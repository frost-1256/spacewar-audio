// SPDX-License-Identifier: MIT
//
// The LPASS side of the microphones of the Nothing Phone (1): LPI pins of the SoundWire
// TX bus, frame-sync generator (VA macro), TX macro clocks and decimators.
//   any SWR_MICn -> DEC1 (left, mono) and DEC2 (right)
// Registers, order and values: WCD938X_MIC_SPEC.md, sections 3.3, 5.1, 5.2 and 5.6.
//
// LpassTx remembers every register before its first change. Teardown() switches off in
// the right order and then puts the old values back; it may be called at any point, also
// after a failure, and more than once. When the ADSP is gone, the Mmio policy refuses
// all of it: the registers have lost their values with the power anyway.
#pragma once
#include "epi_lpass_mmio.hxx"

namespace epi {
namespace audio {

constexpr uint32_t kLpiSwrTxPins[4] = {0, 1, 2, 14};            // clock, data 0, data 1, data 2
constexpr uint32_t kLpiSwrTxCtl[4] = {0x004, 0x006, 0x006, 0x006};
constexpr uint32_t kLpiSwrTxSlewMask = 0xFF;
constexpr uint32_t kLpiSwrTxSlew = 0x55;
constexpr uint32_t LpiCtl(uint32_t pin) { return kLpassPinBase + 0x1000 * pin; }

constexpr uint32_t kMicUnmuteMs = 100;          // after the decimator clock
constexpr uint32_t kMicSettleMs = 300;

struct LpassTxVersion { uint32_t Id0, Id1; };   // expected: 0x01, 0x0F

template <class Mmio, class Delay>
class LpassTx {
public:
    LpassTx(Mmio& mmio, Delay& delay) : mmio_(mmio), delay_(delay), pins_(mmio), clocks_(mmio), gate_(mmio), paths_(mmio) {}
    LpassTx(const LpassTx&) = delete;
    LpassTx& operator=(const LpassTx&) = delete;

    // Reads only. The very first LPASS access has to be this one.
    LpassStatus CheckVersion(LpassTxVersion* version)
    {
        version->Id0 = mmio_.Read32(kLpassVaBase + 0x0C0);
        version->Id1 = 0;
        if (!mmio_.Ok() || LpassLooksBlocked(version->Id0)) return LpassStatus::Blocked;
        version->Id1 = mmio_.Read32(kLpassVaBase + 0x0C4);
        if (!mmio_.Ok() || LpassLooksBlocked(version->Id1)) return LpassStatus::Blocked;
        // 02 0E is Bolero 2.1, which needs a different step in EnableDecimators().
        return (version->Id0 & 0xFF) == 0x01 && (version->Id1 & 0xFF) == 0x0F ? LpassStatus::Ok : LpassStatus::BadVersion;
    }

    LpassStatus EnablePins()
    {
        bool ok = true;
        for (uint32_t i = 0; i < 4; ++i) ok = pins_.SetChecked(LpiCtl(kLpiSwrTxPins[i]), 0x3FF, kLpiSwrTxCtl[i]) && ok;
        ok = pins_.SetChecked(kLpassSlew, kLpiSwrTxSlewMask, kLpiSwrTxSlew) && ok;
        return Result(ok);
    }

    // Macro clock, frame sync and the clock of the SoundWire master.
    LpassStatus EnableClocks()
    {
        const uint32_t running = (mmio_.Read32(kLpassTxBase + 0x000) | mmio_.Read32(kLpassTxBase + 0x008)) & 1;
        if (!mmio_.Ok()) return LpassStatus::Blocked;
        if (running) return LpassStatus::InUse;
        clocksOn_ = true;
        (void)clocks_.Set(kLpassVaBase + 0x000, 0x01, 0x01);
        (void)clocks_.Set(kLpassVaBase + 0x004, 0x03, 0x03);
        (void)clocks_.Set(kLpassVaBase + 0x004, 0x03, 0x01);
        (void)clocks_.Set(kLpassVaBase + 0x080, 0x02, 0x02);
        (void)clocks_.Set(kLpassTxBase + 0x090, 0x01, 0x01);        // 9.6 MHz
        bool ok = clocks_.SetChecked(kLpassTxBase + 0x000, 0x01, 0x01);
        ok = clocks_.SetChecked(kLpassTxBase + 0x004, 0x01, 0x01) && ok;
        (void)clocks_.Set(kLpassTxBase + 0x008, 0x02, 0x02);        // SoundWire: reset, clock, release
        (void)clocks_.Set(kLpassTxBase + 0x008, 0x01, 0x01);
        ok = clocks_.SetChecked(kLpassTxBase + 0x008, 0x03, 0x01) && ok;
        return Result(ok);
    }

    // Hardware clock gating of the SoundWire master off. After EnableClocks().
    LpassStatus DisableSwrGate()
    {
        const bool ok = gate_.SetChecked(kLpassSwrTxGate, 0x2, 0);
        LpassStallUs(delay_, 500);
        return Result(ok);
    }

    // Muted, with the fast high-pass filter. DEC1 takes swrMic[0], DEC2 takes swrMic[1];
    // count: 1 or 2.
    LpassStatus EnableDecimators(const uint32_t* swrMic, uint32_t count)
    {
        if (!count || count > 2 || swrMic[0] > 11 || (count == 2 && swrMic[1] > 11)) return LpassStatus::InvalidParameter;
        decimators_ = count == 2 ? 0x6 : 0x2;
        bool ok = true;
        for (uint32_t n = 1; n <= 2; ++n) {
            if (!(decimators_ & (1u << n))) continue;
            const uint32_t mux = kLpassTxBase + 0x100 + 8 * n;
            const uint32_t dec = Dec(n);
            const uint32_t input = swrMic[n - 1] + 1;                           // 0 is no input
            const bool digital = input >= 5;
            ok = paths_.SetChecked(mux, 0x0F, input) && ok;
            ok = paths_.SetChecked(mux + 4, 0x03, 0x01) && ok;                  // from SoundWire
            // Stock treats SWR_MIC4 and up as digital microphones although SWR_MIC5 carries AMIC5.
            (void)paths_.Set(dec + 0x04, 0x80, digital ? 0x80 : 0x00);
            if (digital) (void)paths_.Set(kLpassVaBase + 0x094, 0x80, 0x00);
            ok = paths_.SetChecked(dec, 0x0F, 0x04) && ok;                      // 48 kHz
            (void)paths_.Set(dec + 0x04, 0x06, 0x00);
            (void)paths_.Set(dec, 0x10, 0x10);                                  // mute
            ok = paths_.SetChecked(dec, 0x30, 0x30) && ok;                      // clock on
            (void)paths_.Set(dec + 0x04, 0x60, 0x40);                           // 150 Hz
            (void)paths_.Set(dec + 0x18, 0x03, 0x02);
            (void)paths_.Set(dec + 0x18, 0x03, 0x01);
            if (!mmio_.Ok()) return LpassStatus::Blocked;
            delay_.SleepMs(6);
            (void)paths_.Set(dec + 0x0C, 0xFF, 0x00);                           // 0 dB
        }
        (void)paths_.Set(kLpassTxBase + 0x088, 0x01, 0x01);                     // SoundWire input clocks, Bolero 2.0 only
        (void)paths_.Set(kLpassTxBase + 0x0D0, 0x0E, 0x0C);
        (void)paths_.Set(kLpassTxBase + 0x0D4, 0x0E, 0x0C);
        for (uint32_t reg = 0x0C0; reg <= 0x0CC; reg += 4) (void)paths_.Set(kLpassTxBase + reg, 0x0E, 0x00);
        return Result(ok && !paths_.Full());
    }

    // kMicUnmuteMs after EnableDecimators().
    LpassStatus Unmute()
    {
        bool ok = true;
        for (uint32_t n = 1; n <= 2; ++n)
            if (decimators_ & (1u << n)) ok = paths_.SetChecked(Dec(n), 0x10, 0x00) && ok;
        return Result(ok);
    }

    // kMicSettleMs after EnableDecimators(): from 150 Hz to 4 Hz.
    LpassStatus SettleHighPass()
    {
        for (uint32_t n = 1; n <= 2; ++n) {
            if (!(decimators_ & (1u << n))) continue;
            (void)paths_.Set(Dec(n) + 0x04, 0x60, 0x00);
            (void)paths_.Set(Dec(n) + 0x18, 0x03, 0x02);
            delay_.StallUs(20);
            (void)paths_.Set(Dec(n) + 0x18, 0x03, 0x01);
        }
        return Result(true);
    }

    void DisableDecimators()
    {
        for (uint32_t n = 1; n <= 2; ++n) {
            if (!(decimators_ & (1u << n))) continue;
            (void)paths_.Set(Dec(n), 0x10, 0x10);
            (void)paths_.Set(Dec(n), 0x20, 0x00);
            (void)paths_.Set(Dec(n) + 0x04, 0x06, 0x00);
            (void)paths_.Set(Dec(n), 0x10, 0x00);
        }
        if (decimators_) (void)paths_.Set(kLpassTxBase + 0x088, 0x01, 0x00);
        decimators_ = 0;
        paths_.Restore();
    }

    // Everything off and every register as it was. The SoundWire master must be stopped.
    LpassStatus Teardown()
    {
        DisableDecimators();
        gate_.Restore();
        if (clocksOn_) {
            (void)clocks_.Set(kLpassTxBase + 0x008, 0x01, 0x00);
            (void)clocks_.Set(kLpassTxBase + 0x004, 0x01, 0x00);
            (void)clocks_.Set(kLpassTxBase + 0x000, 0x01, 0x00);
            (void)clocks_.Set(kLpassVaBase + 0x080, 0x02, 0x00);
            (void)clocks_.Set(kLpassVaBase + 0x004, 0x03, 0x00);
            (void)clocks_.Set(kLpassVaBase + 0x000, 0x01, 0x00);
        }
        clocksOn_ = false;
        clocks_.Restore();
        pins_.Restore();
        return Result(true);
    }

private:
    static constexpr uint32_t Dec(uint32_t n) { return kLpassTxBase + 0x400 + 0x80 * n; }
    LpassStatus Result(bool ok) const { return !mmio_.Ok() ? LpassStatus::Blocked : ok ? LpassStatus::Ok : LpassStatus::VerifyFailed; }

    Mmio& mmio_;
    Delay& delay_;
    LpassJournal<Mmio, 5> pins_;
    LpassJournal<Mmio, 8> clocks_;
    LpassJournal<Mmio, 1> gate_;
    LpassJournal<Mmio, 24> paths_;
    uint32_t decimators_ = 0;
    bool clocksOn_ = false;
};

} // namespace audio
} // namespace epi
