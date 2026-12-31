// SPDX-License-Identifier: MIT
//
// The LPASS side of USB-C analog headphones on Nothing Phone (1) (SM7325):
//   - LPI RX SoundWire pins: GPIO3 (rx_swr_clk), GPIO4 (rx_swr_data0), GPIO5 (rx_swr_data1)
//     preserving TX slew bits [7:0] in 0x0355A000.
//   - Bolero RX Macro (0x03200000): MCLK/FS_CNT/SWR clocks (+0x100/+0x104/+0x108, verified
//     against stock rx_macro_dlkm.ko) and stereo interpolators INT0/INT1 (+0x400/+0x480).
//   - SoundWire RX Master (0x03210000, HCTL gate 0x032A90A0): reuses SwrMaster<Mmio, Delay>
//     with kSwrFifoCpu1, enumerates wcd938x-rx-slave (0x0D_01170224) while strictly ignoring
//     pm8350b-swr-haptics (0x01_F0170220) and leaving RX SWR port 6 untouched.
//
// Prerequisites:
//   - ADSP votes 3 (LPASS_HW_MACRO) and 4 (LPASS_HW_DCODEC) held.
//   - RX clocks 0x30E (RX_CORE_MCLK) and 0x30F (RX_CORE_NPL_MCLK) at 22,579,200 Hz.
//   - PM7325 L17 (cdc-vdd-buck, 1.8 V) for WCD9385 HPHL/HPHR output stage.
//
// Every register modified is journaled before its first write and restored in reverse
// order by Teardown(). Pure integer C++17, header-only, 100% host-testable.
#pragma once
#include "epi_swr.hxx"
#include "epi_lpass_tx.hxx"         // LpiCtl()

namespace epi {
namespace audio {

constexpr uint32_t kLpiSwrRxPins[3] = {3, 4, 5};                // rx_swr_clk, rx_swr_data0, rx_swr_data1
constexpr uint32_t kLpiSwrRxCtl[3] = {0x004, 0x006, 0x006};     // func1, 2 mA; clk no-pull, data0/1 bus-hold
constexpr uint32_t kLpiSwrRxSleepCtl = 0x005;                   // sleep configuration
// RX slew bits in 0x0355A000: strictly disjoint from TX bits [7:0] (kLpiSwrTxSlewMask = 0xFF).
constexpr uint32_t kLpiSwrRxSlewMask = 0x3F00;
constexpr uint32_t kLpiSwrRxSlew = 0x1500;
static_assert((kLpiSwrRxSlewMask & kLpiSwrTxSlewMask) == 0, "RX slew must never overwrite TX slew bits [7:0]");

// SoundWire RX slave IDs (spacewar.dts:23025, 23037).
constexpr uint32_t kWcdRxIdLow = kActiveAudioSocProfile.wcdRxSwrIdLow;        // wcd938x-rx-slave
constexpr uint32_t kWcdRxIdHigh = kActiveAudioSocProfile.wcdRxSwrIdHigh;
constexpr uint32_t kHapticsSwrIdLow = kActiveAudioSocProfile.hapticsSwrIdLow; // pm8350b-swr-haptics: MUST be ignored
constexpr uint32_t kHapticsSwrIdHigh = kActiveAudioSocProfile.hapticsSwrIdHigh;
constexpr uint8_t  kHapticsSwrPort = kActiveAudioSocProfile.hapticsSwrPort;   // port 6 belongs to haptics: NEVER enable

// RX SoundWire data ports (spacewar.dts:23021, 23143):
//   Port 1: HPHL (0x09) + HPHR (0x0A), mask 0x03
//   Port 2: CLSH (0x0D), mask 0x01
//   Port 3: COMP_L (0x0B) + COMP_R (0x0C), mask 0x03 (optional, disabled in Stage 1)
constexpr uint32_t kWcdRxCorePortCount = 2;
constexpr SwrPort kWcdRxCorePorts[kWcdRxCorePortCount] = {
    // master port, mask; slave port, mask; interval, offset1, offset2, lane
    {1, 0x03, 1, 0x03, 3, 0, 0, 0},
    {2, 0x01, 2, 0x01, 3, 1, 0, 0},
};
constexpr SwrPort kWcdRxCompPort = {3, 0x03, 3, 0x03, 7, 2, 0, 0};

static_assert(kWcdRxCorePorts[0].MasterPort != kHapticsSwrPort &&
              kWcdRxCorePorts[1].MasterPort != kHapticsSwrPort &&
              kWcdRxCompPort.MasterPort != kHapticsSwrPort,
              "RX SWR audio ports must never collide with haptics port 6");

// Bolero 2.0 RX macro register offsets (verified against stock rx_macro_dlkm.ko).
namespace rxreg {
constexpr uint32_t kTopCfg0        = 0x000;
constexpr uint32_t kRx0Mux         = 0x020;     // RX_MACRO RX0 MUX (AIF1_PB = 1)
constexpr uint32_t kRx1Mux         = 0x024;     // RX_MACRO RX1 MUX (AIF1_PB = 1)
constexpr uint32_t kInt0Mix1Inp0   = 0x034;     // RX INT0_1 MIX1 INP0 (RX0 = 1)
constexpr uint32_t kInt1Mix1Inp0   = 0x038;     // RX INT1_1 MIX1 INP0 (RX1 = 2)
constexpr uint32_t kMclkControl    = 0x100;     // [0]: MCLK_EN, [1]: MCLK2_EN
constexpr uint32_t kFsCntControl   = 0x104;     // [0]: FS_CNT_EN, [1]: FS_CNT_RESET
constexpr uint32_t kSwrControl     = 0x108;     // [0]: SWR_CLK_EN, [1]: SWR_RESET
constexpr uint32_t kRx0PathCtl     = 0x400;     // [3:0] rate (4=48k), [4] mute, [5] clk, [6] reset
constexpr uint32_t kRx0PathCfg0    = 0x404;
constexpr uint32_t kRx0VolCtl      = 0x40C;     // 0x00 = 0 dB (mixer value 84)
constexpr uint32_t kRx0DsmDemCtl   = 0x42C;     // [0]: CLSH_DSM_OUT
constexpr uint32_t kRx1PathCtl     = 0x480;
constexpr uint32_t kRx1PathCfg0    = 0x484;
constexpr uint32_t kRx1VolCtl      = 0x48C;
constexpr uint32_t kRx1DsmDemCtl   = 0x4AC;
constexpr uint32_t kClshCrc        = 0x508;
constexpr uint32_t kComp0Ctl0      = 0x780;
constexpr uint32_t kComp1Ctl0      = 0x790;
} // namespace rxreg

struct LpassRxVersion { uint32_t Id0, Id1; };   // expected: 0x01, 0x0F (Bolero 2.0)

template <class Mmio, class Delay>
class LpassRx {
public:
    LpassRx(Mmio& mmio, Delay& delay)
        : mmio_(mmio), delay_(delay), pins_(mmio), clocks_(mmio), gate_(mmio), paths_(mmio) {}
    LpassRx(const LpassRx&) = delete;
    LpassRx& operator=(const LpassRx&) = delete;

    // Reads only. Verify Bolero 2.0 (0x01, 0x0F) before any RX macro write.
    LpassStatus CheckVersion(LpassRxVersion* version)
    {
        version->Id0 = mmio_.Read32(kLpassVaBase + 0x0C0);
        version->Id1 = 0;
        if (!mmio_.Ok() || LpassLooksBlocked(version->Id0)) return LpassStatus::Blocked;
        version->Id1 = mmio_.Read32(kLpassVaBase + 0x0C4);
        if (!mmio_.Ok() || LpassLooksBlocked(version->Id1)) return LpassStatus::Blocked;
        return (version->Id0 & 0xFF) == 0x01 && (version->Id1 & 0xFF) == 0x0F
            ? LpassStatus::Ok : LpassStatus::BadVersion;
    }

    // Configure LPI GPIO3/4/5 and RX slew bits while preserving TX slew bits [7:0].
    LpassStatus EnablePins()
    {
        bool ok = true;
        for (uint32_t i = 0; i < 3; ++i)
            ok = pins_.SetChecked(LpiCtl(kLpiSwrRxPins[i]), 0x3FF, kLpiSwrRxCtl[i]) && ok;
        ok = pins_.SetChecked(kLpassSlew, kLpiSwrRxSlewMask, kLpiSwrRxSlew) && ok;
        return Result(ok);
    }

    // Enable VA frame-sync (if not already active) and Bolero RX macro + RX SWR clocks.
    LpassStatus EnableClocks()
    {
        const uint32_t running = (mmio_.Read32(kLpassRxBase + rxreg::kMclkControl) |
                                  mmio_.Read32(kLpassRxBase + rxreg::kSwrControl)) & 1;
        if (!mmio_.Ok()) return LpassStatus::Blocked;
        if (running) return LpassStatus::InUse;
        clocksOn_ = true;

        // VA frame-sync generator: start if not already enabled by TX macro.
        const uint32_t vaOn = mmio_.Read32(kLpassVaBase + 0x000) & 1;
        if (!mmio_.Ok()) return LpassStatus::Blocked;
        if (!vaOn) {
            vaStarted_ = true;
            (void)clocks_.Set(kLpassVaBase + 0x000, 0x01, 0x01);
            (void)clocks_.Set(kLpassVaBase + 0x004, 0x03, 0x03);
            (void)clocks_.Set(kLpassVaBase + 0x004, 0x03, 0x01);
            (void)clocks_.Set(kLpassVaBase + 0x080, 0x02, 0x02);
        }

        // Verified against rx_macro_mclk_enable + rx_swrm_clock in stock rx_macro_dlkm.ko.
        bool ok = clocks_.SetChecked(kLpassRxBase + rxreg::kMclkControl, 0x01, 0x01);
        ok = clocks_.SetChecked(kLpassRxBase + rxreg::kMclkControl, 0x02, 0x02) && ok;
        (void)clocks_.Set(kLpassRxBase + rxreg::kFsCntControl, 0x02, 0x00);
        ok = clocks_.SetChecked(kLpassRxBase + rxreg::kFsCntControl, 0x01, 0x01) && ok;
        (void)clocks_.Set(kLpassRxBase + rxreg::kSwrControl, 0x02, 0x02);
        (void)clocks_.Set(kLpassRxBase + rxreg::kSwrControl, 0x01, 0x01);
        ok = clocks_.SetChecked(kLpassRxBase + rxreg::kSwrControl, 0x03, 0x01) && ok;
        return Result(ok);
    }

    // Clear RX SoundWire HCTL hardware clock gate (0x032A90A0 bit 1). After EnableClocks().
    LpassStatus DisableSwrGate()
    {
        const bool ok = gate_.SetChecked(kLpassSwrRxGate, 0x2, 0);
        LpassStallUs(delay_, 500);
        return Result(ok);
    }

    // Configure stereo 48 kHz digital path: AIF1_PB -> RX0/RX1 -> INT0/INT1 -> CLSH_DSM_OUT.
    // Starts muted (PGA mute bit 4 = 1); call Unmute() after WCD9385 HPH PA ramp completes.
    LpassStatus EnableInterpolators(bool enableCompander = false)
    {
        bool ok = true;
        interpOn_ = true;
        companderOn_ = enableCompander;

        // Input muxes and interpolator mixer inputs.
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx0Mux, 0x0F, 0x01) && ok;        // AIF1_PB
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx1Mux, 0x0F, 0x01) && ok;        // AIF1_PB
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kInt0Mix1Inp0, 0x0F, 0x01) && ok;  // RX0
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kInt1Mix1Inp0, 0x0F, 0x02) && ok;  // RX1

        // DEM muxes -> CLSH_DSM_OUT.
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx0DsmDemCtl, 0x01, 0x01) && ok;
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx1DsmDemCtl, 0x01, 0x01) && ok;

        // INT0 and INT1 path control: 48 kHz (0x04), muted (0x10), reset pulse (0x40), clock on (0x20).
        constexpr uint32_t kPathBase[2] = {rxreg::kRx0PathCtl, rxreg::kRx1PathCtl};
        constexpr uint32_t kVolBase[2]  = {rxreg::kRx0VolCtl,  rxreg::kRx1VolCtl};
        for (uint32_t i = 0; i < 2; ++i) {
            const uint32_t ctl = kLpassRxBase + kPathBase[i];
            ok = paths_.SetChecked(ctl, 0x0F, 0x04) && ok;      // 48 kHz
            (void)paths_.Set(ctl, 0x10, 0x10);                  // PGA mute during bring-up
            (void)paths_.Set(ctl, 0x40, 0x40);                  // soft reset
            (void)paths_.Set(ctl, 0x40, 0x00);                  // release reset
            ok = paths_.SetChecked(ctl, 0x30, 0x30) && ok;      // muted + clock enabled
            (void)paths_.Set(kLpassRxBase + kVolBase[i], 0xFF, 0x00); // 0 dB
        }

        // Class-H CRC / dynamic supply sideband enable.
        (void)paths_.Set(kLpassRxBase + rxreg::kClshCrc, 0x01, 0x01);

        if (enableCompander) {
            (void)paths_.Set(kLpassRxBase + rxreg::kComp0Ctl0, 0x01, 0x01);
            (void)paths_.Set(kLpassRxBase + rxreg::kComp1Ctl0, 0x01, 0x01);
        }
        return Result(ok && !paths_.Full());
    }

    LpassStatus Unmute()
    {
        if (!interpOn_) return LpassStatus::InvalidParameter;
        bool ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx0PathCtl, 0x10, 0x00);
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx1PathCtl, 0x10, 0x00) && ok;
        return Result(ok);
    }

    LpassStatus Mute()
    {
        if (!interpOn_) return LpassStatus::Ok;
        bool ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx0PathCtl, 0x10, 0x10);
        ok = paths_.SetChecked(kLpassRxBase + rxreg::kRx1PathCtl, 0x10, 0x10) && ok;
        return Result(ok);
    }

    void DisableInterpolators()
    {
        if (interpOn_) {
            (void)paths_.Set(kLpassRxBase + rxreg::kRx0PathCtl, 0x10, 0x10);
            (void)paths_.Set(kLpassRxBase + rxreg::kRx1PathCtl, 0x10, 0x10);
            (void)paths_.Set(kLpassRxBase + rxreg::kRx0PathCtl, 0x20, 0x00);
            (void)paths_.Set(kLpassRxBase + rxreg::kRx1PathCtl, 0x20, 0x00);
            if (companderOn_) {
                (void)paths_.Set(kLpassRxBase + rxreg::kComp0Ctl0, 0x01, 0x00);
                (void)paths_.Set(kLpassRxBase + rxreg::kComp1Ctl0, 0x01, 0x00);
            }
            (void)paths_.Set(kLpassRxBase + rxreg::kClshCrc, 0x01, 0x00);
        }
        interpOn_ = false;
        companderOn_ = false;
        paths_.Restore();
    }

    // Strict reverse-order teardown. Caller must stop SWR RX master before calling Teardown().
    LpassStatus Teardown()
    {
        DisableInterpolators();
        gate_.Restore();
        if (clocksOn_) {
            (void)clocks_.Set(kLpassRxBase + rxreg::kSwrControl, 0x01, 0x00);
            (void)clocks_.Set(kLpassRxBase + rxreg::kFsCntControl, 0x01, 0x00);
            (void)clocks_.Set(kLpassRxBase + rxreg::kMclkControl, 0x03, 0x00);
            if (vaStarted_) {
                (void)clocks_.Set(kLpassVaBase + 0x080, 0x02, 0x00);
                (void)clocks_.Set(kLpassVaBase + 0x004, 0x03, 0x00);
                (void)clocks_.Set(kLpassVaBase + 0x000, 0x01, 0x00);
            }
        }
        clocksOn_ = false;
        vaStarted_ = false;
        clocks_.Restore();
        pins_.Restore();
        return Result(true);
    }

private:
    LpassStatus Result(bool ok) const
    {
        return !mmio_.Ok() ? LpassStatus::Blocked : ok ? LpassStatus::Ok : LpassStatus::VerifyFailed;
    }

    Mmio& mmio_;
    Delay& delay_;
    LpassJournal<Mmio, 4> pins_;        // 3 LPI pins + slew
    LpassJournal<Mmio, 8> clocks_;      // VA (optional 3) + RX clocks (3)
    LpassJournal<Mmio, 1> gate_;        // 0x032A90A0
    LpassJournal<Mmio, 16> paths_;      // muxes, DEM, INT0/1, vol, CLSH, compander
    bool clocksOn_ = false;
    bool vaStarted_ = false;
    bool interpOn_ = false;
    bool companderOn_ = false;
};

// WCD9385 RX SoundWire slave controller (0x0D_01170224 on SWR RX Master 0x03210000).
// Explicitly ignores pm8350b-swr-haptics (0x01_F0170220) and never touches port 6.
template <class Swr>
class Wcd938xRxSlave {
public:
    explicit Wcd938xRxSlave(Swr& swr) : swr_(swr) {}
    Wcd938xRxSlave(const Wcd938xRxSlave&) = delete;
    Wcd938xRxSlave& operator=(const Wcd938xRxSlave&) = delete;

    LpassStatus Attach()
    {
        const LpassStatus st = swr_.Enumerate(kWcdRxIdLow, kWcdRxIdHigh, &device_);
        portsOn_ = false;
        companderOn_ = false;
        return st;
    }

    uint32_t Device() const { return device_; }

    // Enable RX SoundWire data ports: Port 1 (HPHL+HPHR) + Port 2 (CLSH), optionally Port 3 (COMP).
    // Never touches port 6 (pm8350b-swr-haptics).
    LpassStatus EnablePorts(bool enableCompander = false)
    {
        if (!device_) return LpassStatus::NotEnumerated;
        portsOn_ = true;
        companderOn_ = enableCompander;
        SwrPort ports[3] = {kWcdRxCorePorts[0], kWcdRxCorePorts[1], kWcdRxCompPort};
        const uint32_t count = enableCompander ? 3u : kWcdRxCorePortCount;
        const uint32_t bank = swr_.ActiveBank() ^ 1;
        swr_.ClearErrors();
        LpassStatus st = swr_.SetHostClockDiv2(bank);
        if (LpassOk(st)) st = swr_.SetPorts(bank, device_, ports, count, true);
        if (LpassOk(st)) st = swr_.SwitchBank(bank, kSwrFrame9M6);
        if (LpassOk(st)) st = swr_.SetPorts(bank ^ 1, device_, ports, count, true);
        return LpassOk(st) ? swr_.CheckErrors() : st;
    }

    LpassStatus DisablePorts()
    {
        if (!portsOn_ || !device_) {
            portsOn_ = false;
            return LpassStatus::Ok;
        }
        portsOn_ = false;
        SwrPort ports[3] = {kWcdRxCorePorts[0], kWcdRxCorePorts[1], kWcdRxCompPort};
        const uint32_t count = companderOn_ ? 3u : kWcdRxCorePortCount;
        companderOn_ = false;
        const uint32_t bank = swr_.ActiveBank() ^ 1;
        LpassStatus st = swr_.SetPorts(bank, device_, ports, count, false);
        if (LpassOk(st)) st = swr_.SwitchBank(bank, kSwrFrameIdle);
        if (LpassOk(st)) st = swr_.SetPorts(bank ^ 1, device_, ports, count, false);
        return st;
    }

private:
    Swr& swr_;
    uint32_t device_ = 0;
    bool portsOn_ = false;
    bool companderOn_ = false;
};

} // namespace audio
} // namespace epi
