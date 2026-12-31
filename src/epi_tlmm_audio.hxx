// SPDX-License-Identifier: MIT
//
// TLMM pin setup for the speaker path of the Nothing Phone (1) (SM7325):
// PRI_MI2S on GPIO97..100 and the amplifier reset on GPIO101.
// Register facts and their sources: TFA9873_HW_SPEC.md.
//
// TlmmAudioPins<Mmio> needs a policy with
//     uint32_t Read32(uint32_t offset);
//     void Write32(uint32_t offset, uint32_t value);
// where offset is relative to kTlmmPhysBase. TlmmKernelMmio is the WDK one.
// The caller must own these pins: do not also list them in an ACPI _CRS, since
// the GPIO class driver then changes them on its own.
#pragma once
#include "audio_soc_profile.hxx"

namespace epi {
namespace audio {

// Pin registers start 0x100000 above the 0x0F000000 block. This is also the
// base of the \_SB.GIO0 memory window.
constexpr uint32_t kTlmmPhysBase = kActiveAudioSocProfile.tlmmPhysBase;
constexpr uint32_t kTlmmPinStride = kActiveAudioSocProfile.tlmmPinStride;

constexpr uint32_t kTlmmFuncGpio = 0;
constexpr uint32_t kTlmmFuncMi2s = kActiveAudioSocProfile.mi2sFunc; // pri_mi2s, mi2s0_* on GPIO96..100
constexpr uint32_t kTlmmFuncQup02 = kActiveAudioSocProfile.tfaI2cFunc; // GPIO8, GPIO9

constexpr uint32_t kTlmmCtlManaged = 0x3FF; // pull, function, drive, output enable
constexpr uint32_t kTlmmIoOut = 1u << 1;

enum class TlmmPull : uint32_t { None = 0, Down = 1, Keeper = 2, Up = 3 };

constexpr uint32_t TlmmCtlOffset(uint32_t pin) { return pin * kTlmmPinStride; }
constexpr uint32_t TlmmIoOffset(uint32_t pin) { return pin * kTlmmPinStride + 4; }
// Drive strength is 2..16 mA in steps of 2.
constexpr uint32_t TlmmCtl(uint32_t func, TlmmPull pull, uint32_t driveMa, bool outputEnable)
{
    return static_cast<uint32_t>(pull) | (func << 2) | ((driveMa / 2 - 1) << 6) |
           (outputEnable ? 1u << 9 : 0u);
}

constexpr uint32_t kPinMi2sMclk = 96; // Not connected to the amplifiers; never touched here.
constexpr uint32_t kPinMi2sSck = kActiveAudioSocProfile.mi2sPinSck;
constexpr uint32_t kPinMi2sSd0 = kActiveAudioSocProfile.mi2sPinSd0;  // Amplifiers -> SoC (current sense)
constexpr uint32_t kPinMi2sSd1 = kActiveAudioSocProfile.mi2sPinSd1;  // SoC -> amplifiers (playback)
constexpr uint32_t kPinMi2sWs = kActiveAudioSocProfile.mi2sPinWs;
constexpr uint32_t kPinTfaReset = kActiveAudioSocProfile.tfaResetGpio;

constexpr uint32_t kMi2sActiveCtl = TlmmCtl(kTlmmFuncMi2s, TlmmPull::None, 8, true);
constexpr uint32_t kMi2sSleepCtl = TlmmCtl(kTlmmFuncGpio, TlmmPull::Down, 2, false);
constexpr uint32_t kTfaI2cActiveCtl = TlmmCtl(kTlmmFuncQup02, TlmmPull::Up, 2, false);

static_assert(kMi2sActiveCtl == 0x2C4, "MI2S active pin setup");
static_assert(kMi2sSleepCtl == 0x001, "MI2S sleep pin setup");
static_assert(kTfaI2cActiveCtl == 0x007, "I2C pin setup");

#if defined(_WDMDDK_)
// Maps nothing itself. `base` is MmMapIoSpaceEx(kTlmmPhysBase, ..., PAGE_READWRITE |
// PAGE_NOCACHE) covering at least GPIO97..101.
class TlmmKernelMmio {
public:
    explicit TlmmKernelMmio(void* base) : base_(static_cast<uint8_t*>(base)) {}
    uint32_t Read32(uint32_t offset) { return READ_REGISTER_ULONG(Reg(offset)); }
    void Write32(uint32_t offset, uint32_t value) { WRITE_REGISTER_ULONG(Reg(offset), value); }

private:
    volatile ULONG* Reg(uint32_t offset) { return reinterpret_cast<volatile ULONG*>(base_ + offset); }
    uint8_t* base_;
};
#endif

template <class Mmio>
class TlmmAudioPins {
public:
    explicit TlmmAudioPins(Mmio& mmio) : mmio_(mmio) {}

    // Record the five pins. Later calls keep the first record until Restore().
    bool Save()
    {
        if (saved_) return true;
        for (uint32_t i = 0; i < kPinCount; ++i) {
            ctl_[i] = mmio_.Read32(TlmmCtlOffset(kFirstPin + i));
            io_[i] = mmio_.Read32(TlmmIoOffset(kFirstPin + i));
            if (ctl_[i] == 0xFFFFFFFFu) return false; // Unmapped or blocked window.
        }
        saved_ = true;
        return true;
    }

    // Route GPIO97..100 to PRI_MI2S. Do this before the ADSP starts the port.
    bool EnableMi2s()
    {
        if (!Save()) return false;
        for (uint32_t pin = kPinMi2sSck; pin <= kPinMi2sWs; ++pin) {
            // The stock setup also latches the GPIO output high.
            mmio_.Write32(TlmmIoOffset(pin), mmio_.Read32(TlmmIoOffset(pin)) | kTlmmIoOut);
            WriteCtl(pin, kMi2sActiveCtl);
        }
        return Mi2sEnabled();
    }

    // Input with pull-down. Do this after the amplifiers are powered down.
    bool SleepMi2s()
    {
        if (!Save()) return false;
        for (uint32_t pin = kPinMi2sSck; pin <= kPinMi2sWs; ++pin) WriteCtl(pin, kMi2sSleepCtl);
        return true;
    }

    bool Mi2sEnabled()
    {
        for (uint32_t pin = kPinMi2sSck; pin <= kPinMi2sWs; ++pin)
            if ((mmio_.Read32(TlmmCtlOffset(pin)) & kTlmmCtlManaged) != kMi2sActiveCtl) return false;
        return true;
    }

    // High asserts reset. Pull and drive keep their current values, as on stock.
    bool SetReset(bool high)
    {
        if (!Save()) return false;
        // Latch the level first so that enabling the output cannot glitch.
        const uint32_t io = mmio_.Read32(TlmmIoOffset(kPinTfaReset));
        mmio_.Write32(TlmmIoOffset(kPinTfaReset), high ? (io | kTlmmIoOut) : (io & ~kTlmmIoOut));
        const uint32_t ctl = mmio_.Read32(TlmmCtlOffset(kPinTfaReset));
        mmio_.Write32(TlmmCtlOffset(kPinTfaReset), (ctl & ~kFuncMask) | kOutputEnable);
        (void)mmio_.Read32(TlmmCtlOffset(kPinTfaReset)); // Flush before the caller's delay.
        return true;
    }

    // Put back what Save() found. Does nothing without a record.
    void Restore()
    {
        if (!saved_) return;
        for (uint32_t i = 0; i < kPinCount; ++i) {
            const uint32_t pin = kFirstPin + i;
            // Never drive a level the pin did not have: set the latch first if the
            // pin goes back to an output, and stop driving first if it does not.
            const bool output = (ctl_[i] & kOutputEnable) != 0;
            if (output) mmio_.Write32(TlmmIoOffset(pin), io_[i]);
            mmio_.Write32(TlmmCtlOffset(pin), ctl_[i]);
            if (!output) mmio_.Write32(TlmmIoOffset(pin), io_[i]);
        }
        (void)mmio_.Read32(TlmmCtlOffset(kPinTfaReset));
        saved_ = false;
    }

private:
    static constexpr uint32_t kFirstPin = kPinMi2sSck;
    static constexpr uint32_t kPinCount = kPinTfaReset - kPinMi2sSck + 1;
    static constexpr uint32_t kFuncMask = 0xFu << 2;
    static constexpr uint32_t kOutputEnable = 1u << 9;

    void WriteCtl(uint32_t pin, uint32_t managed)
    {
        const uint32_t ctl = mmio_.Read32(TlmmCtlOffset(pin));
        mmio_.Write32(TlmmCtlOffset(pin), (ctl & ~kTlmmCtlManaged) | managed);
        (void)mmio_.Read32(TlmmCtlOffset(pin));
    }

    Mmio& mmio_;
    uint32_t ctl_[kPinCount] = {};
    uint32_t io_[kPinCount] = {};
    bool saved_ = false;
};

} // namespace audio
} // namespace epi
