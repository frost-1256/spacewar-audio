// SPDX-License-Identifier: MIT
//
// ON Semiconductor FSA4480 USB Type-C analog audio switch on Nothing Phone (1) (SM7325).
// Bus: QUP0 SE1 (0x00984000, EpiI2c bus_id = 0), 7-bit address 0x42, 400 kHz.
// Expected DEVICE_ID (0x00): 0xF1 (live-verified on spacewar silicon).
//
// Break-before-make is mandatory on every switch transition:
//   1. Write 0x04 = 0x80 (DEVICE_EN = 1, all switches open / high-Z)
//   2. Wait >= 1 ms
//   3. Write 0x05 = select (0x18 USB, 0x00 CTIA, 0x07 OMTP)
//   4. Write 0x04 = enable (0x98 USB, 0x9F Audio)
//   5. Read back and verify 0x06 (SWITCH_STATUS0) and 0x07 (SWITCH_STATUS1)
// On any error during an audio switch, USB 2.0 default mode is restored automatically.
//
// Pure integer C++17, header-only, 100% host-testable.
#pragma once
#include <stdint.h>
#include "audio_soc_profile.hxx"
#include "epii2c_client.hxx"

namespace epi {
namespace audio {

constexpr uint32_t kFsa4480BusId = kActiveAudioSocProfile.fsa4480BusId;           // QUP0 SE1 (0x00984000), GPIO4/5
constexpr uint8_t  kFsa4480Addr = kActiveAudioSocProfile.fsa4480Addr;             // 7-bit I2C address
constexpr uint32_t kFsa4480SpeedKhz = kActiveAudioSocProfile.fsa4480SpeedKhz;
constexpr uint8_t  kFsa4480ExpectedId = kActiveAudioSocProfile.fsa4480ExpectedId; // spacewar silicon DEVICE_ID
constexpr uint32_t kFsaBreakBeforeMakeMs = 1;       // mandatory >= 1 ms open window
constexpr uint32_t kFsaRegDumpCount = 32;           // 0x00..0x1F

// Register map (ON Semi FSA4480 datasheet / Linux fsa4480.c)
namespace fsareg {
constexpr uint8_t kDeviceId       = 0x00;
constexpr uint8_t kOvpIntFlag     = 0x01;
constexpr uint8_t kOvpIntMask     = 0x02;
constexpr uint8_t kOvpStatus      = 0x03;
constexpr uint8_t kSwitchSettings = 0x04;
constexpr uint8_t kSwitchControl  = 0x05;
constexpr uint8_t kSwitchStatus0  = 0x06;
constexpr uint8_t kSwitchStatus1  = 0x07;
constexpr uint8_t kSlowL          = 0x08;
constexpr uint8_t kSlowR          = 0x09;
constexpr uint8_t kSlowMic        = 0x0A;
constexpr uint8_t kSlowSense      = 0x0B;
constexpr uint8_t kSlowGnd        = 0x0C;
constexpr uint8_t kFunctionEnable = 0x12;
constexpr uint8_t kJackStatus     = 0x17;
constexpr uint8_t kReset          = 0x1E;
constexpr uint8_t kCurrentSource  = 0x1F;
} // namespace fsareg

// Exact verified switch register values
namespace fsaval {
constexpr uint8_t kOpenAll         = 0x80;  // 0x04: DEVICE_EN=1, all switches open
constexpr uint8_t kEnableUsb       = 0x98;  // 0x04: DEVICE_EN | DN_L_EN | DP_R_EN
constexpr uint8_t kEnableAudio     = 0x9F;  // 0x04: DEVICE_EN | DN_L | DP_R | SENSE | MIC | AGND
constexpr uint8_t kControlUsb      = 0x18;  // 0x05: DN_L=USB DN, DP_R=USB DP
constexpr uint8_t kControlCtia     = 0x00;  // 0x05: L/R audio, SBU2=MIC, SBU1=AGND, GSBU1=SENSE
constexpr uint8_t kControlOmtp     = 0x07;  // 0x05: L/R audio, SBU1=MIC, SBU2=AGND, GSBU2=SENSE
constexpr uint8_t kSwapMask        = 0x07;  // XOR mask toggling MIC/AGND/SENSE polarity
constexpr uint8_t kStatus0Usb      = 0x14;  // 0x06: DP=01, DN=01, SENSE=00
constexpr uint8_t kStatus1Usb      = 0x00;  // 0x07: SBU2=open, SBU1=open
constexpr uint8_t kStatus0Ctia     = 0x29;  // 0x06: R=10, L=10, SENSE=01
constexpr uint8_t kStatus1Ctia     = 0x0A;  // 0x07: SBU2=MIC(001), SBU1=AGND(010)
constexpr uint8_t kStatus0Omtp     = 0x2A;  // 0x06: R=10, L=10, SENSE=10
constexpr uint8_t kStatus1Omtp     = 0x11;  // 0x07: SBU2=AGND(010), SBU1=MIC(001)
constexpr uint8_t kFuncManual      = 0x08;  // 0x12: slow turn-on enabled, auto-detect off
constexpr uint8_t kSoftReset       = 0x01;  // 0x1E: I2C software reset
constexpr uint8_t kCurrentDefault  = 0x07;  // 0x1F: 700 uA
} // namespace fsaval

enum class FsaStatus : int32_t {
    Ok = 0,
    BusError = -1,
    WrongChip = -2,
    VerifyFailed = -3,
    InvalidMode = -4,
};
constexpr bool FsaOk(FsaStatus s) { return s == FsaStatus::Ok; }

enum class FsaMode : uint32_t {
    Usb = 0,
    AudioCtia = 1,
    AudioOmtp = 2,
};

struct FsaSnapshot {
    uint8_t DeviceId;
    uint8_t Settings;   // 0x04
    uint8_t Control;    // 0x05
    uint8_t Status0;    // 0x06
    uint8_t Status1;    // 0x07
    uint8_t FuncEnable; // 0x12
    uint8_t JackStatus; // 0x17
};

// Bus policy needs:
//   bool ReadReg8(uint8_t addr, uint8_t reg, uint8_t* value);
//   bool WriteReg8(uint8_t addr, uint8_t reg, uint8_t value);
// Delay policy needs:
//   void SleepMs(uint32_t ms);
template <class Bus, class Delay>
class Fsa4480 {
public:
    Fsa4480(Bus& i2cBus, Delay& delay) : bus_(i2cBus), delay_(delay) {}
    Fsa4480(const Fsa4480&) = delete;
    Fsa4480& operator=(const Fsa4480&) = delete;

    FsaMode Mode() const { return mode_; }
    uint8_t CurrentControl() const { return control_; }

    FsaStatus ReadReg(uint8_t reg, uint8_t* value)
    {
        if (!value) return FsaStatus::InvalidMode;
        return bus_.ReadReg8(kFsa4480Addr, reg, value) ? FsaStatus::Ok : FsaStatus::BusError;
    }

    FsaStatus WriteReg(uint8_t reg, uint8_t value)
    {
        return bus_.WriteReg8(kFsa4480Addr, reg, value) ? FsaStatus::Ok : FsaStatus::BusError;
    }

    // Read-only identification check: expects 0x00 == 0xF1.
    FsaStatus Probe(uint8_t* deviceId = nullptr)
    {
        uint8_t id = 0;
        const FsaStatus st = ReadReg(fsareg::kDeviceId, &id);
        if (deviceId) *deviceId = id;
        if (!FsaOk(st)) return st;
        return id == kFsa4480ExpectedId ? FsaStatus::Ok : FsaStatus::WrongChip;
    }

    // Read-only snapshot of key switch registers.
    FsaStatus ReadSnapshot(FsaSnapshot* out)
    {
        if (!out) return FsaStatus::InvalidMode;
        *out = {};
        if (!FsaOk(ReadReg(fsareg::kDeviceId, &out->DeviceId))) return FsaStatus::BusError;
        if (!FsaOk(ReadReg(fsareg::kSwitchSettings, &out->Settings))) return FsaStatus::BusError;
        if (!FsaOk(ReadReg(fsareg::kSwitchControl, &out->Control))) return FsaStatus::BusError;
        if (!FsaOk(ReadReg(fsareg::kSwitchStatus0, &out->Status0))) return FsaStatus::BusError;
        if (!FsaOk(ReadReg(fsareg::kSwitchStatus1, &out->Status1))) return FsaStatus::BusError;
        if (!FsaOk(ReadReg(fsareg::kFunctionEnable, &out->FuncEnable))) return FsaStatus::BusError;
        if (!FsaOk(ReadReg(fsareg::kJackStatus, &out->JackStatus))) return FsaStatus::BusError;
        return FsaStatus::Ok;
    }

    // Read-only dump of registers 0x00..0x1F (Stage 0 headset-probe).
    FsaStatus DumpRegs(uint8_t (&regs)[kFsaRegDumpCount])
    {
        for (uint8_t i = 0; i < kFsaRegDumpCount; ++i) {
            const FsaStatus st = ReadReg(i, &regs[i]);
            if (!FsaOk(st)) return st;
        }
        return FsaStatus::Ok;
    }

    // Break-before-make switch with mandatory >= 1 ms open window and 0x06/0x07 verification.
    // On any error while switching to audio mode, restores USB 2.0 default automatically.
    FsaStatus SetMode(FsaMode target)
    {
        uint8_t select = 0;
        uint8_t enable = 0;
        uint8_t exp06 = 0;
        uint8_t exp07 = 0;
        if (!ModeTable(target, &select, &enable, &exp06, &exp07)) return FsaStatus::InvalidMode;

        const FsaStatus st = ApplyBreakBeforeMake(select, enable, exp06, exp07);
        if (FsaOk(st)) {
            mode_ = target;
            control_ = select;
            return FsaStatus::Ok;
        }
        if (target != FsaMode::Usb) (void)RestoreUsb();
        return st;
    }

    // Toggle MIC / AGND + SENSE polarity (cur_05 ^ 0x07) with break-before-make.
    // Used when WCD9385 MBHC detects OMTP or flipped SBU polarity.
    FsaStatus SwapMicGnd()
    {
        uint8_t cur05 = 0;
        FsaStatus st = ReadReg(fsareg::kSwitchControl, &cur05);
        if (!FsaOk(st)) {
            (void)RestoreUsb();
            return st;
        }
        if (cur05 != fsaval::kControlCtia && cur05 != fsaval::kControlOmtp) {
            (void)RestoreUsb();
            return FsaStatus::InvalidMode;
        }
        const uint8_t next05 = static_cast<uint8_t>(cur05 ^ fsaval::kSwapMask);
        const FsaMode nextMode = next05 == fsaval::kControlOmtp ? FsaMode::AudioOmtp : FsaMode::AudioCtia;
        return SetMode(nextMode);
    }

    // Guaranteed USB 2.0 default restore (0x04=0x80 -> >= 1 ms -> 0x05=0x18 -> 0x04=0x98 -> verify 0x14/0x00).
    FsaStatus RestoreUsb()
    {
        const FsaStatus st = ApplyBreakBeforeMake(fsaval::kControlUsb, fsaval::kEnableUsb,
                                                  fsaval::kStatus0Usb, fsaval::kStatus1Usb);
        if (FsaOk(st)) {
            mode_ = FsaMode::Usb;
            control_ = fsaval::kControlUsb;
        }
        return st;
    }

    // Full I2C software reset (0x1E = 0x01), wait >= 1 ms, verify default USB registers (0x04=0x98, 0x05=0x18).
    FsaStatus SoftReset()
    {
        FsaStatus st = WriteReg(fsareg::kReset, fsaval::kSoftReset);
        if (!FsaOk(st)) return st;
        delay_.SleepMs(kFsaBreakBeforeMakeMs);
        uint8_t s04 = 0, s05 = 0;
        st = ReadReg(fsareg::kSwitchSettings, &s04);
        if (FsaOk(st)) st = ReadReg(fsareg::kSwitchControl, &s05);
        if (!FsaOk(st)) return st;
        if (s04 != fsaval::kEnableUsb || s05 != fsaval::kControlUsb) return FsaStatus::VerifyFailed;
        mode_ = FsaMode::Usb;
        control_ = fsaval::kControlUsb;
        return FsaStatus::Ok;
    }

private:
    static bool ModeTable(FsaMode mode, uint8_t* select, uint8_t* enable, uint8_t* exp06, uint8_t* exp07)
    {
        switch (mode) {
        case FsaMode::Usb:
            *select = fsaval::kControlUsb;
            *enable = fsaval::kEnableUsb;
            *exp06 = fsaval::kStatus0Usb;
            *exp07 = fsaval::kStatus1Usb;
            return true;
        case FsaMode::AudioCtia:
            *select = fsaval::kControlCtia;
            *enable = fsaval::kEnableAudio;
            *exp06 = fsaval::kStatus0Ctia;
            *exp07 = fsaval::kStatus1Ctia;
            return true;
        case FsaMode::AudioOmtp:
            *select = fsaval::kControlOmtp;
            *enable = fsaval::kEnableAudio;
            *exp06 = fsaval::kStatus0Omtp;
            *exp07 = fsaval::kStatus1Omtp;
            return true;
        default:
            return false;
        }
    }

    FsaStatus ApplyBreakBeforeMake(uint8_t select, uint8_t enable, uint8_t exp06, uint8_t exp07)
    {
        // Step 1: Open all switches (high-Z) before changing selection.
        FsaStatus st = WriteReg(fsareg::kSwitchSettings, fsaval::kOpenAll);
        if (!FsaOk(st)) return st;
        // Step 2: Mandatory break-before-make settling window (>= 1 ms).
        delay_.SleepMs(kFsaBreakBeforeMakeMs);
        // Step 3: Select target routing.
        st = WriteReg(fsareg::kSwitchControl, select);
        if (!FsaOk(st)) return st;
        // Step 4: Close target switches.
        st = WriteReg(fsareg::kSwitchSettings, enable);
        if (!FsaOk(st)) return st;
        // Step 5: Read back and verify actual switch status registers 0x06 and 0x07.
        uint8_t st0 = 0, st1 = 0;
        st = ReadReg(fsareg::kSwitchStatus0, &st0);
        if (FsaOk(st)) st = ReadReg(fsareg::kSwitchStatus1, &st1);
        if (!FsaOk(st)) return st;
        return (st0 == exp06 && st1 == exp07) ? FsaStatus::Ok : FsaStatus::VerifyFailed;
    }

    Bus& bus_;
    Delay& delay_;
    FsaMode mode_ = FsaMode::Usb;
    uint8_t control_ = fsaval::kControlUsb;
};

// EpiI2c transport adapter targeting bus 0 (QUP0 SE1, 0x00984000), 400 kHz, addr 0x42.
template <class Target>
class EpiI2cFsaBus {
public:
    I2cClient<Target> client;

    bool Open(uint64_t nowUs)
    {
        client.Try(nowUs);
        return client.Connected();
    }
    void Close() { client.Close(); }
    bool Connected() const { return client.Connected(); }

    bool ReadReg8(uint8_t addr, uint8_t reg, uint8_t* value)
    {
        if (!value || addr != kFsa4480Addr || !client.Connected()) return false;
        EPII2C_TRANSFER x = {};
        x.bus_id = kFsa4480BusId;
        x.addr7 = addr;
        x.write_len = 1;
        x.read_len = 1;
        x.write_buf[0] = reg;
        if (client.Send(x, 0) != EPII2C_OK) return false;
        *value = x.read_buf[0];
        return true;
    }

    bool WriteReg8(uint8_t addr, uint8_t reg, uint8_t value)
    {
        if (addr != kFsa4480Addr || !client.Connected()) return false;
        EPII2C_TRANSFER x = {};
        x.bus_id = kFsa4480BusId;
        x.addr7 = addr;
        x.write_len = 2;
        x.read_len = 0;
        x.write_buf[0] = reg;
        x.write_buf[1] = value;
        return client.Send(x, 0) == EPII2C_OK;
    }
};

} // namespace audio
} // namespace epi
