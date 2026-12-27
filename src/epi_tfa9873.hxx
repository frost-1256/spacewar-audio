// SPDX-License-Identifier: MIT
//
// Control module for the two TFA9873 (N1B0 silicon) speaker amplifiers of the
// Nothing Phone (1). Register facts and their sources: TFA9873_HW_SPEC.md.
//
// Freestanding C++17: no exceptions, RTTI, heap or STL. All calls must be made
// at PASSIVE_LEVEL by one owner at a time; the module does no locking.
#pragma once
#if defined(_KERNEL_MODE)
// The kernel CRT has no <stdint.h>, and the compiler's one clashes with it.
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef int int32_t;
typedef unsigned int uint32_t;
#else
#include <stdint.h>
#endif

namespace epi {
namespace audio {

enum class TfaStatus : int32_t {
    Ok = 0,
    InvalidParameter = -1,
    BusError = -2,
    WrongChip = -3,          // Revision register is not a supported TFA9873.
    NotConfigured = -4,      // ColdConfigure() has not succeeded since the last reset.
    ClockTimeout = -5,       // Power-up: CLKS stayed 0. Power-down: PWDN did not stick.
    ResetTimeout = -6,       // I2CR did not self-clear.
    ForbiddenRegister = -7,  // The write could program one-time memory.
};

constexpr bool TfaOk(TfaStatus s) { return s == TfaStatus::Ok; }

// Transport. Values are in host order; the bus carries them MSB first (see
// TfaEncodeWrite). Addresses are 7-bit.
class ITfaBus {
public:
    virtual bool ReadReg16(uint8_t addr, uint8_t reg, uint16_t* value) = 0;
    virtual bool WriteReg16(uint8_t addr, uint8_t reg, uint16_t value) = 0;
    virtual void DelayMs(uint32_t ms) = 0;
    // Physical level of TLMM GPIO101. High holds both amplifiers in reset.
    virtual void SetResetGpio(bool high) = 0;

protected:
    ITfaBus() = default;
    ~ITfaBus() = default;
};

// Wire format helpers for the SPB transport.
// Write: START addr+W, reg, MSB, LSB, STOP.
// Read:  START addr+W, reg, RESTART addr+R, MSB, LSB, STOP.
constexpr uint32_t kTfaWriteFrameBytes = 3;
inline void TfaEncodeWrite(uint8_t reg, uint16_t value, uint8_t (&frame)[kTfaWriteFrameBytes])
{
    frame[0] = reg;
    frame[1] = static_cast<uint8_t>(value >> 8);
    frame[2] = static_cast<uint8_t>(value & 0xFF);
}
constexpr uint16_t TfaDecodeRead(uint8_t msb, uint8_t lsb)
{
    return static_cast<uint16_t>((static_cast<uint32_t>(msb) << 8) | lsb);
}

// Bitfield descriptor: register [15:8], lowest bit [7:4], width-1 [3:0]. This
// is the encoding the firmware container uses.
using TfaBf = uint16_t;
constexpr uint8_t TfaBfReg(TfaBf bf) { return static_cast<uint8_t>(bf >> 8); }
constexpr uint32_t TfaBfShift(TfaBf bf) { return (bf >> 4) & 0xFu; }
constexpr uint32_t TfaBfWidth(TfaBf bf) { return (bf & 0xFu) + 1u; }
constexpr uint16_t TfaBfMax(TfaBf bf) { return static_cast<uint16_t>((1u << TfaBfWidth(bf)) - 1u); }
constexpr uint16_t TfaBfMask(TfaBf bf)
{
    return static_cast<uint16_t>(static_cast<uint32_t>(TfaBfMax(bf)) << TfaBfShift(bf));
}
constexpr uint16_t TfaBfInsert(uint16_t reg, TfaBf bf, uint16_t value)
{
    return static_cast<uint16_t>((reg & ~static_cast<uint32_t>(TfaBfMask(bf))) |
                                 ((static_cast<uint32_t>(value) << TfaBfShift(bf)) & TfaBfMask(bf)));
}
constexpr uint16_t TfaBfExtract(uint16_t reg, TfaBf bf)
{
    return static_cast<uint16_t>((reg & TfaBfMask(bf)) >> TfaBfShift(bf));
}

namespace tfabf {
constexpr TfaBf PowerDown = 0x0000;       // PWDN
constexpr TfaBf SoftReset = 0x0010;       // I2CR, self-clearing
constexpr TfaBf AmpEnable = 0x0030;       // AMPE
constexpr TfaBf BoostEnable = 0x0040;     // DCA
constexpr TfaBf SourceConfigured = 0x0120;// MANSCONF
constexpr TfaBf SampleRate = 0x0203;      // AUDFS
constexpr TfaBf InputLevel = 0x0240;      // INPLEV
constexpr TfaBf SenseFracDelay = 0x0255;  // FRACTDEL
constexpr TfaBf PllRefInternal = 0x0420;  // REFCKSEL
constexpr TfaBf FsSyncEnable = 0x0480;    // FSSYNCEN
constexpr TfaBf ClocksStable = 0x1060;    // CLKS
constexpr TfaBf PllLock = 0x1160;         // PLLS
constexpr TfaBf AmpEngaged = 0x11D0;      // SWS
constexpr TfaBf AmpEnabled = 0x11E0;      // AMPS
constexpr TfaBf RefsEnabled = 0x11F0;     // AREFS
constexpr TfaBf ManagerState = 0x1433;    // MANSTATE
constexpr TfaBf TdmSlots = 0x2013;        // TDMSLOTS (slots - 1)
constexpr TfaBf TdmBckPerFs = 0x20C3;     // TDMNBCK
constexpr TfaBf TdmSlotLength = 0x2144;   // TDMSLLN (bits - 1)
constexpr TfaBf TdmSampleSize = 0x2224;   // TDMSSIZE (bits - 1)
constexpr TfaBf TdmCurrentEnable = 0x2330;// TDMCSE
constexpr TfaBf TdmVoltageEnable = 0x2340;// TDMVSE
constexpr TfaBf TdmSink0Slot = 0x2603;    // TDMSPKS: slot that is played
constexpr TfaBf TdmSink1Slot = 0x2643;    // TDMDCS
constexpr TfaBf TdmCurrentSlot = 0x26C3;  // TDMCSS
constexpr TfaBf TdmVoltageSlot = 0x2703;  // TDMVSS
constexpr TfaBf AmpOcpRef = 0x54A1;
constexpr TfaBf PwmFreq = 0x5900;         // PWMFREQ
constexpr TfaBf SpeakerGain = 0x5F63;     // TDMSPKG
constexpr TfaBf IdlePowerMode = 0x60E1;   // IPM
constexpr TfaBf LowNoiseMode = 0x62E1;    // LNMODE
constexpr TfaBf LowPower1Mode = 0x64E1;   // LPM1MODE
constexpr TfaBf TdmSourceMap = 0x6802;    // TDMSRCMAP
constexpr TfaBf TdmSourceA = 0x6831;      // TDMSRCAS
constexpr TfaBf TdmSourceB = 0x6851;      // TDMSRCBS
constexpr TfaBf CurrentComp = 0x6F50;     // ENCURCOMP
constexpr TfaBf BoostMaxCurrent = 0x7003; // DCMCC
constexpr TfaBf BoostSlope = 0x71C1;
constexpr TfaBf BoostOcpRef = 0x7371;
constexpr TfaBf BoostTrip1 = 0x7444;      // DCTRIP
constexpr TfaBf BoostTripTrack = 0x7584;  // DCTRIPT
constexpr TfaBf BoostVoltage2 = 0x7695;   // DCVOS
constexpr TfaBf SenseTranSkip = 0x8510;
constexpr TfaBf ExtTempSelect = 0xB190;   // TROS
constexpr TfaBf PllLutSelect = 0xF910;
} // namespace tfabf

constexpr uint8_t kTfaAddrTop = 0x34;     // 'P', slot 0 (left), earpiece speaker
constexpr uint8_t kTfaAddrBottom = 0x35;  // 'S', slot 1 (right), bottom speaker
constexpr uint8_t kTfaRegRevision = 0x03;
constexpr uint16_t kTfaRevision9873B0 = 0x0B73;

constexpr uint32_t kTfaResetHoldMs = 10;
constexpr uint32_t kTfaResetSettleMs = 10;
constexpr uint32_t kTfaClockPollMs = 10;
constexpr uint32_t kTfaClockOnPolls = 11;
constexpr uint32_t kTfaShutdownPolls = 10;  // kTfaClockPollMs apart
constexpr uint32_t kTfaBusRetries = 5;
constexpr uint32_t kTfaBusRetryMs = 5;

enum class TfaProfile : uint8_t { Speaker, Receiver, Powerdown };

// Fault bits for TfaDiagnostics::Faults.
enum TfaFault : uint32_t {
    kTfaFaultOverTemp = 1u << 0,
    kTfaFaultUnderVoltage = 1u << 1,
    kTfaFaultOverVoltage = 1u << 2,
    kTfaFaultAmpOverCurrent = 1u << 3,
    kTfaFaultBoostOverCurrent = 1u << 4,
    kTfaFaultLostClock = 1u << 5,
    kTfaFaultTdm = 1u << 6,
    kTfaFaultClockOutOfRange = 1u << 7,
    kTfaFaultManagerAlarm = 1u << 8,
};

constexpr uint32_t kTfaDumpCount = 32;
struct TfaDiagnostics {
    uint8_t Address;
    uint8_t ManagerState;       // MANSTATE
    bool ClocksStable;
    bool PllLocked;
    bool AmpEngaged;
    bool RefsEnabled;
    uint32_t Faults;            // TfaFault bits collected since PowerUpClocks()
    int32_t TemperatureC;       // Signed 9-bit TEMPS
    uint32_t VddpMillivolts;    // VDDPS, full scale 1023 = 13 V
    uint16_t BatteryRaw;        // BATS, scale not confirmed for this chip
    uint8_t Registers[kTfaDumpCount];
    uint16_t Values[kTfaDumpCount];
};

// One amplifier.
class TfaAmp {
public:
    void Attach(ITfaBus* bus, uint8_t addr);

    uint8_t Address() const { return addr_; }
    bool Configured() const { return configured_; }
    bool Running() const { return running_; }
    TfaProfile Profile() const { return profile_; }

    // Accepts only revision 0x0B73. `revision` (optional) gets the raw value.
    TfaStatus Probe(uint16_t* revision = nullptr);

    // Soft reset, key unlock, silicon settings, board settings and profile.
    // Ends powered down with the output stage off. Needs no I2S clock.
    TfaStatus ColdConfigure(TfaProfile profile);

    // Change settings. The chip must be stopped (PowerDown) first.
    TfaStatus ApplyProfile(TfaProfile profile);

    // BCLK and WS must already be running. Clears AMPE together with PWDN, so the
    // output stage is off whatever the register held before.
    TfaStatus PowerUpClocks();
    // Turn the output stage on (or off while muted).
    TfaStatus EnableOutput();
    // Safe at any time after ColdConfigure. Keep BCLK/WS running until it returns.
    // CLKS is no sign of a stop: it follows the external clock, not the amplifier.
    TfaStatus PowerDown();

    TfaStatus SetMute(bool mute);
    bool Muted() const { return muted_; }

    // Raw TDMSPKG code. The dB value and direction per code are not documented,
    // so only the code the stock profile uses is accepted by default.
    TfaStatus SetGainCode(uint8_t code, bool allowUnverified = false);
    TfaStatus GetGainCode(uint8_t* code);

    TfaStatus ReadDiagnostics(TfaDiagnostics* out);

    TfaStatus ReadReg(uint8_t reg, uint16_t* value);
    TfaStatus WriteReg(uint8_t reg, uint16_t value);
    TfaStatus ReadBf(TfaBf bf, uint16_t* value);
    TfaStatus TfaWriteBf(TfaBf bf, uint16_t value);

    // The hardware reset line dropped all settings.
    void OnHardwareReset();

private:
    struct Setting {
        TfaBf Field;
        uint16_t Value;
    };
    TfaStatus WriteSettings(const Setting* settings, uint32_t count);
    TfaStatus UnlockKeys();
    TfaStatus WriteSiliconSettings();
    TfaStatus WriteBoardSettings();
    TfaStatus EnterProfile(TfaProfile profile);
    TfaStatus LeaveProfile(TfaProfile profile);
    TfaStatus WaitClocks();
    TfaStatus WaitShutdown();

    ITfaBus* bus_ = nullptr;
    uint8_t addr_ = 0;
    TfaProfile profile_ = TfaProfile::Powerdown;
    bool configured_ = false;
    bool running_ = false;
    bool muted_ = false;
    uint32_t stickyFaults_ = 0;
};

// Both amplifiers with their shared reset line.
class TfaPair {
public:
    void Attach(ITfaBus* bus);

    // Pulse GPIO101, check both chips, and configure them powered down.
    TfaStatus ColdStart(TfaProfile profile);

    // Speaker: both. Receiver: top only, bottom stays off. Powerdown: both off.
    // If the pair is running it is stopped, changed and restarted.
    TfaStatus SetProfile(TfaProfile profile);

    // BCLK/WS running -> PowerUp -> audio. Any failure stops both chips.
    TfaStatus PowerUp();
    // Audio at zero -> PowerDown -> BCLK/WS may stop.
    TfaStatus PowerDown();
    TfaStatus SetMute(bool mute);

    bool Running() const { return running_; }
    TfaProfile Profile() const { return profile_; }
    TfaAmp& Top() { return amps_[0]; }
    TfaAmp& Bottom() { return amps_[1]; }

private:
    bool IsActive(uint32_t index) const;

    ITfaBus* bus_ = nullptr;
    TfaAmp amps_[2];
    TfaProfile profile_ = TfaProfile::Powerdown;
    bool running_ = false;
};

} // namespace audio
} // namespace epi
