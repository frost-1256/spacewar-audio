// SPDX-License-Identifier: MIT
#include "epi_tfa9873.hxx"

namespace epi {
namespace audio {
namespace {

constexpr uint16_t kHiddenCode = 0x5A6B;
constexpr uint8_t kKeyCode = 0x5A;
constexpr uint8_t kRegSysControl0 = 0x00;
constexpr uint8_t kRegStatus0 = 0x10;
constexpr uint8_t kRegStatus1 = 0x11;
constexpr uint8_t kRegHiddenCode = 0x0F;
constexpr uint8_t kRegKey1 = 0xA0;
constexpr uint8_t kRegKey2 = 0xA1;
constexpr uint8_t kRegKey1Seed = 0xFB;
constexpr uint32_t kSoftResetPolls = 10;

struct RegValue {
    uint8_t Reg;
    uint16_t Value;
};

// Whole-register settings the stock driver applies to revision 0x0B73.
constexpr RegValue kSilicon0B73[] = {
    {0x02, 0x0628}, {0x61, 0x0183}, {0x63, 0x005A}, {0x6F, 0x0082}, {0x70, 0xA3EB},
    {0x73, 0x0187}, {0x83, 0x071C}, {0x85, 0x0380}, {0xD5, 0x004D},
};

// 0x10/0x11 first: the bits in them are the ones used for start-up decisions.
constexpr uint8_t kDumpRegisters[kTfaDumpCount] = {
    0x10, 0x11, 0x13, 0x14, 0x15, 0x16, 0x17, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x20, 0x21, 0x22,
    0x23, 0x26, 0x27, 0x51, 0x52, 0x59, 0x5F, 0x60, 0x62, 0x64, 0x68, 0x6E, 0x70, 0x74, 0x76, 0xA2,
};

// Registers 0xA2..0xA8 drive the MTP copy engine and 0xF0..0xFF are its shadow.
// The board only needs the PLL table select in 0xF9.
constexpr bool IsForbiddenWrite(uint8_t reg)
{
    return (reg >= 0xA2 && reg <= 0xA8) || (reg >= 0xF0 && reg != TfaBfReg(tfabf::PllLutSelect));
}

constexpr uint8_t StockGainCode(TfaProfile profile)
{
    return profile == TfaProfile::Receiver ? 15 : 6;
}

uint32_t DecodeFaults0(uint16_t status0)
{
    uint32_t faults = 0;
    if (!(status0 & (1u << 1))) faults |= kTfaFaultBoostOverCurrent;
    if (!(status0 & (1u << 2))) faults |= kTfaFaultOverTemp;
    if (status0 & (1u << 3)) faults |= kTfaFaultAmpOverCurrent;
    if (!(status0 & (1u << 4))) faults |= kTfaFaultUnderVoltage;
    if (status0 & (1u << 5)) faults |= kTfaFaultManagerAlarm;
    if (status0 & (1u << 8)) faults |= kTfaFaultLostClock;
    if (status0 & (1u << 10)) faults |= kTfaFaultTdm;
    return faults;
}

} // namespace

void TfaAmp::Attach(ITfaBus* bus, uint8_t addr)
{
    bus_ = bus;
    addr_ = addr;
    muted_ = false;
    OnHardwareReset();
}

void TfaAmp::OnHardwareReset()
{
    configured_ = false;
    running_ = false;
    profile_ = TfaProfile::Powerdown;
    stickyFaults_ = 0;
}

TfaStatus TfaAmp::ReadReg(uint8_t reg, uint16_t* value)
{
    if (!bus_ || !value) return TfaStatus::InvalidParameter;
    for (uint32_t attempt = 0;; ++attempt) {
        if (bus_->ReadReg16(addr_, reg, value)) return TfaStatus::Ok;
        if (attempt == kTfaBusRetries) return TfaStatus::BusError;
        bus_->DelayMs(kTfaBusRetryMs);
    }
}

TfaStatus TfaAmp::WriteReg(uint8_t reg, uint16_t value)
{
    if (!bus_) return TfaStatus::InvalidParameter;
    if (IsForbiddenWrite(reg)) return TfaStatus::ForbiddenRegister;
    for (uint32_t attempt = 0;; ++attempt) {
        if (bus_->WriteReg16(addr_, reg, value)) return TfaStatus::Ok;
        if (attempt == kTfaBusRetries) return TfaStatus::BusError;
        bus_->DelayMs(kTfaBusRetryMs);
    }
}

TfaStatus TfaAmp::ReadBf(TfaBf bf, uint16_t* value)
{
    if (!value) return TfaStatus::InvalidParameter;
    uint16_t reg = 0;
    const TfaStatus status = ReadReg(TfaBfReg(bf), &reg);
    if (TfaOk(status)) *value = TfaBfExtract(reg, bf);
    return status;
}

TfaStatus TfaAmp::TfaWriteBf(TfaBf bf, uint16_t value)
{
    if (value > TfaBfMax(bf)) return TfaStatus::InvalidParameter;
    uint16_t before = 0;
    const TfaStatus status = ReadReg(TfaBfReg(bf), &before);
    if (!TfaOk(status)) return status;
    const uint16_t after = TfaBfInsert(before, bf, value);
    return after == before ? TfaStatus::Ok : WriteReg(TfaBfReg(bf), after);
}

TfaStatus TfaAmp::WriteSettings(const Setting* settings, uint32_t count)
{
    for (uint32_t i = 0; i < count; ++i) {
        const TfaStatus status = TfaWriteBf(settings[i].Field, settings[i].Value);
        if (!TfaOk(status)) return status;
    }
    return TfaStatus::Ok;
}

TfaStatus TfaAmp::Probe(uint16_t* revision)
{
    uint16_t value = 0;
    const TfaStatus status = ReadReg(kTfaRegRevision, &value);
    if (!TfaOk(status)) return status;
    if (revision) *revision = value;
    return value == kTfaRevision9873B0 ? TfaStatus::Ok : TfaStatus::WrongChip;
}

// The unlock state must persist: the board settings below touch hidden fields.
TfaStatus TfaAmp::UnlockKeys()
{
    TfaStatus status = WriteReg(kRegHiddenCode, kHiddenCode);
    uint16_t seed = 0;
    if (TfaOk(status)) status = ReadReg(kRegKey1Seed, &seed);
    if (TfaOk(status)) status = WriteReg(kRegKey1, static_cast<uint16_t>(seed ^ kKeyCode));
    if (TfaOk(status)) status = WriteReg(kRegHiddenCode, kHiddenCode);
    if (TfaOk(status)) status = WriteReg(kRegKey2, kKeyCode);
    return status;
}

TfaStatus TfaAmp::WriteSiliconSettings()
{
    for (const RegValue& item : kSilicon0B73) {
        const TfaStatus status = WriteReg(item.Reg, item.Value);
        if (!TfaOk(status)) return status;
    }
    return TfaWriteBf(tfabf::FsSyncEnable, 0);
}

TfaStatus TfaAmp::WriteBoardSettings()
{
    const uint16_t slot = addr_ == kTfaAddrBottom ? 1 : 0;
    const uint16_t other = static_cast<uint16_t>(slot ^ 1);
    const Setting settings[] = {
        // Two 32-bit slots, 64 bit clocks per frame.
        {tfabf::TdmBckPerFs, 2},
        {tfabf::TdmSlotLength, 31},
        {tfabf::TdmSampleSize, 31},
        {tfabf::TdmSlots, 1},
        // Only the current-sense source is driven back, in the chip's own slot.
        {tfabf::TdmCurrentEnable, 1},
        {tfabf::TdmVoltageEnable, 0},
        {tfabf::TdmSink0Slot, slot},
        {tfabf::TdmSink1Slot, other},
        {tfabf::TdmCurrentSlot, slot},
        {tfabf::TdmVoltageSlot, other},
        {tfabf::TdmSourceMap, 3},
        {tfabf::TdmSourceA, 1},
        {tfabf::TdmSourceB, 2},
        {tfabf::SampleRate, 8}, // 48 kHz
        {tfabf::CurrentComp, 0},
        {tfabf::SenseTranSkip, 0},
        {tfabf::AmpOcpRef, 3},
        {tfabf::BoostOcpRef, 3},
        {tfabf::PllLutSelect, 1},
        {tfabf::SpeakerGain, 6},
        {tfabf::BoostTrip1, 11},
        {tfabf::BoostTripTrack, 16},
        {tfabf::BoostVoltage2, 46},
        {tfabf::BoostMaxCurrent, 10},
        {tfabf::BoostSlope, 1},
    };
    return WriteSettings(settings, sizeof(settings) / sizeof(settings[0]));
}

TfaStatus TfaAmp::EnterProfile(TfaProfile profile)
{
    static constexpr Setting speaker[] = {
        {tfabf::SampleRate, 8},    {tfabf::SenseFracDelay, 49}, {tfabf::BoostEnable, 1},
        {tfabf::LowPower1Mode, 0}, {tfabf::IdlePowerMode, 0},   {tfabf::LowNoiseMode, 0},
        {tfabf::ExtTempSelect, 0},
    };
    static constexpr Setting receiver[] = {
        {tfabf::SampleRate, 8},     {tfabf::InputLevel, 1},    {tfabf::SpeakerGain, 15},
        {tfabf::SenseFracDelay, 49},{tfabf::BoostEnable, 0},   {tfabf::LowPower1Mode, 0},
        {tfabf::IdlePowerMode, 0},  {tfabf::LowNoiseMode, 3},  {tfabf::ExtTempSelect, 0},
        {tfabf::PwmFreq, 0},
    };
    static constexpr Setting powerdown[] = {
        {tfabf::PowerDown, 1}, {tfabf::SenseFracDelay, 49},
    };
    switch (profile) {
    case TfaProfile::Speaker: return WriteSettings(speaker, sizeof(speaker) / sizeof(speaker[0]));
    case TfaProfile::Receiver: return WriteSettings(receiver, sizeof(receiver) / sizeof(receiver[0]));
    case TfaProfile::Powerdown: return WriteSettings(powerdown, sizeof(powerdown) / sizeof(powerdown[0]));
    }
    return TfaStatus::InvalidParameter;
}

TfaStatus TfaAmp::LeaveProfile(TfaProfile profile)
{
    static constexpr Setting speaker[] = {
        {tfabf::BoostEnable, 0}, {tfabf::LowPower1Mode, 0}, {tfabf::IdlePowerMode, 0}, {tfabf::LowNoiseMode, 0},
    };
    static constexpr Setting receiver[] = {
        {tfabf::SpeakerGain, 6},   {tfabf::InputLevel, 0},    {tfabf::BoostEnable, 0}, {tfabf::LowPower1Mode, 0},
        {tfabf::IdlePowerMode, 0}, {tfabf::LowNoiseMode, 0},  {tfabf::PwmFreq, 1},
    };
    static constexpr Setting powerdown[] = {
        {tfabf::BoostEnable, 0}, {tfabf::AmpEnable, 0},
    };
    switch (profile) {
    case TfaProfile::Speaker: return WriteSettings(speaker, sizeof(speaker) / sizeof(speaker[0]));
    case TfaProfile::Receiver: return WriteSettings(receiver, sizeof(receiver) / sizeof(receiver[0]));
    case TfaProfile::Powerdown: return WriteSettings(powerdown, sizeof(powerdown) / sizeof(powerdown[0]));
    }
    return TfaStatus::InvalidParameter;
}

TfaStatus TfaAmp::ColdConfigure(TfaProfile profile)
{
    if (profile > TfaProfile::Powerdown) return TfaStatus::InvalidParameter;
    TfaStatus status = Probe();
    if (!TfaOk(status)) return status;

    OnHardwareReset();
    status = WriteReg(kRegSysControl0, TfaBfMask(tfabf::SoftReset));
    if (!TfaOk(status)) return status;
    uint16_t resetting = 1;
    for (uint32_t i = 0; i < kSoftResetPolls; ++i) {
        status = ReadBf(tfabf::SoftReset, &resetting);
        if (!TfaOk(status)) return status;
        if (!resetting) break;
        bus_->DelayMs(1);
    }
    if (resetting) return TfaStatus::ResetTimeout;

    // Stay off while the settings are incomplete.
    status = TfaWriteBf(tfabf::PowerDown, 1);
    if (TfaOk(status)) status = TfaWriteBf(tfabf::AmpEnable, 0);
    if (TfaOk(status)) status = UnlockKeys();
    if (TfaOk(status)) status = WriteSiliconSettings();
    if (TfaOk(status)) status = WriteBoardSettings();
    if (TfaOk(status)) status = EnterProfile(profile);
    if (!TfaOk(status)) return status;
    profile_ = profile;
    configured_ = true;
    return TfaStatus::Ok;
}

TfaStatus TfaAmp::ApplyProfile(TfaProfile profile)
{
    if (profile > TfaProfile::Powerdown) return TfaStatus::InvalidParameter;
    if (!configured_ || running_) return TfaStatus::NotConfigured;
    if (profile == profile_) return TfaStatus::Ok;
    TfaStatus status = LeaveProfile(profile_);
    if (TfaOk(status)) status = EnterProfile(profile);
    // A partial change matches no profile, so require a cold configuration.
    if (!TfaOk(status)) {
        configured_ = false;
        return status;
    }
    profile_ = profile;
    return TfaStatus::Ok;
}

TfaStatus TfaAmp::WaitClocks()
{
    for (uint32_t i = 0; i < kTfaClockOnPolls; ++i) {
        uint16_t stable = 0;
        const TfaStatus status = ReadBf(tfabf::ClocksStable, &stable);
        if (!TfaOk(status)) return status;
        if (stable) return TfaStatus::Ok;
        bus_->DelayMs(kTfaClockPollMs);
    }
    return TfaStatus::ClockTimeout;
}

// PWDN is set: wait until the references are off or the device manager is back in
// state 0. The stock driver does not wait at all, so a slow chip is no error as long
// as it holds PWDN.
TfaStatus TfaAmp::WaitShutdown()
{
    for (uint32_t i = 0; i < kTfaShutdownPolls; ++i) {
        uint16_t refs = 0;
        uint16_t state = 0;
        TfaStatus status = ReadBf(tfabf::RefsEnabled, &refs);
        if (TfaOk(status) && refs) status = ReadBf(tfabf::ManagerState, &state);
        if (!TfaOk(status)) return status;
        if (!refs || !state) return TfaStatus::Ok;
        bus_->DelayMs(kTfaClockPollMs);
    }
    uint16_t down = 0;
    const TfaStatus status = ReadBf(tfabf::PowerDown, &down);
    if (!TfaOk(status)) return status;
    return down ? TfaStatus::Ok : TfaStatus::ClockTimeout;
}

TfaStatus TfaAmp::PowerUpClocks()
{
    if (!configured_ || profile_ == TfaProfile::Powerdown) return TfaStatus::NotConfigured;
    if (running_) return TfaStatus::Ok;
    TfaStatus status = TfaWriteBf(tfabf::SourceConfigured, 1);
    // The first device run found AMPE = 1 here although ColdConfigure() had cleared it.
    // Clear both bits in one write, and AMPE once more if the chip sets it on its own.
    uint16_t control = 0;
    if (TfaOk(status)) status = ReadReg(kRegSysControl0, &control);
    if (TfaOk(status))
        status = WriteReg(kRegSysControl0, static_cast<uint16_t>(
            control & ~(TfaBfMask(tfabf::PowerDown) | TfaBfMask(tfabf::AmpEnable))));
    if (TfaOk(status)) status = WaitClocks();
    if (TfaOk(status)) status = TfaWriteBf(tfabf::AmpEnable, 0);
    if (!TfaOk(status)) {
        // Do not leave the manager waiting for a clock that may appear later.
        (void)TfaWriteBf(tfabf::PowerDown, 1);
        return status;
    }
    stickyFaults_ = 0;
    running_ = true;
    return TfaStatus::Ok;
}

TfaStatus TfaAmp::EnableOutput()
{
    if (!running_) return TfaStatus::NotConfigured;
    return TfaWriteBf(tfabf::AmpEnable, muted_ ? 0 : 1);
}

TfaStatus TfaAmp::PowerDown()
{
    if (!configured_) return TfaStatus::NotConfigured;
    // PWDN first: the device manager ramps the output down before it stops the
    // clocks. Clearing AMPE first would cut the output stage without a ramp.
    // Reading 0x10 clears its sticky fault bits, so collect them before the stop itself
    // sets some. A failed read must not keep the amplifier on.
    uint16_t status0 = 0;
    if (running_ && TfaOk(ReadReg(kRegStatus0, &status0))) stickyFaults_ |= DecodeFaults0(status0);
    const TfaStatus powerDown = TfaWriteBf(tfabf::PowerDown, 1);
    TfaStatus settle = TfaStatus::Ok;
    if (TfaOk(powerDown) && running_) settle = WaitShutdown();
    const TfaStatus ampOff = TfaWriteBf(tfabf::AmpEnable, 0);
    if (TfaOk(powerDown) && TfaOk(ampOff) && TfaOk(settle)) running_ = false;
    if (!TfaOk(powerDown)) return powerDown;
    if (!TfaOk(ampOff)) return ampOff;
    return settle;
}

TfaStatus TfaAmp::SetMute(bool mute)
{
    muted_ = mute;
    return running_ ? EnableOutput() : TfaStatus::Ok;
}

TfaStatus TfaAmp::SetGainCode(uint8_t code, bool allowUnverified)
{
    if (!configured_) return TfaStatus::NotConfigured;
    if (code > TfaBfMax(tfabf::SpeakerGain)) return TfaStatus::InvalidParameter;
    if (code != StockGainCode(profile_) && !allowUnverified) return TfaStatus::InvalidParameter;
    return TfaWriteBf(tfabf::SpeakerGain, code);
}

TfaStatus TfaAmp::GetGainCode(uint8_t* code)
{
    if (!code) return TfaStatus::InvalidParameter;
    uint16_t value = 0;
    const TfaStatus status = ReadBf(tfabf::SpeakerGain, &value);
    if (TfaOk(status)) *code = static_cast<uint8_t>(value);
    return status;
}

TfaStatus TfaAmp::ReadDiagnostics(TfaDiagnostics* out)
{
    if (!out) return TfaStatus::InvalidParameter;
    *out = TfaDiagnostics{};
    out->Address = addr_;
    for (uint32_t i = 0; i < kTfaDumpCount; ++i) {
        out->Registers[i] = kDumpRegisters[i];
        const TfaStatus status = ReadReg(kDumpRegisters[i], &out->Values[i]);
        if (!TfaOk(status)) return status;
        const uint16_t value = out->Values[i];
        switch (kDumpRegisters[i]) {
        case kRegStatus0:
            if (running_) stickyFaults_ |= DecodeFaults0(value);
            out->ClocksStable = TfaBfExtract(value, tfabf::ClocksStable) != 0;
            break;
        case kRegStatus1:
            out->PllLocked = TfaBfExtract(value, tfabf::PllLock) != 0;
            out->AmpEngaged = TfaBfExtract(value, tfabf::AmpEngaged) != 0;
            out->RefsEnabled = TfaBfExtract(value, tfabf::RefsEnabled) != 0;
            if (running_ && (value & (1u << 12))) stickyFaults_ |= kTfaFaultClockOutOfRange;
            break;
        case 0x13:
            if (running_ && !(value & (1u << 8))) stickyFaults_ |= kTfaFaultOverVoltage;
            break;
        case 0x14:
            out->ManagerState = static_cast<uint8_t>(TfaBfExtract(value, tfabf::ManagerState));
            break;
        case 0x15:
            out->BatteryRaw = value & 0x3FF;
            break;
        case 0x16:
            out->TemperatureC = static_cast<int32_t>(value & 0x1FF) - ((value & 0x100) ? 512 : 0);
            break;
        case 0x17:
            out->VddpMillivolts = (value & 0x3FFu) * 13000u / 1023u;
            break;
        default:
            break;
        }
    }
    out->Faults = stickyFaults_;
    return TfaStatus::Ok;
}

void TfaPair::Attach(ITfaBus* bus)
{
    bus_ = bus;
    amps_[0].Attach(bus, kTfaAddrTop);
    amps_[1].Attach(bus, kTfaAddrBottom);
    profile_ = TfaProfile::Powerdown;
    running_ = false;
}

bool TfaPair::IsActive(uint32_t index) const
{
    return profile_ == TfaProfile::Speaker || (profile_ == TfaProfile::Receiver && index == 0);
}

TfaStatus TfaPair::ColdStart(TfaProfile profile)
{
    if (!bus_ || profile > TfaProfile::Powerdown) return TfaStatus::InvalidParameter;
    if (running_) (void)PowerDown();
    bus_->SetResetGpio(true);
    bus_->DelayMs(kTfaResetHoldMs);
    bus_->SetResetGpio(false);
    bus_->DelayMs(kTfaResetSettleMs);
    running_ = false;
    profile_ = TfaProfile::Powerdown;
    for (TfaAmp& amp : amps_) amp.OnHardwareReset();

    // Check both chips before writing to either.
    for (TfaAmp& amp : amps_) {
        const TfaStatus status = amp.Probe();
        if (!TfaOk(status)) return status;
    }
    for (uint32_t i = 0; i < 2; ++i) {
        const bool off = profile == TfaProfile::Receiver && i != 0;
        const TfaStatus status = amps_[i].ColdConfigure(off ? TfaProfile::Powerdown : profile);
        if (!TfaOk(status)) return status;
    }
    profile_ = profile;
    return TfaStatus::Ok;
}

TfaStatus TfaPair::SetProfile(TfaProfile profile)
{
    if (profile > TfaProfile::Powerdown) return TfaStatus::InvalidParameter;
    const bool restart = running_ && profile != TfaProfile::Powerdown;
    if (profile == profile_) return TfaStatus::Ok;
    if (running_) {
        const TfaStatus status = PowerDown();
        if (!TfaOk(status)) return status;
    }
    for (uint32_t i = 0; i < 2; ++i) {
        const bool off = profile == TfaProfile::Receiver && i != 0;
        const TfaStatus status = amps_[i].ApplyProfile(off ? TfaProfile::Powerdown : profile);
        if (!TfaOk(status)) return status;
    }
    profile_ = profile;
    return restart ? PowerUp() : TfaStatus::Ok;
}

TfaStatus TfaPair::PowerUp()
{
    if (profile_ == TfaProfile::Powerdown) return TfaStatus::NotConfigured;
    if (running_) return TfaStatus::Ok;
    TfaStatus status = TfaStatus::Ok;
    for (uint32_t i = 0; i < 2 && TfaOk(status); ++i)
        if (IsActive(i)) status = amps_[i].PowerUpClocks();
    // Enable the outputs back to back so both speakers start together.
    for (uint32_t i = 0; i < 2 && TfaOk(status); ++i)
        if (IsActive(i)) status = amps_[i].EnableOutput();
    if (!TfaOk(status)) {
        (void)PowerDown();
        return status;
    }
    running_ = true;
    return TfaStatus::Ok;
}

TfaStatus TfaPair::PowerDown()
{
    TfaStatus result = TfaStatus::Ok;
    for (TfaAmp& amp : amps_) {
        const TfaStatus status = amp.PowerDown();
        if (TfaOk(result)) result = status;
    }
    running_ = amps_[0].Running() || amps_[1].Running();
    return result;
}

TfaStatus TfaPair::SetMute(bool mute)
{
    TfaStatus result = TfaStatus::Ok;
    for (TfaAmp& amp : amps_) {
        const TfaStatus status = amp.SetMute(mute);
        if (TfaOk(result)) result = status;
    }
    return result;
}

} // namespace audio
} // namespace epi
