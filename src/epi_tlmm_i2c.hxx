// SPDX-License-Identifier: MIT
//
// Open-drain I2C master on two TLMM pins of the Nothing Phone (1) (SM7325):
// GPIO8 = SDA, GPIO9 = SCL, the bus of the two TFA9873 amplifiers. It does not
// touch the QUP serial engine. Register facts: TFA9873_HW_SPEC.md, section 4.
//
// Electrical rule: the output latch (IO[1]) stays 0 and only the output enable
// (CTL[9]) changes, so a line is either pulled low or released, never driven
// high. The line state is always read back from IO[0].
//
// Every wait is bounded by a poll count, so a dead bus cannot hang the caller.
//
// Policies:
//     Mmio:  uint32_t Read32(uint32_t offset); void Write32(uint32_t offset, uint32_t value);
//            offset is relative to kTlmmPhysBase.
//     Delay: void StallUs(uint32_t us); void SleepMs(uint32_t ms);
// PASSIVE_LEVEL, one caller at a time.
#pragma once
#include "epi_tfa9873.hxx"
#include "epi_tlmm_audio.hxx"

namespace epi {
namespace audio {

constexpr uint32_t kPinTfaSda = kActiveAudioSocProfile.tfaI2cSdaGpio;
constexpr uint32_t kPinTfaScl = kActiveAudioSocProfile.tfaI2cSclGpio;

// GPIO function, pull-up, 2 mA. The output enable is added while a line is low.
constexpr uint32_t kI2cReleasedCtl = TlmmCtl(kTlmmFuncGpio, TlmmPull::Up, 2, false);
constexpr uint32_t kI2cOutputEnable = 1u << 9;
constexpr uint32_t kI2cIoIn = 1u << 0;
static_assert(kI2cReleasedCtl == 0x003, "I2C released pin setup");

// Standard mode needs tLOW >= 4.7 us and tHIGH >= 4.0 us; this gives <= 100 kHz.
constexpr uint32_t kI2cHoldUs = 1;             // SCL falling edge to SDA change
constexpr uint32_t kI2cSetupUs = 4;            // SDA change to SCL rising edge
constexpr uint32_t kI2cHighUs = 5;
constexpr uint32_t kI2cStretchPolls = 5000;    // about 1 us each
constexpr uint32_t kI2cRecoveryClocks = 9;

enum class I2cStatus : int32_t {
    Ok = 0,
    NotReady = -1,       // Begin() has not succeeded.
    PinsBlocked = -2,    // The pin registers read as all ones or ignore writes.
    AddressNack = -3,
    DataNack = -4,
    SclStuck = -5,       // SCL stayed low longer than the stretch limit.
    SdaStuck = -6,       // SDA stayed low although this side released it.
    InvalidParameter = -7,
};
constexpr bool I2cOk(I2cStatus s) { return s == I2cStatus::Ok; }

struct I2cStats {
    uint32_t Transfers;
    uint32_t Failures;
    uint32_t Recoveries;      // stuck-SDA recoveries that were attempted
    uint32_t MaxStretchPolls; // longest wait for SCL to rise
};

template <class Mmio, class Delay>
class TlmmI2cBus {
public:
    TlmmI2cBus(Mmio& mmio, Delay& delay) : mmio_(mmio), delay_(delay) {}
    TlmmI2cBus(const TlmmI2cBus&) = delete;
    TlmmI2cBus& operator=(const TlmmI2cBus&) = delete;

    // Record both pins, switch them to released open-drain GPIO and make sure the
    // bus is idle. Whatever this returns, call End() to put the pins back.
    I2cStatus Begin()
    {
        if (ready_) return I2cStatus::Ok;
        if (!saved_) {
            for (uint32_t i = 0; i < 2; ++i) {
                savedCtl_[i] = mmio_.Read32(TlmmCtlOffset(kPins[i]));
                savedIo_[i] = mmio_.Read32(TlmmIoOffset(kPins[i]));
                if (savedCtl_[i] == 0xFFFFFFFFu) return Record(I2cStatus::PinsBlocked);
            }
            saved_ = true;
        }
        bool applied = true;
        for (uint32_t i = 0; i < 2; ++i) {
            // Release the pin before clearing its latch, so this cannot pull it low.
            base_[i] = (savedCtl_[i] & ~kTlmmCtlManaged) | kI2cReleasedCtl;
            mmio_.Write32(TlmmCtlOffset(kPins[i]), base_[i]);
            mmio_.Write32(TlmmIoOffset(kPins[i]), savedIo_[i] & ~kTlmmIoOut);
            if ((mmio_.Read32(TlmmCtlOffset(kPins[i])) & kTlmmCtlManaged) != kI2cReleasedCtl ||
                (mmio_.Read32(TlmmIoOffset(kPins[i])) & kTlmmIoOut) != 0) applied = false;
        }
        if (!applied) return Record(I2cStatus::PinsBlocked);
        delay_.StallUs(kI2cSetupUs + kI2cHighUs);
        const I2cStatus status = MakeIdle();
        ready_ = I2cOk(status);
        return Record(status);
    }

    // Put back what Begin() found. Does nothing without a record.
    void End()
    {
        ready_ = false;
        if (!saved_) return;
        for (uint32_t i = 0; i < 2; ++i) {
            // Set the latch first if the pin goes back to an output, and stop
            // driving first if it does not.
            const bool output = (savedCtl_[i] & kI2cOutputEnable) != 0;
            if (output) mmio_.Write32(TlmmIoOffset(kPins[i]), savedIo_[i]);
            mmio_.Write32(TlmmCtlOffset(kPins[i]), savedCtl_[i]);
            if (!output) mmio_.Write32(TlmmIoOffset(kPins[i]), savedIo_[i]);
            (void)mmio_.Read32(TlmmCtlOffset(kPins[i]));
        }
        saved_ = false;
    }

    // Address the device for writing and stop. No data byte is sent.
    I2cStatus ProbeAddress(uint8_t addr)
    {
        I2cStatus status = Start(addr);
        if (I2cOk(status)) status = WriteByte(AddressByte(addr, false), I2cStatus::AddressNack);
        return Finish(status);
    }

    // START addr+W, reg, MSB, LSB, STOP.
    I2cStatus Write16(uint8_t addr, uint8_t reg, uint16_t value)
    {
        uint8_t frame[kTfaWriteFrameBytes];
        TfaEncodeWrite(reg, value, frame);
        I2cStatus status = Start(addr);
        if (I2cOk(status)) status = WriteByte(AddressByte(addr, false), I2cStatus::AddressNack);
        for (uint32_t i = 0; i < kTfaWriteFrameBytes && I2cOk(status); ++i)
            status = WriteByte(frame[i], I2cStatus::DataNack);
        return Finish(status);
    }

    // START addr+W, reg, RESTART addr+R, MSB (ACK), LSB (NACK), STOP.
    // *value is only written on success.
    I2cStatus Read16(uint8_t addr, uint8_t reg, uint16_t* value)
    {
        if (!value) return Record(I2cStatus::InvalidParameter);
        uint8_t msb = 0;
        uint8_t lsb = 0;
        I2cStatus status = Start(addr);
        if (I2cOk(status)) status = WriteByte(AddressByte(addr, false), I2cStatus::AddressNack);
        if (I2cOk(status)) status = WriteByte(reg, I2cStatus::DataNack);
        if (I2cOk(status)) status = Restart();
        if (I2cOk(status)) status = WriteByte(AddressByte(addr, true), I2cStatus::AddressNack);
        if (I2cOk(status)) status = ReadByte(&msb, true);
        if (I2cOk(status)) status = ReadByte(&lsb, false);
        status = Finish(status);
        if (I2cOk(status)) *value = TfaDecodeRead(msb, lsb);
        return status;
    }

    bool Ready() const { return ready_; }
    I2cStatus LastStatus() const { return last_; }
    const I2cStats& Stats() const { return stats_; }
    bool SdaHigh() { return LineHigh(kSda); }
    bool SclHigh() { return LineHigh(kScl); }

private:
    enum Line : uint32_t { kSda = 0, kScl = 1 };
    static constexpr uint32_t kPins[2] = {kPinTfaSda, kPinTfaScl};

    static constexpr uint8_t AddressByte(uint8_t addr, bool read)
    {
        return static_cast<uint8_t>((addr << 1) | (read ? 1 : 0));
    }

    I2cStatus Record(I2cStatus status)
    {
        last_ = status;
        return status;
    }

    void SetLine(Line line, bool low)
    {
        const uint32_t offset = TlmmCtlOffset(kPins[line]);
        mmio_.Write32(offset, low ? base_[line] | kI2cOutputEnable : base_[line]);
        (void)mmio_.Read32(offset); // The write has reached the pin before any delay starts.
    }
    void Low(Line line) { SetLine(line, true); }
    void Release(Line line) { SetLine(line, false); }
    bool LineHigh(Line line) { return (mmio_.Read32(TlmmIoOffset(kPins[line])) & kI2cIoIn) != 0; }

    // Release SCL, wait until every device lets it rise, then keep it high.
    bool ClockHigh()
    {
        Release(kScl);
        for (uint32_t polls = 0; polls < kI2cStretchPolls; ++polls) {
            if (LineHigh(kScl)) {
                if (polls > stats_.MaxStretchPolls) stats_.MaxStretchPolls = polls;
                delay_.StallUs(kI2cHighUs);
                return true;
            }
            delay_.StallUs(1);
        }
        return false;
    }
    void ClockLow()
    {
        Low(kScl);
        delay_.StallUs(kI2cHoldUs);
    }

    // One clock with SDA low or released. SCL is low before and after.
    I2cStatus Clock(bool sdaLow, bool* sampledHigh)
    {
        SetLine(kSda, sdaLow);
        delay_.StallUs(kI2cSetupUs);
        if (!ClockHigh()) return I2cStatus::SclStuck;
        *sampledHigh = LineHigh(kSda);
        ClockLow();
        return I2cStatus::Ok;
    }

    I2cStatus WriteByte(uint8_t value, I2cStatus nack)
    {
        bool high = false;
        for (uint32_t mask = 0x80; mask != 0; mask >>= 1) {
            const bool one = (value & mask) != 0;
            const I2cStatus status = Clock(!one, &high);
            if (!I2cOk(status)) return status;
            if (one && !high) return I2cStatus::SdaStuck; // Something else holds SDA.
        }
        const I2cStatus status = Clock(false, &high);
        if (!I2cOk(status)) return status;
        return high ? nack : I2cStatus::Ok;
    }

    I2cStatus ReadByte(uint8_t* value, bool ack)
    {
        uint32_t bits = 0;
        bool high = false;
        for (uint32_t i = 0; i < 8; ++i) {
            const I2cStatus status = Clock(false, &high);
            if (!I2cOk(status)) return status;
            bits = (bits << 1) | (high ? 1u : 0u);
        }
        *value = static_cast<uint8_t>(bits);
        return Clock(ack, &high);
    }

    I2cStatus Start(uint8_t addr)
    {
        if (!ready_) return I2cStatus::NotReady;
        if (addr > 0x7F) return I2cStatus::InvalidParameter;
        started_ = true;
        const I2cStatus status = MakeIdle();
        if (!I2cOk(status)) return status;
        StartCondition();
        return I2cStatus::Ok;
    }

    // SDA falls while SCL is high.
    void StartCondition()
    {
        Low(kSda);
        delay_.StallUs(kI2cHighUs);
        ClockLow();
    }

    I2cStatus Restart()
    {
        Release(kSda);
        delay_.StallUs(kI2cSetupUs);
        if (!ClockHigh()) return I2cStatus::SclStuck;
        if (!LineHigh(kSda)) return I2cStatus::SdaStuck;
        StartCondition();
        return I2cStatus::Ok;
    }

    // SDA rises while SCL is high. SCL is low before.
    I2cStatus Stop()
    {
        Low(kSda);
        delay_.StallUs(kI2cSetupUs);
        const bool clocked = ClockHigh();
        Release(kSda);
        delay_.StallUs(kI2cHighUs);
        if (!clocked) return I2cStatus::SclStuck;
        return LineHigh(kSda) ? I2cStatus::Ok : I2cStatus::SdaStuck;
    }

    // Release both lines. If a device still holds SDA (it was cut off in the middle
    // of a read), clock until it lets go and finish with a STOP. A '1' data bit also
    // looks released, so a STOP that fails only means that more clocks are needed:
    // nine of them always include the acknowledge slot, where the device sees a NACK.
    I2cStatus MakeIdle()
    {
        Release(kSda);
        if (!ClockHigh()) return I2cStatus::SclStuck;
        if (LineHigh(kSda)) return I2cStatus::Ok;
        ++stats_.Recoveries;
        ClockLow();
        for (uint32_t i = 0; i < kI2cRecoveryClocks; ++i) {
            bool high = false;
            I2cStatus status = Clock(false, &high);
            if (!I2cOk(status)) return status;
            if (!high) continue;
            status = Stop();
            if (status != I2cStatus::SdaStuck) return status;
            ClockLow();
        }
        delay_.StallUs(kI2cSetupUs);
        return ClockHigh() ? I2cStatus::SdaStuck : I2cStatus::SclStuck; // Leave SCL released.
    }

    // Ends every transfer, also a failed one, with an idle bus where possible.
    I2cStatus Finish(I2cStatus status)
    {
        if (started_) {
            started_ = false;
            ++stats_.Transfers;
            // After SclStuck no clock can be made, and the next Start() checks again.
            if (status == I2cStatus::SclStuck) {
                Release(kSda);
                Release(kScl);
            } else {
                Low(kScl); // Already low, except after MakeIdle() or Restart() failed.
                delay_.StallUs(kI2cHoldUs);
                I2cStatus stop = Stop();
                if (stop == I2cStatus::SdaStuck) stop = MakeIdle();
                if (I2cOk(status)) status = stop;
            }
        }
        if (!I2cOk(status)) ++stats_.Failures;
        return Record(status);
    }

    Mmio& mmio_;
    Delay& delay_;
    uint32_t savedCtl_[2] = {};
    uint32_t savedIo_[2] = {};
    uint32_t base_[2] = {};
    bool saved_ = false;
    bool ready_ = false;
    bool started_ = false;
    I2cStatus last_ = I2cStatus::NotReady;
    I2cStats stats_ = {};
};

// The amplifier transport: the bus above plus the reset line on GPIO101.
template <class Mmio, class Delay>
class TlmmTfaBus final : public ITfaBus {
public:
    TlmmTfaBus(TlmmI2cBus<Mmio, Delay>& i2c, TlmmAudioPins<Mmio>& pins, Delay& delay)
        : i2c_(i2c), pins_(pins), delay_(delay) {}

    bool ReadReg16(uint8_t addr, uint8_t reg, uint16_t* value) override { return I2cOk(i2c_.Read16(addr, reg, value)); }
    bool WriteReg16(uint8_t addr, uint8_t reg, uint16_t value) override { return I2cOk(i2c_.Write16(addr, reg, value)); }
    void DelayMs(uint32_t ms) override { delay_.SleepMs(ms); }
    void SetResetGpio(bool high) override { (void)pins_.SetReset(high); }

private:
    TlmmI2cBus<Mmio, Delay>& i2c_;
    TlmmAudioPins<Mmio>& pins_;
    Delay& delay_;
};

#if defined(_WDMDDK_)
// Maps only the pages of GPIO8..9 and GPIO97..101. Any other offset reads as all
// ones and ignores writes.
class TlmmProbeMmio {
public:
    TlmmProbeMmio() = default;
    ~TlmmProbeMmio() { Unmap(); }
    TlmmProbeMmio(const TlmmProbeMmio&) = delete;
    TlmmProbeMmio& operator=(const TlmmProbeMmio&) = delete;

    NTSTATUS Map(bool legacyI2c = true)
    {
        if (legacyI2c && !i2c_) i2c_ = MapPins(kPinTfaSda, kI2cPins);
        if (!audio_) audio_ = MapPins(kPinMi2sSck, kAudioPins);
        if ((!legacyI2c || i2c_) && audio_) return STATUS_SUCCESS;
        Unmap();
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    void Unmap()
    {
        if (i2c_) MmUnmapIoSpace(i2c_, kI2cPins * kTlmmPinStride);
        if (audio_) MmUnmapIoSpace(audio_, kAudioPins * kTlmmPinStride);
        i2c_ = nullptr;
        audio_ = nullptr;
    }

    uint32_t Read32(uint32_t offset)
    {
        volatile ULONG* reg = Reg(offset);
        return reg ? READ_REGISTER_ULONG(reg) : 0xFFFFFFFFu;
    }
    void Write32(uint32_t offset, uint32_t value)
    {
        volatile ULONG* reg = Reg(offset);
        if (reg) WRITE_REGISTER_ULONG(reg, value);
    }

private:
    static constexpr uint32_t kI2cPins = kPinTfaScl - kPinTfaSda + 1;
    static constexpr uint32_t kAudioPins = kPinTfaReset - kPinMi2sSck + 1;

    static uint8_t* MapPins(uint32_t first, uint32_t count)
    {
        PHYSICAL_ADDRESS address;
        address.QuadPart = static_cast<LONGLONG>(kTlmmPhysBase) + TlmmCtlOffset(first);
        return static_cast<uint8_t*>(MmMapIoSpaceEx(address, count * kTlmmPinStride, PAGE_READWRITE | PAGE_NOCACHE));
    }
    volatile ULONG* Reg(uint32_t offset)
    {
        const uint32_t pin = offset / kTlmmPinStride;
        const uint32_t inPage = offset % kTlmmPinStride;
        uint8_t* base = nullptr;
        if (i2c_ && pin >= kPinTfaSda && pin <= kPinTfaScl)
            base = i2c_ + (pin - kPinTfaSda) * kTlmmPinStride;
        else if (audio_ && pin >= kPinMi2sSck && pin <= kPinTfaReset)
            base = audio_ + (pin - kPinMi2sSck) * kTlmmPinStride;
        return base ? reinterpret_cast<volatile ULONG*>(base + inPage) : nullptr;
    }

    uint8_t* i2c_ = nullptr;
    uint8_t* audio_ = nullptr;
};

// PASSIVE_LEVEL.
class KernelDelay {
public:
    void StallUs(uint32_t us) { KeStallExecutionProcessor(us); }
    void SleepMs(uint32_t ms)
    {
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>(ms) * 10000;
        (void)KeDelayExecutionThread(KernelMode, FALSE, &due);
    }
};
#endif

} // namespace audio
} // namespace epi
