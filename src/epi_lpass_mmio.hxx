// SPDX-License-Identifier: MIT
//
// Access to the LPASS register blocks of the Nothing Phone (1) (SM7325), shared by
// epi_swr.hxx, epi_wcd938x.hxx and epi_lpass_tx.hxx. Facts and sources: WCD938X_MIC_SPEC.md.
//
// An access without power or clock ends in a bus error that no __try can catch (WHEA
// 0x124). So no module touches a register directly. They all take an Mmio policy with
//     uint32_t Read32(uint32_t address);
//     void Write32(uint32_t address, uint32_t value);
//     bool Ok() const;
// where address is physical. The policy refuses an access when the votes, the clocks or
// the ADSP connection are missing, or when the block was not opened. A refused read
// returns all ones, a refused write does nothing, and Ok() stays false from then on. The
// modules look at Ok() once per operation instead of after every register.
#pragma once
#include "epi_tlmm_audio.hxx"               // uint32_t etc. in kernel and host builds

namespace epi {
namespace audio {

constexpr uint32_t kLpassVaBase = kActiveAudioSocProfile.lpassVaBase;       // VA macro: version, frame-sync generator
constexpr uint32_t kLpassRxBase = kActiveAudioSocProfile.lpassRxBase;       // Bolero RX macro (headphones)
constexpr uint32_t kLpassTxBase = kActiveAudioSocProfile.lpassTxBase;       // Bolero TX macro
constexpr uint32_t kLpassSwrTxBase = kActiveAudioSocProfile.lpassSwrTxBase; // SoundWire TX master
constexpr uint32_t kLpassSwrRxBase = kActiveAudioSocProfile.lpassSwrRxBase; // SoundWire RX master (headphones)
constexpr uint32_t kLpassPinBase = kActiveAudioSocProfile.lpassPinBase;     // LPI TLMM, 0x1000 per pin
constexpr uint32_t kLpassSlew = kActiveAudioSocProfile.lpassSlewAddr;       // slew rate of all LPI pins
constexpr uint32_t kLpassSwrRxGate = kActiveAudioSocProfile.lpassSwrRxGateAddr; // hardware clock gating of the RX master
constexpr uint32_t kLpassSwrTxGate = kActiveAudioSocProfile.lpassSwrTxGateAddr; // hardware clock gating of the TX master
constexpr uint32_t kLpassRxMclkMux = kActiveAudioSocProfile.lpassRxMclkMuxAddr; // qcom,rx_mclk_mode_muxsel (read-only Stage 0)

enum class LpassStatus : int32_t {
    Ok = 0,
    Blocked = -1,           // votes, clocks or the ADSP are gone, or the block is not open
    BadVersion = -2,        // not the hardware that the sequences were written for
    InUse = -3,             // somebody else runs the block
    VerifyFailed = -4,      // a register did not take the value
    LinkTimeout = -5,       // the SoundWire frame generator did not start
    FifoTimeout = -6,       // the SoundWire command queue does not move
    NoResponse = -7,        // no valid answer to a SoundWire read
    NotEnumerated = -8,     // the codec did not show up on the bus
    BankTimeout = -9,       // the SoundWire bank switch did not happen
    BusError = -10,         // the SoundWire master reports a clash or a command error
    WrongChip = -11,
    InvalidParameter = -12,
};
constexpr bool LpassOk(LpassStatus s) { return s == LpassStatus::Ok; }

// What a blocked or unclocked register reads as.
constexpr bool LpassLooksBlocked(uint32_t value) { return value == 0xFFFFFFFFu || (value >> 16) == 0xDEADu; }

// Busy waits above 50 us are split, so that a KeStallExecutionProcessor behind the
// policy stays short.
template <class Delay>
void LpassStallUs(Delay& delay, uint32_t us)
{
    for (; us > 50; us -= 50) delay.StallUs(50);
    delay.StallUs(us);
}

// Remembers what each register held before its first change, to put it back later.
template <class Mmio, uint32_t kCapacity>
class LpassJournal {
public:
    explicit LpassJournal(Mmio& mmio) : mmio_(mmio) {}

    // Read, change the masked bits, write. Returns the value written.
    uint32_t Set(uint32_t address, uint32_t mask, uint32_t bits)
    {
        const uint32_t old = mmio_.Read32(address);
        if (!mmio_.Ok()) return old;
        if (!Remember(address, old)) return old;
        const uint32_t value = (old & ~mask) | (bits & mask);
        mmio_.Write32(address, value);
        return value;
    }
    // The same, and the masked bits have to read back.
    bool SetChecked(uint32_t address, uint32_t mask, uint32_t bits)
    {
        (void)Set(address, mask, bits);
        return !full_ && mmio_.Ok() && ((mmio_.Read32(address) ^ bits) & mask) == 0;
    }
    // Newest first. The last read makes sure that the writes have arrived.
    void Restore()
    {
        while (count_) {
            --count_;
            mmio_.Write32(address_[count_], value_[count_]);
            if (!count_) (void)mmio_.Read32(address_[0]);
        }
        full_ = false;
    }
    bool Full() const { return full_; }

private:
    bool Remember(uint32_t address, uint32_t value)
    {
        for (uint32_t i = 0; i < count_; ++i)
            if (address_[i] == address) return true;
        if (count_ == kCapacity) {          // a mistake in the caller: change nothing that cannot be undone
            full_ = true;
            return false;
        }
        address_[count_] = address;
        value_[count_++] = value;
        return true;
    }

    Mmio& mmio_;
    uint32_t address_[kCapacity] = {};
    uint32_t value_[kCapacity] = {};
    uint32_t count_ = 0;
    bool full_ = false;
};

#if defined(_WDMDDK_)
// Whether registers may be touched right now. Called before every single access, so it
// has to be cheap: read a few flags. An ADSP restart between this call and the access
// cannot be excluded; that window is the part of the risk that remains.
typedef bool (*LpassGate)(void* context);

enum class LpassAccess {
    ReadOnly,       // VA macro, TX macro, LPI pins and slew; writes are refused by the mapping too
    Full,           // the same for writing, plus the TX SoundWire master and its clock gate
    RxReadOnly,     // VA, TX, LPI, slew, SWR TX, gate page, RX macro and SWR RX (all read-only)
    FullWithRx,     // Full plus RX macro (0x03200000) and RX SoundWire master (0x03210000) read/write
};

// The WDK policy. Open() after the votes and clocks, Close() before they are released.
// PASSIVE_LEVEL, one owner.
class LpassKernelMmio {
public:
    LpassKernelMmio(LpassGate gate, void* context) : gate_(gate), context_(context) {}
    ~LpassKernelMmio() { Close(); }
    LpassKernelMmio(const LpassKernelMmio&) = delete;
    LpassKernelMmio& operator=(const LpassKernelMmio&) = delete;

    NTSTATUS Open(LpassAccess access)
    {
        Close();
        ok_ = true;
        access_ = access;
        const bool writable = access == LpassAccess::Full || access == LpassAccess::FullWithRx;
        for (uint32_t i = 0; i < Blocks(); ++i) {
            PHYSICAL_ADDRESS address;
            address.QuadPart = kBlocks[i].Base;
            base_[i] = static_cast<uint8_t*>(MmMapIoSpaceEx(address, kBlocks[i].Size,
                (writable ? PAGE_READWRITE : PAGE_READONLY) | PAGE_NOCACHE));
            if (!base_[i]) {
                Close();
                return STATUS_INSUFFICIENT_RESOURCES;
            }
        }
        return STATUS_SUCCESS;
    }
    void Close()
    {
        for (uint32_t i = 0; i < kBlockCount; ++i) {
            if (base_[i]) MmUnmapIoSpace(base_[i], kBlocks[i].Size);
            base_[i] = nullptr;
        }
        ok_ = false;
    }
    bool Ok() const { return ok_; }

    uint32_t Read32(uint32_t address)
    {
        volatile ULONG* reg = Reg(address);
        return reg ? READ_REGISTER_ULONG(reg) : 0xFFFFFFFFu;
    }
    void Write32(uint32_t address, uint32_t value)
    {
        volatile ULONG* reg = Reg(address);
        if (!reg) return;
        if (access_ != LpassAccess::Full && access_ != LpassAccess::FullWithRx) ok_ = false;
        else WRITE_REGISTER_ULONG(reg, value);
    }

private:
    struct Block { uint32_t Base; uint32_t Size; };
    static constexpr uint32_t kReadOnlyBlocks = 4;
    static constexpr uint32_t kTxFullBlocks = 6;
    static constexpr uint32_t kBlockCount = 8;
    static constexpr Block kBlocks[kBlockCount] = {
        {kLpassVaBase, 0x1000}, {kLpassTxBase, 0x1000}, {kLpassPinBase, 0xF000}, {kLpassSlew, 0x1000},
        {kLpassSwrTxBase, 0x2000}, {kLpassSwrTxGate & ~0xFFFu, 0x1000},
        {kLpassRxBase, 0x1000}, {kLpassSwrRxBase, 0x2000},
    };
    uint32_t Blocks() const
    {
        switch (access_) {
        case LpassAccess::ReadOnly: return kReadOnlyBlocks;
        case LpassAccess::Full: return kTxFullBlocks;
        default: return kBlockCount;
        }
    }

    // Null, and Ok() false for good, when the access must not happen.
    volatile ULONG* Reg(uint32_t address)
    {
        if (ok_ && (address & 3) == 0 && gate_(context_)) {
            for (uint32_t i = 0; i < kBlockCount; ++i)
                if (base_[i] && address - kBlocks[i].Base < kBlocks[i].Size)
                    return reinterpret_cast<volatile ULONG*>(base_[i] + (address - kBlocks[i].Base));
        }
        ok_ = false;
        return nullptr;
    }

    LpassGate gate_;
    void* context_;
    LpassAccess access_ = LpassAccess::ReadOnly;
    uint8_t* base_[kBlockCount] = {};
    bool ok_ = false;
};
#endif

} // namespace audio
} // namespace epi
