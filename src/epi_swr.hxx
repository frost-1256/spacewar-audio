// SPDX-License-Identifier: MIT
//
// SoundWire master of the SM7325 LPASS ("swrm" 1.6), polled, without interrupts.
// Registers, order and timing: WCD938X_MIC_SPEC.md, sections 5.3 and 5.4.
//
// SwrMaster<Mmio, Delay> takes its base address and command FIFO as parameters: the TX
// master (0x03230000) carries the microphones and all codec registers, the RX master
// (0x03210000) the headset. Mmio is the policy of epi_lpass_mmio.hxx; Delay needs
// StallUs(us) and SleepMs(ms). PASSIVE_LEVEL, one owner.
//
// The macro in front of the master has to supply its clock before the first call.
#pragma once
#include "epi_lpass_mmio.hxx"

namespace epi {
namespace audio {

// The master has one set of command registers for each of two processors.
struct SwrFifo {
    uint32_t WriteCommand, ReadCommand, Status, ReadData;
    uint32_t InterruptEnable[2];        // 0: none
    uint32_t ErrorBits;                 // of the interrupt status
};
constexpr uint32_t kSwrCommonErrors = 0x008 | 0x040 | 0x080 | 0x100 | 0x200;    // clash, write overflow, command, port, read
// Stock Android on this phone.
constexpr SwrFifo kSwrFifoCpu1 = {0x31C, 0x320, 0x328, 0x334, {0x210, 0}, kSwrCommonErrors | 0x40000 | 0x80000};
// qcaucd7325.sys and mainline Linux. Do not mix the two on one master.
constexpr SwrFifo kSwrFifoCpu0 = {0x300, 0x304, 0x30C, 0x318, {0x204, 0x210}, kSwrCommonErrors | 0x10 | 0x20};

constexpr uint32_t kSwrVersion16 = 0x01060000;
constexpr uint32_t kSwrBusHz = 9600000;             // full bus clock
constexpr uint32_t kSwrBroadcast = 0xF;

// Frame register: 50 rows; columns 2 (idle) or 16 (data); bus clock 9.6 MHz / 2^divider.
constexpr uint32_t SwrFrame(uint32_t columns, uint32_t divider)
{
    const uint32_t period = 2 * (kSwrBusHz >> divider) / (50 * columns * 4000);
    return ((period - 1) << 16) | (divider << 8) | (1u << 3) | (columns == 16 ? 7u : 0u);
}
constexpr uint32_t kSwrFrameIdle = SwrFrame(2, 0);
constexpr uint32_t kSwrFrame9M6 = SwrFrame(16, 0);
static_assert(kSwrFrameIdle == 0x002F0008 && SwrFrame(16, 1) == 0x0002010F && kSwrFrame9M6 == 0x0005000F, "frame values");

// One data port and its counterpart at the other end.
struct SwrPort {
    uint8_t MasterPort;     // from 1
    uint8_t MasterMask;     // channels
    uint8_t SlavePort;      // from 1
    uint8_t SlaveMask;
    uint8_t Interval;       // sample interval - 1
    uint8_t Offset1, Offset2;
    uint8_t Lane;           // data line
};

struct SwrInfo {
    uint32_t Version;           // S+0x000
    uint32_t Params;            // S+0x100
    uint32_t LinkStatus;        // S+0x014 after the start
    uint32_t InterruptStatus;   // S+0x200 at the last look
    uint32_t SlaveStatus;       // S+0x1090 at the last enumeration
    uint32_t DeviceIdLow[6];    // S+0x530 + 8 * m, m = 1..6
    uint32_t DeviceIdHigh[6];
    uint32_t Commands;          // written to the FIFO
    uint32_t ReadRetries;
};

template <class Mmio, class Delay>
class SwrMaster {
public:
    SwrMaster(Mmio& mmio, Delay& delay, uint32_t base, const SwrFifo& fifo)
        : mmio_(mmio), delay_(delay), base_(base), fifo_(fifo) {}
    SwrMaster(const SwrMaster&) = delete;
    SwrMaster& operator=(const SwrMaster&) = delete;

    const SwrInfo& Info() const { return info_; }

    // Reads the version and the FIFO depths. Writes nothing.
    LpassStatus Identify()
    {
        info_.Version = Read(0x000);
        info_.Params = Read(0x100);
        if (!mmio_.Ok()) return LpassStatus::Blocked;
        writeDepth_ = (info_.Params >> 10) & 0x1F;
        return info_.Version == kSwrVersion16 && writeDepth_ ? LpassStatus::Ok : LpassStatus::BadVersion;
    }

    // Reset and start with an idle frame. The slave may still be in reset. Stop() undoes it.
    LpassStatus Start()
    {
        const LpassStatus known = Identify();
        if (!LpassOk(known)) return known;
        Write(0x0008, 1);
        Write(0x0008, 1);
        Write(0x1044, 1);                                   // bus reset
        Write(0x101C, kSwrFrameIdle);
        Write(0x0500, 1);                                   // automatic enumeration
        Write(0x1048, (Read(0x1048) & ~0x003E0000u) | (0x1Fu << 17));
        Write(0x0314, 3);                                   // command retries
        Write(0x1044, 2);                                   // bus clock
        Write(0x0004, 2);
        Write(0x0208, 0xFFFFFFFF);
        for (uint32_t enable : fifo_.InterruptEnable)       // polled: nothing handles these interrupts
            if (enable) Write(enable, 0);
        Write(0x0004, 3);
        writeId_ = readId_ = 0;
        for (uint32_t i = 0;; ++i) {
            info_.LinkStatus = Read(0x0014);
            if (!mmio_.Ok()) return LpassStatus::Blocked;
            if (info_.LinkStatus & 1) break;
            if (i == kLinkTries) return LpassStatus::LinkTimeout;
            LpassStallUs(delay_, 500);
        }
        Write(0x0314, Read(0x0314) | 0x80000000u);          // go on after an ignored command
        return mmio_.Ok() ? LpassStatus::Ok : LpassStatus::Blocked;
    }

    void Stop()
    {
        Write(0x0004, 0);
        (void)Read(0x0004);
    }

    // Look for a slave after its reset was released. id: the two enumeration words.
    LpassStatus Enumerate(uint32_t idLow, uint32_t idHigh, uint32_t* device)
    {
        *device = 0;
        for (uint32_t attempt = 0; attempt < kEnumerationTries; ++attempt) {
            if (attempt) delay_.SleepMs(1);
            info_.SlaveStatus = Read(0x1090);
            for (uint32_t m = 1; m <= 6; ++m) {
                info_.DeviceIdLow[m - 1] = Read(0x530 + 8 * m);
                info_.DeviceIdHigh[m - 1] = Read(0x534 + 8 * m);
            }
            if (!mmio_.Ok()) return LpassStatus::Blocked;
            for (uint32_t m = 1; m <= 6; ++m) {
                const uint32_t state = (info_.SlaveStatus >> (2 * m)) & 3;
                if (info_.DeviceIdLow[m - 1] != idLow || (info_.DeviceIdHigh[m - 1] & 0xFFFF) != idHigh) continue;
                if (state != 1 && state != 2) continue;     // attached, or attached with an alert
                *device = m;
                return Command(4, kSwrBroadcast, 0, 0x41);  // slave interrupt mask, as stock
            }
        }
        return LpassStatus::NotEnumerated;
    }

    LpassStatus WriteReg(uint32_t device, uint32_t reg, uint32_t value) { return Command(value, device, NextId(&writeId_), reg); }

    LpassStatus ReadReg(uint32_t device, uint32_t reg, uint32_t* value)
    {
        *value = 0;
        const uint32_t id = NextId(&readId_);
        const uint32_t word = Pack(1, device, id, reg);
        LpassStatus st = WaitWriteRoom();
        if (!LpassOk(st)) return st;
        LpassStallUs(delay_, 100);
        PostRead(word);
        for (uint32_t attempt = 0;; ++attempt) {
            const uint32_t answer = WaitReadData() ? Read(fifo_.ReadData) : 0xFFFFFFFFu;
            if (!mmio_.Ok()) return LpassStatus::Blocked;
            if (answer != 0xFFFFFFFFu && ((answer >> 8) & 0xF) == id) {
                *value = answer & 0xFF;
                return LpassStatus::Ok;
            }
            if (attempt == kReadRetries) return LpassStatus::NoResponse;
            info_.ReadRetries++;
            LpassStallUs(delay_, 500);
            if (attempt == kReadRetries - 1) {              // drop whatever is queued and ask again
                Write(0x0308, 1);
                PostRead(word);
            }
        }
    }

    uint32_t ActiveBank() { return Read(0x104C) & 1; }

    // Data ports for one bank: codec side, then this side. enable = false clears the channels.
    LpassStatus SetPorts(uint32_t bank, uint32_t device, const SwrPort* ports, uint32_t count, bool enable)
    {
        const uint32_t b = 0x10 * bank;
        for (uint32_t i = 0; i < count; ++i) {
            const SwrPort& p = ports[i];
            const uint32_t slave = 0x100 * p.SlavePort + b;
            const uint32_t master = 0x100 * p.MasterPort + 0x40 * bank;
            if (enable) {
                const struct { uint32_t Reg, Value; } regs[] = {
                    {slave + 0x22, p.Interval}, {slave + 0x24, p.Offset1}, {slave + 0x25, p.Offset2}, {slave + 0x28, p.Lane}};
                for (const auto& r : regs) {
                    const LpassStatus st = WriteReg(device, r.Reg, r.Value);
                    if (!LpassOk(st)) return st;
                }
            }
            const LpassStatus st = WriteReg(device, slave + 0x20, enable ? p.SlaveMask : 0);
            if (!LpassOk(st)) return st;
            Write(0x1024 + master, (enable ? p.MasterMask : 0u) << 24 | static_cast<uint32_t>(p.Offset2) << 16 |
                                       static_cast<uint32_t>(p.Offset1) << 8 | p.Interval);
            if (!enable) continue;
            Write(0x103C + master, 0);
            Write(0x1028 + master, p.Lane);
            Write(0x1034 + master, 0xF0);
        }
        return mmio_.Ok() ? LpassStatus::Ok : LpassStatus::Blocked;
    }

    // Half-rate clock of the slaves for this bank, before its first use with data.
    LpassStatus SetHostClockDiv2(uint32_t bank) { return Command(1, kSwrBroadcast, NextId(&writeId_), 0xE0 + 0x10 * bank); }

    // Make the (inactive) bank the active one with this frame, and wait until it is.
    LpassStatus SwitchBank(uint32_t bank, uint32_t frame)
    {
        Write(0x101C + 0x40 * bank, frame);
        const LpassStatus st = Command(frame & 0xFF, kSwrBroadcast, 0xF, 0x60 + 0x10 * bank);
        if (!LpassOk(st)) return st;
        for (uint32_t i = 0; i < kBankTries; ++i) {
            delay_.SleepMs(1);
            const uint32_t active = ActiveBank();
            if (!mmio_.Ok()) return LpassStatus::Blocked;
            if (active == bank) return LpassStatus::Ok;
        }
        return LpassStatus::BankTimeout;
    }

    void ClearErrors() { Write(0x0208, 0xFFFFFFFF); }
    LpassStatus CheckErrors()
    {
        info_.InterruptStatus = Read(0x0200);
        if (!mmio_.Ok()) return LpassStatus::Blocked;
        return info_.InterruptStatus & fifo_.ErrorBits ? LpassStatus::BusError : LpassStatus::Ok;
    }

private:
    static constexpr uint32_t kLinkTries = 100;         // 500 us each
    static constexpr uint32_t kFifoTries = 30;          // 500 us each
    static constexpr uint32_t kReadRetries = 3;
    static constexpr uint32_t kEnumerationTries = 5;
    static constexpr uint32_t kBankTries = 200;         // 1 ms each

    static constexpr uint32_t Pack(uint32_t data, uint32_t device, uint32_t id, uint32_t reg)
    {
        return (data & 0xFF) << 24 | (device & 0xF) << 20 | (id & 0xF) << 16 | (reg & 0xFFFF);
    }
    // 0..14; 15 marks a bank switch.
    static uint32_t NextId(uint32_t* id) { return *id = *id < 14 ? *id + 1 : 0; }

    uint32_t Read(uint32_t offset) { return mmio_.Read32(base_ + offset); }
    void Write(uint32_t offset, uint32_t value) { mmio_.Write32(base_ + offset, value); }

    LpassStatus WaitWriteRoom()
    {
        for (uint32_t i = 0; i <= kFifoTries; ++i) {
            const uint32_t status = Read(fifo_.Status);
            if (!mmio_.Ok()) return LpassStatus::Blocked;
            if (((status >> 8) & 0x1F) < writeDepth_) return LpassStatus::Ok;
            LpassStallUs(delay_, 500);
        }
        return LpassStatus::FifoTimeout;
    }
    bool WaitReadData()
    {
        for (uint32_t i = 0; i <= kFifoTries && mmio_.Ok(); ++i) {
            if ((Read(fifo_.Status) >> 16) & 0x1F) return mmio_.Ok();
            LpassStallUs(delay_, 500);
        }
        return false;
    }
    void PostRead(uint32_t word)
    {
        Write(fifo_.ReadCommand, word);
        info_.Commands++;
        LpassStallUs(delay_, 250);
    }
    LpassStatus Command(uint32_t data, uint32_t device, uint32_t id, uint32_t reg)
    {
        const LpassStatus st = WaitWriteRoom();
        if (!LpassOk(st)) return st;
        Write(fifo_.WriteCommand, Pack(data, device, id, reg));
        info_.Commands++;
        LpassStallUs(delay_, 150);
        return mmio_.Ok() ? LpassStatus::Ok : LpassStatus::Blocked;
    }

    Mmio& mmio_;
    Delay& delay_;
    const uint32_t base_;
    const SwrFifo fifo_;
    uint32_t writeDepth_ = 0;
    uint32_t writeId_ = 0;
    uint32_t readId_ = 0;
    SwrInfo info_ = {};
};

} // namespace audio
} // namespace epi
