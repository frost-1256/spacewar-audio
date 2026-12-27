// SPDX-License-Identifier: MIT
//
// Host tests for the open-drain TLMM I2C master (epi_tlmm_i2c.hxx). No device access.
//
// From an x64 developer environment, in this directory:
//   cl /nologo /EHsc /W4 /WX /std:c++17 tlmm_i2c_test.cxx /Fe:tlmm_i2c_test.exe
//
// The mock sits at register level: it derives both wires from the CTL/IO values
// that the master writes, feeds them to simulated slaves, and checks the I2C
// timing and the open-drain rule on every change.
#include "../src/epi_tfa9873.cxx"
#include "../src/epi_tlmm_i2c.hxx"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <vector>

using namespace epi::audio;

static int g_checks = 0;
#define CHECK(expr)                                                     \
    do {                                                                \
        ++g_checks;                                                     \
        if (!(expr)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            std::exit(1);                                               \
        }                                                               \
    } while (0)

namespace {

struct Slave {
    enum class State { Idle, Address, AddressAck, Rx, RxAck, Tx, TxAck };

    uint8_t Addr = 0;
    uint16_t Regs[256] = {};
    uint8_t Pointer = 0;
    bool Alive = true;
    int NackDataByte = -1;       // refuse this received byte (0 = register number)
    uint64_t StretchUs = 0;      // hold SCL this long after falling edges
    bool StretchOnlyAcks = false;
    int Transfers = 0;
    int Commits = 0;

    bool SdaLow = false;
    uint64_t SclLowUntil = 0;

    State St = State::Idle;
    uint32_t Shift = 0;
    int Bits = 0;
    int Bytes = 0;
    bool Read = false;
    bool MasterAck = false;
    uint8_t Msb = 0;

    void OnStart()
    {
        St = State::Address;
        Shift = 0;
        Bits = 0;
        SdaLow = false;
    }
    void OnStop()
    {
        St = State::Idle;
        SdaLow = false;
    }
    void OnRise(bool sda)
    {
        if (St == State::Address || St == State::Rx) {
            Shift = (Shift << 1) | (sda ? 1u : 0u);
            ++Bits;
        } else if (St == State::Tx) {
            ++Bits;
        } else if (St == State::TxAck) {
            MasterAck = !sda;
        }
    }
    uint8_t TxByte() const
    {
        return static_cast<uint8_t>((Bytes & 1) ? Regs[Pointer] & 0xFF : Regs[Pointer] >> 8);
    }
    void DriveTxBit() { SdaLow = ((TxByte() >> (7 - Bits)) & 1) == 0; }
    void OnFall(uint64_t now)
    {
        bool ackSlot = false;
        switch (St) {
        case State::Idle: return;
        case State::Address:
            if (Bits < 8) break;
            if (!Alive || (Shift >> 1) != Addr) {
                St = State::Idle;
                return;
            }
            Read = (Shift & 1) != 0;
            if (!Read) Bytes = 0;
            ++Transfers;
            SdaLow = true;
            ackSlot = true;
            St = State::AddressAck;
            break;
        case State::AddressAck:
            Bits = 0;
            Shift = 0;
            Bytes = 0;
            if (Read) {
                St = State::Tx;
                DriveTxBit();
            } else {
                St = State::Rx;
                SdaLow = false;
            }
            break;
        case State::Rx:
            if (Bits < 8) break;
            St = State::RxAck;
            ackSlot = true;
            if (Bytes == NackDataByte) {
                SdaLow = false;
                St = State::Idle;
                return;
            }
            SdaLow = true;
            Receive(static_cast<uint8_t>(Shift));
            ++Bytes;
            break;
        case State::RxAck:
            St = State::Rx;
            Bits = 0;
            Shift = 0;
            SdaLow = false;
            break;
        case State::Tx:
            if (Bits < 8) {
                DriveTxBit();
                break;
            }
            St = State::TxAck;
            SdaLow = false;
            ackSlot = true;
            break;
        case State::TxAck:
            if (!MasterAck) {
                St = State::Idle;
                return;
            }
            ++Bytes;
            Bits = 0;
            St = State::Tx;
            DriveTxBit();
            break;
        }
        if (StretchUs && (ackSlot || !StretchOnlyAcks)) SclLowUntil = now + StretchUs;
    }
    void Receive(uint8_t byte)
    {
        if (Bytes == 0) Pointer = byte;
        if (Bytes == 1) Msb = byte;
        if (Bytes == 2) {
            // The reset bit of register 0x00 clears itself, as on the chip.
            const uint16_t value = static_cast<uint16_t>((Msb << 8) | byte);
            Regs[Pointer] = Pointer == 0 ? static_cast<uint16_t>(value & ~2u) : value;
            ++Commits;
        }
    }
};

struct CutOff {};

struct Board {
    std::map<uint32_t, uint32_t> Regs;
    std::vector<Slave*> Slaves;
    uint64_t Now = 0;
    bool SclStuck = false;
    bool SdaStuck = false;
    int SdaStuckClocks = 0;    // SDA is held until this many SCL falling edges
    bool Blocked = false;      // the register window reads as all ones
    bool ReadOnly = false;     // writes are ignored
    bool CheckTiming = true;
    bool Active = false;       // the open-drain rule applies between Begin() and End()

    bool Scl = true;
    bool Sda = true;
    uint64_t SclRose = 0, SclFell = 0, SdaChanged = 0, Started = 0, Stopped = 0;
    uint64_t LastRise = 0;
    bool HaveClock = false;
    uint64_t MinPeriod = ~0ull;
    int Falls = 0;
    int Starts = 0;
    int Stops = 0;

    explicit Board(uint32_t ctl = 0, uint32_t io = 0)
    {
        for (uint32_t pin = 0; pin < 175; ++pin) {
            Regs[TlmmCtlOffset(pin)] = ctl;
            Regs[TlmmIoOffset(pin)] = io;
        }
    }

    bool PinLow(uint32_t pin)
    {
        const uint32_t ctl = Regs[TlmmCtlOffset(pin)];
        return ((ctl >> 2) & 0xF) == 0 && (ctl & (1u << 9)) && !(Regs[TlmmIoOffset(pin)] & 2u);
    }

    void Update()
    {
        for (;;) {
            bool sclLow = SclStuck || PinLow(9);
            bool sdaLow = SdaStuck || SdaStuckClocks > 0 || PinLow(8);
            for (Slave* s : Slaves) {
                sclLow |= s->SclLowUntil > Now;
                sdaLow |= s->SdaLow;
            }
            // SCL first: SDA changes that follow a falling edge are data changes.
            if (Scl == sclLow) {
                Scl = !sclLow;
                if (Scl) {
                    if (CheckTiming) {
                        CHECK(Now - SclFell >= 5);      // tLOW 4.7 us
                        CHECK(Now - SdaChanged >= 1);   // tSU;DAT 0.25 us
                        if (HaveClock && Now - LastRise < MinPeriod) MinPeriod = Now - LastRise;
                    }
                    HaveClock = true;
                    LastRise = SclRose = Now;
                    for (Slave* s : Slaves) s->OnRise(!sdaLow);
                } else {
                    if (CheckTiming) {
                        CHECK(Now - SclRose >= 4);      // tHIGH 4.0 us
                        CHECK(Now - Started >= 4);      // tHD;STA 4.0 us
                    }
                    SclFell = Now;
                    ++Falls;
                    if (SdaStuckClocks > 0) --SdaStuckClocks;
                    for (Slave* s : Slaves) s->OnFall(Now);
                }
                continue;
            }
            if (Sda == sdaLow) {
                Sda = !sdaLow;
                if (Scl) {
                    if (Sda) {
                        if (CheckTiming) CHECK(Now - SclRose >= 4);     // tSU;STO 4.0 us
                        ++Stops;
                        Stopped = Now;
                        for (Slave* s : Slaves) s->OnStop();
                    } else {
                        if (CheckTiming) {
                            CHECK(Now - SclRose >= 5);                  // tSU;STA 4.7 us
                            CHECK(Stopped == 0 || Now - Stopped >= 5);  // tBUF 4.7 us
                        }
                        ++Starts;
                        Started = Now;
                        for (Slave* s : Slaves) s->OnStart();
                    }
                }
                SdaChanged = Now;
                continue;
            }
            return;
        }
    }

    // Apply a fault that the test just set: that edge is not the master's.
    void Inject()
    {
        const bool check = CheckTiming;
        CheckTiming = false;
        Update();
        CheckTiming = check;
    }

    uint32_t Read32(uint32_t offset)
    {
        if (Blocked) return 0xFFFFFFFFu;
        CHECK(Regs.count(offset) == 1);
        uint32_t value = Regs[offset];
        if (offset == TlmmIoOffset(8)) value = (value & ~1u) | (Sda ? 1u : 0u);
        if (offset == TlmmIoOffset(9)) value = (value & ~1u) | (Scl ? 1u : 0u);
        return value;
    }
    void Write32(uint32_t offset, uint32_t value)
    {
        if (ReadOnly) return;
        const uint32_t pin = offset / 0x1000;
        CHECK(pin == 8 || pin == 9 || pin == 101);      // no other pin may be touched
        CHECK(offset % 0x1000 == 0 || offset % 0x1000 == 4);
        Regs[offset] = value;
        if (Active && pin != 101) {
            const uint32_t ctl = Regs[TlmmCtlOffset(pin)];
            CHECK((ctl & 0x1FF) == 0x003);              // GPIO, pull-up, 2 mA
            CHECK((Regs[TlmmIoOffset(pin)] & 2u) == 0); // never driven high
        }
        Update();
    }
};

struct BoardDelay {
    Board& B;
    long StallsLeft = -1;       // >= 0: cut the master off after this many stalls
    void StallUs(uint32_t us)
    {
        if (StallsLeft == 0) throw CutOff{};
        if (StallsLeft > 0) --StallsLeft;
        for (uint32_t i = 0; i < us; ++i) {
            ++B.Now;
            B.Update();
        }
    }
    void SleepMs(uint32_t ms) { StallUs(ms * 1000); }
};

using Bus = TlmmI2cBus<Board, BoardDelay>;

struct Rig {
    Slave Top, Bottom;
    Board B;
    BoardDelay D{B};
    Bus I2c{B, D};

    explicit Rig(uint32_t ctl = 0, uint32_t io = 0) : B(ctl, io)
    {
        Top.Addr = 0x34;
        Bottom.Addr = 0x35;
        for (uint32_t r = 0; r < 256; ++r) {
            Top.Regs[r] = static_cast<uint16_t>(r * 0x0101 ^ 0x5AA5);
            Bottom.Regs[r] = static_cast<uint16_t>(~Top.Regs[r]);
        }
        B.Slaves = {&Top, &Bottom};
    }
    I2cStatus Begin()
    {
        const I2cStatus status = I2c.Begin();
        B.Active = true;
        return status;
    }
    void End()
    {
        B.Active = false;
        I2c.End();
    }
    bool Idle() { return B.Scl && B.Sda && Top.St == Slave::State::Idle && Bottom.St == Slave::State::Idle; }
};

void TestReadWrite()
{
    Rig rig;
    CHECK(rig.Begin() == I2cStatus::Ok);
    for (uint32_t r = 0; r < 256; ++r) {
        uint16_t value = 0;
        CHECK(rig.I2c.Read16(0x34, static_cast<uint8_t>(r), &value) == I2cStatus::Ok);
        CHECK(value == rig.Top.Regs[r]);
        CHECK(rig.I2c.Read16(0x35, static_cast<uint8_t>(r), &value) == I2cStatus::Ok);
        CHECK(value == rig.Bottom.Regs[r]);
        CHECK(rig.Idle());
    }
    // Big endian on the wire: the slave stores the first data byte as the MSB.
    CHECK(rig.I2c.Write16(0x34, 0x20, 0x1234) == I2cStatus::Ok);
    CHECK(rig.Top.Regs[0x20] == 0x1234 && rig.Top.Msb == 0x12);
    CHECK(rig.Bottom.Regs[0x20] != 0x1234 && rig.Bottom.Commits == 0);
    const uint16_t patterns[] = {0x0000, 0xFFFF, 0xAAAA, 0x5555, 0x8001, 0x00FF, 0xFF00};
    for (uint16_t p : patterns) {
        uint16_t value = static_cast<uint16_t>(~p);
        CHECK(rig.I2c.Write16(0x35, 0x5F, p) == I2cStatus::Ok);
        CHECK(rig.I2c.Read16(0x35, 0x5F, &value) == I2cStatus::Ok);
        CHECK(value == p);
        CHECK(rig.Idle());
    }
    CHECK(rig.I2c.Stats().Failures == 0 && rig.I2c.Stats().Recoveries == 0);
    CHECK(rig.B.MinPeriod >= 10);       // at most 100 kHz
    std::printf("  fastest SCL period: %llu us\n", static_cast<unsigned long long>(rig.B.MinPeriod));
}

void TestNack()
{
    Rig rig;
    CHECK(rig.Begin() == I2cStatus::Ok);
    uint32_t found = 0;
    for (uint8_t addr = 0x30; addr <= 0x3F; ++addr) {
        const I2cStatus status = rig.I2c.ProbeAddress(addr);
        CHECK(status == I2cStatus::Ok || status == I2cStatus::AddressNack);
        if (I2cOk(status)) found |= 1u << (addr - 0x30);
        CHECK(rig.Idle());
    }
    CHECK(found == 0x30);               // 0x34 and 0x35 only
    CHECK(rig.Top.Commits == 0 && rig.Bottom.Commits == 0);

    uint16_t value = 0x7777;
    CHECK(rig.I2c.Read16(0x36, 3, &value) == I2cStatus::AddressNack);
    CHECK(value == 0x7777);             // untouched on failure
    CHECK(rig.I2c.LastStatus() == I2cStatus::AddressNack);
    for (int byte = 0; byte < 3; ++byte) {
        rig.Top.NackDataByte = byte;
        const uint16_t before = rig.Top.Regs[0x21];
        CHECK(rig.I2c.Write16(0x34, 0x21, static_cast<uint16_t>(~before)) == I2cStatus::DataNack);
        CHECK(rig.Top.Regs[0x21] == before);
        CHECK(rig.Idle());
    }
    rig.Top.NackDataByte = 0;
    CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::DataNack);
    rig.Top.NackDataByte = -1;
    CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::Ok && value == rig.Top.Regs[3]);

    CHECK(rig.I2c.Read16(0x34, 3, nullptr) == I2cStatus::InvalidParameter);
    const int starts = rig.B.Starts;
    CHECK(rig.I2c.Read16(0x80, 3, &value) == I2cStatus::InvalidParameter);
    CHECK(rig.B.Starts == starts);
}

void TestStretch()
{
    for (bool onlyAcks : {true, false}) {
        for (uint64_t us : {3u, 20u, 300u, 4000u}) {
            Rig rig;
            rig.Top.StretchUs = us;
            rig.Top.StretchOnlyAcks = onlyAcks;
            CHECK(rig.Begin() == I2cStatus::Ok);
            uint16_t value = 0;
            CHECK(rig.I2c.Write16(0x34, 0x40, 0xC3A5) == I2cStatus::Ok);
            CHECK(rig.I2c.Read16(0x34, 0x40, &value) == I2cStatus::Ok && value == 0xC3A5);
            CHECK(us < 20 || rig.I2c.Stats().MaxStretchPolls + 10 >= us);
        }
    }
    // Longer than the limit: fails, in bounded time, and works again afterwards.
    Rig rig;
    CHECK(rig.Begin() == I2cStatus::Ok);
    rig.Top.StretchUs = 50000;
    rig.Top.StretchOnlyAcks = true;
    uint16_t value = 0;
    const uint64_t begin = rig.B.Now;
    CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::SclStuck);
    CHECK(rig.B.Now - begin < 20000);
    rig.Top.StretchUs = 0;
    rig.D.StallUs(60000);
    CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::Ok && value == rig.Top.Regs[3]);
}

void TestStuckLines()
{
    for (int clocks = 1; clocks <= 9; ++clocks) {
        Rig rig;
        rig.B.SdaStuckClocks = clocks;
        rig.B.Inject();
        CHECK(!rig.B.Sda);
        CHECK(rig.Begin() == I2cStatus::Ok);
        CHECK(rig.I2c.Stats().Recoveries == 1);
        CHECK(rig.B.Stops >= 1 && rig.Idle());
        uint16_t value = 0;
        CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::Ok && value == rig.Top.Regs[3]);
    }
    {
        Rig rig;                        // SDA shorted: fails, in bounded time
        rig.B.SdaStuck = true;
        rig.B.Inject();
        CHECK(rig.Begin() == I2cStatus::SdaStuck);
        CHECK(rig.B.Falls <= 20 && rig.B.Now < 1000);
        CHECK(rig.B.Scl);               // the master let go of SCL
        uint16_t value = 0;
        CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::NotReady);
        rig.End();
        rig.B.SdaStuck = false;
        rig.B.Inject();
        CHECK(rig.Begin() == I2cStatus::Ok);
        rig.B.SdaStuck = true;          // and again in the middle of operation
        rig.B.Inject();
        const uint64_t begin = rig.B.Now;
        CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::SdaStuck);
        CHECK(rig.B.Now - begin < 2000 && rig.B.Scl);
        rig.B.SdaStuck = false;
        rig.B.Inject();
        CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::Ok && value == rig.Top.Regs[3]);
    }
    {
        Rig rig;                        // SCL shorted
        rig.B.SclStuck = true;
        rig.B.Inject();
        CHECK(rig.Begin() == I2cStatus::SclStuck);
        CHECK(rig.B.Now < 10000);
        rig.End();
        rig.B.SclStuck = false;
        rig.B.Inject();
        CHECK(rig.Begin() == I2cStatus::Ok);
        rig.B.SclStuck = true;
        rig.B.Inject();
        uint16_t value = 0;
        const uint64_t begin = rig.B.Now;
        CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::SclStuck);
        CHECK(rig.B.Now - begin < 20000);
        rig.B.SclStuck = false;
        rig.B.Inject();
        CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::Ok && value == rig.Top.Regs[3]);
    }
}

// Stop the master at every single step of a transfer, then start over with a new
// one: it must free the bus, and no register may hold anything but old or new data.
void TestCutOff()
{
    int cuts = 0;
    int recovered = 0;
    for (bool write : {false, true}) {
        for (uint16_t data : {uint16_t(0x0000), uint16_t(0xFFFF), uint16_t(0xA5C3), uint16_t(0x8001)}) {
            for (long steps = 0;; ++steps) {
                Rig rig;
                rig.Top.Regs[0x42] = write ? static_cast<uint16_t>(~data) : data;
                CHECK(rig.Begin() == I2cStatus::Ok);
                rig.D.StallsLeft = steps;
                bool cut = false;
                try {
                    uint16_t value = 0;
                    CHECK(I2cOk(write ? rig.I2c.Write16(0x34, 0x42, data) : rig.I2c.Read16(0x34, 0x42, &value)));
                } catch (const CutOff&) {
                    cut = true;
                }
                if (!cut) break;
                ++cuts;
                rig.D.StallsLeft = -1;
                rig.B.CheckTiming = false;  // the cut itself breaks the timing
                rig.B.Active = false;
                const std::vector<uint16_t> before(rig.Top.Regs, rig.Top.Regs + 256);
                Bus second(rig.B, rig.D);
                CHECK(second.Begin() == I2cStatus::Ok);
                recovered += static_cast<int>(second.Stats().Recoveries);
                uint16_t value = 0;
                CHECK(second.Read16(0x34, 0x42, &value) == I2cStatus::Ok);
                CHECK(value == data || (write && value == static_cast<uint16_t>(~data)));
                CHECK(second.Read16(0x35, 0x10, &value) == I2cStatus::Ok && value == rig.Bottom.Regs[0x10]);
                CHECK(rig.Idle());
                for (uint32_t r = 0; r < 256; ++r)
                    if (r != 0x42 && rig.Top.Regs[r] != before[r]) CHECK(!"another register changed");
                CHECK(rig.Bottom.Commits == 0);
            }
        }
    }
    CHECK(cuts > 1000 && recovered > 100);
    std::printf("  %d cut-off points, %d needed SDA recovery\n", cuts, recovered);
}

void TestSaveRestore()
{
    // Reserved bits, all pulls, functions, output states.
    const uint32_t ctls[] = {0x000, 0x001, 0x003, 0x007, 0x203, 0x2C4, 0xFFFFFC00 | 0x207, 0x00001A00};
    for (uint32_t ctl : ctls) {
        for (uint32_t io : {0u, 2u}) {
            Rig rig(ctl, io);
            rig.B.CheckTiming = false;  // the pins may start out driven low
            rig.B.Update();
            CHECK(rig.Begin() == I2cStatus::Ok);
            CHECK((rig.B.Regs[TlmmCtlOffset(8)] & ~0x3FFu) == (ctl & ~0x3FFu));
            uint16_t value = 0;
            CHECK(rig.I2c.Read16(0x35, 0x22, &value) == I2cStatus::Ok && value == rig.Bottom.Regs[0x22]);
            rig.End();
            for (uint32_t pin : {8u, 9u}) {
                CHECK(rig.B.Regs[TlmmCtlOffset(pin)] == ctl);
                CHECK((rig.B.Regs[TlmmIoOffset(pin)] & 2u) == io);
            }
            CHECK(rig.I2c.Read16(0x34, 3, &value) == I2cStatus::NotReady);
            rig.B.Regs[TlmmCtlOffset(8)] = 0x55;
            rig.End();                  // without a record it does nothing
            CHECK(rig.B.Regs[TlmmCtlOffset(8)] == 0x55);
        }
    }
    {
        Rig rig;
        rig.B.Blocked = true;
        CHECK(rig.I2c.Begin() == I2cStatus::PinsBlocked);
        rig.B.Blocked = false;
        rig.End();
        CHECK(rig.B.Regs[TlmmCtlOffset(8)] == 0 && rig.B.Regs[TlmmCtlOffset(9)] == 0);
    }
    {
        Rig rig;
        rig.B.ReadOnly = true;
        CHECK(rig.I2c.Begin() == I2cStatus::PinsBlocked);
        CHECK(!rig.I2c.Ready());
    }
}

// The real amplifier module on top of the real bus.
void TestTfaModule()
{
    Rig rig(0x001, 0);
    for (Slave* s : {&rig.Top, &rig.Bottom}) {
        for (uint16_t& r : s->Regs) r = 0;
        s->Regs[3] = kTfaRevision9873B0;
    }
    rig.B.Regs[TlmmCtlOffset(101)] = 0x0C1;     // 8 mA, pull-down: both must survive
    TlmmAudioPins<Board> pins(rig.B);
    TlmmTfaBus<Board, BoardDelay> bus(rig.I2c, pins, rig.D);
    CHECK(rig.Begin() == I2cStatus::Ok);

    bus.SetResetGpio(true);
    CHECK(rig.B.Regs[TlmmCtlOffset(101)] == 0x2C1 && (rig.B.Regs[TlmmIoOffset(101)] & 2u) == 2u);
    bus.SetResetGpio(false);
    CHECK(rig.B.Regs[TlmmCtlOffset(101)] == 0x2C1 && (rig.B.Regs[TlmmIoOffset(101)] & 2u) == 0u);

    TfaPair pair;
    pair.Attach(&bus);
    CHECK(pair.ColdStart(TfaProfile::Receiver) == TfaStatus::Ok);
    CHECK(rig.Top.Regs[0x02] != 0 && (rig.Top.Regs[0x00] & 0x09) == 0x01);     // PWDN=1, AMPE=0
    CHECK(TfaBfExtract(rig.Top.Regs[0x26], tfabf::TdmSink0Slot) == 0);
    CHECK(TfaBfExtract(rig.Bottom.Regs[0x26], tfabf::TdmSink0Slot) == 1);

    // The sequence of the PLL test: bottom chip to Receiver as well, clocks only.
    CHECK(pair.Bottom().ApplyProfile(TfaProfile::Receiver) == TfaStatus::Ok);
    rig.Top.Regs[0x10] = rig.Bottom.Regs[0x10] = 1u << 6;                       // CLKS
    for (TfaAmp* amp : {&pair.Top(), &pair.Bottom()}) CHECK(amp->PowerUpClocks() == TfaStatus::Ok);
    CHECK((rig.Top.Regs[0x00] & 0x19) == 0 && (rig.Bottom.Regs[0x00] & 0x19) == 0); // no output, no boost
    TfaDiagnostics diag = {};
    CHECK(pair.Top().ReadDiagnostics(&diag) == TfaStatus::Ok && diag.ClocksStable && !diag.AmpEngaged);
    rig.Top.Regs[0x10] = rig.Bottom.Regs[0x10] = 0;
    for (TfaAmp* amp : {&pair.Top(), &pair.Bottom()}) CHECK(amp->PowerDown() == TfaStatus::Ok);
    CHECK((rig.Top.Regs[0x00] & 0x09) == 0x01 && (rig.Bottom.Regs[0x00] & 0x09) == 0x01);

    // A missing chip is a bus error after the module's retries, not a hang.
    rig.Bottom.Alive = false;
    CHECK(pair.Bottom().Probe() == TfaStatus::BusError);
    CHECK(rig.I2c.LastStatus() == I2cStatus::AddressNack);

    rig.End();
    CHECK(rig.B.Regs[TlmmCtlOffset(8)] == 0x001);
    // TlmmAudioPins::Restore() writes GPIO97..100 back, which this board does not
    // allow in I2C tests; tfa9873_test.cxx covers it.
}

} // namespace

int main()
{
    struct { const char* Name; void (*Run)(); } tests[] = {
        {"register read/write, byte order, timing", TestReadWrite},
        {"address scan and NACK handling", TestNack},
        {"clock stretching", TestStretch},
        {"stuck lines", TestStuckLines},
        {"transfer cut off at every step", TestCutOff},
        {"pin save/restore", TestSaveRestore},
        {"TFA9873 module over this bus", TestTfaModule},
    };
    for (const auto& test : tests) {
        std::printf("%s\n", test.Name);
        test.Run();
    }
    std::printf("PASS: %d checks\n", g_checks);
    return 0;
}
