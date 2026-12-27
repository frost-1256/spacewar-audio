// SPDX-License-Identifier: MIT
//
// Host tests for epi_tfa9873 and epi_tlmm_audio. No device access.
//
// From an x64 developer environment, in this directory:
//   clang-cl /nologo /EHsc /W4 /WX /std:c++17 tfa9873_test.cxx /Fe:tfa9873_test.exe
//   tfa9873_test.exe [path to the stock tfa98xx.cnt]
// With the container path, the module is also compared with a replay of the
// container. Without it that check is reported as skipped.
#include "../src/epi_tfa9873.cxx"
#include "../src/epi_tlmm_audio.hxx"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace epi::audio;

static int g_checks = 0;
#define CHECK(expr)                                                                   \
    do {                                                                              \
        ++g_checks;                                                                   \
        if (!(expr)) {                                                                \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr);               \
            std::exit(1);                                                             \
        }                                                                             \
    } while (0)
#define CHECK_REG(chip, reg, expected)                                                \
    do {                                                                              \
        ++g_checks;                                                                   \
        const unsigned got_ = (chip).Regs[reg];                                       \
        if (got_ != static_cast<unsigned>(expected)) {                                \
            std::printf("FAIL %s:%d: addr 0x%02X reg 0x%02X = 0x%04X, expected 0x%04X\n", __FILE__, __LINE__, \
                        (chip).Addr, static_cast<unsigned>(reg), got_, static_cast<unsigned>(expected)); \
            std::exit(1);                                                             \
        }                                                                             \
    } while (0)

// ---------------------------------------------------------------- mock chips

struct Event {
    enum Kind { Write, Delay, ResetLine } What;
    uint8_t Addr;
    uint8_t Reg;
    uint16_t Value; // Register value, milliseconds, or line level
};

struct MockChip {
    uint8_t Addr = 0;
    uint16_t Por[256] = {};
    uint16_t Regs[256] = {};
    bool Present = true;
    int ClockPollsLeft = 0;
    int ClockOnDelay = 0;   // Polls before CLKS rises
    bool Locked = false;        // CLKS: rises once the chip runs, then follows BCLK, not PWDN
    int ShutdownPollsLeft = 0;
    int ShutdownDelay = 2;      // Reads of 0x11 until AREFS drops after PWDN = 1
    bool PwdnIgnored = false;
    int FailReads = 0;
    int FailWritesAfter = -1; // Fail every write once this many have passed
    int SoftResets = 0;
    bool SoftResetStuck = false;

    void Reset()
    {
        std::memcpy(Regs, Por, sizeof(Regs));
        Regs[0x00] &= static_cast<uint16_t>(~2u);
        Locked = false;
    }
};

class MockBus final : public ITfaBus {
public:
    MockChip Chips[2];
    bool Bclk = false;
    bool ResetHigh = false;
    std::vector<Event> Log;

    explicit MockBus(uint16_t porFill = 0)
    {
        Chips[0].Addr = 0x34;
        Chips[1].Addr = 0x35;
        for (MockChip& chip : Chips) {
            for (uint16_t& value : chip.Por) value = porFill;
            chip.Por[0x03] = 0x0B73;
            chip.Por[0xFB] = 0x1234;
            chip.Reset();
        }
    }

    MockChip& Chip(uint8_t addr) { return Chips[addr & 1]; }

    bool ReadReg16(uint8_t addr, uint8_t reg, uint16_t* value) override
    {
        CHECK(addr == 0x34 || addr == 0x35);
        MockChip& chip = Chip(addr);
        if (!chip.Present || ResetHigh) return false;
        if (chip.FailReads > 0) {
            --chip.FailReads;
            return false;
        }
        if (reg == 0x10) {
            const bool wanted = (chip.Regs[0] & 1) == 0 && Bclk;
            if (!Bclk) chip.Locked = false;
            else if (!chip.Locked && wanted && chip.ClockPollsLeft-- <= 0) {
                chip.Locked = true;
                chip.Regs[0x11] = 0x8040; // AREFS, PLLS: values of the first device run
                chip.Regs[0x14] = 0x004F; // Manager state 9
            }
            *value = static_cast<uint16_t>((chip.Regs[0x10] & ~0x40u) | (chip.Locked ? 0x40u : 0u));
            chip.Regs[0x10] = 0x0017; // Sticky bits clear on read: no fault
            return true;
        }
        if (reg == 0x11 && chip.Locked && (chip.Regs[0] & 1) && chip.ShutdownPollsLeft-- <= 0) {
            chip.Regs[0x11] = 0;
            chip.Regs[0x14] = 0x0007;
        }
        *value = chip.Regs[reg];
        return true;
    }

    bool WriteReg16(uint8_t addr, uint8_t reg, uint16_t value) override
    {
        CHECK(addr == 0x34 || addr == 0x35);
        MockChip& chip = Chip(addr);
        if (!chip.Present || ResetHigh) return false;
        if (chip.FailWritesAfter == 0) return false;
        if (chip.FailWritesAfter > 0) --chip.FailWritesAfter;
        Log.push_back({Event::Write, addr, reg, value});
        if (reg == 0x00 && (value & 2)) {
            ++chip.SoftResets;
            chip.Reset();
            if (chip.SoftResetStuck) chip.Regs[0] |= 2;
            return true;
        }
        if (reg == 0x00 && (chip.Regs[0] & 1) && !(value & 1)) {
            chip.ClockPollsLeft = chip.ClockOnDelay;
            if (chip.Locked) {
                chip.Regs[0x11] = 0x8040;
                chip.Regs[0x14] = 0x004F;
            }
        }
        if (reg == 0x00 && !(chip.Regs[0] & 1) && (value & 1)) {
            if (chip.PwdnIgnored) value &= static_cast<uint16_t>(~1u);
            chip.ShutdownPollsLeft = chip.ShutdownDelay;
        }
        chip.Regs[reg] = value;
        return true;
    }

    void DelayMs(uint32_t ms) override
    {
        Log.push_back({Event::Delay, 0, 0, static_cast<uint16_t>(ms)});
    }

    void SetResetGpio(bool high) override
    {
        Log.push_back({Event::ResetLine, 0, 0, static_cast<uint16_t>(high)});
        ResetHigh = high;
        if (high)
            for (MockChip& chip : Chips) chip.Reset();
    }

    // Index of the first write that leaves `mask` equal to `expected`.
    int FindWrite(uint8_t addr, uint8_t reg, uint16_t mask, uint16_t expected, size_t from = 0) const
    {
        for (size_t i = from; i < Log.size(); ++i)
            if (Log[i].What == Event::Write && Log[i].Addr == addr && Log[i].Reg == reg &&
                (Log[i].Value & mask) == expected)
                return static_cast<int>(i);
        return -1;
    }
    unsigned DelayTotal() const
    {
        unsigned total = 0;
        for (const Event& e : Log)
            if (e.What == Event::Delay) total += e.Value;
        return total;
    }
};

// ------------------------------------------------------------- expected values

// Hand-computed from the container with every POR value at zero.
struct Expected {
    uint8_t Reg;
    uint16_t Top;
    uint16_t Bottom;
};
static const Expected kCommon[] = {
    {0x04, 0x0000, 0x0000}, {0x0F, 0x5A6B, 0x5A6B}, {0x20, 0x2002, 0x2002}, {0x21, 0x01F0, 0x01F0},
    {0x22, 0x007C, 0x007C}, {0x23, 0x0008, 0x0008}, {0x26, 0x0010, 0x1001}, {0x27, 0x0001, 0x0000},
    {0x54, 0x0C00, 0x0C00}, {0x60, 0x0000, 0x0000}, {0x61, 0x0183, 0x0183}, {0x63, 0x005A, 0x005A},
    {0x64, 0x0000, 0x0000}, {0x68, 0x004B, 0x004B}, {0x6F, 0x0082, 0x0082}, {0x70, 0xA3EA, 0xA3EA},
    {0x71, 0x1000, 0x1000}, {0x73, 0x0187, 0x0187}, {0x74, 0x00B0, 0x00B0}, {0x75, 0x1000, 0x1000},
    {0x76, 0x5C00, 0x5C00}, {0x83, 0x071C, 0x071C}, {0x85, 0x0380, 0x0380}, {0xA0, 0x126E, 0x126E},
    {0xA1, 0x005A, 0x005A}, {0xB1, 0x0000, 0x0000}, {0xD5, 0x004D, 0x004D}, {0xF9, 0x0002, 0x0002},
};
static void CheckCommon(MockBus& bus)
{
    for (const Expected& e : kCommon) {
        CHECK_REG(bus.Chips[0], e.Reg, e.Top);
        CHECK_REG(bus.Chips[1], e.Reg, e.Bottom);
    }
}

// ----------------------------------------------------------------------- tests

static void TestBitfieldsAndWire()
{
    CHECK(TfaBfReg(tfabf::SenseFracDelay) == 0x02 && TfaBfShift(tfabf::SenseFracDelay) == 5);
    CHECK(TfaBfWidth(tfabf::SenseFracDelay) == 6 && TfaBfMask(tfabf::SenseFracDelay) == 0x07E0);
    CHECK(TfaBfMask(0x030F) == 0xFFFF && TfaBfMax(0x030F) == 0xFFFF);
    CHECK(TfaBfInsert(0xFFFF, tfabf::TdmBckPerFs, 2) == 0x2FFF);
    CHECK(TfaBfInsert(0x0000, tfabf::SpeakerGain, 15) == 0x03C0);
    CHECK(TfaBfExtract(0x5C00, tfabf::BoostVoltage2) == 46);
    uint8_t frame[kTfaWriteFrameBytes];
    TfaEncodeWrite(0x00, 0x1234, frame);
    CHECK(frame[0] == 0x00 && frame[1] == 0x12 && frame[2] == 0x34);
    CHECK(TfaDecodeRead(0x0B, 0x73) == 0x0B73);

    MockBus bus(0xFFFF);
    TfaAmp amp;
    amp.Attach(&bus, kTfaAddrTop);
    CHECK(TfaOk(amp.TfaWriteBf(tfabf::TdmBckPerFs, 2)));
    CHECK_REG(bus.Chips[0], 0x20, 0x2FFF);
    CHECK_REG(bus.Chips[1], 0x20, 0xFFFF);
    CHECK(bus.Log.size() == 1);
    CHECK(TfaOk(amp.TfaWriteBf(tfabf::TdmBckPerFs, 2))); // Unchanged value: no bus write
    CHECK(bus.Log.size() == 1);
    CHECK(amp.TfaWriteBf(tfabf::TdmBckPerFs, 16) == TfaStatus::InvalidParameter);
    for (unsigned reg = 0xA2; reg <= 0xA8; ++reg)
        CHECK(amp.WriteReg(static_cast<uint8_t>(reg), 0) == TfaStatus::ForbiddenRegister);
    for (unsigned reg = 0xF0; reg <= 0xFF; ++reg)
        if (reg != 0xF9) CHECK(amp.WriteReg(static_cast<uint8_t>(reg), 0) == TfaStatus::ForbiddenRegister);
    CHECK(bus.Log.size() == 1);
}

static void TestSpeaker()
{
    MockBus bus;
    TfaPair pair;
    pair.Attach(&bus);
    CHECK(TfaOk(pair.ColdStart(TfaProfile::Speaker)));

    // Reset pulse: high 10 ms, then low 10 ms, before any register write.
    CHECK(bus.Log.size() > 4);
    CHECK(bus.Log[0].What == Event::ResetLine && bus.Log[0].Value == 1);
    CHECK(bus.Log[1].What == Event::Delay && bus.Log[1].Value == 10);
    CHECK(bus.Log[2].What == Event::ResetLine && bus.Log[2].Value == 0);
    CHECK(bus.Log[3].What == Event::Delay && bus.Log[3].Value == 10);
    CHECK(bus.Log[4].What == Event::Write && bus.Log[4].Reg == 0x00 && bus.Log[4].Value == 0x0002);

    CheckCommon(bus);
    for (MockChip& chip : bus.Chips) {
        CHECK(chip.SoftResets == 1);
        CHECK_REG(chip, 0x00, 0x0011); // DCA, PWDN, AMPE off
        CHECK_REG(chip, 0x01, 0x0000);
        CHECK_REG(chip, 0x02, 0x0628);
        CHECK_REG(chip, 0x5F, 0x0180);
        CHECK_REG(chip, 0x62, 0x0000);
    }

    // No clock: fail, and leave both chips powered down.
    bus.Log.clear();
    CHECK(pair.PowerUp() == TfaStatus::ClockTimeout);
    CHECK(!pair.Running());
    CHECK(bus.DelayTotal() >= 110 && bus.DelayTotal() < 1000);
    CHECK((bus.Chips[0].Regs[0] & 9) == 1 && (bus.Chips[1].Regs[0] & 9) == 1);
    CHECK(bus.FindWrite(0x34, 0x00, 0x8, 0x8) < 0);

    // Clock lock after some polls.
    bus.Bclk = true;
    bus.Chips[0].ClockOnDelay = 3;
    bus.Chips[1].ClockOnDelay = 5;
    bus.Log.clear();
    CHECK(TfaOk(pair.PowerUp()));
    CHECK(pair.Running());
    for (MockChip& chip : bus.Chips) {
        CHECK_REG(chip, 0x00, 0x0018);
        CHECK_REG(chip, 0x01, 0x0004);
    }
    // PWDN clears on both chips before either output turns on.
    const int upTop = bus.FindWrite(0x34, 0x00, 0x1, 0x0);
    const int upBottom = bus.FindWrite(0x35, 0x00, 0x1, 0x0);
    const int ampTop = bus.FindWrite(0x34, 0x00, 0x8, 0x8);
    CHECK(upTop >= 0 && upTop < upBottom && upBottom < ampTop);
    CHECK(bus.DelayTotal() == 80);

    CHECK(TfaOk(pair.SetMute(true)));
    CHECK_REG(bus.Chips[0], 0x00, 0x0010);
    CHECK_REG(bus.Chips[1], 0x00, 0x0010);
    CHECK(TfaOk(pair.SetMute(false)));
    CHECK_REG(bus.Chips[0], 0x00, 0x0018);

    // PWDN is written while the output is still enabled; AMPE clears after it.
    bus.Log.clear();
    CHECK(TfaOk(pair.PowerDown()));
    CHECK(!pair.Running());
    for (MockChip& chip : bus.Chips) {
        const int down = bus.FindWrite(chip.Addr, 0x00, 0x9, 0x9);
        const int off = bus.FindWrite(chip.Addr, 0x00, 0x9, 0x1);
        CHECK(down >= 0 && off > down);
        CHECK_REG(chip, 0x00, 0x0011);
        CHECK_REG(chip, 0x11, 0x0000);  // Waited for the references, not for CLKS
        CHECK(chip.Locked);             // BCLK still runs, so CLKS is still 1
    }
    CHECK(bus.DelayTotal() == 2 * 20);

    // A muted pair keeps its outputs off across a restart.
    CHECK(TfaOk(pair.SetMute(true)));
    CHECK(TfaOk(pair.PowerUp()));
    CHECK_REG(bus.Chips[0], 0x00, 0x0010);
    CHECK(TfaOk(pair.PowerDown()));
}

static void TestReceiverAndPowerdown()
{
    MockBus bus;
    bus.Bclk = true;
    TfaPair pair;
    pair.Attach(&bus);
    CHECK(TfaOk(pair.ColdStart(TfaProfile::Receiver)));
    CHECK(TfaOk(pair.PowerUp()));
    CheckCommon(bus);
    CHECK_REG(bus.Chips[0], 0x00, 0x0008); // Boost off
    CHECK_REG(bus.Chips[0], 0x02, 0x0638); // INPLEV
    CHECK_REG(bus.Chips[0], 0x5F, 0x03C0);
    CHECK_REG(bus.Chips[0], 0x62, 0xC000);
    CHECK_REG(bus.Chips[0], 0x59, 0x0000);
    CHECK_REG(bus.Chips[1], 0x00, 0x0001); // Bottom speaker stays off
    CHECK_REG(bus.Chips[1], 0x02, 0x0628);
    CHECK_REG(bus.Chips[1], 0x5F, 0x0180);

    // Receiver -> speaker while running: stopped during the change.
    bus.Log.clear();
    CHECK(TfaOk(pair.SetProfile(TfaProfile::Speaker)));
    CHECK(pair.Running() && pair.Profile() == TfaProfile::Speaker);
    const int down = bus.FindWrite(0x34, 0x00, 0x1, 0x1);
    const int gain = bus.FindWrite(0x34, 0x5F, 0x3C0, 0x180);
    const int up = bus.FindWrite(0x34, 0x00, 0x1, 0x0, static_cast<size_t>(gain < 0 ? 0 : gain));
    CHECK(down >= 0 && down < gain && gain < up);
    for (MockChip& chip : bus.Chips) {
        CHECK_REG(chip, 0x00, 0x0018);
        CHECK_REG(chip, 0x02, 0x0628);
        CHECK_REG(chip, 0x5F, 0x0180);
        CHECK_REG(chip, 0x62, 0x0000);
    }
    CHECK_REG(bus.Chips[0], 0x59, 0x0001); // The container restores PWMFREQ on leaving receiver
    CheckCommon(bus);

    // Powerdown_All: both off, and power-up is refused.
    CHECK(TfaOk(pair.SetProfile(TfaProfile::Powerdown)));
    CHECK(!pair.Running());
    for (MockChip& chip : bus.Chips) {
        CHECK_REG(chip, 0x00, 0x0001);
        CHECK_REG(chip, 0x02, 0x0628);
    }
    CHECK(pair.PowerUp() == TfaStatus::NotConfigured);
    CHECK(TfaOk(pair.SetProfile(TfaProfile::Speaker)));
    CHECK_REG(bus.Chips[1], 0x00, 0x0011);

    // The references never drop, but PWDN holds: go on after about 100 ms, as stock does.
    CHECK(TfaOk(pair.PowerUp()));
    bus.Chips[0].ShutdownDelay = 1000;
    bus.Log.clear();
    CHECK(TfaOk(pair.PowerDown()));
    CHECK(!pair.Running());
    CHECK(bus.DelayTotal() == 100 + 20);
    CHECK_REG(bus.Chips[0], 0x00, 0x0011);
    CHECK_REG(bus.Chips[1], 0x00, 0x0011);

    // The manager state alone is enough.
    CHECK(TfaOk(pair.PowerUp()));
    bus.Chips[0].Regs[0x14] = 0x0007;
    bus.Log.clear();
    CHECK(TfaOk(pair.PowerDown()) && bus.DelayTotal() == 20);
    bus.Chips[0].ShutdownDelay = 2;

    // PWDN does not stick: a real failure. AMPE is cleared all the same.
    CHECK(TfaOk(pair.PowerUp()));
    bus.Chips[0].PwdnIgnored = true;
    CHECK(pair.PowerDown() == TfaStatus::ClockTimeout);
    CHECK(pair.Running() && pair.Top().Running() && !pair.Bottom().Running());
    CHECK((bus.Chips[0].Regs[0] & 8) == 0);
    CHECK_REG(bus.Chips[1], 0x00, 0x0011);
    bus.Chips[0].PwdnIgnored = false;
    CHECK(TfaOk(pair.PowerDown()) && !pair.Running());
}

// Seen on the phone: 0x00 = 0x4208 (AMPE = 1) although only the clocks were requested.
static void TestAmpeLeftSet()
{
    MockBus bus;
    bus.Bclk = true;
    TfaAmp amp;
    amp.Attach(&bus, kTfaAddrTop);
    CHECK(TfaOk(amp.ColdConfigure(TfaProfile::Receiver)));
    bus.Chips[0].Regs[0x00] = 0x4209;
    bus.Log.clear();
    CHECK(TfaOk(amp.PowerUpClocks()));
    CHECK_REG(bus.Chips[0], 0x00, 0x4200);
    CHECK(bus.FindWrite(0x34, 0x00, 0x8, 0x8) < 0);     // PWDN never cleared with AMPE still set
    CHECK(TfaOk(amp.EnableOutput()));
    CHECK_REG(bus.Chips[0], 0x00, 0x4208);
    CHECK(TfaOk(amp.PowerDown()));
    CHECK_REG(bus.Chips[0], 0x00, 0x4201);
}

static void TestGain()
{
    MockBus bus;
    TfaAmp amp;
    amp.Attach(&bus, kTfaAddrTop);
    CHECK(amp.SetGainCode(6) == TfaStatus::NotConfigured);
    CHECK(TfaOk(amp.ColdConfigure(TfaProfile::Speaker)));
    uint8_t code = 0;
    CHECK(TfaOk(amp.GetGainCode(&code)) && code == 6);
    CHECK(TfaOk(amp.SetGainCode(6)));
    CHECK(amp.SetGainCode(15) == TfaStatus::InvalidParameter);
    CHECK(amp.SetGainCode(16, true) == TfaStatus::InvalidParameter);
    CHECK_REG(bus.Chips[0], 0x5F, 0x0180);
    CHECK(TfaOk(amp.SetGainCode(7, true)));
    CHECK_REG(bus.Chips[0], 0x5F, 0x01C0);
}

static void TestFailures()
{
    // Wrong or missing chips: no register is written to either chip.
    static const uint16_t revisions[] = {0x0A73, 0x1A73, 0x0B72, 0x0B74, 0x0073, 0x0000, 0xFFFF};
    for (uint16_t revision : revisions) {
        for (int bad = 0; bad < 2; ++bad) {
            MockBus bus;
            bus.Chips[bad].Por[0x03] = revision;
            TfaPair pair;
            pair.Attach(&bus);
            CHECK(pair.ColdStart(TfaProfile::Speaker) == TfaStatus::WrongChip);
            for (const Event& e : bus.Log) CHECK(e.What != Event::Write);
            CHECK(pair.PowerUp() == TfaStatus::NotConfigured);
            uint16_t seen = 0;
            CHECK((bad ? pair.Bottom() : pair.Top()).Probe(&seen) == TfaStatus::WrongChip && seen == revision);
        }
    }
    {
        MockBus bus;
        bus.Chips[1].Present = false;
        TfaPair pair;
        pair.Attach(&bus);
        CHECK(pair.ColdStart(TfaProfile::Speaker) == TfaStatus::BusError);
        for (const Event& e : bus.Log) CHECK(e.What != Event::Write);
    }
    { // Short bus errors are retried, long ones are not hidden.
        MockBus bus;
        TfaAmp amp;
        amp.Attach(&bus, kTfaAddrTop);
        bus.Chips[0].FailReads = 5;
        CHECK(TfaOk(amp.Probe()));
        bus.Chips[0].FailReads = 6;
        CHECK(amp.Probe() == TfaStatus::BusError);
    }
    {
        MockBus bus;
        bus.Chips[0].SoftResetStuck = true;
        TfaAmp amp;
        amp.Attach(&bus, kTfaAddrTop);
        CHECK(amp.ColdConfigure(TfaProfile::Speaker) == TfaStatus::ResetTimeout);
        CHECK(!amp.Configured());
    }
    // A write failure at any point is reported and never leaves an output on.
    MockBus counting;
    TfaAmp counted;
    counted.Attach(&counting, kTfaAddrTop);
    CHECK(TfaOk(counted.ColdConfigure(TfaProfile::Speaker)));
    int writes = 0;
    for (const Event& e : counting.Log) writes += e.What == Event::Write;
    CHECK(writes > 30);
    for (int n = 0; n < writes; ++n) {
        MockBus bus;
        bus.Chips[0].FailWritesAfter = n;
        TfaAmp amp;
        amp.Attach(&bus, kTfaAddrTop);
        CHECK(amp.ColdConfigure(TfaProfile::Speaker) == TfaStatus::BusError);
        CHECK(!amp.Configured());
        CHECK(amp.PowerUpClocks() == TfaStatus::NotConfigured);
        CHECK((bus.Chips[0].Regs[0] & 8) == 0);
    }
    { // One chip without lock stops the other one too.
        MockBus bus;
        bus.Bclk = true;
        bus.Chips[1].ClockOnDelay = 1000;
        TfaPair pair;
        pair.Attach(&bus);
        CHECK(TfaOk(pair.ColdStart(TfaProfile::Speaker)));
        CHECK(pair.PowerUp() == TfaStatus::ClockTimeout);
        CHECK(!pair.Running() && !pair.Top().Running());
        CHECK((bus.Chips[0].Regs[0] & 9) == 1 && (bus.Chips[1].Regs[0] & 9) == 1);
    }
}

static void TestDiagnostics()
{
    MockBus bus;
    bus.Bclk = true;
    TfaPair pair;
    pair.Attach(&bus);
    CHECK(TfaOk(pair.ColdStart(TfaProfile::Speaker)));
    CHECK(TfaOk(pair.PowerUp()));
    MockChip& chip = bus.Chips[0];
    chip.Regs[0x10] = 0x0017;
    chip.Regs[0x11] = 0xE040;                   // AREFS, AMPS, SWS, PLLS
    chip.Regs[0x13] = 0x0100;                   // OVP ok
    chip.Regs[0x14] = 9u << 3;
    chip.Regs[0x15] = 0x0123;
    chip.Regs[0x16] = 0x01FB;                   // -5 C
    chip.Regs[0x17] = 1023;
    TfaDiagnostics d;
    CHECK(TfaOk(pair.Top().ReadDiagnostics(&d)));
    CHECK(d.Address == 0x34 && d.ClocksStable && d.PllLocked && d.AmpEngaged && d.RefsEnabled);
    CHECK(d.ManagerState == 9 && d.Faults == 0 && d.TemperatureC == -5);
    CHECK(d.VddpMillivolts == 13000 && d.BatteryRaw == 0x123);
    CHECK(d.Registers[0] == 0x10 && d.Values[0] == 0x0057);

    chip.Regs[0x10] = 0x0528 | 0x0001;          // All faults that register 0x10 reports
    chip.Regs[0x11] = 0x1000;
    chip.Regs[0x13] = 0x0000;
    CHECK(TfaOk(pair.Top().ReadDiagnostics(&d)));
    CHECK(d.Faults == 0x1FF);
    chip.Regs[0x11] = 0;
    chip.Regs[0x13] = 0x0100;
    CHECK(TfaOk(pair.Top().ReadDiagnostics(&d))); // Sticky bits are remembered
    CHECK(d.Faults == 0x1FF);
    CHECK(TfaOk(pair.PowerDown()));
    CHECK(TfaOk(pair.PowerUp()));
    chip.Regs[0x10] = 0x0017;
    CHECK(TfaOk(pair.Top().ReadDiagnostics(&d)));
    CHECK(d.Faults == 0);
}

// -------------------------------------------------- comparison with the container

struct Container {
    std::vector<uint8_t> Data;
    uint32_t U32(size_t o) const { return Data[o] | (Data[o + 1] << 8) | (Data[o + 2] << 16) | (uint32_t(Data[o + 3]) << 24); }
    uint32_t U16(size_t o) const { return Data[o] | (Data[o + 1] << 8); }
    size_t Offset(size_t o) const { return U32(o) & 0xFFFFFF; }
    std::string Name(size_t o) const { return reinterpret_cast<const char*>(&Data[Offset(o)]); }

    void Apply(size_t item, uint16_t* regs) const
    {
        const uint32_t value = U16(Offset(item)), field = U16(Offset(item) + 2);
        const uint32_t reg = field >> 8, shift = (field >> 4) & 15, width = (field & 15) + 1;
        const uint32_t mask = ((1u << width) - 1) << shift;
        regs[reg] = static_cast<uint16_t>((regs[reg] & ~mask) | ((value << shift) & mask));
    }
    // Replays device settings plus the entry part of `profile`.
    int Replay(uint8_t addr, const char* profile, uint16_t* regs) const
    {
        int fields = 0;
        for (size_t dev = 0; dev < U16(0x28); ++dev) {
            const size_t base = Offset(0x2E + 4 * dev);
            if (Data[base + 2] != addr) continue;
            const size_t count = Data[base];
            for (size_t i = 0; i < count; ++i)
                if (Data[base + 12 + 4 * i + 3] == 16) Apply(base + 12 + 4 * i, regs), ++fields;
            for (size_t i = 0; i < count; ++i) {
                const size_t item = base + 12 + 4 * i;
                if (Data[item + 3] != 1) continue;
                const size_t p = Offset(item);
                if (Name(p + 4) != profile) continue;
                for (size_t k = 1; k < Data[p]; ++k) {
                    const size_t entry = p + 4 + 4 * k;
                    if (Data[entry + 3] == 17) return fields;
                    if (Data[entry + 3] == 16) Apply(entry, regs), ++fields;
                }
            }
        }
        return -1;
    }
};

static bool TestAgainstContainer(const char* path)
{
    std::FILE* file = nullptr;
    if (fopen_s(&file, path, "rb") != 0 || !file) return false;
    Container cnt;
    uint8_t chunk[4096];
    for (size_t n; (n = std::fread(chunk, 1, sizeof(chunk), file)) != 0;)
        cnt.Data.insert(cnt.Data.end(), chunk, chunk + n);
    std::fclose(file);
    CHECK(cnt.Data.size() == 3745 && cnt.U32(6) == 3745 && std::memcmp(&cnt.Data[0x20], "9873N1B", 7) == 0);

    const struct { TfaProfile Id; const char* Name; int Fields; } profiles[] = {
        {TfaProfile::Speaker, "speaker", 25 + 7},
        {TfaProfile::Receiver, "receiver", 25 + 10},
        {TfaProfile::Powerdown, "Powerdown_All.standby", 25 + 2},
    };
    // Different POR patterns expose any field the module sets but the container does not.
    static const uint16_t patterns[] = {0x0000, 0xFFFF, 0xA5C3, 0x5A3C};
    for (uint16_t por : patterns) {
        for (uint8_t addr : {uint8_t(0x34), uint8_t(0x35)}) {
            for (const auto& profile : profiles) {
                MockBus bus(por);
                TfaAmp amp;
                amp.Attach(&bus, addr);
                CHECK(TfaOk(amp.ColdConfigure(profile.Id)));

                MockBus reference(por);
                uint16_t* regs = reference.Chip(addr).Regs;
                const struct { uint8_t Reg; uint16_t Value; } fixed[] = {
                    {0x0F, 0x5A6B}, {0xA0, 0x1234 ^ 0x5A}, {0xA1, 0x5A}, {0x02, 0x0628}, {0x61, 0x0183},
                    {0x63, 0x005A}, {0x6F, 0x0082}, {0x70, 0xA3EB}, {0x73, 0x0187}, {0x83, 0x071C},
                    {0x85, 0x0380}, {0xD5, 0x004D},
                };
                for (const auto& f : fixed) regs[f.Reg] = f.Value;
                regs[0x04] &= static_cast<uint16_t>(~0x0100u);
                CHECK(cnt.Replay(addr, profile.Name, regs) == profile.Fields);
                // The module adds only this: stay powered down with the output off.
                regs[0x00] = static_cast<uint16_t>((regs[0x00] & ~0x8u) | 0x1u);
                for (unsigned r = 0; r < 256; ++r) CHECK_REG(bus.Chip(addr), r, regs[r]);
            }
        }
    }
    return true;
}

// ------------------------------------------------------------------------ TLMM

struct MockMmio {
    std::map<uint32_t, uint32_t> Regs;
    std::vector<std::pair<uint32_t, uint32_t>> Writes;
    uint32_t Default = 0;
    uint32_t Read32(uint32_t offset)
    {
        const auto it = Regs.find(offset);
        return it == Regs.end() ? Default : it->second;
    }
    void Write32(uint32_t offset, uint32_t value)
    {
        Writes.push_back({offset, value});
        Regs[offset] = value;
    }
};

static void TestTlmm()
{
    CHECK(kTlmmPhysBase + TlmmCtlOffset(8) == 0x0F108000);
    CHECK(kTlmmPhysBase + TlmmCtlOffset(96) == 0x0F160000);
    CHECK(kTlmmPhysBase + TlmmCtlOffset(97) == 0x0F161000);
    CHECK(kTlmmPhysBase + TlmmCtlOffset(100) == 0x0F164000);
    CHECK(kTlmmPhysBase + TlmmIoOffset(101) == 0x0F165004);

    MockMmio mmio;
    for (uint32_t pin = 96; pin <= 102; ++pin) {
        mmio.Regs[TlmmCtlOffset(pin)] = 0x1C01 + ((pin & 7) << 6); // Unmanaged bits set
        mmio.Regs[TlmmIoOffset(pin)] = pin & 1;
    }
    const auto original = mmio.Regs;
    TlmmAudioPins<MockMmio> pins(mmio);
    pins.Restore(); // No record yet
    CHECK(mmio.Writes.empty());

    CHECK(pins.EnableMi2s());
    for (uint32_t pin = 97; pin <= 100; ++pin) {
        CHECK(mmio.Regs[TlmmCtlOffset(pin)] == (0x1C00u | 0x2C4u));
        CHECK((mmio.Regs[TlmmIoOffset(pin)] & 2) == 2);
    }
    CHECK(pins.Mi2sEnabled());

    mmio.Writes.clear();
    CHECK(pins.SetReset(true));
    CHECK(mmio.Writes.size() == 2);
    CHECK(mmio.Writes[0].first == 0x65004 && (mmio.Writes[0].second & 2) == 2); // Level before output enable
    CHECK(mmio.Writes[1].first == 0x65000);
    // GPIO function and output enable; pull and drive as before.
    CHECK(mmio.Writes[1].second == ((original.at(0x65000) & ~0x3Cu) | 0x200u));
    CHECK(pins.SetReset(false));
    CHECK((mmio.Regs[0x65004] & 2) == 0 && (mmio.Regs[0x65000] & 0x23C) == 0x200);

    CHECK(pins.SleepMi2s());
    for (uint32_t pin = 97; pin <= 100; ++pin) CHECK((mmio.Regs[TlmmCtlOffset(pin)] & 0x3FF) == 0x001);
    CHECK(!pins.Mi2sEnabled());
    CHECK(pins.EnableMi2s()); // The first record must survive

    mmio.Writes.clear();
    pins.Restore();
    CHECK(mmio.Regs == original);
    CHECK(mmio.Writes.size() == 10 && mmio.Writes[0].first == TlmmCtlOffset(97)); // Input again: stop driving first
    for (const auto& w : mmio.Writes) CHECK(w.first >= 0x61000 && w.first <= 0x65004);

    MockMmio driven; // A pin that was an output gets its level back first
    driven.Regs[TlmmCtlOffset(101)] = 0x200;
    driven.Regs[TlmmIoOffset(101)] = 2;
    TlmmAudioPins<MockMmio> drivenPins(driven);
    CHECK(drivenPins.SetReset(false));
    driven.Writes.clear();
    drivenPins.Restore();
    CHECK(driven.Writes[8].first == 0x65004 && driven.Writes[8].second == 2 && driven.Writes[9].first == 0x65000);

    MockMmio blocked;
    blocked.Default = 0xFFFFFFFF;
    TlmmAudioPins<MockMmio> blockedPins(blocked);
    CHECK(!blockedPins.EnableMi2s() && !blockedPins.SetReset(true) && !blockedPins.SleepMi2s());
    CHECK(blocked.Writes.empty());
}

int main(int argc, char** argv)
{
    const struct { const char* Name; void (*Run)(); } tests[] = {
        {"bitfields, wire format, write guard", TestBitfieldsAndWire},
        {"speaker profile, clock lock, mute, stop order", TestSpeaker},
        {"receiver, Powerdown_All, profile change", TestReceiverAndPowerdown},
        {"AMPE already set at power-up", TestAmpeLeftSet},
        {"gain code", TestGain},
        {"chip ID, bus and clock failures", TestFailures},
        {"diagnostics", TestDiagnostics},
        {"TLMM offsets, CTL values, save/restore", TestTlmm},
    };
    for (const auto& test : tests) {
        const int before = g_checks;
        test.Run();
        std::printf("ok   %-48s %6d checks\n", test.Name, g_checks - before);
    }
    const char* name = "register state equals tfa98xx.cnt replay";
    if (argc < 2) {
        std::printf("skip %-48s no container path given\n", name);
    } else {
        const int before = g_checks;
        if (!TestAgainstContainer(argv[1])) {
            std::printf("FAIL cannot open %s\n", argv[1]);
            return 1;
        }
        std::printf("ok   %-48s %6d checks\n", name, g_checks - before);
    }
    std::printf("PASS %d checks\n", g_checks);
    return 0;
}
