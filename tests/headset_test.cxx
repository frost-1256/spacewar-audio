// SPDX-License-Identifier: MIT
//
// Comprehensive x64 ASan host unit tests for Tier 1 USB-C Analog Audio Headset support:
//   1. FSA4480 (epi_fsa4480.hxx): probe, mandatory break-before-make ordering & >= 1 ms delay,
//      exact USB / CTIA / OMTP sequences, 0x06/0x07 verify, SwapMicGnd (cur_05 ^ 0x07),
//      automatic USB restore on error/verify mismatch, SoftReset, DumpRegs, EpiI2c bus 0 adapter.
//   2. Bolero RX Macro + LPI RX pins + SWR RX Master (epi_lpass_rx.hxx):
//      LPI GPIO3/4/5 active/sleep, TX slew [7:0] preservation in 0x0355A000, RX clocks,
//      SWR RX enumeration of wcd938x-rx-slave (0x0D_01170224) with pm8350b-swr-haptics
//      (0x01_F0170220) present and port 6 strictly untouched, interpolators, reverse teardown.
//   3. WCD9385 HPHL/HPHR + Headset Mic AMIC2 + MBHC (epi_wcd938x.hxx):
//      5 stock HPH init regs, Class-H 0x3008, CNP 0x30CC, RDACs, analog gain 0x30D3/0x30D6,
//      PA enable 0x3009 + 20 ms ramp, strict reverse teardown; AMIC2 (INP2, BIAS2 2.70 V = 0x22);
//      MBHC 3-pole vs 4-pole CTIA vs 4-pole OMTP classification driving FSA4480 MIC/GND swap.
//   4. UCSI Audio Accessory parser (epi_usbc_audio.hxx): PartnerType == 6 + Connected checks.
//   5. 3-Session AprHub coexistence + Q6APR headset packets (0xB030, 0xB039, 0x30E/0x30F).
//
// Build & run with: src\probe\build_host_tests.cmd headset_test (x64 ASan).
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <winioctl.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>
#include <string>

#include "../src/epi_fsa4480.hxx"
#include "../src/epi_lpass_rx.hxx"
#include "../src/epi_wcd938x.hxx"
#include "../src/epi_usbc_audio.hxx"
#include "../src/epi_q6apr.hxx"

using namespace epi::audio;

static uint64_t g_checks = 0;
static uint64_t g_failures = 0;
#define CHECK(c) do { g_checks++; if (!(c)) { g_failures++; std::printf("  FAILED line %d: %s\n", __LINE__, #c); } } while (0)

// =======================================================================================
// 1. FSA4480 Mock & Tests
// =======================================================================================
struct MockDelay {
    uint32_t TotalSleepMs = 0;
    uint32_t TotalStallUs = 0;
    std::vector<uint32_t> Sleeps;
    void SleepMs(uint32_t ms) { TotalSleepMs += ms; Sleeps.push_back(ms); }
    void StallUs(uint32_t us) { TotalStallUs += us; }
};

struct FsaEvent {
    enum Kind { Write, Read, Sleep } Type;
    uint8_t Reg;
    uint8_t Val;
    uint32_t Ms;
};

struct FakeFsaBus {
    uint8_t Regs[32] = {};
    std::vector<FsaEvent> Log;
    bool FailWrite = false;
    bool FailRead = false;
    int FailOnWriteNum = 0;
    int WriteCount = 0;
    bool CorruptStatus0 = false;
    bool CorruptStatus1 = false;

    FakeFsaBus() { Reset(); }

    void Reset()
    {
        std::memset(Regs, 0, sizeof(Regs));
        Regs[fsareg::kDeviceId] = kFsa4480ExpectedId;
        Regs[fsareg::kSwitchSettings] = fsaval::kEnableUsb;
        Regs[fsareg::kSwitchControl] = fsaval::kControlUsb;
        Regs[fsareg::kSwitchStatus0] = fsaval::kStatus0Usb;
        Regs[fsareg::kSwitchStatus1] = fsaval::kStatus1Usb;
        Regs[fsareg::kFunctionEnable] = fsaval::kFuncManual;
        Regs[fsareg::kCurrentSource] = fsaval::kCurrentDefault;
        Log.clear();
        FailWrite = FailRead = CorruptStatus0 = CorruptStatus1 = false;
        FailOnWriteNum = WriteCount = 0;
    }

    void UpdateStatusRegs()
    {
        const uint8_t en = Regs[fsareg::kSwitchSettings];
        const uint8_t sel = Regs[fsareg::kSwitchControl];
        if ((en & 0x80) == 0 || (en & 0x7F) == 0) {
            Regs[fsareg::kSwitchStatus0] = 0x00;
            Regs[fsareg::kSwitchStatus1] = 0x00;
        } else if (en == fsaval::kEnableUsb && sel == fsaval::kControlUsb) {
            Regs[fsareg::kSwitchStatus0] = fsaval::kStatus0Usb;
            Regs[fsareg::kSwitchStatus1] = fsaval::kStatus1Usb;
        } else if (en == fsaval::kEnableAudio && sel == fsaval::kControlCtia) {
            Regs[fsareg::kSwitchStatus0] = fsaval::kStatus0Ctia;
            Regs[fsareg::kSwitchStatus1] = fsaval::kStatus1Ctia;
        } else if (en == fsaval::kEnableAudio && sel == fsaval::kControlOmtp) {
            Regs[fsareg::kSwitchStatus0] = fsaval::kStatus0Omtp;
            Regs[fsareg::kSwitchStatus1] = fsaval::kStatus1Omtp;
        } else {
            Regs[fsareg::kSwitchStatus0] = 0xFF;
            Regs[fsareg::kSwitchStatus1] = 0xFF;
        }
        if (CorruptStatus0) Regs[fsareg::kSwitchStatus0] ^= 0x01;
        if (CorruptStatus1) Regs[fsareg::kSwitchStatus1] ^= 0x01;
    }

    bool ReadReg8(uint8_t addr, uint8_t reg, uint8_t* value)
    {
        CHECK(addr == kFsa4480Addr);
        if (FailRead || reg >= 32) return false;
        *value = Regs[reg];
        Log.push_back({FsaEvent::Read, reg, *value, 0});
        return true;
    }

    bool WriteReg8(uint8_t addr, uint8_t reg, uint8_t value)
    {
        CHECK(addr == kFsa4480Addr);
        WriteCount++;
        if (FailWrite || (FailOnWriteNum && WriteCount == FailOnWriteNum) || reg >= 32) return false;
        Log.push_back({FsaEvent::Write, reg, value, 0});
        if (reg == fsareg::kReset && (value & fsaval::kSoftReset)) {
            Regs[fsareg::kSwitchSettings] = fsaval::kEnableUsb;
            Regs[fsareg::kSwitchControl] = fsaval::kControlUsb;
            UpdateStatusRegs();
            return true;
        }
        // Assert break-before-make: 0x05 must NEVER be written while switches are closed!
        if (reg == fsareg::kSwitchControl) {
            CHECK(Regs[fsareg::kSwitchSettings] == fsaval::kOpenAll);
        }
        Regs[reg] = value;
        if (reg == fsareg::kSwitchSettings || reg == fsareg::kSwitchControl) UpdateStatusRegs();
        return true;
    }
};

struct LoggingDelay {
    FakeFsaBus* Bus = nullptr;
    uint32_t TotalMs = 0;
    void SleepMs(uint32_t ms)
    {
        TotalMs += ms;
        if (Bus) Bus->Log.push_back({FsaEvent::Sleep, 0, 0, ms});
    }
    void StallUs(uint32_t) {}
};

// Verify that the log slice starting at `from` executed exact break-before-make:
//   Write 0x04=0x80 -> Sleep >= 1 ms -> Write 0x05=sel -> Write 0x04=en -> Read 0x06 -> Read 0x07
static void VerifyBbmSequence(const std::vector<FsaEvent>& log, size_t from, uint8_t sel, uint8_t en, uint8_t st0, uint8_t st1)
{
    CHECK(log.size() >= from + 6);
    if (log.size() < from + 6) return;
    CHECK(log[from + 0].Type == FsaEvent::Write && log[from + 0].Reg == 0x04 && log[from + 0].Val == 0x80);
    CHECK(log[from + 1].Type == FsaEvent::Sleep && log[from + 1].Ms >= 1);
    CHECK(log[from + 2].Type == FsaEvent::Write && log[from + 2].Reg == 0x05 && log[from + 2].Val == sel);
    CHECK(log[from + 3].Type == FsaEvent::Write && log[from + 3].Reg == 0x04 && log[from + 3].Val == en);
    CHECK(log[from + 4].Type == FsaEvent::Read  && log[from + 4].Reg == 0x06 && log[from + 4].Val == st0);
    CHECK(log[from + 5].Type == FsaEvent::Read  && log[from + 5].Reg == 0x07 && log[from + 5].Val == st1);
}

static void TestFsa4480()
{
    std::printf("FSA4480 break-before-make, modes, swap, error-restore\n");
    FakeFsaBus bus;
    LoggingDelay delay{&bus, 0};
    Fsa4480<FakeFsaBus, LoggingDelay> fsa(bus, delay);

    // Probe
    uint8_t id = 0;
    CHECK(fsa.Probe(&id) == FsaStatus::Ok && id == 0xF1);
    bus.Regs[0] = 0x09;
    CHECK(fsa.Probe(&id) == FsaStatus::WrongChip && id == 0x09);
    bus.Regs[0] = 0xF1;
    bus.FailRead = true;
    CHECK(fsa.Probe(&id) == FsaStatus::BusError);
    bus.FailRead = false;

    // DumpRegs 0x00..0x1F
    uint8_t dump[32] = {};
    CHECK(fsa.DumpRegs(dump) == FsaStatus::Ok);
    CHECK(dump[0] == 0xF1 && dump[4] == 0x98 && dump[5] == 0x18 && dump[6] == 0x14 && dump[7] == 0x00 && dump[0x12] == 0x08 && dump[0x1F] == 0x07);

    // USB -> CTIA
    bus.Log.clear();
    CHECK(fsa.SetMode(FsaMode::AudioCtia) == FsaStatus::Ok && fsa.Mode() == FsaMode::AudioCtia && fsa.CurrentControl() == 0x00);
    VerifyBbmSequence(bus.Log, 0, 0x00, 0x9F, 0x29, 0x0A);

    // SwapMicGnd: CTIA (0x00) -> OMTP (0x07)
    bus.Log.clear();
    CHECK(fsa.SwapMicGnd() == FsaStatus::Ok && fsa.Mode() == FsaMode::AudioOmtp && fsa.CurrentControl() == 0x07);
    CHECK(bus.Log[0].Type == FsaEvent::Read && bus.Log[0].Reg == 0x05 && bus.Log[0].Val == 0x00);
    VerifyBbmSequence(bus.Log, 1, 0x07, 0x9F, 0x2A, 0x11);

    // SwapMicGnd: OMTP (0x07) -> CTIA (0x00)
    bus.Log.clear();
    CHECK(fsa.SwapMicGnd() == FsaStatus::Ok && fsa.Mode() == FsaMode::AudioCtia && fsa.CurrentControl() == 0x00);
    CHECK(bus.Log[0].Type == FsaEvent::Read && bus.Log[0].Reg == 0x05 && bus.Log[0].Val == 0x07);
    VerifyBbmSequence(bus.Log, 1, 0x00, 0x9F, 0x29, 0x0A);

    // CTIA -> USB restore
    bus.Log.clear();
    CHECK(fsa.RestoreUsb() == FsaStatus::Ok && fsa.Mode() == FsaMode::Usb && fsa.CurrentControl() == 0x18);
    VerifyBbmSequence(bus.Log, 0, 0x18, 0x98, 0x14, 0x00);

    // Direct OMTP switch
    bus.Log.clear();
    CHECK(fsa.SetMode(FsaMode::AudioOmtp) == FsaStatus::Ok && fsa.Mode() == FsaMode::AudioOmtp);
    VerifyBbmSequence(bus.Log, 0, 0x07, 0x9F, 0x2A, 0x11);

    // Verify mismatch while switching to audio -> guaranteed USB restore!
    bus.Reset();
    bus.CorruptStatus0 = true;
    CHECK(fsa.SetMode(FsaMode::AudioCtia) == FsaStatus::VerifyFailed);
    // Even if status0 is corrupted, RestoreUsb wrote 0x05=0x18, 0x04=0x98!
    CHECK(bus.Regs[0x05] == 0x18 && bus.Regs[0x04] == 0x98);

    // Write failure mid-switch -> guaranteed USB restore!
    bus.Reset();
    bus.FailOnWriteNum = 3; // fails on 0x04 = 0x9F
    CHECK(fsa.SetMode(FsaMode::AudioCtia) == FsaStatus::BusError);
    CHECK(bus.Regs[0x05] == 0x18 && bus.Regs[0x04] == 0x98 && bus.Regs[0x06] == 0x14 && bus.Regs[0x07] == 0x00 && fsa.Mode() == FsaMode::Usb);

    // SwapMicGnd while in USB mode -> invalid mode + stays USB
    CHECK(fsa.SwapMicGnd() == FsaStatus::InvalidMode && fsa.Mode() == FsaMode::Usb);

    // SoftReset
    CHECK(fsa.SetMode(FsaMode::AudioOmtp) == FsaStatus::Ok);
    CHECK(fsa.SoftReset() == FsaStatus::Ok && fsa.Mode() == FsaMode::Usb && bus.Regs[0x04] == 0x98 && bus.Regs[0x05] == 0x18);

    // EpiI2cFsaBus transport check (bus_id = 0, addr7 = 0x42, 400 kHz)
    struct FakeI2cTarget {
        bool Connected = false;
        uint32_t LastBusId = 99, LastAddr = 0, LastSpeed = 0;
        epi::OpenResult Open() { Connected = true; return epi::OpenResult::Connected; }
        void Close() { Connected = false; }
        bool Send(EPII2C_TRANSFER& x, uint64_t)
        {
            LastBusId = x.bus_id;
            LastAddr = x.addr7;
            LastSpeed = x.speed_khz;
            x.result_code = EPII2C_OK;
            if (x.read_len == 1 && x.write_buf[0] == 0x00) x.read_buf[0] = 0xF1;
            return true;
        }
    };
    EpiI2cFsaBus<FakeI2cTarget> i2cBus;
    CHECK(i2cBus.Open(0) && i2cBus.Connected());
    uint8_t got = 0;
    CHECK(i2cBus.ReadReg8(0x42, 0x00, &got) && got == 0xF1);
    CHECK(i2cBus.client.target.LastBusId == 0 && i2cBus.client.target.LastAddr == 0x42 && i2cBus.client.target.LastSpeed == 400);
    CHECK(!i2cBus.ReadReg8(0x34, 0x00, &got));   // rejects non-FSA4480 addresses
    i2cBus.Close();
}

// =======================================================================================
// 2. Bolero RX Macro + SWR RX Master (with Haptics Coexistence) Tests
// =======================================================================================
struct FakeRxMmio {
    std::map<uint32_t, uint32_t> Initial;
    std::map<uint32_t, uint32_t> Regs;
    std::map<uint32_t, uint32_t> SwrRx;
    std::map<uint32_t, uint32_t> RxSlaveRegs;
    bool GateOpen = true;
    uint32_t ActiveBank = 0;
    uint32_t HapticsDevice = 1;         // pm8350b-swr-haptics at device 1
    uint32_t WcdRxDevice = 2;           // wcd938x-rx-slave at device 2
    bool HapticsTouched = false;
    bool Port6Touched = false;
    uint32_t Reads = 0, Writes = 0;

    FakeRxMmio()
    {
        Initial[kLpassVaBase + 0x000] = 0;
        Initial[kLpassVaBase + 0x004] = 0;
        Initial[kLpassVaBase + 0x080] = 0;
        Initial[kLpassVaBase + 0x0C0] = 0x01;
        Initial[kLpassVaBase + 0x0C4] = 0x0F;
        // LPI GPIO3/4/5 initially in sleep (0x005), TX slew [7:0] = 0x55 MUST stay preserved!
        Initial[LpiCtl(3)] = kLpiSwrRxSleepCtl;
        Initial[LpiCtl(4)] = kLpiSwrRxSleepCtl;
        Initial[LpiCtl(5)] = kLpiSwrRxSleepCtl;
        Initial[kLpassSlew] = 0x00010055u;
        Initial[kLpassSwrRxGate] = 0x2;
        for (uint32_t off : {rxreg::kTopCfg0, rxreg::kRx0Mux, rxreg::kRx1Mux, rxreg::kInt0Mix1Inp0, rxreg::kInt1Mix1Inp0,
                             rxreg::kMclkControl, rxreg::kFsCntControl, rxreg::kSwrControl,
                             rxreg::kRx0PathCtl, rxreg::kRx0PathCfg0, rxreg::kRx0VolCtl, rxreg::kRx0DsmDemCtl,
                             rxreg::kRx1PathCtl, rxreg::kRx1PathCfg0, rxreg::kRx1VolCtl, rxreg::kRx1DsmDemCtl,
                             rxreg::kClshCrc, rxreg::kComp0Ctl0, rxreg::kComp1Ctl0}) {
            Initial[kLpassRxBase + off] = 0;
        }
        Regs = Initial;
    }

    bool Ok() const { return GateOpen; }

    uint32_t Read32(uint32_t addr)
    {
        if (!GateOpen) return 0xFFFFFFFFu;
        Reads++;
        if (addr >= kLpassSwrRxBase && addr < kLpassSwrRxBase + 0x2000) {
            const uint32_t off = addr - kLpassSwrRxBase;
            if (off == 0x000) return kSwrVersion16;
            if (off == 0x100) return (8u << 10) | (8u << 15) | 3u;
            if (off == 0x014) return (SwrRx[0x004] & 1) ? 1u : 0u;
            if (off == 0x104C) return ActiveBank;
            if (off == 0x328) return 0; // CPU1 FIFO status: write empty, read 0
            if (off == 0x200) return SwrRx[0x200];
            if (off == 0x1090) {
                return (1u << (2 * HapticsDevice)) | (1u << (2 * WcdRxDevice));
            }
            if (off >= 0x538 && off < 0x568) {
                const uint32_t dev = (off - 0x530) / 8;
                if (dev == HapticsDevice) return (off & 4) ? kHapticsSwrIdHigh : kHapticsSwrIdLow;
                if (dev == WcdRxDevice)   return (off & 4) ? kWcdRxIdHigh : kWcdRxIdLow;
                return 0;
            }
            return SwrRx[off];
        }
        CHECK(Regs.count(addr) == 1);
        return Regs[addr];
    }

    void Write32(uint32_t addr, uint32_t value)
    {
        if (!GateOpen) return;
        Writes++;
        if (addr >= kLpassSwrRxBase && addr < kLpassSwrRxBase + 0x2000) {
            const uint32_t off = addr - kLpassSwrRxBase;
            // Catch any access to haptics port 6 master registers (0x1600..0x16FF)!
            if (off >= 0x1600 && off < 0x1700) Port6Touched = true;
            if (off == 0x31C) {
                const uint32_t dev = (value >> 20) & 0xF;
                const uint32_t id = (value >> 16) & 0xF;
                const uint32_t reg = value & 0xFFFF;
                const uint32_t data = value >> 24;
                if (dev == HapticsDevice) HapticsTouched = true;
                if (dev == kSwrBroadcast && (reg == 0x60 || reg == 0x70) && id == 0xF) {
                    ActiveBank = (reg >> 4) & 1;
                } else if (dev == WcdRxDevice) {
                    if (reg >= 0x600 && reg < 0x700) Port6Touched = true;
                    RxSlaveRegs[reg] = data;
                }
                return;
            }
            if (off == 0x208) { SwrRx[0x200] &= ~value; return; }
            SwrRx[off] = value;
            return;
        }
        CHECK(Regs.count(addr) == 1);
        Regs[addr] = value;
    }
};

static void TestLpassRxAndSwrRx()
{
    std::printf("Bolero RX macro, LPI RX pins (TX slew preserved), SWR RX (haptics port 6 untouched)\n");
    FakeRxMmio mmio;
    MockDelay delay;
    LpassRx<FakeRxMmio, MockDelay> rx(mmio, delay);
    SwrMaster<FakeRxMmio, MockDelay> swrRx(mmio, delay, kLpassSwrRxBase, kSwrFifoCpu1);
    Wcd938xRxSlave<SwrMaster<FakeRxMmio, MockDelay>> rxSlave(swrRx);

    // Version check
    LpassRxVersion ver = {};
    CHECK(rx.CheckVersion(&ver) == LpassStatus::Ok && ver.Id0 == 0x01 && ver.Id1 == 0x0F);

    // LPI pins + slew (TX bits [7:0] == 0x55 must be preserved!)
    CHECK(rx.EnablePins() == LpassStatus::Ok);
    CHECK(mmio.Regs[LpiCtl(3)] == 0x004 && mmio.Regs[LpiCtl(4)] == 0x006 && mmio.Regs[LpiCtl(5)] == 0x006);
    CHECK((mmio.Regs[kLpassSlew] & 0xFF) == 0x55);
    CHECK((mmio.Regs[kLpassSlew] & kLpiSwrRxSlewMask) == kLpiSwrRxSlew);

    // Clocks + HCTL gate + SWR RX start
    CHECK(rx.EnableClocks() == LpassStatus::Ok);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kMclkControl] & 3) == 3);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kFsCntControl] & 3) == 1);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kSwrControl] & 3) == 1);
    CHECK(rx.DisableSwrGate() == LpassStatus::Ok && (mmio.Regs[kLpassSwrRxGate] & 2) == 0);
    CHECK(swrRx.Start() == LpassStatus::Ok);

    // Enumerate wcd938x-rx-slave (0x0D_01170224) at device 2 while haptics is at device 1!
    CHECK(rxSlave.Attach() == LpassStatus::Ok && rxSlave.Device() == 2);
    CHECK(!mmio.HapticsTouched && !mmio.Port6Touched);

    // Interpolators + RX SWR ports (Port 1 HPHL+HPHR + Port 2 CLSH, Port 6 never touched!)
    CHECK(rx.EnableInterpolators(false) == LpassStatus::Ok);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kRx0PathCtl] & 0x3F) == 0x34); // 48kHz + muted + clk
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kRx1PathCtl] & 0x3F) == 0x34);
    CHECK(rxSlave.EnablePorts(false) == LpassStatus::Ok);
    CHECK(!mmio.HapticsTouched && !mmio.Port6Touched);
    // Verify active bank has Port 1 mask=0x03 and Port 2 mask=0x01
    const uint32_t b = mmio.ActiveBank;
    CHECK((mmio.SwrRx[0x1124 + 0x40 * b] >> 24) == 0x03);
    CHECK((mmio.SwrRx[0x1224 + 0x40 * b] >> 24) == 0x01);
    CHECK(mmio.RxSlaveRegs[0x120 + 0x10 * b] == 0x03);
    CHECK(mmio.RxSlaveRegs[0x220 + 0x10 * b] == 0x01);

    // Unmute & Mute
    CHECK(rx.Unmute() == LpassStatus::Ok);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kRx0PathCtl] & 0x10) == 0);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kRx1PathCtl] & 0x10) == 0);
    CHECK(rx.Mute() == LpassStatus::Ok);
    CHECK((mmio.Regs[kLpassRxBase + rxreg::kRx0PathCtl] & 0x10) == 0x10);

    // Strict reverse teardown restores EVERY register including LPI GPIO3/4/5 sleep & TX slew 0x55!
    CHECK(rxSlave.DisablePorts() == LpassStatus::Ok);
    swrRx.Stop();
    CHECK(rx.Teardown() == LpassStatus::Ok);
    CHECK(!mmio.HapticsTouched && !mmio.Port6Touched);
    for (const auto& kv : mmio.Initial) {
        CHECK(mmio.Regs[kv.first] == kv.second);
    }
    CHECK((mmio.Regs[kLpassSlew] & 0xFF) == 0x55);

    // InUse check when RX macro already active
    mmio.Regs[kLpassRxBase + rxreg::kMclkControl] = 1;
    CHECK(rx.EnableClocks() == LpassStatus::InUse);
    mmio.Regs[kLpassRxBase + rxreg::kMclkControl] = 0;

    // Blocked MMIO check
    mmio.GateOpen = false;
    CHECK(rx.CheckVersion(&ver) == LpassStatus::Blocked);
}

// =======================================================================================
// 3. WCD9385 HPHL/HPHR + AMIC2 Headset Mic + MBHC (3-pole / CTIA / OMTP) Tests
// =======================================================================================
struct FakeTxSwr {
    std::map<uint32_t, uint8_t> Codec;
    std::vector<std::pair<uint32_t, uint8_t>> WriteOrder;
    uint32_t ActiveBankVal = 0;
    uint32_t Dev = 1;
    // Dynamic MBHC RESULT_3 hook based on FSA4480 control register!
    FakeFsaBus* Fsa = nullptr;
    enum class Plug { ThreePole, Ctia4Pole, Omtp4Pole } PlugKind = Plug::Ctia4Pole;

    FakeTxSwr()
    {
        Codec[0x3401] = 0x00; Codec[0x3402] = 0x00; Codec[0x3403] = 0x0D; Codec[0x3404] = 0x01;
        Codec[0x34B0] = 0x0A; // WCD9385
        Codec[0x34CE] = 0x05;
    }

    LpassStatus Enumerate(uint32_t low, uint32_t high, uint32_t* dev)
    {
        CHECK(low == kWcdTxIdLow && high == kWcdTxIdHigh);
        *dev = Dev;
        return LpassStatus::Ok;
    }
    LpassStatus ReadReg(uint32_t dev, uint32_t reg, uint32_t* val)
    {
        CHECK(dev == Dev);
        if (reg == wcdreg::kMbhcResult3 && Fsa) {
            const uint8_t fsa05 = Fsa->Regs[fsareg::kSwitchControl];
            const bool biasOn = (Codec[wcdreg::kMicBias2] & 0x40) != 0;
            if (!biasOn) *val = 0x00;
            else if (PlugKind == Plug::Ctia4Pole) *val = (fsa05 == fsaval::kControlCtia) ? 0x60u : 0x04u;
            else if (PlugKind == Plug::Omtp4Pole) *val = (fsa05 == fsaval::kControlOmtp) ? 0x68u : 0x03u;
            else *val = 0x02u; // 3-pole: shorted to GND on both polarities
            return LpassStatus::Ok;
        }
        *val = Codec[reg];
        return LpassStatus::Ok;
    }
    LpassStatus WriteReg(uint32_t dev, uint32_t reg, uint32_t val)
    {
        CHECK(dev == Dev);
        Codec[reg] = static_cast<uint8_t>(val);
        WriteOrder.push_back({reg, static_cast<uint8_t>(val)});
        return LpassStatus::Ok;
    }
    uint32_t ActiveBank() const { return ActiveBankVal; }
    void ClearErrors() {}
    LpassStatus SetHostClockDiv2(uint32_t) { return LpassStatus::Ok; }
    LpassStatus SetPorts(uint32_t, uint32_t, const SwrPort*, uint32_t, bool) { return LpassStatus::Ok; }
    LpassStatus SwitchBank(uint32_t bank, uint32_t) { ActiveBankVal = bank; return LpassStatus::Ok; }
    LpassStatus CheckErrors() { return LpassStatus::Ok; }
};

static void TestWcd9385HeadsetAndMbhc()
{
    std::printf("WCD9385 HPHL/HPHR startup/teardown, AMIC2 headset mic, MBHC CTIA/OMTP/3-pole\n");
    FakeFsaBus fsaBus;
    LoggingDelay fsaDelay{&fsaBus, 0};
    Fsa4480<FakeFsaBus, LoggingDelay> fsa(fsaBus, fsaDelay);

    FakeTxSwr swr;
    swr.Fsa = &fsaBus;
    MockDelay codecDelay;
    Wcd938x<FakeTxSwr, MockDelay> codec(swr, codecDelay);

    CHECK(codec.Attach() == LpassStatus::Ok && codec.Device() == 1);
    CHECK(codec.Init() == LpassStatus::Ok);

    // HPHL/HPHR invalid gain rejected
    CHECK(codec.EnableHeadphones(kWcdHphMaxGain + 1) == LpassStatus::InvalidParameter);

    // HPHL/HPHR startup (default gain 16)
    swr.WriteOrder.clear();
    codecDelay.Sleeps.clear();
    CHECK(codec.EnableHeadphones() == LpassStatus::Ok && codec.HeadphonesEnabled());
    // Verify 5 stock HPH init regs written
    CHECK((swr.Codec[0x3132] & 0xF0) == 0x00);
    CHECK((swr.Codec[0x3140] & 0x1F) == 0x15);
    CHECK((swr.Codec[0x3141] & 0x1F) == 0x15);
    CHECK((swr.Codec[0x30DD] & 0xC0) == 0x80);
    CHECK((swr.Codec[0x30E2] & 0xC0) == 0xC0);
    // Verify Class-H (0x3008), CNP ramp (0x30CC), RDAC+gain (0x30D3/0x30D6 = 0x80|16), PA (0x3009 = 0xE0) + 20 ms ramp
    CHECK(swr.Codec[wcdreg::kAnaRxSupplies] != 0);
    CHECK(swr.Codec[wcdreg::kHphCnpWgCtl] != 0);
    CHECK(swr.Codec[wcdreg::kHphLEn] == (0x80 | 16));
    CHECK(swr.Codec[wcdreg::kHphREn] == (0x80 | 16));
    CHECK((swr.Codec[wcdreg::kAnaHph] & 0xE0) == 0xE0);
    CHECK(!codecDelay.Sleeps.empty() && codecDelay.Sleeps.back() == kWcdHphRampMs);

    // Strict reverse teardown: PA off + 20 ms -> RDACs off -> Class-H off
    swr.WriteOrder.clear();
    codecDelay.Sleeps.clear();
    CHECK(codec.DisableHeadphones() == LpassStatus::Ok && !codec.HeadphonesEnabled());
    CHECK(swr.WriteOrder.size() == 4);
    CHECK(swr.WriteOrder[0].first == wcdreg::kAnaHph && (swr.WriteOrder[0].second & 0xE0) == 0);
    CHECK(swr.WriteOrder[1].first == wcdreg::kHphLEn && (swr.WriteOrder[1].second & 0x80) == 0);
    CHECK(swr.WriteOrder[2].first == wcdreg::kHphREn && (swr.WriteOrder[2].second & 0x80) == 0);
    CHECK(swr.WriteOrder[3].first == wcdreg::kAnaRxSupplies && swr.WriteOrder[3].second == 0);
    CHECK(codecDelay.Sleeps.size() == 1 && codecDelay.Sleeps[0] == kWcdHphRampMs);

    // AMIC2 headset mic path (BIAS2 2.70 V = 0x22 | 0x40 = 0x62, ADC2 MUX = INP2 -> 0x3127 bit 7 == 0)
    swr.Codec[0x3127] = 0x80; // start with AMIC3 selected to prove INP2 clears bit 7!
    CHECK(codec.EnableHeadsetMicBias() == LpassStatus::Ok && swr.Codec[wcdreg::kMicBias2] == 0x62);
    CHECK(codec.EnableHeadsetMicConverter(12) == LpassStatus::Ok);
    CHECK((swr.Codec[0x300F] & 0x1F) == 12 && (swr.Codec[0x3127] & 0x90) == 0x00 && (swr.Codec[0x3410] & 0xF0) == 0x50);
    CHECK(codec.EnableHeadsetMicPort() == LpassStatus::Ok);
    CHECK(codec.DisablePorts() == LpassStatus::Ok);
    CHECK(codec.DisableHeadsetMicAnalog() == LpassStatus::Ok && (swr.Codec[wcdreg::kMicBias2] & 0xC0) == 0);

    // MBHC Case 1: 4-pole CTIA
    swr.PlugKind = FakeTxSwr::Plug::Ctia4Pole;
    HeadsetJackType jack = HeadsetJackType::None;
    uint8_t r3 = 0;
    CHECK(codec.ClassifyHeadset(fsa, &jack, &r3) == LpassStatus::Ok);
    CHECK(jack == HeadsetJackType::Headset4PoleCtia && r3 == 0x60 && fsa.Mode() == FsaMode::AudioCtia && fsaBus.Regs[0x05] == 0x00);
    CHECK((swr.Codec[wcdreg::kMicBias2] & 0x40) != 0); // BIAS2 kept on for 4-pole headset mic

    // MBHC Case 2: 4-pole OMTP (shorted on CTIA -> auto FSA4480 swap -> valid on OMTP!)
    fsaBus.Reset();
    swr.PlugKind = FakeTxSwr::Plug::Omtp4Pole;
    CHECK(codec.ClassifyHeadset(fsa, &jack, &r3) == LpassStatus::Ok);
    CHECK(jack == HeadsetJackType::Headset4PoleOmtp && r3 == 0x68 && fsa.Mode() == FsaMode::AudioOmtp && fsaBus.Regs[0x05] == 0x07);
    CHECK(fsaBus.Regs[0x06] == 0x2A && fsaBus.Regs[0x07] == 0x11);

    // MBHC Case 3: 3-pole TRS headphones (shorted on both -> reverts to CTIA, BIAS2 off)
    fsaBus.Reset();
    swr.PlugKind = FakeTxSwr::Plug::ThreePole;
    CHECK(codec.ClassifyHeadset(fsa, &jack, &r3) == LpassStatus::Ok);
    CHECK(jack == HeadsetJackType::Headphones3Pole && fsa.Mode() == FsaMode::AudioCtia && fsaBus.Regs[0x05] == 0x00);
    CHECK((swr.Codec[wcdreg::kMicBias2] & 0xC0) == 0);
}

// =======================================================================================
// 4. UCSI Audio Accessory Parser Tests
// =======================================================================================
static void TestUcsiAudioParser()
{
    std::printf("UCSI Audio Accessory mailbox parser (0x80330FA4)\n");
    uint8_t box[kUcsiMailboxBytes] = {};
    // Version = 0 -> not available
    UsbcAudioState s = ParseUcsiAudioMailbox(box);
    CHECK(!s.Available && !s.AudioAccessory);

    // Version = 0x0100, CONTROL = GET_CONNECTOR_STATUS (0x00010012), Connected=1, PartnerType=6 (Audio)
    box[0] = 0x00; box[1] = 0x01;
    box[kUcsiControlOffset + 0] = kUcsiCmdGetConnectorStatus;
    box[kUcsiControlOffset + 2] = 0x01;
    const uint32_t msgAudio = (1u << 19) | (6u << 29);
    std::memcpy(box + kUcsiMessageInOffset, &msgAudio, 4);
    s = ParseUcsiAudioMailbox(box);
    CHECK(s.Available && s.Connected && s.PartnerType == 6 && s.AudioAccessory);

    // Connected=1, PartnerType=1 (DFP / PC) -> NOT audio accessory
    const uint32_t msgPc = (1u << 19) | (1u << 29) | (1u << 21);
    std::memcpy(box + kUcsiMessageInOffset, &msgPc, 4);
    s = ParseUcsiAudioMailbox(box);
    CHECK(s.Available && s.Connected && s.PartnerType == 1 && !s.AudioAccessory);

    // Connected=0, PartnerType=6 -> unplugged
    const uint32_t msgUnplugged = (6u << 29);
    std::memcpy(box + kUcsiMessageInOffset, &msgUnplugged, 4);
    s = ParseUcsiAudioMailbox(box);
    CHECK(s.Available && !s.Connected && !s.AudioAccessory);

    // Different CONTROL command -> ignored unless parseRawMessage == true
    std::memcpy(box + kUcsiMessageInOffset, &msgAudio, 4);
    box[kUcsiControlOffset + 0] = 0x06; // GET_CAPABILITY
    s = ParseUcsiAudioMailbox(box, false);
    CHECK(s.Available && !s.AudioAccessory);
    s = ParseUcsiAudioMailbox(box, true);
    CHECK(s.Available && s.AudioAccessory);
}

// =======================================================================================
// 5. Q6APR Headset Packets & 3-Session ASM Demux Coexistence Tests
// =======================================================================================
static void TestQ6AprHeadsetAndThreeSessions()
{
    std::printf("Q6APR headset packets (0xB030, 0xB039, 0x30E/0x30F) and 3-session demux\n");
    uint8_t buf[128] = {};

    // RX_CDC_DMA_RX_0 (0xB030) stereo S16_LE mask 0x0003
    const EPI_PCM_FORMAT hphFmt = {48000, 2, 16};
    UINT32 n = EpiAfeBuildCodecDmaConfig(buf, sizeof(buf), EPI_SPACEWAR_HPH_PORT, &hphFmt, EPI_SPACEWAR_HPH_MASK_STEREO);
    CHECK(n == sizeof(EPI_PKT_AFE_CODEC_DMA_CONFIG));
    const auto* dma = reinterpret_cast<const EPI_PKT_AFE_CODEC_DMA_CONFIG*>(buf);
    CHECK(dma->Cmd.PortId == 0xB030 && dma->Data.SampleRate == 48000 && dma->Data.Channels == 2 && dma->Data.ActiveChannelsMask == 0x0003);

    // TX_CDC_DMA_TX_4 (0xB039) mono S16_LE mask 0x0001
    const EPI_PCM_FORMAT hsMicFmt = {48000, 1, 16};
    n = EpiAfeBuildCodecDmaConfig(buf, sizeof(buf), EPI_SPACEWAR_HSMIC_PORT, &hsMicFmt, EPI_SPACEWAR_HSMIC_MASK_MONO);
    CHECK(n == sizeof(EPI_PKT_AFE_CODEC_DMA_CONFIG));
    CHECK(dma->Cmd.PortId == 0xB039 && dma->Data.Channels == 1 && dma->Data.ActiveChannelsMask == 0x0001);

    // Clocks 0x30E / 0x30F at 22,579,200 Hz
    n = EpiAfeBuildClockSet(buf, sizeof(buf), EPI_AFE_CLK_RX_CORE_MCLK, EPI_SPACEWAR_HPH_CLK_HZ);
    CHECK(n == sizeof(EPI_PKT_AFE_CLOCK_SET));
    const auto* clk = reinterpret_cast<const EPI_PKT_AFE_CLOCK_SET*>(buf);
    CHECK(clk->Data.ClkId == 0x30E && clk->Data.FreqHz == 22579200 && clk->Data.Enable == 1);

    n = EpiAfeBuildClockSet(buf, sizeof(buf), EPI_AFE_CLK_RX_CORE_NPL_MCLK, EPI_SPACEWAR_HPH_CLK_HZ);
    CHECK(n == sizeof(EPI_PKT_AFE_CLOCK_SET));
    CHECK(clk->Data.ClkId == 0x30F && clk->Data.FreqHz == 22579200 && clk->Data.Enable == 1);

    // Session 3 playback ASM packets
    n = EpiAsmBuildOpenWrite(buf, sizeof(buf), 3, 1, 16, TRUE);
    CHECK(n == sizeof(EPI_PKT_ASM_OPEN_WRITE_V3));
    const auto* openW = reinterpret_cast<const EPI_PKT_ASM_OPEN_WRITE_V3*>(buf);
    CHECK(openW->Hdr.DstPort == 0x0301 && openW->BitsPerSample == 16);

    // 3-session concurrent event demux through EpiQ6Apr (Sessions 1, 2, 3)
    struct ThreeSessionCtx {
        int writeS1 = 0, readS2 = 0, writeS3 = 0, strays = 0;
        UINT64 lastAddrS1 = 0, lastAddrS3 = 0;
    } ctx;

    EpiQ6Apr apr;
    CHECK(apr.Init([](void*, const void*, UINT32) -> BOOLEAN { return TRUE; }, nullptr));
    apr.SetOnline(TRUE);
    apr.SetWriteDone([](void* c, UINT8 session, UINT32, UINT64 addr, UINT32 status) {
        auto* s = static_cast<ThreeSessionCtx*>(c);
        if (status != 0) { s->strays++; return; }
        if (session == 1) { s->writeS1++; s->lastAddrS1 = addr; }
        else if (session == 3) { s->writeS3++; s->lastAddrS3 = addr; }
        else s->strays++;
    }, &ctx);
    apr.SetReadDone([](void* c, UINT8 session, UINT32, const EPI_ASM_EVENT_READ_DONE_V2* ev) {
        auto* s = static_cast<ThreeSessionCtx*>(c);
        if (session == 2 && ev->Status == 0) s->readS2++;
        else s->strays++;
    }, &ctx);

    // Feed WRITE_DONE for Session 1 (Speakers), READ_DONE for Session 2 (Mic), WRITE_DONE for Session 3 (Headphones)
    struct WriteDonePkt { EPI_APR_HDR Hdr; EPI_ASM_EVENT_WRITE_DONE_V2 Ev; };
    struct ReadDonePkt  { EPI_APR_HDR Hdr; EPI_ASM_EVENT_READ_DONE_V2 Ev; };

    WriteDonePkt w1 = {};
    w1.Hdr.HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_EVENT);
    w1.Hdr.PktSize = sizeof(w1);
    w1.Hdr.SrcSvc = w1.Hdr.DstSvc = EPI_APR_SVC_ASM;
    w1.Hdr.SrcDomain = EPI_APR_DOMAIN_ADSP; w1.Hdr.DstDomain = EPI_APR_DOMAIN_APPS;
    w1.Hdr.SrcPort = w1.Hdr.DstPort = 0x0101;
    w1.Hdr.Opcode = EPI_ASM_DATA_EVENT_WRITE_DONE_V2;
    w1.Ev = {0x11110000u, 1u, 1u, 0u};
    apr.OnReceive(&w1, sizeof(w1));

    ReadDonePkt r2 = {};
    r2.Hdr.HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_EVENT);
    r2.Hdr.PktSize = sizeof(r2);
    r2.Hdr.SrcSvc = r2.Hdr.DstSvc = EPI_APR_SVC_ASM;
    r2.Hdr.SrcDomain = EPI_APR_DOMAIN_ADSP; r2.Hdr.DstDomain = EPI_APR_DOMAIN_APPS;
    r2.Hdr.SrcPort = r2.Hdr.DstPort = 0x0201;
    r2.Hdr.Opcode = EPI_ASM_DATA_EVENT_READ_DONE_V2;
    r2.Ev.EncodedBytes = 960;
    apr.OnReceive(&r2, sizeof(r2));

    WriteDonePkt w3 = w1;
    w3.Hdr.SrcPort = w3.Hdr.DstPort = 0x0301;
    w3.Ev = {0x33330000u, 1u, 2u, 0u};
    apr.OnReceive(&w3, sizeof(w3));

    CHECK(ctx.writeS1 == 1 && ctx.lastAddrS1 == 0x111110000ull);
    CHECK(ctx.readS2 == 1);
    CHECK(ctx.writeS3 == 1 && ctx.lastAddrS3 == 0x133330000ull);
    CHECK(ctx.strays == 0 && apr.Stats.RxMalformed == 0 && apr.Stats.RxUnmatched == 0);
    apr.Uninit();
}

int main()
{
    TestFsa4480();
    TestLpassRxAndSwrRx();
    TestWcd9385HeadsetAndMbhc();
    TestUcsiAudioParser();
    TestQ6AprHeadsetAndThreeSessions();

    std::printf("%s: %llu checks, %llu failures\n", g_failures ? "FAIL" : "PASS",
                static_cast<unsigned long long>(g_checks), static_cast<unsigned long long>(g_failures));
    return g_failures ? 1 : 0;
}
