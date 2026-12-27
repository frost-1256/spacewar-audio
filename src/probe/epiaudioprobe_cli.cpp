// SPDX-License-Identifier: MIT
//
// epiaudioprobe.exe (Akatsuki Project): runs the tests of EpiAudioProbe.sys and
// prints what came back. Usage() lists the commands.

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <winioctl.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include "epi_audio_probe_ioctl.h"

namespace {

const char* AprStatusName(INT32 code)
{
    static const char* const names[] = {"OK", "INVALID_PARAM", "NOT_READY", "BUSY", "SEND_FAILED",
                                        "TIMEOUT", "DISCONNECTED", "DSP_ERROR", "BAD_RESPONSE"};
    return code >= 0 && code < static_cast<INT32>(ARRAYSIZE(names)) ? names[code] : "?";
}

const char* TfaStatusName(INT32 code)
{
    static const char* const names[] = {"Ok", "InvalidParameter", "BusError", "WrongChip", "NotConfigured",
                                        "ClockTimeout", "ResetTimeout", "ForbiddenRegister"};
    return code <= 0 && code > -static_cast<INT32>(ARRAYSIZE(names)) ? names[-code] : "?";
}

const char* I2cStatusName(INT32 code)
{
    static const char* const names[] = {"Ok", "NotReady", "PinsBlocked", "AddressNack", "DataNack",
                                        "SclStuck", "SdaStuck", "InvalidParameter"};
    return code <= 0 && code > -static_cast<INT32>(ARRAYSIZE(names)) ? names[-code] : "?";
}

const char* NtStatusName(INT32 code)
{
    switch (static_cast<UINT32>(code)) {
    case 0x00000000: return "STATUS_SUCCESS";
    case 0x80000011: return "STATUS_DEVICE_BUSY";
    case 0xC0000001: return "STATUS_UNSUCCESSFUL";
    case 0xC000000D: return "STATUS_INVALID_PARAMETER";
    case 0xC0000022: return "STATUS_ACCESS_DENIED";
    case 0xC000000E: return "STATUS_NO_SUCH_DEVICE";
    case 0xC0000034: return "STATUS_OBJECT_NAME_NOT_FOUND";
    case 0xC0000059: return "STATUS_REVISION_MISMATCH";
    case 0xC000009D: return "STATUS_DEVICE_NOT_CONNECTED";
    case 0xC0000141: return "STATUS_INVALID_ADDRESS";
    case 0xC000009A: return "STATUS_INSUFFICIENT_RESOURCES";
    case 0xC00000A3: return "STATUS_DEVICE_NOT_READY";
    case 0xC00000B5: return "STATUS_IO_TIMEOUT";
    case 0xC00000BB: return "STATUS_NOT_SUPPORTED";
    case 0xC0000184: return "STATUS_INVALID_DEVICE_STATE";
    case 0xC0000185: return "STATUS_IO_DEVICE_ERROR";
    default: return "see ntstatus.h";
    }
}

const char* OpcodeName(UINT32 opcode)
{
    switch (opcode) {
    case 0x000110E8: return "APR_BASIC_RSP_RESULT";
    case 0x000100BE: return "APR_RSP_ACCEPTED";
    case 0x00012905: return "AVCS_GET_VERSIONS";
    case 0x00012906: return "AVCS_GET_VERSIONS_RSP";
    case 0x0001292C: return "AVCS_CMD_GET_FWK_VERSION";
    case 0x0001292D: return "AVCS_CMDRSP_GET_FWK_VERSION";
    case 0x000100E5: return "AFE_PORT_CMD_DEVICE_START";
    case 0x000100E6: return "AFE_PORT_CMD_DEVICE_STOP";
    case 0x000100EF: return "AFE_PORT_CMD_SET_PARAM_V2 (I2S config)";
    case 0x000100F3: return "AFE_SVC_CMD_SET_PARAM (clock)";
    case 0x00010325: return "ADM_CMD_MATRIX_MAP_ROUTINGS_V5";
    case 0x00010326: return "ADM_CMD_DEVICE_OPEN_V5";
    case 0x00010327: return "ADM_CMD_DEVICE_CLOSE_V5";
    case 0x00010329: return "ADM_CMDRSP_DEVICE_OPEN_V5";
    case 0x0001036A: return "ADM_CMD_DEVICE_OPEN_V8";
    case 0x0001036B: return "ADM_CMDRSP_DEVICE_OPEN_V8";
    case 0x00010BCD: return "ASM_STREAM_CMD_CLOSE";
    case 0x00010D92: return "ASM_CMD_SHARED_MEM_MAP_REGIONS";
    case 0x00010D93: return "ASM_CMDRSP_SHARED_MEM_MAP_REGIONS";
    case 0x00010D94: return "ASM_CMD_SHARED_MEM_UNMAP_REGIONS";
    case 0x00010D98: return "ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2";
    case 0x00010D99: return "ASM_DATA_EVENT_WRITE_DONE_V2";
    case 0x00010DAA: return "ASM_SESSION_CMD_RUN_V2";
    case 0x00010DAB: return "ASM_DATA_CMD_WRITE_V2";
    case 0x00010DB3: return "ASM_STREAM_CMD_OPEN_WRITE_V3";
    default: return "";
    }
}

const char* ServiceName(UINT32 id)
{
    switch (id) {
    case 3: return "Core";
    case 4: return "AFE";
    case 5: return "VSM";
    case 6: return "VPM";
    case 7: return "ASM";
    case 8: return "ADM";
    default: return "";
    }
}

using NameFn = const char* (*)(INT32);

void PrintStep(const char* label, const EPIAP_STEP& s, NameFn name, bool hex = false)
{
    if (!s.Ran) {
        std::printf("  %-22s (not reached)\n", label);
        return;
    }
    char code[32];
    std::snprintf(code, sizeof(code), hex ? "0x%08X" : "%d", static_cast<unsigned>(s.Code));
    std::printf("  %-22s %-10s %-28s %8.3f ms\n", label, code, name ? name(s.Code) : "", s.ElapsedUs / 1000.0);
}

void PrintAprStep(const char* label, const EPIAP_STEP& s)
{
    PrintStep(label, s, AprStatusName);
    if (s.Ran) std::printf("  %-22s DSP status 0x%08X\n", "", s.DspStatus);
}

void PrintGlink(const EPIAP_GLINK& g)
{
    std::printf("[GLINK] SMEM / lpass / apr_audio_svc\n");
    PrintStep("acquire interface", g.Acquire, NtStatusName, true);
    PrintStep("register link state", g.LinkRegister, nullptr);
    PrintStep("start client", g.Start, NtStatusName, true);
    PrintStep("wait for CONNECTED", g.Connect, NtStatusName, true);
    PrintStep("stop client", g.Stop, NtStatusName, true);
    std::printf("  interface size 0x%X version %u\n", g.InterfaceSize, g.InterfaceVersion);
    std::printf("  link: %s, channel connected: %s, lost connections: %u\n",
                !g.LinkSeen ? "no state reported" : g.LinkUp ? "UP" : "DOWN", g.ChannelConnected ? "YES" : "NO", g.Disconnects);
    std::printf("  rx %u packets, %u malformed, %u unmatched, %u command timeouts\n", g.RxPackets, g.RxMalformed,
                g.RxUnmatched, g.Timeouts);
    for (UINT32 i = 0; i < g.TraceTotal && i < EPIAP_TRACE_MAX; ++i) {
        const EPIAP_TRACE& t = g.Trace[i];
        std::printf("  %10.3f ms %s svc %-2u opcode 0x%08X size %-4u %s", t.TimeUs / 1000.0, t.Rx ? "<-" : "->", t.Service,
                    t.Opcode, t.Size, OpcodeName(t.Opcode));
        if (t.ResultOpcode) std::printf(": command 0x%08X status 0x%08X", t.ResultOpcode, t.ResultStatus);
        std::printf("\n");
    }
    if (g.TraceTotal > EPIAP_TRACE_MAX) std::printf("  (%u more packets)\n", g.TraceTotal - EPIAP_TRACE_MAX);
}

void PrintPins(const EPIAP_PINSET& p)
{
    static const UINT32 pins[EPIAP_PIN_COUNT] = EPIAP_PINS;
    std::printf("[TLMM]\n");
    PrintStep("map and save", p.Map, NtStatusName, true);
    if (!p.Map.Ran) return;
    std::printf("  GPIO   CTL/IO before        active               after\n");
    bool restored = true;
    for (UINT32 i = 0; i < EPIAP_PIN_COUNT; ++i) {
        std::printf("  %-4u   %08X/%08X    %08X/%08X    %08X/%08X\n", pins[i], p.Before[i].Ctl, p.Before[i].Io, p.Active[i].Ctl,
                    p.Active[i].Io, p.After[i].Ctl, p.After[i].Io);
        // IO[0] is the input level and may change by itself.
        restored = restored && p.Before[i].Ctl == p.After[i].Ctl && ((p.Before[i].Io ^ p.After[i].Io) & ~1u) == 0;
    }
    std::printf("  restored: %s\n", restored ? "YES" : "NO  <-- pins differ from before the test");
}

void PrintPads(const EPIAP_PAD (&p)[4])
{
    static const char* const pads[4] = {"GPIO97  SCK", "GPIO98  SD0", "GPIO99  SD1", "GPIO100 WS"};
    for (UINT32 i = 0; i < 4; ++i)
        std::printf("  pad %s: high in %4u of %u reads, %4u edges -> %s\n", pads[i], p[i].High, EPIAP_PAD_SAMPLES, p[i].Edges,
                    p[i].Edges ? "toggles" : "constant");
}

void PrintAfe(const EPIAP_AFE& a)
{
    std::printf("[AFE] PRIMARY_MI2S_RX 0x1000, SD1, 48 kHz, S32_LE, 2 ch, BCLK 3.072 MHz\n");
    std::printf("  MI2S pins enabled: %s\n", a.Mi2sPinsEnabled ? "YES" : "NO");
    PrintAprStep("clock + I2S config", a.Config);
    PrintAprStep("port start", a.PortStart);
    PrintAprStep("port stop", a.PortStop);
    PrintAprStep("clock off", a.ClockOff);
    if (!a.RunUs) return;
    std::printf("  port ran %.3f ms\n", a.RunUs / 1000.0);
    PrintPads(a.Pads);
}

void PrintI2c(const EPIAP_I2C& b)
{
    std::printf("[I2C] GPIO8 SDA / GPIO9 SCL, bit-banged\n");
    PrintStep("take the bus", b.Begin, I2cStatusName);
    if (!b.Begin.Ran) return;
    std::printf("  GPIO101 reset pulse: %s\n  addresses that answer in 0x30..0x3F:", b.ResetPulsed ? "done" : "not reached");
    for (UINT32 i = 0; i < 16; ++i)
        if (b.AckMask & (1u << i)) std::printf(" 0x%02X", 0x30 + i);
    std::printf("%s\n", b.AckMask ? "" : " none");
    std::printf("  lines at the end: SDA %s, SCL %s; last transfer: %s\n", b.SdaHigh ? "high" : "LOW", b.SclHigh ? "high" : "LOW",
                I2cStatusName(b.LastStatus));
    std::printf("  %u transfers, %u failed (12 or more are unused scan addresses), %u recoveries, longest SCL wait ~%u us\n",
                b.Transfers, b.Failures, b.Recoveries, b.MaxStretchPolls);
}

void PrintSnapshot(const char* label, const EPIAP_TFA_SNAPSHOT& s)
{
    static const UINT8 regs[EPIAP_TFA_REG_COUNT] = EPIAP_TFA_REGS;
    std::printf("  -- %s --\n", label);
    if (!s.Ran) {
        std::printf("    (not reached)\n");
        return;
    }
    UINT16 value[256] = {};
    bool valid[256] = {};
    for (UINT32 i = 0; i < EPIAP_TFA_REG_COUNT; ++i) {
        value[regs[i]] = s.Regs[i];
        valid[regs[i]] = (s.ValidMask >> i) & 1;
        if (i == 4 || i == 0) std::printf("   ");
        if (valid[regs[i]]) std::printf(" %02X=%04X", regs[i], s.Regs[i]);
        else std::printf(" %02X=----", regs[i]);
        if (i == 3 || i == EPIAP_TFA_REG_COUNT - 1) std::printf("\n");
    }
    if (valid[0x00])
        std::printf("    0x00: PWDN=%u AMPE=%u DCA=%u\n", value[0] & 1, (value[0] >> 3) & 1, (value[0] >> 4) & 1);
    if (valid[0x10] && valid[0x11])
        std::printf("    0x10/0x11: CLKS=%u PLLS=%u SWS=%u AMPS=%u AREFS=%u\n", (value[0x10] >> 6) & 1, (value[0x11] >> 6) & 1,
                    (value[0x11] >> 13) & 1, (value[0x11] >> 14) & 1, (value[0x11] >> 15) & 1);
    std::printf("    diagnostics: %s", TfaStatusName(s.DiagStatus));
    if (s.DiagStatus == 0)
        std::printf(", CLKS=%u PLLS=%u AREFS=%u SWS=%u, manager state %u, faults 0x%03X, %d C, VDDP %u mV, battery raw %u",
                    s.ClocksStable, s.PllLocked, s.RefsEnabled, s.AmpEngaged, s.ManagerState, s.Faults, s.TemperatureC,
                    s.VddpMillivolts, s.BatteryRaw);
    std::printf("\n");
    if (s.DiagStatus != 0) return;
    for (UINT32 i = 0; i < EPIAP_TFA_DUMP_COUNT; ++i)
        std::printf("%s %02X=%04X%s", i % 8 ? "" : "    dump", s.DumpRegs[i], s.DumpValues[i], i % 8 == 7 ? "\n" : "");
}

void PrintAmpHeader(UINT32 index, UINT32 address, UINT32 revision, const EPIAP_STEP& probe)
{
    std::printf("[TFA9873 0x%02X %s]\n", address ? address : 0x34 + index, index ? "bottom" : "top");
    PrintStep("probe", probe, TfaStatusName);
    if (probe.Ran) std::printf("  revision 0x03 = 0x%04X (expected 0x0B73)\n", revision);
}

void Print(const EPIAP_ADSP_RESULT& r)
{
    PrintGlink(r.Glink);
    std::printf("[ADSP version]\n");
    PrintAprStep("query", r.Query);
    if (!r.Query.Ran || r.Query.Code) return;
    std::printf("  framework %u.%u.%u.%u, build ID 0x%08X, %u services\n", r.Major, r.Minor, r.Branch, r.SubBranch, r.BuildId,
                r.NumServices);
    for (UINT32 i = 0; i < r.NumServices && i < EPIAP_SERVICES_MAX; ++i)
        std::printf("    service %-3u %-5s major %-5u minor %u\n", r.Services[i].Id, ServiceName(r.Services[i].Id),
                    r.Services[i].Major, r.Services[i].Minor);
}

void Print(const EPIAP_AFE_RESULT& r)
{
    PrintGlink(r.Glink);
    PrintPins(r.Pins);
    PrintAfe(r.Afe);
}

void Print(const EPIAP_TFA_RESULT& r)
{
    PrintPins(r.Pins);
    PrintI2c(r.I2c);
    for (UINT32 i = 0; i < 2; ++i) {
        PrintAmpHeader(i, r.Amp[i].Address, r.Amp[i].Revision, r.Amp[i].Probe);
        PrintSnapshot("after hardware reset", r.Amp[i].Por);
    }
}

void Print(const EPIAP_PLL_RESULT& r)
{
    PrintGlink(r.Glink);
    PrintPins(r.Pins);
    PrintAfe(r.Afe);
    PrintI2c(r.I2c);
    if (r.SafetyReset) std::printf("  NOTE: an amplifier could not be configured or powered down cleanly; GPIO101 was pulsed\n");
    for (UINT32 i = 0; i < 2; ++i) {
        const EPIAP_PLL_AMP& a = r.Amp[i];
        PrintAmpHeader(i, a.Address, a.Revision, a.Probe);
        PrintStep("configure (receiver)", a.Configure, TfaStatusName);
        PrintStep("clocks on", a.PowerUpClocks, TfaStatusName);
        PrintStep("power down", a.PowerDown, TfaStatusName);
        PrintSnapshot("before (powered down)", a.Before);
        PrintSnapshot(a.DuringForced ? "during (CLKS timed out, PWDN=0 again for 20 ms)" : "during (clocks on, output off)", a.During);
        PrintSnapshot("after power down", a.After);
        const bool locked = a.PowerUpClocks.Ran && a.PowerUpClocks.Code == 0;
        std::printf("  => CLKS %s, PLLS %s\n", locked ? "STABLE" : "NOT STABLE",
                    a.During.Ran && a.During.DiagStatus == 0 && a.During.PllLocked ? "LOCKED" : "NOT LOCKED");
    }
}

void PrintSmmu(const char* label, const EPIAP_SMMU& s)
{
    static const struct { UINT32 Bit; const char* Text; } reasons[] = {
        {EPIAP_SMMU_MAP, "register page could not be mapped"},
        {EPIAP_SMMU_BYPASS, "sCR0.CLIENTPD = 1, the SMMU is off"},
        {EPIAP_SMMU_LAYOUT, "IDR0/IDR1 do not place CB22 at 0x15096000"},
        {EPIAP_SMMU_MATCH, "not exactly one valid SMR matches SID 0x1801"},
        {EPIAP_SMMU_SMR, "SMR[23] is not 0x80001801"},
        {EPIAP_SMMU_TYPE, "S2CR[23] type is not translation"},
        {EPIAP_SMMU_BANK, "S2CR[23] does not select CB22"},
        {EPIAP_SMMU_STAGE1_ON, "CB22 stage 1 is on (SCTLR.M = 1): a plain physical address would fault"},
        {EPIAP_SMMU_CB_FAULT, "CB22 FSR reports a fault"},
        {EPIAP_SMMU_GLOBAL_FAULT, "sGFSR reports a fault"},
    };
    std::printf("[SMMU %s]", label);
    if (!s.Ran) {
        std::printf(" (not reached)\n");
        return;
    }
    std::printf(" SafeToMap = %s\n", s.SafeToMap ? "YES" : "NO");
    std::printf("  sCR0 %08X  IDR0 %08X  IDR1 %08X  sGFSR %08X\n", s.Scr0, s.Idr0, s.Idr1, s.Sgfsr);
    std::printf("  SMR[23] %08X  S2CR[23] %08X (type %u, CB%u)  matches for SID 0x1801: %u\n", s.Smr23, s.S2cr23,
                (s.S2cr23 >> 16) & 3, s.S2cr23 & 0xFF, s.Matches);
    if (s.Cb22Read)
        std::printf("  CB22 SCTLR %08X (M=%u)  TTBR0 %08X%08X  TCR %08X\n       FSR %08X  FAR %08X%08X  FSYNR0 %08X\n", s.Cb22Sctlr,
                    s.Cb22Sctlr & 1, s.Cb22Ttbr0Hi, s.Cb22Ttbr0Lo, s.Cb22Tcr, s.Cb22Fsr, s.Cb22FarHi, s.Cb22FarLo, s.Cb22Fsynr0);
    else std::printf("  CB22 was not read\n");
    for (const auto& r : reasons)
        if (s.Blockers & r.Bit) std::printf("  STOP: %s\n", r.Text);
}

void Print(const EPIAP_SMMU_RESULT& r) { PrintSmmu("audio stream", r.Smmu); }

void Print(const EPIAP_TONE_RESULT& r)
{
    std::printf("[TONE] %s profile, %u ms, %d dBFS peak; left/top 440.00 Hz, right/bottom 554.37 Hz\n",
                r.Profile == EPIAP_TONE_SPEAKER ? "speaker" : "receiver", r.DurationMs, r.AmplitudeDb);
    PrintSmmu("before", r.SmmuBefore);
    if (!r.SmmuBefore.SafeToMap) {
        std::printf("  refused: nothing was sent to the ADSP and no pin was touched\n");
        return;
    }
    PrintStep("allocate buffer", r.Alloc, NtStatusName, true);
    std::printf("  PA 0x%llX, %u bytes, ADSP address 0x%llX%s\n", r.BufferPa, r.BufferBytes, r.DspAddress,
                r.BufferKept ? "  <-- NOT freed, the ADSP may still use it" : "");
    PrintGlink(r.Glink);
    PrintAprStep("version query", r.Query);
    std::printf("  framework %u.%u, ASM %u, ADM %u (2 and 4 required)\n", r.Major, r.Minor, r.AsmVersion, r.AdmVersion);
    PrintPins(r.Pins);
    PrintAfe(r.Afe);
    PrintI2c(r.I2c);
    if (r.SafetyReset) std::printf("  NOTE: an amplifier did not stop cleanly; GPIO101 was pulsed\n");
    for (UINT32 i = 0; i < 2; ++i) {
        const EPIAP_TONE_AMP& a = r.Amp[i];
        PrintAmpHeader(i, a.Address, a.Revision, a.Probe);
        PrintStep("configure", a.Configure, TfaStatusName);
        PrintStep("clocks on", a.PowerUpClocks, TfaStatusName);
        PrintStep("output on", a.EnableOutput, TfaStatusName);
        PrintStep("power down", a.PowerDown, TfaStatusName);
        PrintSnapshot("during the tone", a.During);
        PrintSnapshot("after power down (faults: whole run)", a.After);
    }
    std::printf("[ASM/ADM] session 1, 48 kHz, S32_LE, 2 ch\n");
    PrintAprStep("open write V3", r.AsmOpen);
    PrintSmmu("before the map command", r.SmmuAtMap);
    PrintAprStep("map buffer", r.AsmMap);
    PrintSmmu("after the map command", r.SmmuMapped);
    PrintAprStep("PCM format V5", r.AsmFormat);
    PrintAprStep("ADM open V5", r.AdmOpenV5);
    PrintAprStep("ADM open V8", r.AdmOpenV8);
    PrintAprStep("ADM matrix map", r.AdmMatrix);
    PrintAprStep("run", r.AsmRun);
    std::printf("  map handle 0x%08X, COPP %u\n", r.MapHandle, r.CoppId);
    PrintStep("stream", r.Stream, NtStatusName, true);
    PrintSmmu("after the first ADSP read", r.SmmuFirstRead);
    if (r.Stream.Ran) {
        std::printf("  periods of %u frames: %u planned, %u written, %u done, %u errors (last status 0x%08X)\n", r.PeriodFrames,
                    r.PeriodsTotal, r.PeriodsWritten, r.PeriodsDone, r.WriteErrors, r.LastWriteStatus);
        std::printf("  streamed for %.1f ms (%.1f ms of audio), longest gap between confirmations %.1f ms\n", r.StreamUs / 1000.0,
                    r.PeriodsTotal * (r.PeriodFrames / 48.0), r.LongestGapUs / 1000.0);
        std::printf("  pads during the tone:\n");
        PrintPads(r.TonePads);
        std::printf("  => SD1 %s: %u edges before the stream, %u during the tone\n",
                    r.Sd1Edges ? "CARRIES DATA" : "IS SILENT", r.Afe.Pads[2].Edges, r.Sd1Edges);
    }
    PrintAprStep("close stream", r.AsmClose);
    PrintAprStep("unmap buffer", r.AsmUnmap);
    PrintAprStep("ADM close", r.AdmClose);
    PrintSmmu("after", r.SmmuAfter);
}

template <class Result>
bool Run(HANDLE device, const char* title, DWORD code, const void* input = nullptr, DWORD inputBytes = 0)
{
    std::printf("\n===== %s =====\n", title);
    std::fflush(stdout);
    auto result = std::make_unique<Result>();
    std::memset(result.get(), 0, sizeof(Result));
    DWORD bytes = 0;
    if (!DeviceIoControl(device, code, const_cast<void*>(input), inputBytes, result.get(), sizeof(Result), &bytes, nullptr)) {
        std::printf("DeviceIoControl failed: error %lu\n", GetLastError());
        return false;
    }
    const EPIAP_HEADER& h = result->Header;
    if (bytes != sizeof(Result) || h.Magic != EPIAP_MAGIC || h.Version != EPIAP_VERSION || h.Size != sizeof(Result)) {
        std::printf("driver and program do not match: %lu bytes, version %u\n", bytes, h.Version);
        return false;
    }
    Print(*result);
    std::printf("RESULT %s: 0x%08X %s (%.1f ms)\n", title, static_cast<UINT32>(h.Overall), NtStatusName(h.Overall),
                h.ElapsedUs / 1000.0);
    if (h.Pinned)
        std::printf("WARNING: GLINK has not confirmed the channel close. The driver refuses to stop until it does;\n"
                    "         run \"epiaudioprobe.exe adsp\" to try again before \"sc stop\".\n");
    std::fflush(stdout);
    return h.Overall == 0;
}

int Usage()
{
    std::printf("Usage: epiaudioprobe.exe [adsp|afe|tfa|pll|smmu|all]\n"
                "       epiaudioprobe.exe tone [receiver|speaker] [duration_ms] [peak_dbfs]\n"
                "  adsp  GLINK/APR connection and ADSP service versions\n"
                "  afe   start PRIMARY_MI2S_RX for 100 ms, silent\n"
                "  tfa   reset and identify both TFA9873 amplifiers\n"
                "  pll   bit clock + amplifiers: check CLKS/PLLS with the outputs off\n"
                "  smmu  read the APPS SMMU state of the audio stream; run this before tone\n"
                "  all   adsp, tfa, afe, pll\n"
                "  tone  AUDIBLE: 440 Hz on the top speaker, 554 Hz on the bottom one\n"
                "        defaults: receiver 1500 -24; limits: 100..5000 ms, -60..-12 dBFS\n"
                "Exit code: 0 all passed, 1 a test failed, 2 usage or driver not available.\n");
    return 2;
}

bool ParseNumber(const char* text, long low, long high, long* value)
{
    char* end = nullptr;
    *value = std::strtol(text, &end, 10);
    return end != text && !*end && *value >= low && *value <= high;
}

bool ParseTone(int argc, char** argv, EPIAP_TONE_INPUT* in)
{
    long duration = 1500;
    long level = -24;
    if (argc > 5) return false;
    if (argc > 2 && !_stricmp(argv[2], "speaker")) in->Profile = EPIAP_TONE_SPEAKER;
    else if (argc <= 2 || !_stricmp(argv[2], "receiver")) in->Profile = EPIAP_TONE_RECEIVER;
    else return false;
    if (argc > 3 && !ParseNumber(argv[3], 100, 5000, &duration)) return false;
    if (argc > 4 && !ParseNumber(argv[4], -60, -12, &level)) return false;
    in->DurationMs = static_cast<UINT32>(duration);
    in->AmplitudeDb = level;
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2) return Usage();
    const char* test = argv[1];
    const bool tone = !_stricmp(test, "tone");
    EPIAP_TONE_INPUT toneInput = {};
    if (tone ? !ParseTone(argc, argv, &toneInput) : argc != 2) return Usage();
    const bool smmu = !_stricmp(test, "smmu");
    const bool all = !_stricmp(test, "all");
    const bool adsp = all || !_stricmp(test, "adsp");
    const bool tfa = all || !_stricmp(test, "tfa");
    const bool afe = all || !_stricmp(test, "afe");
    const bool pll = all || !_stricmp(test, "pll");
    if (!adsp && !tfa && !afe && !pll && !smmu && !tone) return Usage();

    HANDLE device = CreateFileW(EPIAP_WIN32_NAME, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (device == INVALID_HANDLE_VALUE) {
        const DWORD error = GetLastError();
        std::printf("cannot open EpiAudioProbe: error %lu%s\n", error,
                    error == ERROR_FILE_NOT_FOUND ? " (is the driver started?)"
                    : error == ERROR_ACCESS_DENIED ? " (run as administrator)" : "");
        return 2;
    }
    bool ok = true;
    if (adsp) ok = Run<EPIAP_ADSP_RESULT>(device, "ADSP", IOCTL_EPIAUDIO_PROBE_ADSP) && ok;
    if (tfa) ok = Run<EPIAP_TFA_RESULT>(device, "TFA", IOCTL_EPIAUDIO_PROBE_TFA) && ok;
    if (afe) ok = Run<EPIAP_AFE_RESULT>(device, "AFE", IOCTL_EPIAUDIO_TEST_AFE) && ok;
    if (pll) ok = Run<EPIAP_PLL_RESULT>(device, "PLL", IOCTL_EPIAUDIO_TEST_PLL_LOCK) && ok;
    if (smmu) ok = Run<EPIAP_SMMU_RESULT>(device, "SMMU", IOCTL_EPIAUDIO_CHECK_SMMU) && ok;
    if (tone) ok = Run<EPIAP_TONE_RESULT>(device, "TONE", IOCTL_EPIAUDIO_PLAY_TONE, &toneInput, sizeof(toneInput)) && ok;
    CloseHandle(device);
    return ok ? 0 : 1;
}
