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
#include "epi_wav.hxx"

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

const char* LpassStatusName(INT32 code)
{
    static const char* const names[] = {"Ok", "Blocked", "BadVersion", "InUse", "VerifyFailed", "LinkTimeout", "FifoTimeout",
                                        "NoResponse", "NotEnumerated", "BankTimeout", "BusError", "WrongChip", "InvalidParameter"};
    return code <= 0 && code > -static_cast<INT32>(ARRAYSIZE(names)) ? names[-code] : "?";
}

const char* FsaStatusName(INT32 code)
{
    static const char* const names[] = {"Ok", "BusError", "WrongChip", "VerifyFailed", "InvalidMode"};
    return code <= 0 && code > -static_cast<INT32>(ARRAYSIZE(names)) ? names[-code] : "?";
}

const char* NtStatusName(INT32 code)
{
    switch (static_cast<UINT32>(code)) {
    case 0x00000000: return "STATUS_SUCCESS";
    case 0x80000011: return "STATUS_DEVICE_BUSY";
    case 0xC0000001: return "STATUS_UNSUCCESSFUL";
    case 0xC000000D: return "STATUS_INVALID_PARAMETER";
    case 0xC0000004: return "STATUS_INFO_LENGTH_MISMATCH";
    case 0xC0000022: return "STATUS_ACCESS_DENIED";
    case 0xC000003A: return "STATUS_OBJECT_PATH_NOT_FOUND";
    case 0xC000003E: return "STATUS_DATA_ERROR";
    case 0xC0000043: return "STATUS_SHARING_VIOLATION";
    case 0xC000009E: return "STATUS_DEVICE_POWER_FAILURE";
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
    case 0x000100EF: return "AFE_PORT_CMD_SET_PARAM_V2 (port config)";
    case 0x000100F3: return "AFE_SVC_CMD_SET_PARAM (clock)";
    case 0x000100F4: return "AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE";
    case 0x000100F5: return "AFE_CMDRSP_REMOTE_LPASS_CORE_HW_VOTE";
    case 0x000100F6: return "AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE";
    case 0x00010325: return "ADM_CMD_MATRIX_MAP_ROUTINGS_V5";
    case 0x00010326: return "ADM_CMD_DEVICE_OPEN_V5";
    case 0x00010327: return "ADM_CMD_DEVICE_CLOSE_V5";
    case 0x00010329: return "ADM_CMDRSP_DEVICE_OPEN_V5";
    case 0x0001036A: return "ADM_CMD_DEVICE_OPEN_V8";
    case 0x0001036B: return "ADM_CMDRSP_DEVICE_OPEN_V8";
    case 0x00010BCD: return "ASM_STREAM_CMD_CLOSE";
    case 0x00010C10: return "ASM_STREAM_CMD_SET_ENCDEC_PARAM";
    case 0x00010D92: return "ASM_CMD_SHARED_MEM_MAP_REGIONS";
    case 0x00010D93: return "ASM_CMDRSP_SHARED_MEM_MAP_REGIONS";
    case 0x00010D94: return "ASM_CMD_SHARED_MEM_UNMAP_REGIONS";
    case 0x00010D98: return "ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2";
    case 0x00010D99: return "ASM_DATA_EVENT_WRITE_DONE_V2";
    case 0x00010D9A: return "ASM_DATA_EVENT_READ_DONE_V2";
    case 0x00010DAA: return "ASM_SESSION_CMD_RUN_V2";
    case 0x00010DAB: return "ASM_DATA_CMD_WRITE_V2";
    case 0x00010DAC: return "ASM_DATA_CMD_READ_V2";
    case 0x00010DB3: return "ASM_STREAM_CMD_OPEN_WRITE_V3";
    case 0x00010DB4: return "ASM_STREAM_CMD_OPEN_READ_V3";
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

void PrintLpassStep(const char* label, const EPIAP_STEP& s) { PrintStep(label, s, LpassStatusName); }

void Print(const EPIAP_MIC_POWER_RESULT& r)
{
    static const char* const names[2] = {"L17 (codec buck, headphones only)", "L18 (codec 1.8 V, needed)"};
    static const char* const states[3] = {"UNKNOWN", "OFF", "ON"};
    std::printf("[GPIO83] codec reset, low = reset\n");
    PrintStep("map (read only)", r.MapPin, NtStatusName, true);
    if (r.MapPin.Ran && r.MapPin.Code == 0)
        std::printf("  CTL %08X  IO %08X: output %s, latch %s, pin %s\n", r.ResetPin.Ctl, r.ResetPin.Io,
                    r.ResetPin.Ctl & 0x200 ? "enabled" : "disabled", r.ResetPin.Io & 2 ? "high" : "low", r.ResetPin.Io & 1 ? "HIGH" : "LOW");
    std::printf("[PM7325] SPMI slave 1, read only\n");
    PrintStep("open SPMI", r.OpenSpmi, NtStatusName, true);
    for (UINT32 i = 0; i < 2; ++i) {
        const EPIAP_RAIL& a = r.Rail[i];
        std::printf("  %s, page 0x%04X: %s\n", names[i], a.Page, a.State < 3 ? states[a.State] : "?");
        PrintStep("  read", a.Read, NtStatusName, true);
        if (!a.Read.Ran || a.Read.Code) continue;
        std::printf("    type 0x%02X subtype 0x%02X", a.Type, a.Subtype);
        if (a.Type == 4) std::printf(", STATUS1 0x%02X, VSET %u mV, EN_CTL 0x%02X\n", a.Status1, a.Millivolts, a.EnCtl);
        else std::printf(": not an LDO page, ignored\n");
    }
    if (r.Rail[1].State == EPIAP_RAIL_UNKNOWN)
        std::printf("  NOTE: the state of L18 is unknown. That is not \"off\": go on with micvote, but keep it in mind.\n");
    if (r.Rail[1].State == EPIAP_RAIL_OFF) std::printf("  STOP: the codec has no power. Do not go on.\n");
}

void PrintVotes(const EPIAP_MIC_VOTES& v)
{
    std::printf("[LPASS votes and clocks]\n");
    PrintAprStep("version query", v.Query);
    std::printf("  framework %u.%u, ASM %u, ADM %u (2 and 4 required)\n", v.Major, v.Minor, v.AsmVersion, v.AdmVersion);
    PrintAprStep("vote block 3 (macro)", v.VoteMacro);
    PrintAprStep("vote block 4 (dcodec)", v.VoteDcodec);
    std::printf("  handles 0x%08X, 0x%08X\n", v.HandleMacro, v.HandleDcodec);
    PrintAprStep("clock 0x30C on", v.Mclk);
    PrintAprStep("clock 0x30D on", v.Npl);
    PrintAprStep("clock 0x30D off", v.NplOff);
    PrintAprStep("clock 0x30C off", v.MclkOff);
    PrintAprStep("release block 4", v.DevoteDcodec);
    PrintAprStep("release block 3", v.DevoteMacro);
    std::printf("  held for %.1f ms\n", v.HeldUs / 1000.0);
    if (v.VotesLeft)
        std::printf("  WARNING: the ADSP may still hold%s%s; only a restart of the ADSP or the phone clears that\n",
                    v.VotesLeft & EPIAP_VOTE_MACRO ? " block 3" : "", v.VotesLeft & EPIAP_VOTE_DCODEC ? " block 4" : "");
}

void PrintLog(const EPIAP_MIC_LOG& l)
{
    std::printf("[LOG] %%SystemRoot%%\\Temp\\EpiAudioProbe.log: %u lines, 0x%08X %s\n", l.Lines, static_cast<UINT32>(l.Status),
                NtStatusName(l.Status));
}

void Print(const EPIAP_MIC_VOTE_RESULT& r)
{
    PrintGlink(r.Glink);
    PrintVotes(r.Votes);
}

void Print(const EPIAP_MIC_REGS_RESULT& r)
{
    static const char* const names[EPIAP_MIC_REG_COUNT] = {
        "VA version 0", "VA version 1", "LPI pin 0", "LPI pin 1", "LPI pin 2", "LPI pin 14", "LPI slew",
        "TX main clock", "TX frame sync", "TX SoundWire", "TX clock rate", "TX DEC1 control", "TX DEC1 config", "TX DEC1 gate"};
    PrintGlink(r.Glink);
    PrintVotes(r.Votes);
    PrintLog(r.Log);
    std::printf("[LPASS registers]\n");
    PrintStep("map (read only)", r.Map, NtStatusName, true);
    PrintLpassStep("read", r.Read);
    for (UINT32 i = 0; i < EPIAP_MIC_REG_COUNT; ++i) {
        const EPIAP_MIC_REG& a = r.Regs[i];
        if (!a.Read) std::printf("  0x%08X  --------  %-16s (not reached)\n", a.Address, names[i]);
        else if (!a.Mask) std::printf("  0x%08X  %08X  %-16s (any value)\n", a.Address, a.Value, names[i]);
        else std::printf("  0x%08X  %08X  %-16s expected %08X in %08X: %s\n", a.Address, a.Value, names[i], a.Expected, a.Mask,
                         (r.Unexpected >> i) & 1 ? "DIFFERENT" : "ok");
    }
    if (r.Unexpected && r.Header.Overall == 0)
        std::printf("  NOTE: compare the different values with the specification before micswr\n");
}

void PrintMicHw(const EPIAP_MIC_HW& h, UINT32 flags)
{
    std::printf("[LPASS, SoundWire, WCD938x] command FIFO of CPU%u\n", flags & EPIAP_MIC_FIFO_CPU0 ? 0 : 1);
    PrintStep("map registers", h.MapRegs, NtStatusName, true);
    PrintLpassStep("Bolero version", h.Version);
    if (h.Version.Ran) std::printf("  VA macro ID %02X %02X (expected 01 0F)\n", h.VaId0, h.VaId1);
    PrintLpassStep("LPI pins", h.Pins);
    PrintLpassStep("macro clocks", h.Clocks);
    PrintLpassStep("SoundWire version", h.Identify);
    if (h.Identify.Ran) std::printf("  version %08X (expected 01060000), parameters %08X\n", h.SwrVersion, h.SwrParams);
    PrintStep("map GPIO83", h.MapReset, NtStatusName, true);
    PrintLpassStep("codec reset low", h.ResetLow);
    PrintLpassStep("clock gating off", h.Gate);
    PrintLpassStep("SoundWire start", h.SwrStart);
    PrintLpassStep("codec reset high", h.ResetHigh);
    PrintLpassStep("enumerate codec", h.Enumerate);
    if (h.Enumerate.Ran) {
        std::printf("  link status %08X, slave status %08X, codec at device %u%s\n", h.SwrLink, h.SwrSlaves, h.Device,
                    h.Device ? "" : " (not found)");
        for (UINT32 i = 0; i < 6; ++i)
            if (h.SwrIdLow[i] || h.SwrIdHigh[i])
                std::printf("    device %u: ID %08X %08X%s\n", i + 1, h.SwrIdHigh[i], h.SwrIdLow[i], h.Device == i + 1 ? "  <-- WCD938x TX" : "");
    }
    if (h.ReadId.Ran || h.PortsOff.Ran) {
        PrintLpassStep("codec ID", h.ReadId);
        const UINT32 variant = (h.Id[4] >> 1) & 0xF;
        std::printf("  0x3401..0x3404 = %02X %02X %02X %02X, 0x34B0 = %02X (%s); %u reads, %u differ\n", h.Id[0], h.Id[1], h.Id[2], h.Id[3],
                    h.Id[4], variant == 0 ? "WCD9380" : variant == 5 ? "WCD9385" : "unknown variant", h.IdReads, h.IdMismatches);
        PrintLpassStep("codec setup", h.CodecInit);
        PrintLpassStep("microphone bias", h.Bias);
        std::printf("  0x3022 (BIAS1) = %02X, 0x3025 (BIAS3) = %02X, 0x3026 (BIAS4) = %02X; 63 = on, 2.75 V\n", h.Bias1, h.Bias3, h.Bias4);
    }
    if (h.PathRegsRead) {
        static constexpr UINT32 regs[] = EPIAP_MIC_PATH_REG_LIST;
        std::printf("  codec while recording:");
        for (UINT32 i = 0; i < h.PathRegsRead && i < EPIAP_MIC_PATH_REGS; ++i)
            std::printf("%s%04X=%02X", i && i % 8 == 0 ? "\n                         " : " ", regs[i], h.PathRegs[i]);
        std::printf("\n");
    }
    if (h.Converters.Ran) {
        PrintLpassStep("converters", h.Converters);
        PrintLpassStep("decimators", h.Decimators);
        PrintLpassStep("SoundWire ports", h.Ports);
        PrintLpassStep("unmute", h.Unmute);
        PrintLpassStep("high-pass to 4 Hz", h.HighPass);
        PrintLpassStep("bus errors", h.BusCheck);
        PrintLpassStep("ports off", h.PortsOff);
    }
    if (h.AnalogOff.Ran) PrintLpassStep("codec off", h.AnalogOff);
    PrintLpassStep("codec reset held", h.ResetHeld);
    PrintLpassStep("LPASS registers back", h.LpassOff);
    std::printf("  SoundWire: %u commands, %u read retries, interrupt status %08X\n", h.SwrCommands, h.SwrReadRetries, h.SwrInterrupts);
    if (!h.MapReset.Ran) return;
    const bool restored = h.ResetBefore.Ctl == h.ResetAfter.Ctl && ((h.ResetBefore.Io ^ h.ResetAfter.Io) & ~1u) == 0;
    std::printf("  GPIO83 CTL/IO before %08X/%08X, active %08X/%08X, after %08X/%08X, restored: %s\n", h.ResetBefore.Ctl, h.ResetBefore.Io,
                h.ResetActive.Ctl, h.ResetActive.Io, h.ResetAfter.Ctl, h.ResetAfter.Io, restored ? "YES" : "NO");
}

void Print(const EPIAP_MIC_BUS_RESULT& r)
{
    PrintGlink(r.Glink);
    PrintVotes(r.Votes);
    PrintLog(r.Log);
    PrintMicHw(r.Hw, r.Flags);
}

void PrintFsaSnap(const char* label, const EPIAP_FSA_SNAPSHOT& s)
{
    std::printf("  %-8s ID=0x%02X 04=0x%02X 05=0x%02X 06=0x%02X 07=0x%02X 12=0x%02X 17=0x%02X\n",
                label, s.DeviceId, s.Settings, s.Control, s.Status0, s.Status1, s.FuncEnable, s.JackStatus);
}

void Print(const EPIAP_HEADSET_PROBE_RESULT& r)
{
    static const char* const regNames[EPIAP_HPH_REG_COUNT] = {
        "VA version 0", "VA version 1", "LPI pin 3 (RX clk)", "LPI pin 4 (RX d0)", "LPI pin 5 (RX d1)",
        "LPI slew", "RX TOP_CFG0", "RX MCLK_CTL", "RX FS_CNT_CTL", "RX SWR_CTL", "SWR RX gate"
    };
    std::printf("[FSA4480] EpiI2c bus 0, addr 0x42 (expected ID 0xF1)\n");
    PrintStep("open EpiI2c", r.FsaOpen, NtStatusName, true);
    PrintStep("dump 0x00..0x1F", r.FsaDump, FsaStatusName);
    if (r.FsaDump.Ran && r.FsaDump.Code == 0) {
        std::printf("  DEVICE_ID=0x%02X 04(EN)=0x%02X 05(SEL)=0x%02X 06(ST0)=0x%02X 07(ST1)=0x%02X 12(FN)=0x%02X 17(JK)=0x%02X\n",
                    r.FsaRegs[0], r.FsaRegs[4], r.FsaRegs[5], r.FsaRegs[6], r.FsaRegs[7], r.FsaRegs[0x12], r.FsaRegs[0x17]);
        for (UINT32 i = 0; i < EPIAP_FSA_REG_COUNT; ++i)
            std::printf("%s %02X=%02X%s", i % 8 ? "" : "  regs", i, r.FsaRegs[i], i % 8 == 7 ? "\n" : "");
    }
    std::printf("[UCSI] optional read-only mailbox (0x80330FA4)\n");
    PrintStep("query UCSI", r.UcsiQuery, NtStatusName, true);
    if (r.UcsiAvailable)
        std::printf("  version=0x%08X CCI=0x%08X connected=%u partnerType=%u audioAcc=%s (msg0=0x%08X)\n",
                    r.UcsiVersion, r.UcsiCci, r.UcsiConnected, r.UcsiPartnerType, r.UcsiAudioAccessory ? "YES" : "NO", r.UcsiMessageIn0);
    std::printf("[PM7325] L17 (cdc-vdd-buck, needed for HPHL/HPHR) & L18\n");
    PrintStep("open SPMI", r.OpenSpmi, NtStatusName, true);
    static const char* const states[3] = {"UNKNOWN", "OFF", "ON"};
    for (UINT32 i = 0; i < 2; ++i) {
        const EPIAP_RAIL& a = r.Rail[i];
        std::printf("  L%u (0x%04X): %s, %u mV, EN_CTL=0x%02X\n", 17 + i, a.Page, a.State < 3 ? states[a.State] : "?", a.Millivolts, a.EnCtl);
    }
    PrintGlink(r.Glink);
    std::printf("[LPASS RX] votes 3+4, clocks 0x30E/0x30F (22.5792 MHz), read-only\n");
    PrintAprStep("vote block 3", r.VoteMacro);
    PrintAprStep("vote block 4", r.VoteDcodec);
    PrintAprStep("clock 0x30E on", r.RxMclk);
    PrintAprStep("clock 0x30F on", r.RxNpl);
    PrintStep("map RxReadOnly", r.Map, NtStatusName, true);
    PrintLpassStep("read RX regs", r.Read);
    for (UINT32 i = 0; i < EPIAP_HPH_REG_COUNT; ++i) {
        const EPIAP_MIC_REG& a = r.Regs[i];
        if (!a.Read) std::printf("  0x%08X  --------  %-20s (not reached)\n", a.Address, regNames[i]);
        else std::printf("  0x%08X  %08X  %-20s\n", a.Address, a.Value, regNames[i]);
    }
    PrintAprStep("clock 0x30F off", r.RxNplOff);
    PrintAprStep("clock 0x30E off", r.RxMclkOff);
    PrintAprStep("release block 4", r.DevoteDcodec);
    PrintAprStep("release block 3", r.DevoteMacro);
}

void Print(const EPIAP_FSA_SWITCH_RESULT& r)
{
    static const char* const modes[3] = {"usb", "ctia", "omtp"};
    std::printf("[FSA4480 SWITCH] target=%s (break-before-make)\n", r.Mode < 3 ? modes[r.Mode] : "?");
    PrintStep("open EpiI2c", r.Open, NtStatusName, true);
    PrintStep("probe (0xF1)", r.Probe, FsaStatusName);
    PrintStep("switch + verify", r.Switch, FsaStatusName);
    PrintFsaSnap("before", r.Before);
    PrintFsaSnap("after", r.After);
}

void Print(const EPIAP_HPH_TONE_RESULT& r)
{
    std::printf("[HPH-TONE] %u ms, %d dBFS, %s, HPH gain %u (AFE 0xB030, session 3)\n",
                r.DurationMs, r.AmplitudeDb, r.Mode == EPIAP_FSA_MODE_OMTP ? "omtp" : "ctia", r.Gain);
    PrintSmmu("before", r.SmmuBefore);
    PrintStep("allocate buffer", r.Alloc, NtStatusName, true);
    PrintGlink(r.Glink);
    PrintStep("FSA4480 audio", r.FsaSwitch, FsaStatusName);
    PrintAprStep("vote macro", r.VoteMacro);
    PrintAprStep("vote dcodec", r.VoteDcodec);
    PrintAprStep("RX MCLK 0x30E", r.RxMclk);
    PrintAprStep("RX NPL 0x30F", r.RxNpl);
    PrintLpassStep("RX pins", r.RxPins);
    PrintLpassStep("RX clocks", r.RxClocks);
    PrintLpassStep("SWR RX start", r.RxSwrStart);
    PrintLpassStep("SWR RX enum", r.RxEnumerate);
    std::printf("  TX slave device %u, RX slave device %u\n", r.TxSwrDevice, r.RxSwrDevice);
    PrintLpassStep("WCD9385 HPH", r.HphEnable);
    PrintAprStep("AFE 0xB030 cfg", r.PortConfig);
    PrintAprStep("AFE 0xB030 start", r.PortStart);
    PrintLpassStep("RX interp", r.RxInterp);
    PrintLpassStep("SWR RX ports", r.RxPorts);
    PrintAprStep("ASM open S3", r.AsmOpen);
    PrintAprStep("ASM map", r.AsmMap);
    PrintAprStep("ASM format", r.AsmFormat);
    PrintAprStep("ADM open", r.AdmOpen);
    PrintAprStep("ADM matrix", r.AdmMatrix);
    PrintAprStep("ASM run", r.AsmRun);
    PrintStep("stream", r.Stream, NtStatusName, true);
    std::printf("  periods: %u planned, %u written, %u done, %u errors\n",
                r.PeriodsTotal, r.PeriodsWritten, r.PeriodsDone, r.WriteErrors);
    PrintStep("FSA4480 USB restore", r.FsaRestore, FsaStatusName);
}

void Print(const EPIAP_MIC_RECORD_RESULT& r)
{
    if (r.Channels == 2) std::printf("[RECORD] stereo: left AMIC%u, right AMIC%u", r.Input[0], r.Input[1]);
    else std::printf("[RECORD] mono: AMIC%u", r.Input[0]);
    std::printf(", %u ms, converter gain %u (%.1f dB)\n", r.DurationMs, r.Gain, r.Gain * 1.5);
    PrintSmmu("before", r.SmmuBefore);
    if (!r.SmmuBefore.SafeToMap) {
        std::printf("  refused: nothing was sent to the ADSP and no register was touched\n");
        return;
    }
    PrintStep("allocate buffer", r.Alloc, NtStatusName, true);
    std::printf("  PA 0x%llX, %u bytes, ADSP address 0x%llX%s\n", r.BufferPa, r.BufferBytes, r.DspAddress,
                r.BufferKept ? "  <-- NOT freed, the ADSP may still use it" : "");
    PrintGlink(r.Glink);
    PrintVotes(r.Votes);
    PrintLog(r.Log);
    PrintMicHw(r.Hw, r.Flags);
    std::printf("[AFE/ASM/ADM] port 0xB037, session 2, 48 kHz, S16_LE, %u ch\n", r.Channels);
    PrintAprStep("port config", r.PortConfig);
    PrintAprStep("port start", r.PortStart);
    PrintAprStep("open read V3", r.AsmOpen);
    PrintAprStep("PCM encoder V5", r.AsmEncoder);
    PrintSmmu("before the map command", r.SmmuAtMap);
    PrintAprStep("map buffer", r.AsmMap);
    PrintSmmu("after the map command", r.SmmuMapped);
    PrintAprStep("ADM open V5", r.AdmOpenV5);
    PrintAprStep("ADM open V8", r.AdmOpenV8);
    PrintAprStep("ADM matrix map", r.AdmMatrix);
    PrintAprStep("run", r.AsmRun);
    std::printf("  map handle 0x%08X, COPP %u\n", r.MapHandle, r.CoppId);
    PrintStep("stream", r.Stream, NtStatusName, true);
    PrintSmmu("after the first ADSP write", r.SmmuFirstWrite);
    PrintAprStep("close stream", r.AsmClose);
    PrintAprStep("unmap buffer", r.AsmUnmap);
    PrintAprStep("ADM close", r.AdmClose);
    PrintAprStep("port stop", r.PortStop);
    PrintSmmu("after", r.SmmuAfter);
    if (!r.Stream.Ran) return;
    std::printf("  periods of %u frames: %u queued, %u done, %u before the recording, %u short, %u errors (last status 0x%08X)\n",
                r.PeriodFrames, r.PeriodsQueued, r.PeriodsDone, r.PeriodsSkipped, r.PeriodsShort, r.ReadErrors, r.LastReadStatus);
    std::printf("  READ_DONE: first after %.1f ms, then every %.1f to %.1f ms (10.0 expected), %u time stamp jumps, stream %.1f ms\n",
                r.FirstDoneUs / 1000.0, r.ShortestGapUs / 1000.0, r.LongestGapUs / 1000.0, r.TimeJumps, r.StreamUs / 1000.0);
    std::printf("  => fill pattern: %s (%u periods untouched, %u with damage behind the end, guard pages %s)\n",
                !r.PeriodsDone ? "NOT TESTED" : r.Untouched || r.SlackDamaged || r.GuardDamaged ? "FAILED" : "OK, the ADSP writes reach the buffer",
                r.Untouched, r.SlackDamaged, r.GuardDamaged ? "CHANGED" : "intact");
}

void PrintLevels(const INT16* pcm, UINT32 frames, UINT32 channels, const UINT32 (&input)[2])
{
    std::printf("[LEVELS] %u frames, %.1f ms\n", frames, frames / 48.0);
    for (UINT32 c = 0; c < channels; ++c) {
        const epi::audio::PcmLevels l = epi::audio::MeasurePcm(pcm, frames, channels, c);
        std::printf("  AMIC%u peak %5d (%.1f dBFS), RMS %.1f (%.1f dBFS), DC %.1f, zero samples %u (%.1f %%), clipped %u%s\n",
                    input[c], l.Peak, epi::audio::PcmDb(l.Peak), l.Rms, epi::audio::PcmDb(l.Rms), l.Dc, l.Zeros,
                    100.0 * l.Zeros / frames, l.Clipped, l.Zeros == frames ? "  <-- DIGITAL SILENCE" : "");
    }
}

bool WriteWav(const char* path, const INT16* pcm, UINT32 bytes, UINT32 channels)
{
    UINT8 header[epi::audio::kWavHeaderBytes];
    epi::audio::WavHeader(header, EPIAP_MIC_RATE, static_cast<UINT16>(channels), bytes);
    std::FILE* file = std::fopen(path, "wb");
    if (!file) {
        std::printf("cannot create %s\n", path);
        return false;
    }
    bool ok = std::fwrite(header, 1, sizeof(header), file) == sizeof(header) && std::fwrite(pcm, 1, bytes, file) == bytes;
    ok = std::fclose(file) == 0 && ok;
    std::printf(ok ? "wrote %s, %u bytes\n" : "writing %s failed (%u bytes)\n", path, bytes + static_cast<UINT32>(sizeof(header)));
    return ok;
}

bool Finish(const char* title, const EPIAP_HEADER& h)
{
    std::printf("RESULT %s: 0x%08X %s (%.1f ms)\n", title, static_cast<UINT32>(h.Overall), NtStatusName(h.Overall),
                h.ElapsedUs / 1000.0);
    if (h.Pinned)
        std::printf("WARNING: GLINK has not confirmed the channel close. The driver refuses to stop until it does;\n"
                    "         run \"epiaudioprobe.exe adsp\" to try again before \"sc stop\".\n");
    std::fflush(stdout);
    return h.Overall == 0;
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
    return Finish(title, h);
}

// The samples follow the result structure, so this cannot use Run(). levels: of the first
// channel, may be nullptr.
bool Record(HANDLE device, const EPIAP_MIC_RECORD_INPUT& input, const char* path, epi::audio::PcmLevels* levels = nullptr)
{
    std::printf("\n===== REC =====\n");
    std::fflush(stdout);
    const DWORD size = sizeof(EPIAP_MIC_RECORD_RESULT) + EPIAP_MIC_PCM_BYTES(input.DurationMs, input.Channels);
    const auto buffer = std::make_unique<UINT64[]>(size / sizeof(UINT64) + 1);
    const auto* r = reinterpret_cast<const EPIAP_MIC_RECORD_RESULT*>(buffer.get());
    EPIAP_MIC_RECORD_INPUT in = input;
    DWORD bytes = 0;
    if (!DeviceIoControl(device, IOCTL_EPIAUDIO_MIC_RECORD, &in, sizeof(in), buffer.get(), size, &bytes, nullptr)) {
        std::printf("DeviceIoControl failed: error %lu\n", GetLastError());
        return false;
    }
    if (bytes < sizeof(*r) || r->Header.Magic != EPIAP_MAGIC || r->Header.Version != EPIAP_VERSION || r->Header.Size != bytes ||
        r->PcmOffset != sizeof(*r) || r->PcmBytes != bytes - sizeof(*r) || r->Channels != input.Channels) {
        std::printf("driver and program do not match: %lu bytes, version %u\n", bytes, r->Header.Version);
        return false;
    }
    Print(*r);
    bool saved = false;
    if (r->PcmBytes) {
        const auto* pcm = reinterpret_cast<const INT16*>(r + 1);
        const UINT32 frames = r->PcmBytes / (2 * r->Channels);
        PrintLevels(pcm, frames, r->Channels, r->Input);
        if (levels) *levels = epi::audio::MeasurePcm(pcm, frames, r->Channels, 0);
        saved = WriteWav(path, pcm, r->PcmBytes, r->Channels);
    }
    else std::printf("no samples, no file written\n");
    return Finish("REC", r->Header) && saved;
}

// Each microphone alone, same gain and duration.
bool ScanMics(HANDLE device, const EPIAP_MIC_RECORD_INPUT& input)
{
    constexpr UINT32 amics[] = {1, 3, 5};
    epi::audio::PcmLevels levels[3] = {};
    bool done[3] = {};
    bool ok = true;
    for (UINT32 i = 0; i < 3; ++i) {
        char path[] = "amic0.wav";
        path[4] = static_cast<char>('0' + amics[i]);
        EPIAP_MIC_RECORD_INPUT in = input;
        in.Channels = 1;
        in.Input[0] = amics[i];
        done[i] = Record(device, in, path, &levels[i]);
        ok = done[i] && ok;
        // Without a clean end the next start is not safe.
        if (!done[i]) break;
    }
    std::printf("\n===== MICSCAN: %u ms each, converter gain %u =====\n", input.DurationMs, input.Gain);
    for (UINT32 i = 0; i < 3; ++i) {
        if (done[i])
            std::printf("  AMIC%u  peak %5d (%6.1f dBFS)  RMS %8.1f (%6.1f dBFS)\n", amics[i], levels[i].Peak, epi::audio::PcmDb(levels[i].Peak),
                        levels[i].Rms, epi::audio::PcmDb(levels[i].Rms));
        else std::printf("  AMIC%u  no recording\n", amics[i]);
    }
    std::printf("Compare a run in silence with a run with sound. A microphone that shows the same level in both does not hear.\n");
    return ok;
}

int Usage()
{
    std::printf("Usage: epiaudioprobe.exe [adsp|afe|tfa|pll|smmu|all]\n"
                "       epiaudioprobe.exe tone [receiver|speaker] [duration_ms] [peak_dbfs]\n"
                "       epiaudioprobe.exe [micpower|micvote|micregs]\n"
                "       epiaudioprobe.exe [micswr|miccodec] [cpu0]\n"
                "       epiaudioprobe.exe rec [ms] [mono|stereo] [gain] [out.wav] [amicN|amicN_M] [cpu0]\n"
                "       epiaudioprobe.exe micscan [ms] [gain] [cpu0]\n"
                "       epiaudioprobe.exe headset-probe\n"
                "       epiaudioprobe.exe fsa-audio [usb|ctia|omtp]\n"
                "       epiaudioprobe.exe hph-tone [ms] [peak_dbfs] [ctia|omtp]\n"
                "  adsp  GLINK/APR connection and ADSP service versions\n"
                "  afe   start PRIMARY_MI2S_RX for 100 ms, silent\n"
                "  tfa   reset and identify both TFA9873 amplifiers\n"
                "  pll   bit clock + amplifiers: check CLKS/PLLS with the outputs off\n"
                "  smmu  read the APPS SMMU state of the audio stream; run this before tone\n"
                "  all   adsp, tfa, afe, pll\n"
                "  tone  AUDIBLE: 440 Hz on the top speaker, 554 Hz on the bottom one\n"
                "        defaults: receiver 1500 -24; limits: 100..5000 ms, -60..-12 dBFS\n"
                "Microphones. Run them in this order, each only after a clean run of the one before;\n"
                "save open work first, a wrong LPASS access restarts the phone:\n"
                "  micpower  codec reset pin and rails L17/L18, read only, without the ADSP\n"
                "  micvote   LPASS votes and TX clocks on for 100 ms and off again, no register access\n"
                "  micregs   first LPASS reads: version, LPI pins, TX macro\n"
                "  micswr    start the SoundWire master and find the codec\n"
                "  miccodec  identify and set up the codec, microphone bias on\n"
                "  rec       record to a WAV file; defaults: 3000 mono 6 mic.wav\n"
                "            limits: 100..5000 ms, gain 0..20 in steps of 1.5 dB\n"
                "            amicN: microphone 1, 3 or 5 (default 5); stereo amicN_M: left and right (default amic5_3)\n"
                "  micscan   record AMIC1, AMIC3 and AMIC5 one after the other to amicN.wav and compare the levels;\n"
                "            defaults: 3000 20\n"
                "  cpu0      the other SoundWire command FIFO; only if the codec is found but never answers\n"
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

// "cpu0" may follow as the last argument.
UINT32 ParseFifo(int* argc, char** argv)
{
    if (*argc < 3 || _stricmp(argv[*argc - 1], "cpu0")) return 0;
    --*argc;
    return EPIAP_MIC_FIFO_CPU0;
}

// "amicN" or "amicN_M" may follow as the last argument. False: it is there but wrong.
bool ParseInputs(int* argc, char** argv, UINT32 (&input)[2])
{
    if (*argc < 3 || _strnicmp(argv[*argc - 1], "amic", 4) || std::strchr(argv[*argc - 1], '.')) return true;
    const char* text = argv[--*argc] + 4;
    const auto valid = [](char c) { return c == '1' || c == '3' || c == '5'; };
    if (!valid(text[0])) return false;
    input[0] = static_cast<UINT32>(text[0] - '0');
    if (!text[1]) return true;
    if (text[1] != '_' || !valid(text[2]) || text[3]) return false;
    input[1] = static_cast<UINT32>(text[2] - '0');
    return input[0] != input[1];
}

bool ParseScan(int argc, char** argv, EPIAP_MIC_RECORD_INPUT* in)
{
    long duration = EPIAP_MIC_DEFAULT_MS;
    long gain = EPIAP_MIC_MAX_GAIN;
    if (argc > 4) return false;
    if (argc > 2 && !ParseNumber(argv[2], EPIAP_MIC_MIN_MS, EPIAP_MIC_MAX_MS, &duration)) return false;
    if (argc > 3 && !ParseNumber(argv[3], 0, EPIAP_MIC_MAX_GAIN, &gain)) return false;
    in->DurationMs = static_cast<UINT32>(duration);
    in->Gain = static_cast<UINT32>(gain);
    return true;
}

bool ParseRecord(int argc, char** argv, EPIAP_MIC_RECORD_INPUT* in, const char** path)
{
    UINT32 input[2] = {};
    if (!ParseInputs(&argc, argv, input)) return false;
    long duration = EPIAP_MIC_DEFAULT_MS;
    long gain = EPIAP_MIC_DEFAULT_GAIN;
    *path = "mic.wav";
    in->Channels = 1;
    if (argc > 6) return false;
    if (argc > 2 && !ParseNumber(argv[2], EPIAP_MIC_MIN_MS, EPIAP_MIC_MAX_MS, &duration)) return false;
    if (argc > 3 && !_stricmp(argv[3], "stereo")) in->Channels = 2;
    else if (argc > 3 && _stricmp(argv[3], "mono")) return false;
    if (argc > 4 && !ParseNumber(argv[4], 0, EPIAP_MIC_MAX_GAIN, &gain)) return false;
    if (argc > 5) *path = argv[5];
    if (in->Channels == 1 && input[1]) return false;
    if (in->Channels == 2 && input[0] && !input[1]) return false;
    in->Input[0] = input[0] ? input[0] : 5;
    in->Input[1] = in->Channels == 1 ? 0 : input[1] ? input[1] : 3;
    in->DurationMs = static_cast<UINT32>(duration);
    in->Gain = static_cast<UINT32>(gain);
    return true;
}

bool ParseFsaSwitch(int argc, char** argv, EPIAP_FSA_SWITCH_INPUT* in)
{
    if (argc > 3) return false;
    if (argc == 2 || !_stricmp(argv[2], "usb")) { in->Mode = EPIAP_FSA_MODE_USB; return true; }
    if (!_stricmp(argv[2], "ctia")) { in->Mode = EPIAP_FSA_MODE_CTIA; return true; }
    if (!_stricmp(argv[2], "omtp")) { in->Mode = EPIAP_FSA_MODE_OMTP; return true; }
    return false;
}

bool ParseHphTone(int argc, char** argv, EPIAP_HPH_TONE_INPUT* in)
{
    long duration = 1500;
    long level = -24;
    in->Mode = EPIAP_FSA_MODE_CTIA;
    in->Gain = 0xFFFFFFFFu;
    if (argc > 5) return false;
    if (argc > 2 && !ParseNumber(argv[2], 100, 5000, &duration)) return false;
    if (argc > 3 && !ParseNumber(argv[3], -60, -12, &level)) return false;
    if (argc > 4) {
        if (!_stricmp(argv[4], "ctia")) in->Mode = EPIAP_FSA_MODE_CTIA;
        else if (!_stricmp(argv[4], "omtp")) in->Mode = EPIAP_FSA_MODE_OMTP;
        else return false;
    }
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
    const bool rec = !_stricmp(test, "rec");
    const bool scan = !_stricmp(test, "micscan");
    const bool micSwr = !_stricmp(test, "micswr");
    const bool micCodec = !_stricmp(test, "miccodec");
    const bool headsetProbe = !_stricmp(test, "headset-probe");
    const bool fsaAudio = !_stricmp(test, "fsa-audio");
    const bool hphTone = !_stricmp(test, "hph-tone");
    EPIAP_MIC_RECORD_INPUT recInput = {};
    EPIAP_MIC_BUS_INPUT busInput = {};
    EPIAP_FSA_SWITCH_INPUT fsaInput = {};
    EPIAP_HPH_TONE_INPUT hphInput = {};
    const char* wav = nullptr;
    if (rec || scan || micSwr || micCodec) recInput.Flags = busInput.Flags = ParseFifo(&argc, argv);
    if (tone ? !ParseTone(argc, argv, &toneInput)
             : rec ? !ParseRecord(argc, argv, &recInput, &wav)
             : scan ? !ParseScan(argc, argv, &recInput)
             : fsaAudio ? !ParseFsaSwitch(argc, argv, &fsaInput)
             : hphTone ? !ParseHphTone(argc, argv, &hphInput)
             : argc != 2) return Usage();
    const bool micPower = !_stricmp(test, "micpower");
    const bool micVote = !_stricmp(test, "micvote");
    const bool micRegs = !_stricmp(test, "micregs");
    const bool smmu = !_stricmp(test, "smmu");
    const bool all = !_stricmp(test, "all");
    const bool adsp = all || !_stricmp(test, "adsp");
    const bool tfa = all || !_stricmp(test, "tfa");
    const bool afe = all || !_stricmp(test, "afe");
    const bool pll = all || !_stricmp(test, "pll");
    if (!adsp && !tfa && !afe && !pll && !smmu && !tone && !micPower && !micVote && !micRegs && !micSwr && !micCodec && !rec && !scan &&
        !headsetProbe && !fsaAudio && !hphTone)
        return Usage();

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
    if (micPower) ok = Run<EPIAP_MIC_POWER_RESULT>(device, "MICPOWER", IOCTL_EPIAUDIO_MIC_POWER) && ok;
    if (micVote) ok = Run<EPIAP_MIC_VOTE_RESULT>(device, "MICVOTE", IOCTL_EPIAUDIO_MIC_VOTE) && ok;
    if (micRegs) ok = Run<EPIAP_MIC_REGS_RESULT>(device, "MICREGS", IOCTL_EPIAUDIO_MIC_REGS) && ok;
    if (micSwr) ok = Run<EPIAP_MIC_BUS_RESULT>(device, "MICSWR", IOCTL_EPIAUDIO_MIC_SWR, &busInput, sizeof(busInput)) && ok;
    if (micCodec) ok = Run<EPIAP_MIC_BUS_RESULT>(device, "MICCODEC", IOCTL_EPIAUDIO_MIC_CODEC, &busInput, sizeof(busInput)) && ok;
    if (rec) ok = Record(device, recInput, wav) && ok;
    if (scan) ok = ScanMics(device, recInput) && ok;
    if (headsetProbe) ok = Run<EPIAP_HEADSET_PROBE_RESULT>(device, "HEADSET-PROBE", IOCTL_EPIAUDIO_HEADSET_PROBE) && ok;
    if (fsaAudio) ok = Run<EPIAP_FSA_SWITCH_RESULT>(device, "FSA-AUDIO", IOCTL_EPIAUDIO_FSA_SWITCH, &fsaInput, sizeof(fsaInput)) && ok;
    if (hphTone) ok = Run<EPIAP_HPH_TONE_RESULT>(device, "HPH-TONE", IOCTL_EPIAUDIO_HPH_TONE, &hphInput, sizeof(hphInput)) && ok;
    CloseHandle(device);
    return ok ? 0 : 1;
}
