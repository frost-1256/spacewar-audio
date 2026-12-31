// SPDX-License-Identifier: MIT
//
// epivoiceprobe.exe (Akatsuki Project, Stage 3C):
// Standalone ARM64 CLI probe for EpiAudio.sys Q6Voice (\\.\EpiAudioVoice).
// Tests ("lpass", "apr_audio_svc") MVM/CVS/CVP CVD V2 session lifecycle and
// handset/speaker routing safely on silicon.

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <winioctl.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "epi_audio_voice_ioctl.h"

namespace {

const char* AprStatusName(INT32 code)
{
    static const char* const names[] = {"OK", "INVALID_PARAM", "NOT_READY", "BUSY", "SEND_FAILED",
                                        "TIMEOUT", "DISCONNECTED", "DSP_ERROR", "BAD_RESPONSE"};
    return code >= 0 && code < static_cast<INT32>(ARRAYSIZE(names)) ? names[code] : "?";
}

const char* NtStatusName(INT32 code)
{
    switch (static_cast<UINT32>(code)) {
    case 0x00000000: return "STATUS_SUCCESS";
    case 0x80000011: return "STATUS_DEVICE_BUSY";
    case 0xC0000001: return "STATUS_UNSUCCESSFUL";
    case 0xC000000D: return "STATUS_INVALID_PARAMETER";
    case 0xC0000022: return "STATUS_ACCESS_DENIED";
    case 0xC0000023: return "STATUS_BUFFER_TOO_SMALL";
    case 0xC000009A: return "STATUS_INSUFFICIENT_RESOURCES";
    case 0xC00000A3: return "STATUS_DEVICE_NOT_READY";
    case 0xC00000B5: return "STATUS_IO_TIMEOUT";
    case 0xC0000184: return "STATUS_INVALID_DEVICE_STATE";
    case 0xC0000185: return "STATUS_IO_DEVICE_ERROR";
    default: return "see ntstatus.h";
    }
}

const char* StepName(UINT32 step)
{
    switch (step) {
    case EPIAV_STEP_NONE: return "none";
    case EPIAV_STEP_INTERLOCK: return "interlock";
    case EPIAV_STEP_AFE_HUB: return "afe-hub";
    case EPIAV_STEP_PINS: return "tlmm-pins";
    case EPIAV_STEP_AFE_RX: return "afe-rx(0x1000)";
    case EPIAV_STEP_TFA: return "tfa9873";
    case EPIAV_STEP_LPASS_POWER: return "lpass-power";
    case EPIAV_STEP_CODEC: return "wcd9385";
    case EPIAV_STEP_AFE_TX: return "afe-tx(0xB037)";
    case EPIAV_STEP_GLINK_START: return "glink-start";
    case EPIAV_STEP_GLINK_CONNECT: return "glink-connect";
    case EPIAV_STEP_CVD_VERSION: return "cvd-version";
    case EPIAV_STEP_MVM_CREATE: return "mvm-create";
    case EPIAV_STEP_CVS_CREATE: return "cvs-create";
    case EPIAV_STEP_CVP_CREATE: return "cvp-create";
    case EPIAV_STEP_MVM_NETWORK: return "mvm-cal-network";
    case EPIAV_STEP_MVM_ATTACH_CVS: return "mvm-attach-cvs";
    case EPIAV_STEP_MVM_ATTACH_CVP: return "mvm-attach-cvp";
    case EPIAV_STEP_CVP_ENABLE: return "cvp-enable";
    case EPIAV_STEP_MVM_START: return "mvm-start-voice";
    case EPIAV_STEP_SET_MUTE: return "set-tx-mute";
    case EPIAV_STEP_SET_VOLUME: return "set-rx-volume";
    case EPIAV_STEP_SET_ROUTE: return "set-route";
    case EPIAV_STEP_RUNNING: return "running";
    case EPIAV_STEP_MVM_STOP: return "mvm-stop-voice";
    case EPIAV_STEP_MVM_DETACH_CVP: return "mvm-detach-cvp";
    case EPIAV_STEP_CVP_DISABLE: return "cvp-disable";
    case EPIAV_STEP_CVP_DESTROY: return "cvp-destroy";
    case EPIAV_STEP_MVM_DETACH_CVS: return "mvm-detach-cvs";
    case EPIAV_STEP_CVS_DESTROY: return "cvs-destroy";
    case EPIAV_STEP_MVM_DESTROY: return "mvm-destroy";
    case EPIAV_STEP_GLINK_STOP: return "glink-stop";
    case EPIAV_STEP_CVP_DEV_CH: return "cvp-dev-ch";
    case EPIAV_STEP_CVP_MEDIA_FMT: return "cvp-media-fmt";
    case EPIAV_STEP_CVP_TOPO_COMMIT: return "cvp-topo-commit";
    case EPIAV_STEP_MVM_MEDIA_TYPE: return "mvm-cal-media-type";
    case EPIAV_STEP_MVM_DUAL_CONTROL: return "mvm-dual-control";
    case EPIAV_STEP_CVP_CH_INFO_V2: return "cvp-ch-info-v2";
    case EPIAV_STEP_CVP_MFC: return "cvp-mfc";
    case EPIAV_STEP_CVP_MUTE: return "cvp-mute";
    default: return "?";
    }
}

void PrintProbeStep(const char* label, const EPIAUDIO_VOICE_STEP& s, bool ntStatus)
{
    if (!s.Ran) {
        std::printf("  %-18s (not reached)\n", label);
        return;
    }
    if (ntStatus) {
        std::printf("  %-18s 0x%08X %-26s\n", label, static_cast<unsigned>(s.Code), NtStatusName(s.Code));
    } else {
        std::printf("  %-18s %-2d %-14s op=0x%08X dsp=0x%08X\n", label, s.Code, AprStatusName(s.Code), s.Opcode,
                    s.DspStatus);
    }
}

void PrintProbe(const EPIAUDIO_VOICE_PROBE_RESULT& r)
{
    std::printf("[VOICE PROBE] session=%u (%s) channel=lpass/apr_audio_svc\n",
                r.SessionId, r.SessionId == EPIAV_SESSION_MMODE2 ? "VoiceMMode2 11DC5000" : "VoiceMMode1 11C05000");
    std::printf("  overall: 0x%08X (%s)  pinned=%u  elapsed=%.3f ms\n",
                static_cast<unsigned>(r.Overall), NtStatusName(r.Overall), r.Pinned, r.ElapsedUs / 1000.0);
    std::printf("  CVD version: \"%s\" (int=%u)  used_cvp_v3=%u\n", r.CvdVersion, r.CvdIntVersion, r.UsedCvpV3);
    std::printf("  handles: MVM=0x%04X  CVS=0x%04X  CVP=0x%04X\n", r.MvmHandle, r.CvsHandle, r.CvpHandle);
    PrintProbeStep("glink start", r.GlinkStart, true);
    PrintProbeStep("glink connect", r.GlinkConnect, true);
    PrintProbeStep("cvd version", r.CvdQuery, false);
    PrintProbeStep("mvm create", r.MvmCreate, false);
    PrintProbeStep("cvs create", r.CvsCreate, false);
    PrintProbeStep("cvp create v3", r.CvpCreateV3, false);
    PrintProbeStep("cvp create v2", r.CvpCreateV2, false);
    PrintProbeStep("cvp destroy", r.CvpDestroy, false);
    PrintProbeStep("cvs destroy", r.CvsDestroy, false);
    PrintProbeStep("mvm destroy", r.MvmDestroy, false);
    PrintProbeStep("glink stop", r.GlinkStop, true);
}

void PrintCvpProbe(const EPIAUDIO_VOICE_CVP_PROBE_RESULT& r)
{
    std::printf("[CVP PROBE] session=%u flags=0x%04X channel=lpass/apr_audio_svc\n", r.SessionId, r.Flags);
    std::printf("  overall: 0x%08X (%s)  elapsed=%.3f ms  used_cvp_v3=%u  cvd=\"%s\" (int=%u)  cvp_api=%u\n",
                static_cast<unsigned>(r.Overall), NtStatusName(r.Overall), r.ElapsedUs / 1000.0,
                r.UsedCvpV3, r.CvdVersion, r.CvdIntVersion, r.CvpApiVersion);
    std::printf("  cfg: tx_topo=0x%08X rx_topo=0x%08X profile=0x%08X mode=0x%08X ec_ref=0x%04X tx_port=0x%04X rx_port=0x%04X\n",
                r.EffectiveTxTopo, r.EffectiveRxTopo, r.EffectiveProfile, r.EffectiveMode,
                r.EffectiveEcRef, r.EffectiveTxPort, r.EffectiveRxPort);
    std::printf("  handles: MVM=0x%04X  CVP=0x%04X\n", r.MvmHandle, r.CvpHandle);
    PrintProbeStep("glink acquire", r.GlinkAcquire, true);
    PrintProbeStep("cvd version", r.CvdQuery, false);
    PrintProbeStep("mvm create", r.MvmCreate, false);
    PrintProbeStep("mvm dual-ctl", r.DualControl, false);
    PrintProbeStep("cvp create", r.CvpCreate, false);
    PrintProbeStep("cvp dev-ch", r.DevCh, false);
    PrintProbeStep("cvp media-fmt tx", r.MediaFmtTx, false);
    PrintProbeStep("cvp media-fmt rx", r.MediaFmtRx, false);
    PrintProbeStep("cvp topo-commit", r.TopoCommit, false);
    PrintProbeStep("cvp mfc-mixer", r.MfcMixer, false);
    PrintProbeStep("cvp mfc-cfg", r.MfcCfg, false);
    PrintProbeStep("mvm cal-net", r.MvmCalNet, false);
    PrintProbeStep("cvp enable", r.CvpEnable, false);
    PrintProbeStep("mvm attach-cvp", r.MvmAttachCvp, false);
    PrintProbeStep("mvm detach-cvp", r.MvmDetachCvp, false);
    PrintProbeStep("cvp disable", r.CvpDisable, false);
    PrintProbeStep("cvp destroy", r.CvpDestroy, false);
    PrintProbeStep("mvm destroy", r.MvmDestroy, false);
    PrintProbeStep("glink release", r.GlinkRelease, true);
}

void PrintStatus(const char* title, const EPIAUDIO_VOICE_STATUS& s)
{
    std::printf("[%s] overall=0x%08X (%s)\n", title, static_cast<unsigned>(s.Overall), NtStatusName(s.Overall));
    std::printf("  active=%u  session=%u (%s)  route=%s  tx_mute=%u  rx_vol=%u\n",
                s.Active, s.SessionId, s.SessionId == EPIAV_SESSION_MMODE2 ? "11DC5000" : "11C05000",
                s.Route == EPIAV_ROUTE_SPEAKER ? "speaker(0x34+0x35)" : "handset(0x34-only)",
                s.TxMute, s.RxVolumeStep);
    std::printf("  refs: interlock=%ld  afe_hub=%u  hw_ready=%u  voice_glink=%u  pinned=%u  cvp_v3=%u\n",
                s.VoiceRefCount, s.AfeHubJoined, s.HwReady, s.VoiceGlinkOpen, s.Pinned, s.UsedCvpV3);
    std::printf("  handles: MVM=0x%04X  CVS=0x%04X  CVP=0x%04X  cvd=\"%s\" (int=%u)  cvp_api=%u\n",
                s.MvmHandle, s.CvsHandle, s.CvpHandle, s.CvdVersion, s.CvdIntVersion, s.CvpApiVersion);
    std::printf("  last: step=%u (%s)  op=0x%08X  code=%d (%s)  dsp=0x%08X\n",
                s.LastStep, StepName(s.LastStep), s.LastOpcode, s.LastAprStatus,
                AprStatusName(s.LastAprStatus), s.LastDspStatus);
    std::printf("  dsp(FFFFFFFF=skip): dual=0x%X devch=0x%X fmtrx=0x%X fmttx=0x%X commit=0x%X mfcmix=0x%X mfccfg=0x%X\n",
                s.DualControlDsp, s.DevChDsp, s.MediaFmtRxDsp, s.MediaFmtTxDsp, s.TopoCommitDsp, s.MfcMixerDsp, s.MfcCfgDsp);
    std::printf("  dsp(mute/vol):      cvp_rx=0x%X cvp_tx=0x%X cvs_tx=0x%X vol=0x%X\n",
                s.CvpMuteRxDsp, s.CvpMuteTxDsp, s.CvsMuteDsp, s.VolStepDsp);
    std::printf("  stats: starts=%u  updates=%u  stops=%u  errors=%u  start_ms=%u  stop_ms=%u\n",
                s.Starts, s.Updates, s.Stops, s.Errors, s.StartMs, s.StopMs);
    std::printf("  hw: codec=0x%04X var=%u  votes_left=0x%X  safety_resets=%u\n",
                s.CodecId, s.Variant, s.VotesLeft, s.SafetyResets);
    std::printf("  tfa pwr(00): top=0x%04X bot=0x%04X  st0(10): top=0x%04X bot=0x%04X  st1(11): top=0x%04X bot=0x%04X  man(14): top=0x%04X bot=0x%04X\n",
                s.AmpPwr[0], s.AmpPwr[1], s.AmpStatus0[0], s.AmpStatus0[1],
                s.AmpStatus1[0], s.AmpStatus1[1], s.AmpManState[0], s.AmpManState[1]);
}

bool ParseU32(const char* text, UINT32 low, UINT32 high, UINT32* out)
{
    char* end = nullptr;
    const unsigned long v = std::strtoul(text, &end, 10);
    if (end == text || *end || v < low || v > high) return false;
    *out = static_cast<UINT32>(v);
    return true;
}

bool ParseSession(const char* text, UINT32* out)
{
    if (!_stricmp(text, "mmode1") || !std::strcmp(text, "0")) { *out = EPIAV_SESSION_MMODE1; return true; }
    if (!_stricmp(text, "mmode2") || !std::strcmp(text, "1")) { *out = EPIAV_SESSION_MMODE2; return true; }
    return false;
}

bool ParseRoute(const char* text, UINT32* out)
{
    if (!_stricmp(text, "handset")) { *out = EPIAV_ROUTE_HANDSET; return true; }
    if (!_stricmp(text, "speaker")) { *out = EPIAV_ROUTE_SPEAKER; return true; }
    return false;
}

bool ParseMute(const char* text, UINT32* out)
{
    if (!_stricmp(text, "mute") || !_stricmp(text, "on") || !std::strcmp(text, "1")) { *out = 1; return true; }
    if (!_stricmp(text, "unmute") || !_stricmp(text, "off") || !std::strcmp(text, "0")) { *out = 0; return true; }
    return false;
}

bool ParseHexOrDec(const char* text, UINT32* out)
{
    char* end = nullptr;
    const unsigned long v = std::strtoul(text, &end, 0);
    if (end == text || *end) return false;
    *out = static_cast<UINT32>(v);
    return true;
}

bool ParseOverrideArgs(int argc, char** argv, int startIdx, EPIAUDIO_VOICE_START_INPUT* in)
{
    for (int i = startIdx; i < argc;) {
        if (!_stricmp(argv[i], "--tx-topo") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->TxTopologyId)) i += 2;
        else if (!_stricmp(argv[i], "--rx-topo") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->RxTopologyId)) i += 2;
        else if (!_stricmp(argv[i], "--profile") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->ProfileId)) i += 2;
        else if (!_stricmp(argv[i], "--mode") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->VocprocMode)) i += 2;
        else if (!_stricmp(argv[i], "--ec-ref") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->EcRefPortId)) i += 2;
        else if (!_stricmp(argv[i], "--tx-port") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->TxPortId)) i += 2;
        else if (!_stricmp(argv[i], "--rx-port") && i + 1 < argc && ParseHexOrDec(argv[i + 1], &in->RxPortId)) i += 2;
        else if (!_stricmp(argv[i], "--session") && i + 1 < argc && ParseSession(argv[i + 1], &in->SessionId)) i += 2;
        else if (!_stricmp(argv[i], "--v2")) { in->Flags |= EPIAV_FLAG_USE_CVP_V2; i++; }
        else if (!_stricmp(argv[i], "--skip-ec")) { in->Flags |= EPIAV_FLAG_SKIP_EC_REF; i++; }
        else if (!_stricmp(argv[i], "--dev-ch")) { in->Flags |= EPIAV_FLAG_SEND_DEV_CH; i++; }
        else if (!_stricmp(argv[i], "--media-fmt")) { in->Flags |= EPIAV_FLAG_SEND_MEDIA_FMT; i++; }
        else if (!_stricmp(argv[i], "--topo-commit")) { in->Flags |= EPIAV_FLAG_SEND_TOPO_COMMIT; i++; }
        else if (!_stricmp(argv[i], "--attach-first")) { in->Flags |= EPIAV_FLAG_ATTACH_BEFORE_ENABLE; i++; }
        else if (!_stricmp(argv[i], "--cal-first")) { in->Flags |= EPIAV_FLAG_SET_CAL_BEFORE_EN; i++; }
        else if (!_stricmp(argv[i], "--best-effort")) { in->Flags |= EPIAV_FLAG_BEST_EFFORT_PRE_EN; i++; }
        else if (!_stricmp(argv[i], "--rx16")) { in->Flags |= EPIAV_FLAG_RX_FMT_16BIT; i++; }
        else if (!_stricmp(argv[i], "--with-mvm")) { in->Flags |= EPIAV_FLAG_PROBE_WITH_MVM; i++; }
        else if (!_stricmp(argv[i], "--attach-stream")) { in->Flags |= EPIAV_FLAG_ATTACH_STREAM; i++; }
        else if (!_stricmp(argv[i], "--set-cal-net")) { in->Flags |= EPIAV_FLAG_SET_CAL_NET; i++; }
        else if (!_stricmp(argv[i], "--skip-dual-ctl")) { in->Flags |= EPIAV_FLAG_SKIP_DUAL_CONTROL; i++; }
        else if (!_stricmp(argv[i], "--ch-info-v2")) { in->Flags |= EPIAV_FLAG_FORCE_CH_INFO_V2; i++; }
        else if (!_stricmp(argv[i], "--legacy-fmt")) { in->Flags |= EPIAV_FLAG_FORCE_LEGACY_FMT; i++; }
        else if (!_stricmp(argv[i], "--mfc")) { in->Flags |= EPIAV_FLAG_SEND_MFC; i++; }
        else return false;
    }
    return true;
}

int Usage()
{
    std::printf("Usage: epivoiceprobe.exe probe [mmode1|mmode2]\n"
                "       epivoiceprobe.exe cvp-probe [mmode1|mmode2] [override flags...]\n"
                "       epivoiceprobe.exe start [mmode1|mmode2] [handset|speaker] [mute|unmute] [vol_0_100] [override flags...]\n"
                "       (stock HAL volume steps: 0=loudest, 7=quietest)\n"
                "       epivoiceprobe.exe update [route handset|speaker] [mute on|off] [vol 0..100]\n"
                "       epivoiceprobe.exe stop\n"
                "       epivoiceprobe.exe status\n"
                "Override flags: --tx-topo HEX --rx-topo HEX --profile HEX --mode HEX --ec-ref HEX\n"
                "                --tx-port HEX --rx-port HEX --v2 --skip-ec --dev-ch --media-fmt\n"
                "                --topo-commit --attach-first --cal-first --best-effort --rx16 --with-mvm\n"
                "                --attach-stream --set-cal-net --skip-dual-ctl --ch-info-v2 --legacy-fmt --mfc\n"
                "Exit code: 0 success, 1 driver/APR failure, 2 usage or device not available.\n");
    return 2;
}

template <class Out>
bool CallIoctl(HANDLE dev, DWORD code, const void* inBuf, DWORD inLen, Out* out)
{
    DWORD bytes = 0;
    std::memset(out, 0, sizeof(*out));
    if (!DeviceIoControl(dev, code, const_cast<void*>(inBuf), inLen, out, sizeof(*out), &bytes, nullptr)) {
        std::printf("DeviceIoControl(0x%08lX) failed: Win32 error %lu\n", code, GetLastError());
        return false;
    }
    if (bytes != sizeof(*out) || out->Magic != EPIAV_MAGIC || out->Version != EPIAV_VERSION || out->Size != sizeof(*out)) {
        std::printf("unexpected response framing: bytes=%lu magic=0x%08X ver=%u size=%u\n",
                    bytes, out->Magic, out->Version, out->Size);
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2) return Usage();
    const char* cmd = argv[1];

    EPIAUDIO_VOICE_PROBE_INPUT probeIn = {EPIAV_SESSION_MMODE1};
    EPIAUDIO_VOICE_START_INPUT startIn = {};
    startIn.SessionId = EPIAV_SESSION_MMODE1;
    startIn.Route = EPIAV_ROUTE_HANDSET;
    startIn.TxMute = 0;
    startIn.RxVolumeStep = 50;
    EPIAUDIO_VOICE_UPDATE_INPUT updIn = {};

    enum class Action { Probe, CvpProbe, Start, Update, Stop, Status } action;
    if (!_stricmp(cmd, "probe")) {
        action = Action::Probe;
        if (argc > 3 || (argc == 3 && !ParseSession(argv[2], &probeIn.SessionId))) return Usage();
    } else if (!_stricmp(cmd, "cvp-probe")) {
        action = Action::CvpProbe;
        int optStart = 2;
        if (argc > 2 && argv[2][0] != '-') {
            if (!ParseSession(argv[2], &startIn.SessionId)) return Usage();
            optStart = 3;
        }
        if (!ParseOverrideArgs(argc, argv, optStart, &startIn)) return Usage();
    } else if (!_stricmp(cmd, "start")) {
        action = Action::Start;
        int i = 2;
        if (i < argc && argv[i][0] != '-') { if (!ParseSession(argv[i++], &startIn.SessionId)) return Usage(); }
        if (i < argc && argv[i][0] != '-') { if (!ParseRoute(argv[i++], &startIn.Route)) return Usage(); }
        if (i < argc && argv[i][0] != '-') { if (!ParseMute(argv[i++], &startIn.TxMute)) return Usage(); }
        if (i < argc && argv[i][0] != '-') { if (!ParseU32(argv[i++], 0, 100, &startIn.RxVolumeStep)) return Usage(); }
        if (!ParseOverrideArgs(argc, argv, i, &startIn)) return Usage();
    } else if (!_stricmp(cmd, "update")) {
        action = Action::Update;
        for (int i = 2; i < argc;) {
            if (!_stricmp(argv[i], "route") && i + 1 < argc && ParseRoute(argv[i + 1], &updIn.Route)) {
                updIn.Mask |= EPIAV_UPD_ROUTE;
                i += 2;
            } else if (!_stricmp(argv[i], "mute") && i + 1 < argc && ParseMute(argv[i + 1], &updIn.TxMute)) {
                updIn.Mask |= EPIAV_UPD_TX_MUTE;
                i += 2;
            } else if (!_stricmp(argv[i], "vol") && i + 1 < argc && ParseU32(argv[i + 1], 0, 100, &updIn.RxVolumeStep)) {
                updIn.Mask |= EPIAV_UPD_RX_VOLUME;
                i += 2;
            } else {
                return Usage();
            }
        }
        if (!updIn.Mask) return Usage();
    } else if (!_stricmp(cmd, "stop") && argc == 2) {
        action = Action::Stop;
    } else if (!_stricmp(cmd, "status") && argc == 2) {
        action = Action::Status;
    } else {
        return Usage();
    }

    HANDLE dev = CreateFileW(EPIAV_WIN32_NAME, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (dev == INVALID_HANDLE_VALUE) {
        const DWORD err = GetLastError();
        std::printf("cannot open %ls: Win32 error %lu%s\n", EPIAV_WIN32_NAME, err,
                    err == ERROR_FILE_NOT_FOUND ? " (is EpiAudio.sys v1.3+ loaded?)"
                    : err == ERROR_ACCESS_DENIED ? " (run as administrator)" : "");
        return 2;
    }

    bool ok = false;
    switch (action) {
    case Action::Probe: {
        EPIAUDIO_VOICE_PROBE_RESULT res = {};
        if (CallIoctl(dev, IOCTL_EPIAUDIO_VOICE_PROBE, &probeIn, sizeof(probeIn), &res)) {
            PrintProbe(res);
            ok = res.Overall == 0;
        }
        break;
    }
    case Action::CvpProbe: {
        EPIAUDIO_VOICE_CVP_PROBE_RESULT res = {};
        if (CallIoctl(dev, IOCTL_EPIAUDIO_VOICE_CVP_PROBE, &startIn, sizeof(startIn), &res)) {
            PrintCvpProbe(res);
            ok = res.Overall == 0;
        }
        break;
    }
    case Action::Start: {
        EPIAUDIO_VOICE_STATUS st = {};
        if (CallIoctl(dev, IOCTL_EPIAUDIO_VOICE_START, &startIn, sizeof(startIn), &st)) {
            PrintStatus("VOICE START", st);
            ok = st.Overall == 0;
        }
        break;
    }
    case Action::Update: {
        EPIAUDIO_VOICE_STATUS st = {};
        if (CallIoctl(dev, IOCTL_EPIAUDIO_VOICE_UPDATE, &updIn, sizeof(updIn), &st)) {
            PrintStatus("VOICE UPDATE", st);
            ok = st.Overall == 0;
        }
        break;
    }
    case Action::Stop: {
        EPIAUDIO_VOICE_STATUS st = {};
        if (CallIoctl(dev, IOCTL_EPIAUDIO_VOICE_STOP, nullptr, 0, &st)) {
            PrintStatus("VOICE STOP", st);
            ok = st.Overall == 0;
        }
        break;
    }
    case Action::Status: {
        EPIAUDIO_VOICE_STATUS st = {};
        if (CallIoctl(dev, IOCTL_EPIAUDIO_VOICE_STATUS, nullptr, 0, &st)) {
            PrintStatus("VOICE STATUS", st);
            ok = st.Overall == 0;
        }
        break;
    }
    }

    CloseHandle(dev);
    return ok ? 0 : 1;
}
