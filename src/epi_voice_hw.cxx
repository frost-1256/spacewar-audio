// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_voice_hw.hxx"

namespace epi {
namespace audio {
namespace {

constexpr UINT32 kVoiceClockSettleMs = 20;
constexpr UINT32 kVoiceTeardownMs = 1000;
constexpr UINT32 kVoiceAmicLeft = kActiveAudioSocProfile.voiceAmicLeft;
constexpr UINT32 kVoiceAmicRight = kActiveAudioSocProfile.voiceAmicRight;

UINT64 VoiceNowUs()
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    const UINT64 ticks = static_cast<UINT64>(counter.QuadPart);
    const UINT64 rate = static_cast<UINT64>(frequency.QuadPart);
    return ticks / rate * 1000000 + ticks % rate * 1000000 / rate;
}

UINT64 VoiceNowMs()
{
    return VoiceNowUs() / 1000;
}

LONG VoiceLoad(const volatile LONG* value)
{
    return InterlockedCompareExchange(const_cast<volatile LONG*>(value), 0, 0);
}

bool VoiceMayHaveRun(EPI_APR_STATUS status)
{
    return status == EPI_APR_OK || status == EPI_APR_TIMEOUT || status == EPI_APR_DISCONNECTED ||
           status == EPI_APR_BAD_RESPONSE;
}

void CopyCvdVersion(char (&dst)[EPI_VSS_CVD_VERSION_MAX], const char* src)
{
    RtlZeroMemory(dst, sizeof(dst));
    if (!src) return;
    for (UINT32 i = 0; i < EPI_VSS_CVD_VERSION_MAX - 1 && src[i]; ++i) dst[i] = src[i];
}

void FillStep(EPIAUDIO_VOICE_STEP* step, UINT32 opcode, INT32 code, UINT32 dspStatus = 0)
{
    step->Ran = 1;
    step->Code = code;
    step->DspStatus = dspStatus;
    step->Opcode = opcode;
}

class VoiceMutexGuard {
public:
    explicit VoiceMutexGuard(KMUTEX* mutex) : mutex_(mutex)
    {
        (void)KeWaitForSingleObject(mutex_, Executive, KernelMode, FALSE, nullptr);
    }
    ~VoiceMutexGuard() { (void)KeReleaseMutex(mutex_, FALSE); }
    VoiceMutexGuard(const VoiceMutexGuard&) = delete;
    VoiceMutexGuard& operator=(const VoiceMutexGuard&) = delete;

private:
    KMUTEX* mutex_;
};

} // namespace

// ---------------------------------------------------------------------------------------
// Init and GLINK / APR callbacks
// ---------------------------------------------------------------------------------------
void VoiceController::Init(AprHub* hub, VoiceInterlock* interlock, const VoiceHostCallbacks& callbacks)
{
    hub_ = hub;
    interlock_ = interlock;
    callbacks_ = callbacks;
    KeInitializeMutex(&mutex_, 0);
    bus_.Startup(VoiceNowMs() * 1000);
}

void VoiceController::OnAprLost()
{
    InterlockedExchange(&powered_, 0);
}

bool VoiceController::MayTouch(void* context)
{
    const auto* self = static_cast<const VoiceController*>(context);
    return VoiceLoad(&self->powered_) != 0 && self->hub_ && !self->hub_->Lost(self);
}

void VoiceController::RecordStep(UINT32 step, UINT32 opcode, INT32 code, UINT32 dspStatus)
{
    lastStep_ = step;
    lastOpcode_ = opcode;
    lastAprStatus_ = code;
    lastDspStatus_ = dspStatus;
}

void VoiceController::RecordApr(UINT32 step, UINT32 opcode, EPI_APR_STATUS status, UINT32 dspStatus)
{
    RecordStep(step, opcode, static_cast<INT32>(status), dspStatus);
}

bool VoiceController::VoiceCmd(void* packet, UINT32 size)
{
    if (!size || !afeJoined_ || !hub_) return false;
    return hub_->Command(this, packet, size, &slowAfeDsp_);
}

// ---------------------------------------------------------------------------------------
// Non-destructive probe: acquires AprHub session 4 on "lpass/apr_audio_svc" and verifies
// CVD V2 MVM/CVS/CVP session create & destroy.
// ---------------------------------------------------------------------------------------
NTSTATUS VoiceController::Probe(UINT32 sessionId, EPIAUDIO_VOICE_PROBE_RESULT* out)
{
    if (!out || !IsValidVoiceSessionId(sessionId)) return STATUS_INVALID_PARAMETER;
    VoiceMutexGuard guard(&mutex_);
    RtlZeroMemory(out, sizeof(*out));
    out->Magic = EPIAV_MAGIC;
    out->Version = EPIAV_VERSION;
    out->Size = sizeof(*out);
    out->SessionId = sessionId;

    if (active_ || interlockHeld_ || afeJoined_) {
        out->Overall = STATUS_DEVICE_BUSY;
        return STATUS_SUCCESS;
    }
    if (!hub_) {
        out->Overall = STATUS_DEVICE_NOT_READY;
        return STATUS_SUCCESS;
    }

    const UINT64 beginUs = VoiceNowUs();
    AprAcquire acq = {};
    NTSTATUS overall = hub_->Acquire(this, kVoiceAfeSession, nullptr, &acq);
    if (acq.Step == AprStep::Glink) {
        FillStep(&out->GlinkStart, 0, acq.Code);
    } else if (acq.Step == AprStep::Connect) {
        FillStep(&out->GlinkStart, 0, STATUS_SUCCESS);
        FillStep(&out->GlinkConnect, 0, acq.Code);
    } else {
        FillStep(&out->GlinkStart, 0, STATUS_SUCCESS);
        FillStep(&out->GlinkConnect, 0, STATUS_SUCCESS);
    }

    EpiQ6Apr* apr = &hub_->Apr();
    UINT16 mvm = 0;
    UINT16 cvs = 0;
    UINT16 cvp = 0;
    bool useV3 = true;

    if (NT_SUCCESS(overall)) {
        char cvdVer[EPI_VSS_CVD_VERSION_MAX] = {};
        UINT32 cvdInt = 0;
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceGetCvdVersion(apr, sessionId, cvdVer, &cvdInt, &dsp);
        FillStep(&out->CvdQuery, EPI_VSS_IMVM_CMD_GET_CVD_VERSION, static_cast<INT32>(st), dsp);
        if (st == EPI_APR_OK) {
            CopyCvdVersion(out->CvdVersion, cvdVer);
            out->CvdIntVersion = cvdInt;
            if (cvdInt > 0 && cvdInt <= 2) useV3 = false;
        }
    }

    if (NT_SUCCESS(overall)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceCreateMvmSession(apr, sessionId, &mvm, &dsp);
        FillStep(&out->MvmCreate, EPI_VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION, static_cast<INT32>(st), dsp);
        out->MvmHandle = mvm;
        if (st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }

    if (NT_SUCCESS(overall)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceCreateCvsSession(apr, sessionId, &cvs, &dsp);
        FillStep(&out->CvsCreate, EPI_VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION, static_cast<INT32>(st), dsp);
        out->CvsHandle = cvs;
        if (st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }

    if (NT_SUCCESS(overall)) {
        UINT32 dsp = 0;
        EPI_APR_STATUS st = EPI_APR_DSP_ERROR;
        if (useV3) {
            st = EpiVoiceCreateCvpSession(apr, sessionId, kActiveAudioSocProfile.voiceTxPortId, kActiveAudioSocProfile.voiceRxPortId,
                                          TRUE, &cvp, &dsp);
            FillStep(&out->CvpCreateV3, EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3, static_cast<INT32>(st), dsp);
            if (st == EPI_APR_OK) out->UsedCvpV3 = 1;
        }
        // Fallback to V2 only on definite refusal or when CVD version <= 2.1.
        if (!useV3 || st == EPI_APR_DSP_ERROR) {
            dsp = 0;
            st = EpiVoiceCreateCvpSession(apr, sessionId, kActiveAudioSocProfile.voiceTxPortId, kActiveAudioSocProfile.voiceRxPortId,
                                          FALSE, &cvp, &dsp);
            FillStep(&out->CvpCreateV2, EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2, static_cast<INT32>(st), dsp);
            if (st == EPI_APR_OK) out->UsedCvpV3 = 0;
        }
        out->CvpHandle = cvp;
        if (st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }

    // Teardown always runs for any handle that was created.
    if (cvp) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDestroySession(apr, EPI_APR_SVC_CVP, sessionId, cvp, &dsp, kVoiceTeardownMs);
        FillStep(&out->CvpDestroy, EPI_APR_IBASIC_CMD_DESTROY_SESSION, static_cast<INT32>(st), dsp);
        if (NT_SUCCESS(overall) && st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }
    if (cvs) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDestroySession(apr, EPI_APR_SVC_CVS, sessionId, cvs, &dsp, kVoiceTeardownMs);
        FillStep(&out->CvsDestroy, EPI_APR_IBASIC_CMD_DESTROY_SESSION, static_cast<INT32>(st), dsp);
        if (NT_SUCCESS(overall) && st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }
    if (mvm) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDestroySession(apr, EPI_APR_SVC_MVM, sessionId, mvm, &dsp, kVoiceTeardownMs);
        FillStep(&out->MvmDestroy, EPI_APR_IBASIC_CMD_DESTROY_SESSION, static_cast<INT32>(st), dsp);
        if (NT_SUCCESS(overall) && st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }

    const NTSTATUS closed = hub_->Release(this);
    FillStep(&out->GlinkStop, 0, static_cast<INT32>(closed));
    if (NT_SUCCESS(overall) && !NT_SUCCESS(closed)) overall = closed;

    out->Overall = static_cast<INT32>(overall);
    out->Pinned = NT_SUCCESS(closed) ? 0u : 1u;
    out->ElapsedUs = static_cast<UINT32>(VoiceNowUs() - beginUs);
    return STATUS_SUCCESS;
}

namespace {

struct ResolvedCvpParams {
    UINT32 TxTopologyId;
    UINT32 RxTopologyId;
    UINT32 ProfileId;
    UINT32 VocprocMode;
    UINT16 EcRefPortId;
    UINT16 TxPortId;
    UINT16 RxPortId;
    UINT16 RxFmtBits;
};

ResolvedCvpParams ResolveCvpParams(const EPIAUDIO_VOICE_START_INPUT& in)
{
    ResolvedCvpParams p = {};
    p.TxTopologyId = in.TxTopologyId ? in.TxTopologyId : kActiveAudioSocProfile.voiceVocprocTopoNone;
    p.RxTopologyId = in.RxTopologyId ? in.RxTopologyId : kActiveAudioSocProfile.voiceVocprocTopoNone;
    p.ProfileId = in.ProfileId ? in.ProfileId : kActiveAudioSocProfile.voiceNetworkIdDefault;
    p.VocprocMode = in.VocprocMode ? in.VocprocMode : kActiveAudioSocProfile.voiceVocprocModeEcIntMixing;
    if ((in.Flags & EPIAV_FLAG_SKIP_EC_REF) || in.EcRefPortId == 0 || in.EcRefPortId == 0xFFFFFFFFu) {
        p.EcRefPortId = kActiveAudioSocProfile.voiceEcRefPortNone;
    } else {
        p.EcRefPortId = static_cast<UINT16>(in.EcRefPortId);
    }
    p.TxPortId = in.TxPortId ? static_cast<UINT16>(in.TxPortId) : kActiveAudioSocProfile.voiceTxPortId;
    p.RxPortId = in.RxPortId ? static_cast<UINT16>(in.RxPortId) : kActiveAudioSocProfile.voiceRxPortId;
    p.RxFmtBits = (in.Flags & EPIAV_FLAG_RX_FMT_16BIT) ? 16u : 32u;
    return p;
}

} // namespace

// ---------------------------------------------------------------------------------------
// Non-destructive CVP create + pre-enable + enable probe directly on ADSP (no HW touched)
// ---------------------------------------------------------------------------------------
NTSTATUS VoiceController::CvpProbe(const EPIAUDIO_VOICE_START_INPUT& input, EPIAUDIO_VOICE_CVP_PROBE_RESULT* out)
{
    if (!out || !IsValidVoiceSessionId(input.SessionId)) return STATUS_INVALID_PARAMETER;
    VoiceMutexGuard guard(&mutex_);
    RtlZeroMemory(out, sizeof(*out));
    out->Magic = EPIAV_MAGIC;
    out->Version = EPIAV_VERSION;
    out->Size = sizeof(*out);
    out->SessionId = input.SessionId;
    out->Flags = input.Flags;

    const ResolvedCvpParams cfg = ResolveCvpParams(input);
    out->EffectiveTxTopo = cfg.TxTopologyId;
    out->EffectiveRxTopo = cfg.RxTopologyId;
    out->EffectiveProfile = cfg.ProfileId;
    out->EffectiveMode = cfg.VocprocMode;
    out->EffectiveEcRef = cfg.EcRefPortId;
    out->EffectiveTxPort = cfg.TxPortId;
    out->EffectiveRxPort = cfg.RxPortId;

    if (active_ || interlockHeld_ || afeJoined_) {
        out->Overall = STATUS_DEVICE_BUSY;
        return STATUS_SUCCESS;
    }
    if (!hub_) {
        out->Overall = STATUS_DEVICE_NOT_READY;
        return STATUS_SUCCESS;
    }

    const UINT64 beginUs = VoiceNowUs();
    AprAcquire acq = {};
    NTSTATUS overall = hub_->Acquire(this, kVoiceAfeSession, nullptr, &acq);
    FillStep(&out->GlinkAcquire, 0, acq.Code);

    EpiQ6Apr* apr = &hub_->Apr();
    UINT16 mvm = 0;
    UINT16 cvp = 0;
    bool useV3 = (input.Flags & EPIAV_FLAG_USE_CVP_V2) == 0;
    const bool bestEffortPre = (input.Flags & EPIAV_FLAG_BEST_EFFORT_PRE_EN) != 0;
    const bool withMvm = (input.Flags & EPIAV_FLAG_PROBE_WITH_MVM) != 0 ||
                         (input.Flags & (EPIAV_FLAG_ATTACH_BEFORE_ENABLE | EPIAV_FLAG_SET_CAL_BEFORE_EN)) != 0;
    bool attached = false;
    bool enabled = false;

    if (NT_SUCCESS(overall)) {
        EPI_Q6CORE_VERSION coreVer = {};
        if (EpiCoreQueryVersion(apr, &coreVer) == EPI_APR_OK) {
            out->CvpApiVersion = EpiCoreServiceVersion(&coreVer, EPI_APR_SVC_CVP);
        }
        char cvdVer[EPI_VSS_CVD_VERSION_MAX] = {};
        UINT32 cvdInt = 0;
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceGetCvdVersion(apr, input.SessionId, cvdVer, &cvdInt, &dsp);
        FillStep(&out->CvdQuery, EPI_VSS_IMVM_CMD_GET_CVD_VERSION, static_cast<INT32>(st), dsp);
        if (st == EPI_APR_OK) {
            CopyCvdVersion(out->CvdVersion, cvdVer);
            out->CvdIntVersion = cvdInt;
            if (cvdInt > 0 && cvdInt <= 2) useV3 = false;
        }
    }

    if (NT_SUCCESS(overall) && withMvm) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceCreateMvmSession(apr, input.SessionId, &mvm, &dsp);
        FillStep(&out->MvmCreate, EPI_VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION, static_cast<INT32>(st), dsp);
        out->MvmHandle = mvm;
        if (st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }

    if (NT_SUCCESS(overall) && mvm && !(input.Flags & EPIAV_FLAG_SKIP_DUAL_CONTROL)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceSetMvmDualControl(apr, input.SessionId, mvm, TRUE, &dsp);
        FillStep(&out->DualControl, EPI_VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL, static_cast<INT32>(st), dsp);
        if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
    }

    if (NT_SUCCESS(overall)) {
        UINT32 dsp = 0;
        EPI_APR_STATUS st = EpiVoiceCreateCvpSessionEx(apr, input.SessionId, cfg.TxPortId, cfg.RxPortId,
                                                       cfg.TxTopologyId, cfg.RxTopologyId, cfg.ProfileId,
                                                       cfg.VocprocMode, cfg.EcRefPortId, useV3 ? TRUE : FALSE,
                                                       &cvp, &dsp);
        const UINT32 op = useV3 ? EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3
                                : EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;
        FillStep(&out->CvpCreate, op, static_cast<INT32>(st), dsp);
        if (st == EPI_APR_OK) out->UsedCvpV3 = useV3 ? 1u : 0u;
        out->CvpHandle = cvp;
        if (st != EPI_APR_OK) overall = STATUS_IO_DEVICE_ERROR;
    }

    const bool useChInfoV2 = ((input.Flags & EPIAV_FLAG_FORCE_CH_INFO_V2) != 0) ||
                             (!(input.Flags & EPIAV_FLAG_FORCE_LEGACY_FMT) && out->CvpApiVersion > 1);
    const UINT16 rxAlsaFmt = (input.Flags & EPIAV_FLAG_RX_FMT_16BIT) ? EPI_ALSA_FMT_S16_LE : EPI_ALSA_FMT_S32_LE;
    const UINT16 txAlsaFmt = EPI_ALSA_FMT_S16_LE;

    if (NT_SUCCESS(overall) && (input.Flags & EPIAV_FLAG_SEND_DEV_CH) && !useChInfoV2) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceSetCvpDevChannels(apr, input.SessionId, cvp, 2u, 1u, &dsp);
        FillStep(&out->DevCh, EPI_VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS, static_cast<INT32>(st), dsp);
        if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
    }
    if (NT_SUCCESS(overall) && (input.Flags & EPIAV_FLAG_SEND_MEDIA_FMT)) {
        UINT32 dsp = 0;
        if (useChInfoV2) {
            EPI_APR_STATUS st = EpiVoiceSetCvpChInfoV2(apr, input.SessionId, cvp, EPI_VSS_PARAM_CH_INFO_RX,
                                                        2u, rxAlsaFmt, &dsp);
            FillStep(&out->MediaFmtRx, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, static_cast<INT32>(st), dsp);
            if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
            if (NT_SUCCESS(overall)) {
                dsp = 0;
                st = EpiVoiceSetCvpChInfoV2(apr, input.SessionId, cvp, EPI_VSS_PARAM_CH_INFO_TX,
                                             2u, txAlsaFmt, &dsp);
                FillStep(&out->MediaFmtTx, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, static_cast<INT32>(st), dsp);
                if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
            }
        } else {
            EPI_APR_STATUS st = EpiVoiceSetCvpMediaFormat(apr, input.SessionId, cvp, EPI_VSS_PARAM_MEDIA_FMT_RX,
                                                         cfg.RxPortId, 2u, rxAlsaFmt, 48000u, &dsp);
            FillStep(&out->MediaFmtRx, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, static_cast<INT32>(st), dsp);
            if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
            if (NT_SUCCESS(overall)) {
                dsp = 0;
                st = EpiVoiceSetCvpMediaFormat(apr, input.SessionId, cvp, EPI_VSS_PARAM_MEDIA_FMT_TX,
                                              cfg.TxPortId, 2u, txAlsaFmt, 48000u, &dsp);
                FillStep(&out->MediaFmtTx, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, static_cast<INT32>(st), dsp);
                if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
            }
        }
    }
    if (NT_SUCCESS(overall) && (input.Flags & EPIAV_FLAG_SEND_TOPO_COMMIT)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceCommitCvpTopology(apr, input.SessionId, cvp, &dsp);
        FillStep(&out->TopoCommit, EPI_VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT, static_cast<INT32>(st), dsp);
        if (st != EPI_APR_OK && !bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
    }
    if (NT_SUCCESS(overall) && ((input.Flags & EPIAV_FLAG_SEND_MFC) || (out->CvpApiVersion > 1 && (input.Flags & EPIAV_FLAG_SEND_TOPO_COMMIT)))) {
        UINT32 dsp = 0;
        EPI_APR_STATUS st = EpiVoiceSetCvpChMixerV2(apr, input.SessionId, cvp, 2u, &dsp);
        FillStep(&out->MfcMixer, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, static_cast<INT32>(st), dsp);
        dsp = 0;
        st = EpiVoiceSetCvpMfcConfigV2(apr, input.SessionId, cvp, 48000u, 2u, 16u, &dsp);
        FillStep(&out->MfcCfg, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, static_cast<INT32>(st), dsp);
    }
    if (NT_SUCCESS(overall) && mvm && (input.Flags & EPIAV_FLAG_SET_CAL_BEFORE_EN)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceSetCalNetwork(apr, input.SessionId, mvm, cfg.ProfileId, &dsp);
        FillStep(&out->MvmCalNet, EPI_VSS_IMVM_CMD_SET_CAL_NETWORK, static_cast<INT32>(st), dsp);
    }
    if (NT_SUCCESS(overall) && mvm && (input.Flags & EPIAV_FLAG_ATTACH_BEFORE_ENABLE)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceAttachVocproc(apr, input.SessionId, mvm, cvp, &dsp);
        FillStep(&out->MvmAttachCvp, EPI_VSS_IMVM_CMD_ATTACH_VOCPROC, static_cast<INT32>(st), dsp);
        if (st == EPI_APR_OK) attached = true;
        else if (!bestEffortPre) overall = STATUS_IO_DEVICE_ERROR;
    }
    if (NT_SUCCESS(overall)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceEnableVocproc(apr, input.SessionId, cvp, &dsp);
        FillStep(&out->CvpEnable, EPI_VSS_IVOCPROC_CMD_ENABLE, static_cast<INT32>(st), dsp);
        if (st == EPI_APR_OK) enabled = true;
        else overall = STATUS_IO_DEVICE_ERROR;
    }
    if (NT_SUCCESS(overall) && mvm && !attached) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceAttachVocproc(apr, input.SessionId, mvm, cvp, &dsp);
        FillStep(&out->MvmAttachCvp, EPI_VSS_IMVM_CMD_ATTACH_VOCPROC, static_cast<INT32>(st), dsp);
        if (st == EPI_APR_OK) attached = true;
        else overall = STATUS_IO_DEVICE_ERROR;
    }
    if (NT_SUCCESS(overall) && mvm && (input.Flags & EPIAV_FLAG_SET_CAL_NET) && !(input.Flags & EPIAV_FLAG_SET_CAL_BEFORE_EN)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceSetCalNetwork(apr, input.SessionId, mvm, cfg.ProfileId, &dsp);
        FillStep(&out->MvmCalNet, EPI_VSS_IMVM_CMD_SET_CAL_NETWORK, static_cast<INT32>(st), dsp);
    }

    // Reverse teardown.
    if (attached && mvm && cvp) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDetachVocproc(apr, input.SessionId, mvm, cvp, &dsp, kVoiceTeardownMs);
        FillStep(&out->MvmDetachCvp, EPI_VSS_IMVM_CMD_DETACH_VOCPROC, static_cast<INT32>(st), dsp);
    }
    if (enabled && cvp) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDisableVocproc(apr, input.SessionId, cvp, &dsp, kVoiceTeardownMs);
        FillStep(&out->CvpDisable, EPI_VSS_IVOCPROC_CMD_DISABLE, static_cast<INT32>(st), dsp);
    }
    if (cvp) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDestroySession(apr, EPI_APR_SVC_CVP, input.SessionId, cvp, &dsp, kVoiceTeardownMs);
        FillStep(&out->CvpDestroy, EPI_APR_IBASIC_CMD_DESTROY_SESSION, static_cast<INT32>(st), dsp);
    }
    if (mvm) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceDestroySession(apr, EPI_APR_SVC_MVM, input.SessionId, mvm, &dsp, kVoiceTeardownMs);
        FillStep(&out->MvmDestroy, EPI_APR_IBASIC_CMD_DESTROY_SESSION, static_cast<INT32>(st), dsp);
    }
    const NTSTATUS released = hub_->Release(this);
    FillStep(&out->GlinkRelease, 0, static_cast<INT32>(released));
    if (NT_SUCCESS(overall) && !NT_SUCCESS(released)) overall = released;

    out->Overall = static_cast<INT32>(overall);
    out->ElapsedUs = static_cast<UINT32>(VoiceNowUs() - beginUs);
    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------------------
// Hardware bring-up (AFE ports, TFA9873, WCD9385 AMIC3+AMIC5) without WASAPI ASM streams
// ---------------------------------------------------------------------------------------
void VoiceController::ResetAmps()
{
    (void)pins_.SetReset(true);
    delay_.SleepMs(kTfaResetHoldMs);
    (void)pins_.SetReset(false);
    delay_.SleepMs(kTfaResetSettleMs);
}

NTSTATUS VoiceController::StartRxPort()
{
    RecordStep(EPIAV_STEP_PINS, 0, 0);
    const NTSTATUS mapStatus = mmio_.Map(bus_.Select(VoiceNowMs() * 1000));
    if (!NT_SUCCESS(mapStatus)) {
        RecordStep(EPIAV_STEP_PINS, 0, static_cast<INT32>(mapStatus));
        return mapStatus;
    }
    pinsMapped_ = true;
    if (!pins_.Save() || !pins_.EnableMi2s()) {
        RecordStep(EPIAV_STEP_PINS, 0, STATUS_IO_DEVICE_ERROR);
        return STATUS_IO_DEVICE_ERROR;
    }

    rxConfigured_ = true;
    EPI_APR_STATUS st = EpiAfeConfigSpacewarSpeaker(&hub_->Apr());
    RecordApr(EPIAV_STEP_AFE_RX, EPI_AFE_PORT_CMD_SET_PARAM_V2, st);
    if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    rxPortStarted_ = true;
    st = EpiAfePortStart(&hub_->Apr(), kActiveAudioSocProfile.spkMi2sPortId);
    RecordApr(EPIAV_STEP_AFE_RX, EPI_AFE_PORT_CMD_DEVICE_START, st);
    if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
    delay_.SleepMs(kVoiceClockSettleMs);
    return STATUS_SUCCESS;
}

void VoiceController::ReadAmpRegs()
{
    if (!busBegun_) return;
    TfaAmp* amps[2] = {&amps_.Top(), &amps_.Bottom()};
    for (UINT32 i = 0; i < 2; ++i) {
        if (!ampTouched_[i] || !amps[i]->Configured()) continue;
        uint16_t val = 0;
        ampPwr_[i] = TfaOk(amps[i]->ReadReg(0x00, &val)) ? val : 0xFFFFFFFFu;
        ampStatus0_[i] = TfaOk(amps[i]->ReadReg(0x10, &val)) ? val : 0xFFFFFFFFu;
        ampStatus1_[i] = TfaOk(amps[i]->ReadReg(0x11, &val)) ? val : 0xFFFFFFFFu;
        ampManState_[i] = TfaOk(amps[i]->ReadReg(0x14, &val)) ? val : 0xFFFFFFFFu;
    }
}

NTSTATUS VoiceController::StartAmps(VoiceRoute route)
{
    amps_.Attach(&bus_);
    const TfaProfile profile = route == VoiceRoute::Handset ? TfaProfile::Receiver : TfaProfile::Speaker;
    busBegun_ = true;
    const I2cStatus i2c = bus_.Begin();
    if (i2c != I2cStatus::Ok) {
        RecordStep(EPIAV_STEP_TFA, 0, static_cast<INT32>(i2c));
        return STATUS_IO_DEVICE_ERROR;
    }

    // TfaPair::ColdStart already pulses GPIO101, probes both chips, powers ONLY 0x34 in
    // Receiver (0x35 Powerdown), and powers BOTH 0x34 + 0x35 in Speaker.
    ampTouched_[0] = ampTouched_[1] = true;
    TfaStatus st = amps_.ColdStart(profile);
    if (!TfaOk(st)) {
        RecordStep(EPIAV_STEP_TFA, 0, static_cast<INT32>(st));
        return STATUS_IO_DEVICE_ERROR;
    }
    st = amps_.PowerUp();
    if (!TfaOk(st)) {
        RecordStep(EPIAV_STEP_TFA, 0, static_cast<INT32>(st));
        return STATUS_IO_DEVICE_ERROR;
    }
    ReadAmpRegs();
    return STATUS_SUCCESS;
}

NTSTATUS VoiceController::StartTxCodecAndPort()
{
    EpiQ6Apr* apr = &hub_->Apr();
    EPI_APR_STATUS ast = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &macroHandle_);
    macroVoted_ = VoiceMayHaveRun(ast);
    RecordApr(EPIAV_STEP_LPASS_POWER, EPI_AFE_CMD_LPASS_HW_VOTE, ast);
    if (ast != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    ast = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &dcodecHandle_);
    dcodecVoted_ = VoiceMayHaveRun(ast);
    RecordApr(EPIAV_STEP_LPASS_POWER, EPI_AFE_CMD_LPASS_HW_VOTE, ast);
    if (ast != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    ast = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, kActiveAudioSocProfile.micClkHz);
    txMclkOn_ = VoiceMayHaveRun(ast);
    RecordApr(EPIAV_STEP_LPASS_POWER, EPI_AFE_SVC_CMD_SET_PARAM, ast);
    if (ast != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    ast = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, kActiveAudioSocProfile.micClkHz);
    txNplOn_ = VoiceMayHaveRun(ast);
    RecordApr(EPIAV_STEP_LPASS_POWER, EPI_AFE_SVC_CMD_SET_PARAM, ast);
    if (ast != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    InterlockedExchange(&powered_, 1);

    const NTSTATUS mapStatus = lpass_.Open(LpassAccess::Full);
    if (!NT_SUCCESS(mapStatus)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(mapStatus));
        return mapStatus;
    }
    registersOpen_ = true;

    LpassTxVersion ver = {};
    LpassStatus lst = tx_.CheckVersion(&ver);
    if (LpassOk(lst)) lst = tx_.EnablePins();
    if (LpassOk(lst)) lst = tx_.EnableClocks();
    if (LpassOk(lst)) lst = swr_.Identify();
    if (!LpassOk(lst)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(lst));
        return STATUS_IO_DEVICE_ERROR;
    }

    const NTSTATUS rstMap = resetMmio_.Map(true);
    if (!NT_SUCCESS(rstMap)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(rstMap));
        return rstMap;
    }
    resetTouched_ = true;
    if (!reset_.SetRunning(false)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(LpassStatus::VerifyFailed));
        return STATUS_IO_DEVICE_ERROR;
    }
    delay_.StallUs(reset_.kResetHoldUs);

    lst = tx_.DisableSwrGate();
    if (!LpassOk(lst)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(lst));
        return STATUS_IO_DEVICE_ERROR;
    }
    swrStarted_ = true;
    lst = swr_.Start();
    if (!LpassOk(lst) || !reset_.SetRunning(true)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(LpassOk(lst) ? LpassStatus::VerifyFailed : lst));
        return STATUS_IO_DEVICE_ERROR;
    }
    delay_.StallUs(reset_.kResetHoldUs);
    delay_.SleepMs(kWcdEnumerationMs);

    lst = codec_.Attach();
    WcdId id = {};
    if (LpassOk(lst)) lst = codec_.ReadId(&id);
    if (!LpassOk(lst)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(lst));
        return STATUS_IO_DEVICE_ERROR;
    }
    codecId_ = WcdChip(id);
    variant_ = WcdVariant(id);
    codecTouched_ = true;

    const UINT32 mics = WcdMicBit(kVoiceAmicLeft) | WcdMicBit(kVoiceAmicRight);
    lst = codec_.Init();
    if (LpassOk(lst)) lst = codec_.EnableBias(mics);
    if (LpassOk(lst)) lst = codec_.EnableConverters(mics, kMicGainDefault);
    if (!LpassOk(lst)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(lst));
        return STATUS_IO_DEVICE_ERROR;
    }

    const EPI_PCM_FORMAT txFmt = {48000, 2, 16};
    ast = EpiAfeConfigCodecDma(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &txFmt, kActiveAudioSocProfile.micMaskStereo);
    RecordApr(EPIAV_STEP_AFE_TX, EPI_AFE_PORT_CMD_SET_PARAM_V2, ast);
    if (ast != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    ast = EpiAfePortStart(apr, kActiveAudioSocProfile.boleroTxDmaPortId);
    txPortStarted_ = VoiceMayHaveRun(ast);
    RecordApr(EPIAV_STEP_AFE_TX, EPI_AFE_PORT_CMD_DEVICE_START, ast);
    if (ast != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    const uint32_t swrMics[2] = {WcdSwrMic(kVoiceAmicLeft), WcdSwrMic(kVoiceAmicRight)};
    lst = tx_.EnableDecimators(swrMics, 2);
    if (LpassOk(lst)) {
        txPortsOn_ = true;
        lst = codec_.EnablePorts(mics);
    }
    if (!LpassOk(lst)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(lst));
        return STATUS_IO_DEVICE_ERROR;
    }

    // Wait briefly and unmute TX decimators + settle high-pass filter.
    delay_.SleepMs(kMicUnmuteMs);
    lst = tx_.Unmute();
    if (LpassOk(lst)) {
        delay_.SleepMs(kMicSettleMs - kMicUnmuteMs);
        lst = tx_.SettleHighPass();
    }
    if (!LpassOk(lst)) {
        RecordStep(EPIAV_STEP_CODEC, 0, static_cast<INT32>(lst));
        return STATUS_IO_DEVICE_ERROR;
    }
    return STATUS_SUCCESS;
}

NTSTATUS VoiceController::StartHardware(VoiceRoute route)
{
    slowAfeDsp_ = false;
    afeJoined_ = true;
    AprAcquire acq = {};
    const NTSTATUS joined = hub_->Acquire(this, kVoiceAfeSession, nullptr, &acq);
    if (!NT_SUCCESS(joined)) {
        RecordStep(EPIAV_STEP_AFE_HUB, 0, acq.Code);
        return joined;
    }

    NTSTATUS st = StartRxPort();
    if (NT_SUCCESS(st)) st = StartAmps(route);
    if (NT_SUCCESS(st)) st = StartTxCodecAndPort();
    if (NT_SUCCESS(st)) hwReady_ = true;
    return st;
}

// ---------------------------------------------------------------------------------------
// CVD V2 session bring-up over AprHub's shared "lpass/apr_audio_svc" channel
// ---------------------------------------------------------------------------------------
NTSTATUS VoiceController::StartCvd(const EPIAUDIO_VOICE_START_INPUT& input)
{
    EpiQ6Apr* apr = &hub_->Apr();
    bool useV3 = true;
    {
        EPI_Q6CORE_VERSION coreVer = {};
        if (EpiCoreQueryVersion(apr, &coreVer) == EPI_APR_OK) {
            cvpApiVersion_ = EpiCoreServiceVersion(&coreVer, EPI_APR_SVC_CVP);
        }
        char cvdVer[EPI_VSS_CVD_VERSION_MAX] = {};
        UINT32 cvdInt = 0;
        UINT32 dsp = 0;
        const EPI_APR_STATUS st = EpiVoiceGetCvdVersion(apr, input.SessionId, cvdVer, &cvdInt, &dsp);
        RecordApr(EPIAV_STEP_CVD_VERSION, EPI_VSS_IMVM_CMD_GET_CVD_VERSION, st, dsp);
        if (st == EPI_APR_OK) {
            CopyCvdVersion(cvdVersion_, cvdVer);
            cvdIntVersion_ = cvdInt;
            if (cvdInt > 0 && cvdInt <= 2) useV3 = false;
        }
    }

    UINT32 dsp = 0;
    EPI_APR_STATUS st = EpiVoiceCreateMvmSession(apr, input.SessionId, &mvmHandle_, &dsp);
    RecordApr(EPIAV_STEP_MVM_CREATE, EPI_VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION, st, dsp);
    if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    st = EpiVoiceCreateCvsSession(apr, input.SessionId, &cvsHandle_, &dsp);
    RecordApr(EPIAV_STEP_CVS_CREATE, EPI_VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION, st, dsp);
    if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    const ResolvedCvpParams cfg = ResolveCvpParams(input);
    const bool bestEffortPre = (input.Flags & EPIAV_FLAG_BEST_EFFORT_PRE_EN) != 0;
    const bool forceV2 = (input.Flags & EPIAV_FLAG_USE_CVP_V2) != 0;
    if (forceV2) useV3 = false;

    // Passive dual-control ownership for VoiceMMode1/VoiceMMode2 (q6_dlkm.ko 0x40d20..0x40d44):
    // modem already owns and attaches MVM/CVS stream; skip MVM_ATTACH_STREAM / MVM_SET_CAL_NETWORK
    // unless explicitly requested via EPIAV_FLAG_ATTACH_STREAM / EPIAV_FLAG_SET_CAL_NET.
    if (!(input.Flags & EPIAV_FLAG_SKIP_DUAL_CONTROL)) {
        st = EpiVoiceSetMvmDualControl(apr, input.SessionId, mvmHandle_, TRUE, &dsp);
        dualControlDsp_ = dsp;
        RecordApr(EPIAV_STEP_MVM_DUAL_CONTROL, EPI_VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL, st, dsp);
        if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;
    }

    st = EPI_APR_DSP_ERROR;
    usedCvpV3_ = false;
    if (useV3) {
        st = EpiVoiceCreateCvpSessionEx(apr, input.SessionId, cfg.TxPortId, cfg.RxPortId,
                                        cfg.TxTopologyId, cfg.RxTopologyId, cfg.ProfileId,
                                        cfg.VocprocMode, cfg.EcRefPortId, TRUE, &cvpHandle_, &dsp);
        RecordApr(EPIAV_STEP_CVP_CREATE, EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3, st, dsp);
        if (st == EPI_APR_OK) usedCvpV3_ = true;
    }
    if (!useV3 || (!forceV2 && st == EPI_APR_DSP_ERROR)) {
        st = EpiVoiceCreateCvpSessionEx(apr, input.SessionId, cfg.TxPortId, cfg.RxPortId,
                                        cfg.TxTopologyId, cfg.RxTopologyId, cfg.ProfileId,
                                        cfg.VocprocMode, cfg.EcRefPortId, FALSE, &cvpHandle_, &dsp);
        RecordApr(EPIAV_STEP_CVP_CREATE, EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2, st, dsp);
        if (st == EPI_APR_OK) usedCvpV3_ = false;
    }
    if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;

    if (input.Flags & EPIAV_FLAG_ATTACH_STREAM) {
        st = EpiVoiceAttachStream(apr, input.SessionId, mvmHandle_, cvsHandle_, &dsp);
        RecordApr(EPIAV_STEP_MVM_ATTACH_CVS, EPI_VSS_IMVM_CMD_ATTACH_STREAM, st, dsp);
        if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
        streamAttached_ = true;
    }

    // Match stock q6_dlkm.ko 0x3da00..0x3dda8:
    //   - If CVP service API version > 1: send ch_info_v2 (0x1328F RX, 0x1328E TX) + TOPO_COMMIT (0x13198)
    //     + best-effort stereo MFC (0x10912: 0x10342 + 0x10913).
    //   - Else: send DEV_CH (0x13199) + corrected MEDIA_FMT (0x13254 RX, 0x13253 TX) + TOPO_COMMIT (0x13198).
    const UINT32 fmtFlags = (input.Flags & (EPIAV_FLAG_SEND_DEV_CH | EPIAV_FLAG_SEND_MEDIA_FMT | EPIAV_FLAG_SEND_TOPO_COMMIT))
                                ? input.Flags
                                : (input.Flags | EPIAV_FLAG_SEND_DEV_CH | EPIAV_FLAG_SEND_MEDIA_FMT | EPIAV_FLAG_SEND_TOPO_COMMIT);
    const bool useChInfoV2 = ((input.Flags & EPIAV_FLAG_FORCE_CH_INFO_V2) != 0) ||
                             (!(input.Flags & EPIAV_FLAG_FORCE_LEGACY_FMT) && cvpApiVersion_ > 1);
    const UINT16 rxAlsaFmt = (input.Flags & EPIAV_FLAG_RX_FMT_16BIT) ? EPI_ALSA_FMT_S16_LE : EPI_ALSA_FMT_S32_LE;
    const UINT16 txAlsaFmt = EPI_ALSA_FMT_S16_LE;

    if ((fmtFlags & EPIAV_FLAG_SEND_DEV_CH) && !useChInfoV2) {
        st = EpiVoiceSetCvpDevChannels(apr, input.SessionId, cvpHandle_, 2u, 1u, &dsp);
        devChDsp_ = dsp;
        RecordApr(EPIAV_STEP_CVP_DEV_CH, EPI_VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS, st, dsp);
        if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;
    }
    if (fmtFlags & EPIAV_FLAG_SEND_MEDIA_FMT) {
        if (useChInfoV2) {
            st = EpiVoiceSetCvpChInfoV2(apr, input.SessionId, cvpHandle_, EPI_VSS_PARAM_CH_INFO_RX,
                                        2u, rxAlsaFmt, &dsp);
            mediaFmtRxDsp_ = dsp;
            RecordApr(EPIAV_STEP_CVP_CH_INFO_V2, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, st, dsp);
            if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;

            st = EpiVoiceSetCvpChInfoV2(apr, input.SessionId, cvpHandle_, EPI_VSS_PARAM_CH_INFO_TX,
                                        2u, txAlsaFmt, &dsp);
            mediaFmtTxDsp_ = dsp;
            RecordApr(EPIAV_STEP_CVP_CH_INFO_V2, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, st, dsp);
            if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;
        } else {
            st = EpiVoiceSetCvpMediaFormat(apr, input.SessionId, cvpHandle_, EPI_VSS_PARAM_MEDIA_FMT_RX,
                                          cfg.RxPortId, 2u, rxAlsaFmt, 48000u, &dsp);
            mediaFmtRxDsp_ = dsp;
            RecordApr(EPIAV_STEP_CVP_MEDIA_FMT, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, st, dsp);
            if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;

            st = EpiVoiceSetCvpMediaFormat(apr, input.SessionId, cvpHandle_, EPI_VSS_PARAM_MEDIA_FMT_TX,
                                          cfg.TxPortId, 2u, txAlsaFmt, 48000u, &dsp);
            mediaFmtTxDsp_ = dsp;
            RecordApr(EPIAV_STEP_CVP_MEDIA_FMT, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, st, dsp);
            if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;
        }
    }
    if (fmtFlags & EPIAV_FLAG_SEND_TOPO_COMMIT) {
        st = EpiVoiceCommitCvpTopology(apr, input.SessionId, cvpHandle_, &dsp);
        topoCommitDsp_ = dsp;
        RecordApr(EPIAV_STEP_CVP_TOPO_COMMIT, EPI_VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT, st, dsp);
        if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;
    }

    // Stereo MFC config (q6_dlkm.ko 0x41140 -> 0x3e078): best-effort when CvpApiVersion > 1 or requested.
    if ((input.Flags & EPIAV_FLAG_SEND_MFC) || cvpApiVersion_ > 1) {
        st = EpiVoiceSetCvpChMixerV2(apr, input.SessionId, cvpHandle_, 2u, &dsp);
        mfcMixerDsp_ = dsp;
        RecordApr(EPIAV_STEP_CVP_MFC, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, st, dsp);
        st = EpiVoiceSetCvpMfcConfigV2(apr, input.SessionId, cvpHandle_, 48000u, 2u, 16u, &dsp);
        mfcCfgDsp_ = dsp;
        RecordApr(EPIAV_STEP_CVP_MFC, EPI_VSS_ICOMMON_CMD_SET_PARAM_V2, st, dsp);
    }

    if (input.Flags & EPIAV_FLAG_SET_CAL_BEFORE_EN) {
        st = EpiVoiceSetCalNetwork(apr, input.SessionId, mvmHandle_, cfg.ProfileId, &dsp);
        RecordApr(EPIAV_STEP_MVM_NETWORK, EPI_VSS_IMVM_CMD_SET_CAL_NETWORK, st, dsp);
    }

    if (input.Flags & EPIAV_FLAG_ATTACH_BEFORE_ENABLE) {
        st = EpiVoiceAttachVocproc(apr, input.SessionId, mvmHandle_, cvpHandle_, &dsp);
        RecordApr(EPIAV_STEP_MVM_ATTACH_CVP, EPI_VSS_IMVM_CMD_ATTACH_VOCPROC, st, dsp);
        if (st != EPI_APR_OK && !bestEffortPre) return STATUS_IO_DEVICE_ERROR;
        if (st == EPI_APR_OK) vocprocAttached_ = true;

        st = EpiVoiceEnableVocproc(apr, input.SessionId, cvpHandle_, &dsp);
        RecordApr(EPIAV_STEP_CVP_ENABLE, EPI_VSS_IVOCPROC_CMD_ENABLE, st, dsp);
        if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
        vocprocEnabled_ = true;
    } else {
        // Match stock q6_dlkm.ko voc_start_voice_call order:
        //   CVP_ENABLE (0x100C6) -> MVM_ATTACH_VOCPROC (0x1123E).
        st = EpiVoiceEnableVocproc(apr, input.SessionId, cvpHandle_, &dsp);
        RecordApr(EPIAV_STEP_CVP_ENABLE, EPI_VSS_IVOCPROC_CMD_ENABLE, st, dsp);
        if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
        vocprocEnabled_ = true;

        st = EpiVoiceAttachVocproc(apr, input.SessionId, mvmHandle_, cvpHandle_, &dsp);
        RecordApr(EPIAV_STEP_MVM_ATTACH_CVP, EPI_VSS_IMVM_CMD_ATTACH_VOCPROC, st, dsp);
        if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
        vocprocAttached_ = true;
    }

    if ((input.Flags & EPIAV_FLAG_SET_CAL_NET) && !(input.Flags & EPIAV_FLAG_SET_CAL_BEFORE_EN)) {
        st = EpiVoiceSetCalNetwork(apr, input.SessionId, mvmHandle_, cfg.ProfileId, &dsp);
        RecordApr(EPIAV_STEP_MVM_NETWORK, EPI_VSS_IMVM_CMD_SET_CAL_NETWORK, st, dsp);
    }

    // Match stock q6_dlkm.ko 0x42c90..0x42cb0: VOL_STEP -> CVP/CVS MUTE -> MVM_START_VOICE.
    // Best-effort RX volume step (stock HAL uses 0..7 where lower = louder; 0x112C2 needs ACDB cal).
    st = EpiVoiceSetRxVolumeStep(apr, input.SessionId, cvpHandle_, input.RxVolumeStep, EPI_VSS_VOL_RAMP_MS, &dsp);
    volStepDsp_ = dsp;
    RecordApr(EPIAV_STEP_SET_VOLUME, EPI_VSS_IVOLUME_CMD_SET_STEP, st, dsp);
    if (st != EPI_APR_OK && st != EPI_APR_DSP_ERROR) return STATUS_IO_DEVICE_ERROR;

    // Best-effort CVP device unmute (RX always unmuted; TX follows input.TxMute).
    st = EpiVoiceSetDeviceMute(apr, input.SessionId, cvpHandle_, EPI_VSS_DIRECTION_RX, FALSE, EPI_VSS_MUTE_RAMP_MS, &dsp);
    cvpMuteRxDsp_ = dsp;
    RecordApr(EPIAV_STEP_CVP_MUTE, EPI_VSS_IVOCPROC_CMD_SET_DEVICE_MUTE_V2, st, dsp);
    if (st != EPI_APR_OK && st != EPI_APR_DSP_ERROR) return STATUS_IO_DEVICE_ERROR;

    st = EpiVoiceSetDeviceMute(apr, input.SessionId, cvpHandle_, EPI_VSS_DIRECTION_TX, input.TxMute != 0,
                               EPI_VSS_MUTE_RAMP_MS, &dsp);
    cvpMuteTxDsp_ = dsp;
    RecordApr(EPIAV_STEP_CVP_MUTE, EPI_VSS_IVOCPROC_CMD_SET_DEVICE_MUTE_V2, st, dsp);
    if (st != EPI_APR_OK && st != EPI_APR_DSP_ERROR) return STATUS_IO_DEVICE_ERROR;

    st = EpiVoiceSetStreamMute(apr, input.SessionId, cvsHandle_, input.TxMute != 0, EPI_VSS_MUTE_RAMP_MS, &dsp);
    cvsMuteDsp_ = dsp;
    RecordApr(EPIAV_STEP_SET_MUTE, EPI_VSS_ISTREAM_CMD_SET_MUTE_V2, st, dsp);
    if (st != EPI_APR_OK && st != EPI_APR_DSP_ERROR) return STATUS_IO_DEVICE_ERROR;

    st = EpiVoiceStart(apr, input.SessionId, mvmHandle_, &dsp);
    RecordApr(EPIAV_STEP_MVM_START, EPI_VSS_IMVM_CMD_START_VOICE, st, dsp);
    if (st != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
    voiceStarted_ = true;

    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------------------
// Start / Update / Stop / Status / Release
// ---------------------------------------------------------------------------------------
NTSTATUS VoiceController::Start(const EPIAUDIO_VOICE_START_INPUT& input, EPIAUDIO_VOICE_STATUS* outStatus)
{
    if (!IsValidVoiceSessionId(input.SessionId) || !IsValidVoiceRoute(input.Route) ||
        !IsValidVoiceMute(input.TxMute) || !IsValidVoiceVolume(input.RxVolumeStep)) {
        return STATUS_INVALID_PARAMETER;
    }

    VoiceMutexGuard guard(&mutex_);
    if (active_ || interlockHeld_) {
        if (outStatus) FillStatus(outStatus, STATUS_DEVICE_BUSY);
        return STATUS_SUCCESS;
    }

    const UINT64 beginMs = VoiceNowMs();
    sessionId_ = input.SessionId;
    route_ = static_cast<VoiceRoute>(input.Route);
    txMute_ = input.TxMute;
    rxVolumeStep_ = input.RxVolumeStep;
    usedCvpV3_ = false;
    cvdIntVersion_ = 0;
    cvpApiVersion_ = 0;
    CopyCvdVersion(cvdVersion_, "");
    dualControlDsp_ = devChDsp_ = mediaFmtRxDsp_ = mediaFmtTxDsp_ = topoCommitDsp_ = 0xFFFFFFFFu;
    mfcMixerDsp_ = mfcCfgDsp_ = cvpMuteRxDsp_ = cvpMuteTxDsp_ = cvsMuteDsp_ = volStepDsp_ = 0xFFFFFFFFu;
    ampPwr_[0] = ampPwr_[1] = ampStatus0_[0] = ampStatus0_[1] = ampStatus1_[0] = ampStatus1_[1] = 0;
    ampManState_[0] = ampManState_[1] = 0;
    votesLeft_ = 0;
    codecId_ = 0;
    variant_ = 0;

    // Acquire ref-counted VoiceInterlock (stops any running PortCls WASAPI ASM streams cleanly).
    RecordStep(EPIAV_STEP_INTERLOCK, 0, 0);
    interlockHeld_ = true;
    if (interlock_->Acquire() && callbacks_.OnEnterVoice) callbacks_.OnEnterVoice(callbacks_.Context);

    NTSTATUS status = StartHardware(route_);
    if (NT_SUCCESS(status)) status = StartCvd(input);

    if (!NT_SUCCESS(status)) {
        errors_++;
        StopLocked();
        if (outStatus) FillStatus(outStatus, status);
        return STATUS_SUCCESS;
    }

    active_ = true;
    starts_++;
    startMs_ = static_cast<UINT32>(VoiceNowMs() - beginMs);
    RecordStep(EPIAV_STEP_RUNNING, 0, 0, 0);
    if (outStatus) FillStatus(outStatus, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

NTSTATUS VoiceController::Update(const EPIAUDIO_VOICE_UPDATE_INPUT& input, EPIAUDIO_VOICE_STATUS* outStatus)
{
    if (!input.Mask || (input.Mask & ~(EPIAV_UPD_ROUTE | EPIAV_UPD_TX_MUTE | EPIAV_UPD_RX_VOLUME))) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((input.Mask & EPIAV_UPD_ROUTE) && !IsValidVoiceRoute(input.Route)) return STATUS_INVALID_PARAMETER;
    if ((input.Mask & EPIAV_UPD_TX_MUTE) && !IsValidVoiceMute(input.TxMute)) return STATUS_INVALID_PARAMETER;
    if ((input.Mask & EPIAV_UPD_RX_VOLUME) && !IsValidVoiceVolume(input.RxVolumeStep)) return STATUS_INVALID_PARAMETER;

    VoiceMutexGuard guard(&mutex_);
    if (!active_) {
        if (outStatus) FillStatus(outStatus, STATUS_INVALID_DEVICE_STATE);
        return STATUS_SUCCESS;
    }

    NTSTATUS status = STATUS_SUCCESS;
    if (input.Mask & EPIAV_UPD_ROUTE) {
        const VoiceRoute target = static_cast<VoiceRoute>(input.Route);
        const TfaProfile profile = target == VoiceRoute::Handset ? TfaProfile::Receiver : TfaProfile::Speaker;
        const TfaStatus tst = amps_.SetProfile(profile);
        RecordStep(EPIAV_STEP_SET_ROUTE, 0, static_cast<INT32>(tst));
        if (!TfaOk(tst)) {
            status = STATUS_IO_DEVICE_ERROR;
            errors_++;
        } else {
            route_ = target;
            ReadAmpRegs();
        }
    }
    if (NT_SUCCESS(status) && (input.Mask & EPIAV_UPD_TX_MUTE)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS devAst = EpiVoiceSetDeviceMute(&hub_->Apr(), sessionId_, cvpHandle_,
                                                            EPI_VSS_DIRECTION_TX, input.TxMute != 0,
                                                            EPI_VSS_MUTE_RAMP_MS, &dsp);
        cvpMuteTxDsp_ = dsp;
        (void)devAst;
        dsp = 0;
        const EPI_APR_STATUS ast = EpiVoiceSetStreamMute(&hub_->Apr(), sessionId_, cvsHandle_, input.TxMute != 0,
                                                         EPI_VSS_MUTE_RAMP_MS, &dsp);
        cvsMuteDsp_ = dsp;
        RecordApr(EPIAV_STEP_SET_MUTE, EPI_VSS_ISTREAM_CMD_SET_MUTE_V2, ast, dsp);
        if (ast != EPI_APR_OK && ast != EPI_APR_DSP_ERROR) {
            status = STATUS_IO_DEVICE_ERROR;
            errors_++;
        } else {
            txMute_ = input.TxMute;
        }
    }
    if (NT_SUCCESS(status) && (input.Mask & EPIAV_UPD_RX_VOLUME)) {
        UINT32 dsp = 0;
        const EPI_APR_STATUS ast = EpiVoiceSetRxVolumeStep(&hub_->Apr(), sessionId_, cvpHandle_, input.RxVolumeStep,
                                                           EPI_VSS_VOL_RAMP_MS, &dsp);
        RecordApr(EPIAV_STEP_SET_VOLUME, EPI_VSS_IVOLUME_CMD_SET_STEP, ast, dsp);
        if (ast != EPI_APR_OK) {
            status = STATUS_IO_DEVICE_ERROR;
            errors_++;
        } else {
            rxVolumeStep_ = input.RxVolumeStep;
        }
    }

    if (NT_SUCCESS(status)) {
        updates_++;
        RecordStep(EPIAV_STEP_RUNNING, 0, 0, 0);
    }
    if (outStatus) FillStatus(outStatus, status);
    return STATUS_SUCCESS;
}

NTSTATUS VoiceController::Stop(EPIAUDIO_VOICE_STATUS* outStatus)
{
    VoiceMutexGuard guard(&mutex_);
    if (!active_ && !interlockHeld_) {
        if (outStatus) FillStatus(outStatus, STATUS_SUCCESS);
        return STATUS_SUCCESS;
    }
    StopLocked();
    stops_++;
    if (outStatus) FillStatus(outStatus, afeJoined_ ? STATUS_DEVICE_BUSY : STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

NTSTATUS VoiceController::GetStatus(EPIAUDIO_VOICE_STATUS* outStatus)
{
    if (!outStatus) return STATUS_INVALID_PARAMETER;
    VoiceMutexGuard guard(&mutex_);
    if (active_ && busBegun_) ReadAmpRegs();
    FillStatus(outStatus, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

NTSTATUS VoiceController::Release()
{
    VoiceMutexGuard guard(&mutex_);
    if (active_ || interlockHeld_) StopLocked();
    if (afeJoined_ && hub_) {
        const NTSTATUS st = hub_->Release(this);
        if (NT_SUCCESS(st)) afeJoined_ = false;
        return st;
    }
    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------------------
// Teardown helpers
// ---------------------------------------------------------------------------------------
void VoiceController::StopCvd()
{
    if (voiceStarted_ && mvmHandle_) {
        EPI_APR_HDR pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildMvmStopVoice(&pkt, sizeof(pkt), sessionId_, mvmHandle_));
    }
    if (vocprocAttached_ && mvmHandle_ && cvpHandle_) {
        EPI_PKT_VSS_MVM_ATTACH pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildMvmDetachVocproc(&pkt, sizeof(pkt), sessionId_, mvmHandle_, cvpHandle_));
    }
    if (vocprocEnabled_ && cvpHandle_) {
        EPI_APR_HDR pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildCvpDisable(&pkt, sizeof(pkt), sessionId_, cvpHandle_));
    }
    if (cvpHandle_) {
        EPI_APR_HDR pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildDestroySession(&pkt, sizeof(pkt), EPI_APR_SVC_CVP, sessionId_, cvpHandle_));
    }
    if (streamAttached_ && mvmHandle_ && cvsHandle_) {
        EPI_PKT_VSS_MVM_ATTACH pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildMvmDetachStream(&pkt, sizeof(pkt), sessionId_, mvmHandle_, cvsHandle_));
    }
    if (cvsHandle_) {
        EPI_APR_HDR pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildDestroySession(&pkt, sizeof(pkt), EPI_APR_SVC_CVS, sessionId_, cvsHandle_));
    }
    if (mvmHandle_) {
        EPI_APR_HDR pkt;
        (void)VoiceCmd(&pkt, EpiVoiceBuildDestroySession(&pkt, sizeof(pkt), EPI_APR_SVC_MVM, sessionId_, mvmHandle_));
    }

    voiceStarted_ = vocprocEnabled_ = vocprocAttached_ = streamAttached_ = false;
    mvmHandle_ = cvsHandle_ = cvpHandle_ = 0;
}

void VoiceController::StopAmps()
{
    TfaAmp* amps[2] = {&amps_.Top(), &amps_.Bottom()};
    bool reset = false;
    for (UINT32 i = 0; i < 2; ++i) {
        if (!ampTouched_[i]) continue;
        if (!amps[i]->Configured()) {
            reset = true;
            continue;
        }
        if (amps[i]->Running()) {
            uint16_t val = 0;
            ampPwr_[i] = TfaOk(amps[i]->ReadReg(0x00, &val)) ? val : 0xFFFFFFFFu;
            ampStatus1_[i] = TfaOk(amps[i]->ReadReg(0x11, &val)) ? val : 0xFFFFFFFFu;
            ampStatus0_[i] = TfaOk(amps[i]->ReadReg(0x10, &val)) ? val : 0xFFFFFFFFu;
            ampManState_[i] = TfaOk(amps[i]->ReadReg(0x14, &val)) ? val : 0xFFFFFFFFu;
        }
        if (!TfaOk(amps[i]->PowerDown())) reset = true;
    }
    if (reset) {
        ResetAmps();
        safetyResets_++;
    }
    ampTouched_[0] = ampTouched_[1] = false;
}

void VoiceController::StopTxCodecAndPort()
{
    if (txPortStarted_) {
        EPI_PKT_AFE_PORT pkt;
        (void)hub_->Command(this, &pkt, EpiAfeBuildPortCmd(&pkt, sizeof(pkt), kActiveAudioSocProfile.boleroTxDmaPortId,
                                                           EPI_AFE_PORT_CMD_DEVICE_STOP), &slowAfeDsp_);
    }
    txPortStarted_ = false;

    if (registersOpen_) tx_.DisableDecimators();
    if (txPortsOn_) (void)codec_.DisablePorts();
    if (codecTouched_) (void)codec_.DisableAnalog();
    if (resetTouched_) {
        (void)reset_.SetRunning(false);
        delay_.StallUs(reset_.kResetHoldUs);
    }
    if (swrStarted_) swr_.Stop();
    if (registersOpen_) (void)tx_.Teardown();
    if (resetTouched_) reset_.Restore();
    resetMmio_.Unmap();
    lpass_.Close();
    registersOpen_ = resetTouched_ = swrStarted_ = codecTouched_ = txPortsOn_ = false;
}

void VoiceController::StopRxPortAndPower()
{
    InterlockedExchange(&powered_, 0);
    EPI_PKT_AFE_CLOCK_SET clk;
    if (txNplOn_) (void)hub_->Command(this, &clk, EpiAfeBuildClockSet(&clk, sizeof(clk), EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0), &slowAfeDsp_);
    if (txMclkOn_) (void)hub_->Command(this, &clk, EpiAfeBuildClockSet(&clk, sizeof(clk), EPI_AFE_CLK_TX_CORE_MCLK, 0), &slowAfeDsp_);

    EPI_PKT_AFE_HW_DEVOTE devote;
    const bool dcodec = dcodecHandle_ && hub_->Command(this, &devote,
                                                       EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_DCODEC, dcodecHandle_),
                                                       &slowAfeDsp_);
    const bool macro = macroHandle_ && hub_->Command(this, &devote,
                                                     EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_MACRO, macroHandle_),
                                                     &slowAfeDsp_);
    if (macroVoted_ || dcodecVoted_) {
        const bool lost = hub_->Lost(this);
        votesLeft_ = lost ? 0u : ((macroVoted_ && !macro ? 1u : 0u) | (dcodecVoted_ && !dcodec ? 2u : 0u));
    }
    macroVoted_ = dcodecVoted_ = txMclkOn_ = txNplOn_ = false;
    macroHandle_ = dcodecHandle_ = 0;

    if (rxPortStarted_) {
        EPI_PKT_AFE_PORT pkt;
        (void)hub_->Command(this, &pkt, EpiAfeBuildPortCmd(&pkt, sizeof(pkt), kActiveAudioSocProfile.spkMi2sPortId,
                                                           EPI_AFE_PORT_CMD_DEVICE_STOP), &slowAfeDsp_);
    }
    if (rxConfigured_) {
        (void)hub_->Command(this, &clk, EpiAfeBuildClockSet(&clk, sizeof(clk), kActiveAudioSocProfile.spkMi2sClkId, 0), &slowAfeDsp_);
    }
    rxPortStarted_ = rxConfigured_ = false;
}

void VoiceController::StopLocked()
{
    const UINT64 beginMs = VoiceNowMs();
    active_ = false;
    hwReady_ = false;

    StopCvd();
    StopAmps();
    if (busBegun_) bus_.End();
    if (bus_.client.Connected()) bus_.client.Close();
    busBegun_ = false;
    StopTxCodecAndPort();
    StopRxPortAndPower();
    if (pinsMapped_) {
        pins_.Restore();
        mmio_.Unmap();
    }
    pinsMapped_ = false;
    if (afeJoined_) {
        if (NT_SUCCESS(hub_->Release(this))) afeJoined_ = false;
    }

    stopMs_ = static_cast<UINT32>(VoiceNowMs() - beginMs);

    if (interlockHeld_) {
        interlockHeld_ = false;
        if (interlock_->Release() && callbacks_.OnExitVoice) callbacks_.OnExitVoice(callbacks_.Context);
    }
}

void VoiceController::FillStatus(EPIAUDIO_VOICE_STATUS* out, NTSTATUS overall)
{
    RtlZeroMemory(out, sizeof(*out));
    out->Magic = EPIAV_MAGIC;
    out->Version = EPIAV_VERSION;
    out->Size = sizeof(*out);
    out->Overall = static_cast<INT32>(overall);
    out->Active = active_ ? 1u : 0u;
    out->SessionId = sessionId_;
    out->Route = static_cast<UINT32>(route_);
    out->TxMute = txMute_;
    out->RxVolumeStep = rxVolumeStep_;
    out->UsedCvpV3 = usedCvpV3_ ? 1u : 0u;
    out->VoiceGlinkOpen = afeJoined_ ? 1u : 0u;
    out->Pinned = 0u;
    out->VoiceRefCount = interlock_ ? interlock_->RefCount() : 0;
    out->AfeHubJoined = afeJoined_ ? 1u : 0u;
    out->HwReady = hwReady_ ? 1u : 0u;
    out->MvmHandle = mvmHandle_;
    out->CvsHandle = cvsHandle_;
    out->CvpHandle = cvpHandle_;
    out->LastStep = lastStep_;
    out->LastOpcode = lastOpcode_;
    out->LastAprStatus = lastAprStatus_;
    out->LastDspStatus = lastDspStatus_;
    out->CvdIntVersion = cvdIntVersion_;
    CopyCvdVersion(out->CvdVersion, cvdVersion_);
    out->Starts = starts_;
    out->Updates = updates_;
    out->Stops = stops_;
    out->Errors = errors_;
    out->StartMs = startMs_;
    out->StopMs = stopMs_;
    out->AmpStatus0[0] = ampStatus0_[0];
    out->AmpStatus0[1] = ampStatus0_[1];
    out->AmpStatus1[0] = ampStatus1_[0];
    out->AmpStatus1[1] = ampStatus1_[1];
    out->SafetyResets = safetyResets_;
    out->VotesLeft = votesLeft_;
    out->CodecId = codecId_;
    out->Variant = variant_;
    out->CvpApiVersion = cvpApiVersion_;
    out->DualControlDsp = dualControlDsp_;
    out->DevChDsp = devChDsp_;
    out->MediaFmtRxDsp = mediaFmtRxDsp_;
    out->MediaFmtTxDsp = mediaFmtTxDsp_;
    out->TopoCommitDsp = topoCommitDsp_;
    out->MfcMixerDsp = mfcMixerDsp_;
    out->MfcCfgDsp = mfcCfgDsp_;
    out->CvpMuteRxDsp = cvpMuteRxDsp_;
    out->CvpMuteTxDsp = cvpMuteTxDsp_;
    out->CvsMuteDsp = cvsMuteDsp_;
    out->VolStepDsp = volStepDsp_;
    out->AmpPwr[0] = ampPwr_[0];
    out->AmpPwr[1] = ampPwr_[1];
    out->AmpManState[0] = ampManState_[0];
    out->AmpManState[1] = ampManState_[1];
}

} // namespace audio
} // namespace epi
