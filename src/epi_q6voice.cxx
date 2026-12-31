// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - Q6Voice CVD V2/V2.4 APR protocol layer.
// See epi_q6voice.hxx for opcode provenance from SM7325 apr_dlkm.ko and q6_dlkm.ko.

#include "epi_q6voice.hxx"
#include <string.h>

namespace
{
void FillVoiceHdr(EPI_APR_HDR* Hdr, UINT32 Size, UINT8 Svc, UINT16 SrcPort, UINT16 DstPort, UINT32 Opcode)
{
    Hdr->HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_SEQ_CMD);
    Hdr->PktSize = static_cast<UINT16>(Size);
    Hdr->SrcSvc = Svc;
    Hdr->SrcDomain = EPI_APR_DOMAIN_APPS;
    Hdr->SrcPort = SrcPort;
    Hdr->DstSvc = Svc;
    Hdr->DstDomain = EPI_APR_DOMAIN_ADSP;
    Hdr->DstPort = DstPort;
    Hdr->Token = 0;
    Hdr->Opcode = Opcode;
}

template <class T> T* BeginVoice(void* Buf, UINT32 Cap)
{
    if (!Buf || Cap < sizeof(T)) return nullptr;
    memset(Buf, 0, sizeof(T));
    return static_cast<T*>(Buf);
}

BOOLEAN ValidVoiceSession(UINT32 SessionId)
{
    return SessionId == EPI_VOICE_SESSION_MMODE1 || SessionId == EPI_VOICE_SESSION_MMODE2;
}

BOOLEAN ValidVoiceSvc(UINT8 Svc)
{
    return Svc == EPI_APR_SVC_MVM || Svc == EPI_APR_SVC_CVS || Svc == EPI_APR_SVC_CVP;
}

UINT32 BuildPassive(void* Buf, UINT32 Cap, UINT8 Svc, UINT32 SessionId, UINT32 Opcode)
{
    if (!ValidVoiceSession(SessionId)) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CREATE_PASSIVE>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), Svc, EpiVoiceSessionPort(SessionId), 0, Opcode);
    const char* name = EpiVoiceSessionName(SessionId);
    const size_t len = strlen(name);
    if (len >= sizeof(p->Name)) return 0;
    memcpy(p->Name, name, len + 1);
    return sizeof(*p);
}

UINT32 BuildAttach(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 Handle, UINT32 Opcode)
{
    if (!ValidVoiceSession(SessionId) || !MvmHandle || !Handle) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_MVM_ATTACH>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_MVM, EpiVoiceSessionPort(SessionId), MvmHandle, Opcode);
    p->Handle = Handle;
    return sizeof(*p);
}

EPI_APR_STATUS VoiceSimpleCmd(EpiQ6Apr* Apr, void* Pkt, UINT32 Size, UINT32* DspStatus, UINT32 TimeoutMs)
{
    if (DspStatus) *DspStatus = 0;
    if (!Apr || !Size) return EPI_APR_INVALID_PARAM;
    EPI_APR_RESULT res = {};
    const EPI_APR_STATUS st = Apr->Transact(Pkt, Size, 0, nullptr, 0, &res, TimeoutMs);
    if (DspStatus) *DspStatus = res.DspStatus;
    return st;
}

EPI_APR_STATUS VoiceCreateCmd(EpiQ6Apr* Apr, void* Pkt, UINT32 Size, UINT16* OutHandle, UINT32* DspStatus, UINT32 TimeoutMs)
{
    if (DspStatus) *DspStatus = 0;
    if (OutHandle) *OutHandle = 0;
    if (!Apr || !OutHandle || !Size) return EPI_APR_INVALID_PARAM;
    EPI_APR_RESULT res = {};
    const EPI_APR_STATUS st = Apr->Transact(Pkt, Size, 0, nullptr, 0, &res, TimeoutMs);
    if (DspStatus) *DspStatus = res.DspStatus;
    if (st != EPI_APR_OK) return st;
    if (!res.SrcPort) return EPI_APR_BAD_RESPONSE;
    *OutHandle = res.SrcPort;
    return EPI_APR_OK;
}
} // namespace

const char* EpiVoiceSessionName(UINT32 SessionId)
{
    const auto& soc = epi::audio::kActiveAudioSocProfile;
    if (SessionId == EPI_VOICE_SESSION_MMODE1) return soc.voiceMmode1Name;
    if (SessionId == EPI_VOICE_SESSION_MMODE2) return soc.voiceMmode2Name;
    return nullptr;
}

UINT16 EpiVoiceSessionPort(UINT32 SessionId)
{
    const auto& soc = epi::audio::kActiveAudioSocProfile;
    if (SessionId == EPI_VOICE_SESSION_MMODE1) return soc.voiceMmode1Port;
    if (SessionId == EPI_VOICE_SESSION_MMODE2) return soc.voiceMmode2Port;
    return 0;
}

UINT32 EpiVoiceParseCvdIntVersion(const char* Version)
{
    if (!Version || !Version[0]) return 0;
    if (strcmp(Version, "0.0") == 0) return 1;
    if (strcmp(Version, "2.1") == 0) return 2;
    if (strcmp(Version, "2.2") == 0) return 3;
    if (strcmp(Version, "2.3") == 0) return 4;
    if (strcmp(Version, "2.4") == 0) return 5;
    // Any future "2.x" (x >= 5) or "3.x" uses the V3 CVP commands.
    if (Version[0] == '2' && Version[1] == '.' && Version[2] >= '5' && Version[2] <= '9') return 5;
    if (Version[0] >= '3' && Version[0] <= '9' && Version[1] == '.') return 5;
    return 0;
}

// ---------------------------------------------------------------------------------------------------------------
// Pure packet builders
// ---------------------------------------------------------------------------------------------------------------
UINT32 EpiVoiceBuildMvmGetCvdVersion(void* Buf, UINT32 Cap, UINT16 SrcPort)
{
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_MVM, SrcPort, 0, EPI_VSS_IMVM_CMD_GET_CVD_VERSION);
}

UINT32 EpiVoiceBuildMvmCreatePassive(void* Buf, UINT32 Cap, UINT32 SessionId)
{
    return BuildPassive(Buf, Cap, EPI_APR_SVC_MVM, SessionId, EPI_VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION);
}

UINT32 EpiVoiceBuildCvsCreatePassive(void* Buf, UINT32 Cap, UINT32 SessionId)
{
    return BuildPassive(Buf, Cap, EPI_APR_SVC_CVS, SessionId, EPI_VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION);
}

UINT32 EpiVoiceBuildCvpCreateFull(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 TxPortId, UINT16 RxPortId,
                                  UINT32 TxTopologyId, UINT32 RxTopologyId, UINT32 ProfileId,
                                  UINT32 VocprocMode, UINT16 EcRefPortId, BOOLEAN UseV3)
{
    if (!ValidVoiceSession(SessionId)) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_CREATE>(Buf, Cap);
    if (!p) return 0;
    const UINT32 opcode = UseV3 ? EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3
                                : EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), 0, opcode);
    p->Direction = EPI_VSS_IVOCPROC_DIRECTION_RX_TX;
    p->TxPortId = TxPortId;
    p->TxTopologyId = TxTopologyId;
    p->RxPortId = RxPortId;
    p->RxTopologyId = RxTopologyId;
    p->ProfileId = ProfileId;
    p->VocprocMode = VocprocMode;
    p->EcRefPortId = EcRefPortId;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpSetDevice(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                 UINT16 TxPortId, UINT16 RxPortId, UINT32 TxTopologyId, UINT32 RxTopologyId,
                                 UINT32 VocprocMode, UINT16 EcRefPortId, BOOLEAN UseV3)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_SET_DEVICE>(Buf, Cap);
    if (!p) return 0;
    const UINT32 opcode = UseV3 ? EPI_VSS_IVOCPROC_CMD_SET_DEVICE_V3 : EPI_VSS_IVOCPROC_CMD_SET_DEVICE_V2;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle, opcode);
    p->TxPortId = TxPortId;
    p->TxTopologyId = TxTopologyId;
    p->RxPortId = RxPortId;
    p->RxTopologyId = RxTopologyId;
    p->VocprocMode = VocprocMode;
    p->EcRefPortId = EcRefPortId;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildMvmAttachStream(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle)
{
    return BuildAttach(Buf, Cap, SessionId, MvmHandle, CvsHandle, EPI_VSS_IMVM_CMD_ATTACH_STREAM);
}

UINT32 EpiVoiceBuildMvmDetachStream(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle)
{
    return BuildAttach(Buf, Cap, SessionId, MvmHandle, CvsHandle, EPI_VSS_IMVM_CMD_DETACH_STREAM);
}

UINT32 EpiVoiceBuildMvmAttachVocproc(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle)
{
    return BuildAttach(Buf, Cap, SessionId, MvmHandle, CvpHandle, EPI_VSS_IMVM_CMD_ATTACH_VOCPROC);
}

UINT32 EpiVoiceBuildMvmDetachVocproc(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle)
{
    return BuildAttach(Buf, Cap, SessionId, MvmHandle, CvpHandle, EPI_VSS_IMVM_CMD_DETACH_VOCPROC);
}

UINT32 EpiVoiceBuildMvmSetCalNetwork(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT32 NetworkId)
{
    if (!ValidVoiceSession(SessionId) || !MvmHandle) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_MVM_SET_CAL_ID>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_MVM, EpiVoiceSessionPort(SessionId), MvmHandle,
                 EPI_VSS_IMVM_CMD_SET_CAL_NETWORK);
    p->Id = NetworkId;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildMvmSetCalMediaType(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT32 MediaTypeId)
{
    if (!ValidVoiceSession(SessionId) || !MvmHandle) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_MVM_SET_CAL_ID>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_MVM, EpiVoiceSessionPort(SessionId), MvmHandle,
                 EPI_VSS_IMVM_CMD_SET_CAL_MEDIA_TYPE);
    p->Id = MediaTypeId;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildMvmDualControl(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, BOOLEAN Enable)
{
    if (!ValidVoiceSession(SessionId) || !MvmHandle) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_MVM_DUAL_CONTROL>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_MVM, EpiVoiceSessionPort(SessionId), MvmHandle,
                 EPI_VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL);
    p->Enable = Enable ? 1u : 0u;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpTopologyCommit(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle) return 0;
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                             EPI_VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT);
}

UINT32 EpiVoiceBuildCvpDevChannels(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                   UINT16 NumChannels, UINT16 ChannelType)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || !NumChannels) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_DEV_CHANNELS>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS);
    p->NumChannels = NumChannels;
    p->ChannelType = ChannelType;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpMediaFormat(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                   UINT32 ParamId, UINT32 PortId, UINT16 NumChannels,
                                   UINT16 AlsaFormat, UINT32 SampleRate)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || !SampleRate || !NumChannels || NumChannels > 8) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_MEDIA_FMT>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_ICOMMON_CMD_SET_PARAM_V2);
    p->DataSize = 0x38u; // 12B param hdr + 44B media fmt payload (q6common_pack_pp_params V2)
    p->ModuleId = EPI_VSS_MODULE_MEDIA_FMT;
    p->ParamId = ParamId;
    p->ParamSize = 0x2Cu;
    p->PortId = PortId;
    p->NumChannels = NumChannels;
    p->AlsaFormat = AlsaFormat;
    p->SampleRate = SampleRate;
    for (UINT16 i = 0; i < NumChannels; ++i) p->ChannelMap[i] = static_cast<UINT8>(i + 1u); // FL=1, FR=2...
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpChInfoV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                UINT32 ParamId, UINT32 NumChannels, UINT32 AlsaFormat)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || !NumChannels || NumChannels > 8) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_CH_INFO_V2>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_ICOMMON_CMD_SET_PARAM_V2);
    p->DataSize = 0x34u; // 12B param hdr + 40B payload (q6_dlkm.ko 0x46c24)
    p->ModuleId = EPI_VSS_MODULE_MEDIA_FMT;
    p->ParamId = ParamId;
    p->ParamSize = 0x28u;
    p->NumChannels = NumChannels;
    p->AlsaFormat = AlsaFormat;
    for (UINT32 i = 0; i < NumChannels; ++i) p->ChannelMap[i] = static_cast<UINT8>(i + 1u);
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpChMixerV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                 UINT16 NumOutChannels)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || !NumOutChannels) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_CH_MIXER_V2>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_ICOMMON_CMD_SET_PARAM_V2);
    p->DataSize = 0x20u; // 12B param hdr + 20B payload (q6_dlkm.ko 0x3e268)
    p->ModuleId = EPI_VSS_MODULE_MFC;
    p->ParamId = EPI_VSS_PARAM_MFC_CH_MIXER;
    p->ParamSize = 0x14u;
    p->NumOutChannels = NumOutChannels;
    p->Map[0] = 1u;
    p->Map[1] = 1u;
    p->Map[2] = 2u;
    p->Map[3] = 1u;
    p->Weights[0] = 0x4000u;
    p->Weights[1] = 0x4000u;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpMfcConfigV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                  UINT32 SampleRate, UINT16 NumChannels, UINT16 BitsPerSample)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || !SampleRate || !NumChannels || NumChannels > 8) return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_CVP_MFC_CONFIG_V2>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_ICOMMON_CMD_SET_PARAM_V2);
    p->DataSize = 0x54u; // 12B param hdr + 72B payload (q6_dlkm.ko 0x3e558)
    p->ModuleId = EPI_VSS_MODULE_MFC;
    p->ParamId = EPI_VSS_PARAM_MFC_CONFIG;
    p->ParamSize = 0x48u;
    p->SampleRate = SampleRate;
    p->BitsPerSample = BitsPerSample;
    p->NumChannels = NumChannels;
    for (UINT16 i = 0; i < NumChannels; ++i) p->ChannelMap[i] = static_cast<UINT16>(i + 1u);
    return sizeof(*p);
}

UINT32 EpiVoiceBuildCvpSetMuteV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                 UINT16 Direction, UINT16 MuteFlag, UINT16 RampMs)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || Direction > EPI_VSS_IVOCPROC_DIRECTION_RX_TX || MuteFlag > 1)
        return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_SET_MUTE_V2>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_IVOCPROC_CMD_SET_DEVICE_MUTE_V2);
    p->Direction = Direction;
    p->MuteFlag = MuteFlag;
    p->RampDurationMs = RampMs;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildMvmStartVoice(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle)
{
    if (!ValidVoiceSession(SessionId) || !MvmHandle) return 0;
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_MVM, EpiVoiceSessionPort(SessionId), MvmHandle,
                             EPI_VSS_IMVM_CMD_START_VOICE);
}

UINT32 EpiVoiceBuildMvmStopVoice(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle)
{
    if (!ValidVoiceSession(SessionId) || !MvmHandle) return 0;
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_MVM, EpiVoiceSessionPort(SessionId), MvmHandle,
                             EPI_VSS_IMVM_CMD_STOP_VOICE);
}

UINT32 EpiVoiceBuildCvpEnable(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle) return 0;
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                             EPI_VSS_IVOCPROC_CMD_ENABLE);
}

UINT32 EpiVoiceBuildCvpDisable(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle) return 0;
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                             EPI_VSS_IVOCPROC_CMD_DISABLE);
}

UINT32 EpiVoiceBuildDestroySession(void* Buf, UINT32 Cap, UINT8 Svc, UINT32 SessionId, UINT16 Handle)
{
    if (!ValidVoiceSvc(Svc) || !ValidVoiceSession(SessionId) || !Handle) return 0;
    return EpiAprBuildSimple(Buf, Cap, Svc, EpiVoiceSessionPort(SessionId), Handle,
                             EPI_APR_IBASIC_CMD_DESTROY_SESSION);
}

UINT32 EpiVoiceBuildStreamSetMuteV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvsHandle,
                                    UINT16 Direction, UINT16 MuteFlag, UINT16 RampMs)
{
    if (!ValidVoiceSession(SessionId) || !CvsHandle || Direction > EPI_VSS_IVOCPROC_DIRECTION_RX_TX || MuteFlag > 1)
        return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_SET_MUTE_V2>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVS, EpiVoiceSessionPort(SessionId), CvsHandle,
                 EPI_VSS_ISTREAM_CMD_SET_MUTE_V2);
    p->Direction = Direction;
    p->MuteFlag = MuteFlag;
    p->RampDurationMs = RampMs;
    return sizeof(*p);
}

UINT32 EpiVoiceBuildVolumeSetStep(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                  UINT16 Direction, UINT32 Step, UINT16 RampMs)
{
    if (!ValidVoiceSession(SessionId) || !CvpHandle || Direction > EPI_VSS_IVOCPROC_DIRECTION_RX_TX ||
        Step > EPI_VSS_MAX_VOLUME_STEP)
        return 0;
    auto* p = BeginVoice<EPI_PKT_VSS_VOL_SET_STEP>(Buf, Cap);
    if (!p) return 0;
    FillVoiceHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_CVP, EpiVoiceSessionPort(SessionId), CvpHandle,
                 EPI_VSS_IVOLUME_CMD_SET_STEP);
    p->Direction = Direction;
    p->Step = Step;
    p->RampDurationMs = RampMs;
    return sizeof(*p);
}

// ---------------------------------------------------------------------------------------------------------------
// Synchronous service calls
// ---------------------------------------------------------------------------------------------------------------
EPI_APR_STATUS EpiVoiceGetCvdVersion(EpiQ6Apr* Apr, UINT32 SessionId, char (&OutVersion)[EPI_VSS_CVD_VERSION_MAX],
                                     UINT32* OutIntVersion, UINT32* DspStatus, UINT32 TimeoutMs)
{
    memset(OutVersion, 0, sizeof(OutVersion));
    if (OutIntVersion) *OutIntVersion = 0;
    if (DspStatus) *DspStatus = 0;
    if (!Apr || !ValidVoiceSession(SessionId)) return EPI_APR_INVALID_PARAM;

    EPI_APR_HDR pkt;
    const UINT32 n = EpiVoiceBuildMvmGetCvdVersion(&pkt, sizeof(pkt), EpiVoiceSessionPort(SessionId));
    char rsp[EPI_VSS_CVD_VERSION_MAX] = {};
    EPI_APR_RESULT res = {};
    const EPI_APR_STATUS st = Apr->Transact(&pkt, n, EPI_VSS_IMVM_RSP_GET_CVD_VERSION, rsp, sizeof(rsp) - 1, &res,
                                            TimeoutMs);
    if (DspStatus) *DspStatus = res.DspStatus;
    if (st != EPI_APR_OK) return st;
    if (res.RspSize == 0) return EPI_APR_BAD_RESPONSE;
    const UINT32 copyLen = res.RspSize < (EPI_VSS_CVD_VERSION_MAX - 1) ? res.RspSize : (EPI_VSS_CVD_VERSION_MAX - 1);
    memcpy(OutVersion, rsp, copyLen);
    OutVersion[copyLen] = '\0';
    if (OutIntVersion) *OutIntVersion = EpiVoiceParseCvdIntVersion(OutVersion);
    return EPI_APR_OK;
}

EPI_APR_STATUS EpiVoiceCreateMvmSession(EpiQ6Apr* Apr, UINT32 SessionId, UINT16* OutHandle,
                                        UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CREATE_PASSIVE p;
    return VoiceCreateCmd(Apr, &p, EpiVoiceBuildMvmCreatePassive(&p, sizeof(p), SessionId), OutHandle, DspStatus,
                          TimeoutMs);
}

EPI_APR_STATUS EpiVoiceCreateCvsSession(EpiQ6Apr* Apr, UINT32 SessionId, UINT16* OutHandle,
                                        UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CREATE_PASSIVE p;
    return VoiceCreateCmd(Apr, &p, EpiVoiceBuildCvsCreatePassive(&p, sizeof(p), SessionId), OutHandle, DspStatus,
                          TimeoutMs);
}

EPI_APR_STATUS EpiVoiceCreateCvpSession(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 TxPortId, UINT16 RxPortId,
                                        BOOLEAN UseV3, UINT16* OutHandle, UINT32* DspStatus, UINT32 TimeoutMs)
{
    return EpiVoiceCreateCvpSessionEx(Apr, SessionId, TxPortId, RxPortId,
                                      EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE,
                                      EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE,
                                      EPI_VSS_NETWORK_ID_DEFAULT,
                                      EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING,
                                      EPI_VSS_IVOCPROC_PORT_ID_NONE, UseV3,
                                      OutHandle, DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceCreateCvpSessionEx(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 TxPortId, UINT16 RxPortId,
                                          UINT32 TxTopologyId, UINT32 RxTopologyId, UINT32 ProfileId,
                                          UINT32 VocprocMode, UINT16 EcRefPortId, BOOLEAN UseV3,
                                          UINT16* OutHandle, UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_CREATE p;
    return VoiceCreateCmd(Apr, &p,
                          EpiVoiceBuildCvpCreateFull(&p, sizeof(p), SessionId, TxPortId, RxPortId,
                                                     TxTopologyId, RxTopologyId, ProfileId,
                                                     VocprocMode, EcRefPortId, UseV3),
                          OutHandle, DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCvpDevChannels(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                         UINT16 NumChannels, UINT16 ChannelType,
                                         UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_DEV_CHANNELS p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpDevChannels(&p, sizeof(p), SessionId, CvpHandle, NumChannels, ChannelType),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCvpMediaFormat(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                         UINT32 ParamId, UINT32 PortId, UINT16 NumChannels,
                                         UINT16 AlsaFormat, UINT32 SampleRate,
                                         UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_MEDIA_FMT p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpMediaFormat(&p, sizeof(p), SessionId, CvpHandle, ParamId,
                                                      PortId, NumChannels, AlsaFormat, SampleRate),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCvpChInfoV2(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                      UINT32 ParamId, UINT32 NumChannels, UINT32 AlsaFormat,
                                      UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_CH_INFO_V2 p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpChInfoV2(&p, sizeof(p), SessionId, CvpHandle, ParamId,
                                                   NumChannels, AlsaFormat),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCvpChMixerV2(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                       UINT16 NumOutChannels, UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_CH_MIXER_V2 p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpChMixerV2(&p, sizeof(p), SessionId, CvpHandle, NumOutChannels),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCvpMfcConfigV2(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                        UINT32 SampleRate, UINT16 NumChannels, UINT16 BitsPerSample,
                                        UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_MFC_CONFIG_V2 p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpMfcConfigV2(&p, sizeof(p), SessionId, CvpHandle, SampleRate,
                                                      NumChannels, BitsPerSample),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetMvmDualControl(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, BOOLEAN Enable,
                                         UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_DUAL_CONTROL p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmDualControl(&p, sizeof(p), SessionId, MvmHandle, Enable),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetDeviceMute(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle, UINT16 Direction,
                                     BOOLEAN Mute, UINT16 RampMs, UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_SET_MUTE_V2 p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpSetMuteV2(&p, sizeof(p), SessionId, CvpHandle, Direction,
                                                    Mute ? 1u : 0u, RampMs),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceCommitCvpTopology(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                         UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_APR_HDR p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildCvpTopologyCommit(&p, sizeof(p), SessionId, CvpHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCvpDevice(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle, UINT16 TxPortId,
                                    UINT16 RxPortId, BOOLEAN UseV3, UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_CVP_SET_DEVICE p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildCvpSetDevice(&p, sizeof(p), SessionId, CvpHandle, TxPortId, RxPortId,
                                                   EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE,
                                                   EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE,
                                                   EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING,
                                                   EPI_VSS_IVOCPROC_PORT_ID_NONE, UseV3),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceAttachStream(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle,
                                    UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_ATTACH p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmAttachStream(&p, sizeof(p), SessionId, MvmHandle, CvsHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceDetachStream(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle,
                                    UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_ATTACH p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmDetachStream(&p, sizeof(p), SessionId, MvmHandle, CvsHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceAttachVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle,
                                     UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_ATTACH p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmAttachVocproc(&p, sizeof(p), SessionId, MvmHandle, CvpHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceDetachVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle,
                                     UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_ATTACH p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmDetachVocproc(&p, sizeof(p), SessionId, MvmHandle, CvpHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCalNetwork(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT32 NetworkId,
                                     UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_SET_CAL_ID p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmSetCalNetwork(&p, sizeof(p), SessionId, MvmHandle, NetworkId),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetCalMediaType(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT32 MediaTypeId,
                                       UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_MVM_SET_CAL_ID p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmSetCalMediaType(&p, sizeof(p), SessionId, MvmHandle, MediaTypeId),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceEnableVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                     UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_APR_HDR p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildCvpEnable(&p, sizeof(p), SessionId, CvpHandle), DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceDisableVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                      UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_APR_HDR p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildCvpDisable(&p, sizeof(p), SessionId, CvpHandle), DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceStart(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle,
                             UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_APR_HDR p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmStartVoice(&p, sizeof(p), SessionId, MvmHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceStop(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle,
                            UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_APR_HDR p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildMvmStopVoice(&p, sizeof(p), SessionId, MvmHandle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceDestroySession(EpiQ6Apr* Apr, UINT8 Svc, UINT32 SessionId, UINT16 Handle,
                                      UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_APR_HDR p;
    return VoiceSimpleCmd(Apr, &p, EpiVoiceBuildDestroySession(&p, sizeof(p), Svc, SessionId, Handle),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetStreamMute(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvsHandle, BOOLEAN Mute,
                                     UINT16 RampMs, UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_SET_MUTE_V2 p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildStreamSetMuteV2(&p, sizeof(p), SessionId, CvsHandle, EPI_VSS_DIRECTION_TX,
                                                       Mute ? 1u : 0u, RampMs),
                          DspStatus, TimeoutMs);
}

EPI_APR_STATUS EpiVoiceSetRxVolumeStep(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle, UINT32 Step,
                                       UINT16 RampMs, UINT32* DspStatus, UINT32 TimeoutMs)
{
    EPI_PKT_VSS_VOL_SET_STEP p;
    return VoiceSimpleCmd(Apr, &p,
                          EpiVoiceBuildVolumeSetStep(&p, sizeof(p), SessionId, CvpHandle, EPI_VSS_DIRECTION_RX,
                                                     Step, RampMs),
                          DspStatus, TimeoutMs);
}
