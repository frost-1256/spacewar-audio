// SPDX-License-Identifier: MIT
//
// Host unit tests for Stage 3C Q6Voice groundwork:
//   - Verified CVD V2/V2.4 APR packet framing, sizes, offsets, and opcodes (q6_dlkm.ko)
//   - Shared "lpass/apr_audio_svc" session lifecycle (probe, start, V3->V2 fallback, mute, vol, stop)
//   - VoiceInterlock ref-counting, 0->1 / 1->0 transitions, underflow guard, WASAPI gating
//   - TfaProfile::Receiver single-amp (0x34 only, 0x35 Powerdown) vs Speaker (0x34 + 0x35)
//   - IOCTL struct layouts and parameter validation
#include "../src/epi_q6voice.hxx"
#include "../src/epi_voice_interlock.hxx"
#include "../src/epi_tfa9873.cxx"
#include "../src/driver/epi_audio_voice_ioctl.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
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

struct SentPacket {
    std::vector<UINT8> Bytes;
    const EPI_APR_HDR* Hdr() const { return reinterpret_cast<const EPI_APR_HDR*>(Bytes.data()); }
};

struct MockVoiceDsp {
    EpiQ6Apr* Apr = nullptr;
    std::vector<SentPacket> Log;
    const char* CvdVersion = "2.3";
    bool FailCvpV3 = false;
    bool FailStartVoice = false;
    bool CvpEnabled = false;
    UINT16 NextMvm = 0x2001;
    UINT16 NextCvs = 0x3002;
    UINT16 NextCvp = 0x4003;
    UINT32 MuteCalls = 0;
    UINT16 LastMute = 0xFFFF;
    UINT32 VolCalls = 0;
    UINT32 LastVol = 0xFFFFFFFFu;

    void ReplyBasic(const EPI_APR_HDR& req, UINT16 srcPort, UINT32 status)
    {
        struct {
            EPI_APR_HDR Hdr;
            EPI_APR_BASIC_RESULT Res;
        } pkt = {};
        pkt.Hdr.HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_CMD_RSP);
        pkt.Hdr.PktSize = sizeof(pkt);
        pkt.Hdr.SrcSvc = req.DstSvc;
        pkt.Hdr.SrcDomain = EPI_APR_DOMAIN_ADSP;
        pkt.Hdr.SrcPort = srcPort;
        pkt.Hdr.DstSvc = req.SrcSvc;
        pkt.Hdr.DstDomain = EPI_APR_DOMAIN_APPS;
        pkt.Hdr.DstPort = req.SrcPort;
        pkt.Hdr.Token = req.Token;
        pkt.Hdr.Opcode = EPI_APR_BASIC_RSP_RESULT;
        pkt.Res.Opcode = req.Opcode;
        pkt.Res.Status = status;
        Apr->OnReceive(&pkt, sizeof(pkt));
    }

    void ReplyCvdVersion(const EPI_APR_HDR& req)
    {
        UINT8 buf[sizeof(EPI_APR_HDR) + 32] = {};
        auto* h = reinterpret_cast<EPI_APR_HDR*>(buf);
        const UINT32 len = static_cast<UINT32>(std::strlen(CvdVersion) + 1);
        h->HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_CMD_RSP);
        h->PktSize = static_cast<UINT16>(sizeof(EPI_APR_HDR) + len);
        h->SrcSvc = req.DstSvc;
        h->SrcDomain = EPI_APR_DOMAIN_ADSP;
        h->SrcPort = 0;
        h->DstSvc = req.SrcSvc;
        h->DstDomain = EPI_APR_DOMAIN_APPS;
        h->DstPort = req.SrcPort;
        h->Token = req.Token;
        h->Opcode = EPI_VSS_IMVM_RSP_GET_CVD_VERSION;
        std::memcpy(buf + sizeof(EPI_APR_HDR), CvdVersion, len);
        Apr->OnReceive(buf, h->PktSize);
    }

    static BOOLEAN SendThunk(void* ctx, const void* data, UINT32 size)
    {
        auto* self = static_cast<MockVoiceDsp*>(ctx);
        SentPacket p;
        p.Bytes.assign(static_cast<const UINT8*>(data), static_cast<const UINT8*>(data) + size);
        const EPI_APR_HDR* h = p.Hdr();
        EPI_APR_HDR req = *h;
        self->Log.push_back(std::move(p));

        switch (req.Opcode) {
        case EPI_VSS_IMVM_CMD_GET_CVD_VERSION:
            self->ReplyCvdVersion(req);
            break;
        case EPI_VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION:
            self->ReplyBasic(req, self->NextMvm, 0);
            break;
        case EPI_VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION:
            self->ReplyBasic(req, self->NextCvs, 0);
            break;
        case EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3:
            if (self->FailCvpV3) self->ReplyBasic(req, 0, 2);
            else self->ReplyBasic(req, self->NextCvp, 0);
            break;
        case EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2:
            self->ReplyBasic(req, self->NextCvp, 0);
            break;
        case EPI_VSS_IVOCPROC_CMD_ENABLE:
            self->CvpEnabled = true;
            self->ReplyBasic(req, req.DstPort, 0);
            break;
        case EPI_VSS_IVOCPROC_CMD_DISABLE:
            self->CvpEnabled = false;
            self->ReplyBasic(req, req.DstPort, 0);
            break;
        case EPI_VSS_IMVM_CMD_ATTACH_VOCPROC:
            // Match SM7325 CVD V2.4: attaching an un-enabled CVP session fails with ADSP_EFAILED (1).
            self->ReplyBasic(req, req.DstPort, self->CvpEnabled ? 0 : 1);
            break;
        case EPI_VSS_IMVM_CMD_START_VOICE:
            self->ReplyBasic(req, req.DstPort, self->FailStartVoice ? 9 : 0);
            break;
        case EPI_VSS_ISTREAM_CMD_SET_MUTE_V2: {
            const auto* m = reinterpret_cast<const EPI_PKT_VSS_SET_MUTE_V2*>(data);
            self->MuteCalls++;
            self->LastMute = m->MuteFlag;
            self->ReplyBasic(req, req.DstPort, 0);
            break;
        }
        case EPI_VSS_IVOLUME_CMD_SET_STEP: {
            const auto* v = reinterpret_cast<const EPI_PKT_VSS_VOL_SET_STEP*>(data);
            self->VolCalls++;
            self->LastVol = v->Step;
            self->ReplyBasic(req, req.DstPort, 0);
            break;
        }
        default:
            self->ReplyBasic(req, req.DstPort, 0);
            break;
        }
        return TRUE;
    }
};

static void TestPacketBuilders()
{
    CHECK(std::strcmp(EpiVoiceSessionName(0), "11C05000") == 0);
    CHECK(std::strcmp(EpiVoiceSessionName(1), "11DC5000") == 0);
    CHECK(EpiVoiceSessionName(2) == nullptr);
    CHECK(EpiVoiceSessionPort(0) == 6 && EpiVoiceSessionPort(1) == 7 && EpiVoiceSessionPort(2) == 0);
    CHECK(EpiVoiceParseCvdIntVersion("0.0") == 1);
    CHECK(EpiVoiceParseCvdIntVersion("2.1") == 2);
    CHECK(EpiVoiceParseCvdIntVersion("2.2") == 3);
    CHECK(EpiVoiceParseCvdIntVersion("2.3") == 4);
    CHECK(EpiVoiceParseCvdIntVersion("2.4") == 5);
    CHECK(EpiVoiceParseCvdIntVersion("2.6") == 5);
    CHECK(EpiVoiceParseCvdIntVersion("3.0") == 5);
    CHECK(EpiVoiceParseCvdIntVersion("") == 0);

    UINT8 buf[128];
    CHECK(EpiVoiceBuildMvmCreatePassive(buf, 39, 0) == 0);
    CHECK(EpiVoiceBuildMvmCreatePassive(buf, sizeof(buf), 2) == 0);

    UINT32 n = EpiVoiceBuildMvmCreatePassive(buf, sizeof(buf), EPI_VOICE_SESSION_MMODE1);
    CHECK(n == 0x28);
    const auto* mvm = reinterpret_cast<const EPI_PKT_VSS_CREATE_PASSIVE*>(buf);
    CHECK(mvm->Hdr.HdrField == 0x0250 && mvm->Hdr.PktSize == 0x28);
    CHECK(mvm->Hdr.SrcSvc == 9 && mvm->Hdr.DstSvc == 9);
    CHECK(mvm->Hdr.SrcDomain == EPI_APR_DOMAIN_APPS && mvm->Hdr.DstDomain == EPI_APR_DOMAIN_ADSP);
    CHECK(mvm->Hdr.SrcPort == 6 && mvm->Hdr.DstPort == 0);
    CHECK(mvm->Hdr.Opcode == 0x000110FFu && std::strcmp(mvm->Name, "11C05000") == 0);

    n = EpiVoiceBuildCvsCreatePassive(buf, sizeof(buf), EPI_VOICE_SESSION_MMODE2);
    CHECK(n == 0x28);
    const auto* cvs = reinterpret_cast<const EPI_PKT_VSS_CREATE_PASSIVE*>(buf);
    CHECK(cvs->Hdr.SrcSvc == 10 && cvs->Hdr.DstSvc == 10 && cvs->Hdr.SrcPort == 7);
    CHECK(cvs->Hdr.Opcode == 0x00011140u && std::strcmp(cvs->Name, "11DC5000") == 0);

    n = EpiVoiceBuildCvpCreateFull(buf, sizeof(buf), 0, 0xB037, 0x1000,
                                  EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE, EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE,
                                  EPI_VSS_NETWORK_ID_DEFAULT, EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING,
                                  EPI_VSS_IVOCPROC_PORT_ID_NONE, TRUE);
    CHECK(n == 0x40);
    const auto* cvp = reinterpret_cast<const EPI_PKT_VSS_CVP_CREATE*>(buf);
    CHECK(cvp->Hdr.SrcSvc == 11 && cvp->Hdr.DstSvc == 11 && cvp->Hdr.Opcode == 0x00013169u);
    CHECK(cvp->Direction == 2 && cvp->TxPortId == 0xB037 && cvp->RxPortId == 0x1000);
    CHECK(cvp->TxTopologyId == 0x00010F70u && cvp->RxTopologyId == 0x00010F70u);
    CHECK(cvp->ProfileId == 0x0001135Eu && cvp->VocprocMode == 0x00010F7Cu && cvp->EcRefPortId == 0xFFFF);

    n = EpiVoiceBuildCvpSetDevice(buf, sizeof(buf), 0, 0x4003, 0xB037, 0x1000,
                                  0x00010F70u, 0x00010F70u, 0x00010F7Cu, 0xFFFF, FALSE);
    CHECK(n == 0x26);
    const auto* sdev = reinterpret_cast<const EPI_PKT_VSS_CVP_SET_DEVICE*>(buf);
    CHECK(sdev->Hdr.Opcode == 0x000112C6u && sdev->Hdr.DstPort == 0x4003);

    CHECK(EpiVoiceBuildMvmAttachStream(buf, sizeof(buf), 0, 0x2001, 0x3002) == 0x16);
    CHECK(reinterpret_cast<const EPI_PKT_VSS_MVM_ATTACH*>(buf)->Hdr.Opcode == 0x0001123Cu);
    CHECK(EpiVoiceBuildMvmDetachStream(buf, sizeof(buf), 0, 0x2001, 0x3002) == 0x16);
    CHECK(reinterpret_cast<const EPI_PKT_VSS_MVM_ATTACH*>(buf)->Hdr.Opcode == 0x0001123Du);
    CHECK(EpiVoiceBuildMvmAttachVocproc(buf, sizeof(buf), 0, 0x2001, 0x4003) == 0x16);
    CHECK(reinterpret_cast<const EPI_PKT_VSS_MVM_ATTACH*>(buf)->Hdr.Opcode == 0x0001123Eu);
    CHECK(EpiVoiceBuildMvmDetachVocproc(buf, sizeof(buf), 0, 0x2001, 0x4003) == 0x16);
    CHECK(reinterpret_cast<const EPI_PKT_VSS_MVM_ATTACH*>(buf)->Hdr.Opcode == 0x0001123Fu);

    CHECK(EpiVoiceBuildCvpEnable(buf, sizeof(buf), 0, 0x4003) == 0x14);
    CHECK(reinterpret_cast<const EPI_APR_HDR*>(buf)->Opcode == 0x000100C6u);
    CHECK(EpiVoiceBuildCvpDisable(buf, sizeof(buf), 0, 0x4003) == 0x14);
    CHECK(reinterpret_cast<const EPI_APR_HDR*>(buf)->Opcode == 0x000110E1u);
    CHECK(EpiVoiceBuildMvmStartVoice(buf, sizeof(buf), 0, 0x2001) == 0x14);
    CHECK(reinterpret_cast<const EPI_APR_HDR*>(buf)->Opcode == 0x00011190u);
    CHECK(EpiVoiceBuildMvmStopVoice(buf, sizeof(buf), 0, 0x2001) == 0x14);
    CHECK(reinterpret_cast<const EPI_APR_HDR*>(buf)->Opcode == 0x00011192u);
    CHECK(EpiVoiceBuildDestroySession(buf, sizeof(buf), EPI_APR_SVC_CVP, 0, 0x4003) == 0x14);
    CHECK(reinterpret_cast<const EPI_APR_HDR*>(buf)->Opcode == 0x0001003Cu);
    CHECK(EpiVoiceBuildDestroySession(buf, sizeof(buf), EPI_APR_SVC_ASM, 0, 1) == 0);

    CHECK(EpiVoiceBuildStreamSetMuteV2(buf, sizeof(buf), 0, 0x3002, EPI_VSS_DIRECTION_TX, 1, 20) == 0x1A);
    const auto* mute = reinterpret_cast<const EPI_PKT_VSS_SET_MUTE_V2*>(buf);
    CHECK(mute->Hdr.Opcode == 0x0001138Bu && mute->Direction == 0 && mute->MuteFlag == 1 && mute->RampDurationMs == 20);
    CHECK(EpiVoiceBuildStreamSetMuteV2(buf, sizeof(buf), 0, 0x3002, EPI_VSS_DIRECTION_TX, 2, 20) == 0);

    CHECK(EpiVoiceBuildVolumeSetStep(buf, sizeof(buf), 0, 0x4003, EPI_VSS_DIRECTION_RX, 75, 20) == 0x1C);
    const auto* vol = reinterpret_cast<const EPI_PKT_VSS_VOL_SET_STEP*>(buf);
    CHECK(vol->Hdr.Opcode == 0x000112C2u && vol->Direction == 1 && vol->Step == 75 && vol->RampDurationMs == 20);
    CHECK(EpiVoiceBuildVolumeSetStep(buf, sizeof(buf), 0, 0x4003, EPI_VSS_DIRECTION_RX, 101, 20) == 0);

    // Pre-enable q6_dlkm.ko CVD >= 2.3 commands: dev channels, media format, topology commit, cal media type.
    CHECK(EpiVoiceBuildCvpDevChannels(buf, sizeof(buf), 0, 0x4003, 2, 1) == 0x18);
    const auto* dch = reinterpret_cast<const EPI_PKT_VSS_CVP_DEV_CHANNELS*>(buf);
    CHECK(dch->Hdr.DstSvc == EPI_APR_SVC_CVP && dch->Hdr.DstPort == 0x4003 &&
          dch->Hdr.Opcode == 0x00013199u && dch->NumChannels == 2 && dch->ChannelType == 1);

    CHECK(EpiVoiceBuildCvpMediaFormat(buf, sizeof(buf), 0, 0x4003, EPI_VSS_PARAM_MEDIA_FMT_RX, 0x1000u, 2, EPI_ALSA_FMT_S32_LE, 48000u) == 0x5C);
    const auto* mf = reinterpret_cast<const EPI_PKT_VSS_CVP_MEDIA_FMT*>(buf);
    CHECK(mf->Hdr.DstSvc == EPI_APR_SVC_CVP && mf->Hdr.Opcode == 0x0001133Du &&
          mf->DataSize == 0x38u && mf->ModuleId == 0x0001316Eu && mf->ParamId == 0x00013254u &&
          mf->ParamSize == 0x2Cu && mf->PortId == 0x1000u && mf->NumChannels == 2 &&
          mf->AlsaFormat == 10u && mf->SampleRate == 48000u && mf->ChannelMap[0] == 1 && mf->ChannelMap[1] == 2);

    CHECK(EpiVoiceBuildCvpMediaFormat(buf, sizeof(buf), 0, 0x4003, EPI_VSS_PARAM_MEDIA_FMT_TX, 0xB037u, 2, EPI_ALSA_FMT_S16_LE, 48000u) == 0x5C);
    CHECK(mf->ParamId == 0x00013253u && mf->PortId == 0xB037u && mf->AlsaFormat == 2u);

    CHECK(EpiVoiceBuildMvmDualControl(buf, sizeof(buf), 0, 0x2001, TRUE) == 0x15);
    const auto* dc = reinterpret_cast<const EPI_PKT_VSS_MVM_DUAL_CONTROL*>(buf);
    CHECK(dc->Hdr.DstSvc == EPI_APR_SVC_MVM && dc->Hdr.DstPort == 0x2001 &&
          dc->Hdr.Opcode == 0x00011327u && dc->Enable == 1u);

    CHECK(EpiVoiceBuildCvpChInfoV2(buf, sizeof(buf), 0, 0x4003, EPI_VSS_PARAM_CH_INFO_RX, 2u, EPI_ALSA_FMT_S32_LE) == 0x58);
    const auto* ci = reinterpret_cast<const EPI_PKT_VSS_CVP_CH_INFO_V2*>(buf);
    CHECK(ci->Hdr.DstSvc == EPI_APR_SVC_CVP && ci->Hdr.Opcode == 0x0001133Du &&
          ci->DataSize == 0x34u && ci->ModuleId == 0x0001316Eu && ci->ParamId == 0x0001328Fu &&
          ci->ParamSize == 0x28u && ci->NumChannels == 2u && ci->AlsaFormat == 10u &&
          ci->ChannelMap[0] == 1 && ci->ChannelMap[1] == 2);
    CHECK(EpiVoiceBuildCvpChInfoV2(buf, sizeof(buf), 0, 0x4003, EPI_VSS_PARAM_CH_INFO_TX, 2u, EPI_ALSA_FMT_S16_LE) == 0x58);
    CHECK(ci->ParamId == 0x0001328Eu && ci->AlsaFormat == 2u);

    CHECK(EpiVoiceBuildCvpChMixerV2(buf, sizeof(buf), 0, 0x4003, 2u) == 0x44);
    const auto* cm = reinterpret_cast<const EPI_PKT_VSS_CVP_CH_MIXER_V2*>(buf);
    CHECK(cm->Hdr.DstSvc == EPI_APR_SVC_CVP && cm->Hdr.Opcode == 0x0001133Du &&
          cm->DataSize == 0x20u && cm->ModuleId == 0x00010912u && cm->ParamId == 0x00010342u &&
          cm->ParamSize == 0x14u && cm->NumOutChannels == 2u &&
          cm->Map[0] == 1 && cm->Map[1] == 1 && cm->Map[2] == 2 && cm->Map[3] == 1 &&
          cm->Weights[0] == 0x4000u && cm->Weights[1] == 0x4000u);

    CHECK(EpiVoiceBuildCvpMfcConfigV2(buf, sizeof(buf), 0, 0x4003, 48000u, 2u, 16u) == 0x78);
    const auto* mfc = reinterpret_cast<const EPI_PKT_VSS_CVP_MFC_CONFIG_V2*>(buf);
    CHECK(mfc->Hdr.DstSvc == EPI_APR_SVC_CVP && mfc->Hdr.Opcode == 0x0001133Du &&
          mfc->DataSize == 0x54u && mfc->ModuleId == 0x00010912u && mfc->ParamId == 0x00010913u &&
          mfc->ParamSize == 0x48u && mfc->SampleRate == 48000u && mfc->BitsPerSample == 16u &&
          mfc->NumChannels == 2u && mfc->ChannelMap[0] == 1u && mfc->ChannelMap[1] == 2u);

    CHECK(EpiVoiceBuildCvpSetMuteV2(buf, sizeof(buf), 0, 0x4003, EPI_VSS_DIRECTION_RX, 0, 20) == 0x1A);
    const auto* dm = reinterpret_cast<const EPI_PKT_VSS_SET_MUTE_V2*>(buf);
    CHECK(dm->Hdr.DstSvc == EPI_APR_SVC_CVP && dm->Hdr.DstPort == 0x4003 &&
          dm->Hdr.Opcode == 0x0001138Bu && dm->Direction == EPI_VSS_DIRECTION_RX && dm->MuteFlag == 0);

    CHECK(EpiVoiceBuildCvpTopologyCommit(buf, sizeof(buf), 0, 0x4003) == 0x14);
    const auto* tc = reinterpret_cast<const EPI_APR_HDR*>(buf);
    CHECK(tc->DstSvc == EPI_APR_SVC_CVP && tc->DstPort == 0x4003 && tc->Opcode == 0x00013198u);

    CHECK(EpiVoiceBuildMvmSetCalMediaType(buf, sizeof(buf), 0, 0x2001, 0x0001135Eu) == 0x18);
    const auto* cmt = reinterpret_cast<const EPI_PKT_VSS_MVM_SET_CAL_ID*>(buf);
    CHECK(cmt->Hdr.DstSvc == EPI_APR_SVC_MVM && cmt->Hdr.Opcode == 0x0001137Bu && cmt->Id == 0x0001135Eu);
}

static void TestSessionLifecycle()
{
    EpiQ6Apr apr;
    MockVoiceDsp dsp;
    dsp.Apr = &apr;
    CHECK(apr.Init(MockVoiceDsp::SendThunk, &dsp));
    apr.SetOnline(TRUE);

    char ver[EPI_VSS_CVD_VERSION_MAX] = {};
    UINT32 intVer = 0;
    CHECK(EpiVoiceGetCvdVersion(&apr, 0, ver, &intVer) == EPI_APR_OK);
    CHECK(std::strcmp(ver, "2.3") == 0 && intVer == 4);

    UINT16 mvm = 0, cvs = 0, cvp = 0;
    CHECK(EpiVoiceCreateMvmSession(&apr, 0, &mvm) == EPI_APR_OK && mvm == 0x2001);
    CHECK(EpiVoiceCreateCvsSession(&apr, 0, &cvs) == EPI_APR_OK && cvs == 0x3002);
    CHECK(EpiVoiceSetMvmDualControl(&apr, 0, mvm, TRUE) == EPI_APR_OK);
    CHECK(EpiVoiceCreateCvpSessionEx(&apr, 0, 0xB037, 0x1000, EPI_VSS_IVOCPROC_TOPOLOGY_ID_TX_DEFAULT,
                                     EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE, EPI_VSS_NETWORK_ID_DEFAULT,
                                     EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING,
                                     EPI_VSS_IVOCPROC_PORT_ID_NONE, TRUE, &cvp) == EPI_APR_OK && cvp == 0x4003);
    CHECK(EpiVoiceSetCvpChInfoV2(&apr, 0, cvp, EPI_VSS_PARAM_CH_INFO_RX, 2u, EPI_ALSA_FMT_S32_LE) == EPI_APR_OK);
    CHECK(EpiVoiceSetCvpChInfoV2(&apr, 0, cvp, EPI_VSS_PARAM_CH_INFO_TX, 2u, EPI_ALSA_FMT_S16_LE) == EPI_APR_OK);
    CHECK(EpiVoiceSetCvpDevChannels(&apr, 0, cvp, 2, 1) == EPI_APR_OK);
    CHECK(EpiVoiceSetCvpMediaFormat(&apr, 0, cvp, EPI_VSS_PARAM_MEDIA_FMT_RX, 0x1000u, 2, EPI_ALSA_FMT_S32_LE, 48000u) == EPI_APR_OK);
    CHECK(EpiVoiceSetCvpMediaFormat(&apr, 0, cvp, EPI_VSS_PARAM_MEDIA_FMT_TX, 0xB037u, 2, EPI_ALSA_FMT_S16_LE, 48000u) == EPI_APR_OK);
    CHECK(EpiVoiceCommitCvpTopology(&apr, 0, cvp) == EPI_APR_OK);
    CHECK(EpiVoiceSetCvpChMixerV2(&apr, 0, cvp, 2u) == EPI_APR_OK);
    CHECK(EpiVoiceSetCvpMfcConfigV2(&apr, 0, cvp, 48000u, 2u, 16u) == EPI_APR_OK);
    // Confirm q6_dlkm.ko ordering: un-enabled CVP attach fails with DSP_ERROR(1); CVP_ENABLE first succeeds.
    UINT32 attachErr = 0;
    CHECK(EpiVoiceAttachVocproc(&apr, 0, mvm, cvp, &attachErr) == EPI_APR_DSP_ERROR && attachErr == 1);
    CHECK(EpiVoiceEnableVocproc(&apr, 0, cvp) == EPI_APR_OK);
    CHECK(EpiVoiceAttachVocproc(&apr, 0, mvm, cvp, &attachErr) == EPI_APR_OK && attachErr == 0);
    CHECK(EpiVoiceSetRxVolumeStep(&apr, 0, cvp, 0) == EPI_APR_OK && dsp.LastVol == 0);
    CHECK(EpiVoiceSetDeviceMute(&apr, 0, cvp, EPI_VSS_DIRECTION_RX, FALSE) == EPI_APR_OK);
    CHECK(EpiVoiceSetDeviceMute(&apr, 0, cvp, EPI_VSS_DIRECTION_TX, FALSE) == EPI_APR_OK);
    CHECK(EpiVoiceSetStreamMute(&apr, 0, cvs, TRUE) == EPI_APR_OK && dsp.LastMute == 1);
    CHECK(EpiVoiceStart(&apr, 0, mvm) == EPI_APR_OK);
    CHECK(EpiVoiceSetRxVolumeStep(&apr, 0, cvp, 80) == EPI_APR_OK && dsp.LastVol == 80);
    CHECK(EpiVoiceStop(&apr, 0, mvm) == EPI_APR_OK);
    CHECK(EpiVoiceDetachVocproc(&apr, 0, mvm, cvp) == EPI_APR_OK);
    CHECK(EpiVoiceDisableVocproc(&apr, 0, cvp) == EPI_APR_OK);
    CHECK(EpiVoiceDestroySession(&apr, EPI_APR_SVC_CVP, 0, cvp) == EPI_APR_OK);
    CHECK(EpiVoiceDestroySession(&apr, EPI_APR_SVC_CVS, 0, cvs) == EPI_APR_OK);
    CHECK(EpiVoiceDestroySession(&apr, EPI_APR_SVC_MVM, 0, mvm) == EPI_APR_OK);

    // V3 refusal -> V2 fallback path.
    dsp.FailCvpV3 = true;
    UINT32 dspErr = 0;
    cvp = 0;
    CHECK(EpiVoiceCreateCvpSession(&apr, 1, 0xB037, 0x1000, TRUE, &cvp, &dspErr) == EPI_APR_DSP_ERROR && dspErr == 2 && cvp == 0);
    CHECK(EpiVoiceCreateCvpSession(&apr, 1, 0xB037, 0x1000, FALSE, &cvp, &dspErr) == EPI_APR_OK && cvp == 0x4003);

    // Start voice DSP failure propagates exact status.
    dsp.FailStartVoice = true;
    CHECK(EpiVoiceStart(&apr, 0, mvm, &dspErr) == EPI_APR_DSP_ERROR && dspErr == 9);

    // Unsolicited MVM/CVS/CVP events on shared apr_audio_svc are safely counted as unmatched.
    const UINT32 beforeUnmatched = apr.Stats.RxUnmatched;
    for (UINT8 svc : {static_cast<UINT8>(EPI_APR_SVC_MVM), static_cast<UINT8>(EPI_APR_SVC_CVS), static_cast<UINT8>(EPI_APR_SVC_CVP)}) {
        EPI_APR_HDR evt = {};
        evt.HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_EVENT);
        evt.PktSize = sizeof(evt);
        evt.SrcSvc = svc;
        evt.SrcDomain = EPI_APR_DOMAIN_ADSP;
        evt.DstSvc = svc;
        evt.DstDomain = EPI_APR_DOMAIN_APPS;
        evt.Token = 0x1234u; // non-sync token
        evt.Opcode = 0x00019999u;
        apr.OnReceive(&evt, sizeof(evt));
    }
    CHECK(apr.Stats.RxUnmatched == beforeUnmatched + 3);

    apr.Uninit();
}

static void TestVoiceInterlock()
{
    VoiceInterlock lock;
    CHECK(!lock.Active() && lock.RefCount() == 0 && lock.CanStartWasapi());
    bool released = true;
    CHECK(!lock.Release(&released) && !released && lock.RefCount() == 0);

    CHECK(lock.Acquire());          // 0 -> 1
    CHECK(lock.Active() && lock.RefCount() == 1 && !lock.CanStartWasapi());
    CHECK(!lock.Acquire());         // 1 -> 2
    CHECK(lock.Active() && lock.RefCount() == 2 && !lock.CanStartWasapi());
    CHECK(!lock.Release(&released) && released && lock.RefCount() == 1 && lock.Active());
    CHECK(lock.Release(&released) && released && lock.RefCount() == 0 && !lock.Active() && lock.CanStartWasapi());
    CHECK(!lock.Release(&released) && !released && lock.RefCount() == 0);

    CHECK(IsValidVoiceSessionId(0) && IsValidVoiceSessionId(1) && !IsValidVoiceSessionId(2));
    CHECK(IsValidVoiceRoute(0) && IsValidVoiceRoute(1) && !IsValidVoiceRoute(2));
    CHECK(IsValidVoiceMute(0) && IsValidVoiceMute(1) && !IsValidVoiceMute(2));
    CHECK(IsValidVoiceVolume(0) && IsValidVoiceVolume(100) && !IsValidVoiceVolume(101));
}

struct MockTfaBus final : public ITfaBus {
    uint16_t Regs[2][256] = {};
    bool Bclk = true;
    MockTfaBus()
    {
        Regs[0][0x03] = Regs[1][0x03] = 0x0B73;
        Regs[0][0x00] = Regs[1][0x00] = 0x0001;
    }
    int Idx(uint8_t addr) const { return addr == kTfaAddrBottom ? 1 : 0; }
    bool ReadReg16(uint8_t addr, uint8_t reg, uint16_t* val) override
    {
        uint16_t v = Regs[Idx(addr)][reg];
        if (reg == 0x10 && Bclk && !(Regs[Idx(addr)][0x00] & 1)) v |= 1u << 6;
        if (reg == 0x11 && (Regs[Idx(addr)][0x00] & 1)) v = 0;
        *val = v;
        return true;
    }
    bool WriteReg16(uint8_t addr, uint8_t reg, uint16_t val) override
    {
        if (reg == 0x00 && (val & 2)) val &= static_cast<uint16_t>(~2u);
        Regs[Idx(addr)][reg] = val;
        return true;
    }
    void DelayMs(uint32_t) override {}
    void SetResetGpio(bool) override {}
};

static void TestReceiverSingleAmp()
{
    MockTfaBus bus;
    TfaPair pair;
    pair.Attach(&bus);
    CHECK(TfaOk(pair.ColdStart(TfaProfile::Receiver)));
    CHECK(TfaOk(pair.PowerUp()));
    CHECK(pair.Top().Running() && !pair.Bottom().Running());
    CHECK((bus.Regs[0][0x00] & 0x19) == 0x08);  // top 0x34: DCA=0, AMPE=1, PWDN=0
    CHECK((bus.Regs[1][0x00] & 0x19) == 0x01);  // bot 0x35: DCA=0, AMPE=0, PWDN=1

    // Live switch Receiver -> Speaker -> Receiver.
    CHECK(TfaOk(pair.SetProfile(TfaProfile::Speaker)));
    CHECK(pair.Top().Running() && pair.Bottom().Running());
    CHECK((bus.Regs[0][0x00] & 0x19) == 0x18 && (bus.Regs[1][0x00] & 0x19) == 0x18);
    CHECK(TfaOk(pair.SetProfile(TfaProfile::Receiver)));
    CHECK(pair.Top().Running() && !pair.Bottom().Running());
    CHECK((bus.Regs[0][0x00] & 0x19) == 0x08 && (bus.Regs[1][0x00] & 0x19) == 0x01);
    CHECK(TfaOk(pair.PowerDown()));
}

int main()
{
    TestPacketBuilders();
    TestSessionLifecycle();
    TestVoiceInterlock();
    TestReceiverSingleAmp();
    std::printf("PASS voice_test %d checks\n", g_checks);
    return 0;
}
