// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - Q6Voice CVD V2/V2.4 APR protocol layer (MVM/CVS/CVP).
//
// Service IDs, opcodes, packet sizes, and field offsets verified directly against the stock
// SM7325 (LA.UM.9.14) apr_dlkm.ko (svc_tbl_qdsp6) and q6_dlkm.ko (voc_start_voice_call,
// voc_end_voice_call, voice_destroy_mvm_cvs_session, voc_enable_device,
// voice_send_start_voice_cmd, voice_send_stream_mute_cmd, voice_send_vol_step_cmd,
// voice_send_mvm_cvd_version_cmd, qdsp_{mvm,cvs,cvp}_callback).
//
// Compiles cleanly in both WDK ARM64 kernel builds (_KERNEL_MODE) and user-mode host tests.
// Integer code only (0 floating-point instructions).
#pragma once

#include "epi_q6apr.hxx"

// ---------------------------------------------------------------------------------------------------------------
// ADSP CVD Service IDs (verified from apr_dlkm.ko svc_tbl_qdsp6)
// ---------------------------------------------------------------------------------------------------------------
#define EPI_APR_SVC_MVM                                     9
#define EPI_APR_SVC_CVS                                     10
#define EPI_APR_SVC_CVP                                     11

// VoiceMMode session selectors and stock session names / APR SrcPort indices (q6_dlkm.ko)
#define EPI_VOICE_SESSION_MMODE1                            0u
#define EPI_VOICE_SESSION_MMODE2                            1u
#define EPI_VOICE_NAME_MMODE1                               "11C05000"
#define EPI_VOICE_NAME_MMODE2                               "11DC5000"
#define EPI_VOICE_PORT_MMODE1                               6u
#define EPI_VOICE_PORT_MMODE2                               7u
#define EPI_VOICE_SESSION_NAME_BYTES                        20u

// ---------------------------------------------------------------------------------------------------------------
// Verified CVD V2 / V2.4 APR Opcodes (q6_dlkm.ko SM7325 LA.UM.9.14)
// ---------------------------------------------------------------------------------------------------------------
#define EPI_APR_IBASIC_CMD_DESTROY_SESSION                  0x0001003Cu

// MVM (service 9)
#define EPI_VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION     0x000110FFu
#define EPI_VSS_IMVM_CMD_GET_CVD_VERSION                    0x00011378u
#define EPI_VSS_IMVM_RSP_GET_CVD_VERSION                    0x00011379u
#define EPI_VSS_IMVM_CMD_ATTACH_STREAM                      0x0001123Cu
#define EPI_VSS_IMVM_CMD_DETACH_STREAM                      0x0001123Du
#define EPI_VSS_IMVM_CMD_ATTACH_VOCPROC                     0x0001123Eu
#define EPI_VSS_IMVM_CMD_DETACH_VOCPROC                     0x0001123Fu
#define EPI_VSS_IMVM_CMD_SET_CAL_NETWORK                    0x0001137Au
#define EPI_VSS_IMVM_CMD_SET_CAL_MEDIA_TYPE                 0x0001137Bu
#define EPI_VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL            0x00011327u
#define EPI_VSS_IMVM_CMD_START_VOICE                        0x00011190u
#define EPI_VSS_IMVM_CMD_STOP_VOICE                         0x00011192u

// CVS (service 10)
#define EPI_VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION  0x00011140u
#define EPI_VSS_ISTREAM_CMD_SET_MEDIA_TYPE                  0x00011186u
#define EPI_VSS_ISTREAM_CMD_SET_MUTE_V2                     0x0001138Bu

// CVP (service 11)
#define EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2 0x000112BFu
#define EPI_VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3 0x00013169u
#define EPI_VSS_IVOCPROC_CMD_SET_DEVICE_V2                  0x000112C6u
#define EPI_VSS_IVOCPROC_CMD_SET_DEVICE_V3                  0x0001316Au
#define EPI_VSS_IVOCPROC_CMD_ENABLE                         0x000100C6u
#define EPI_VSS_IVOCPROC_CMD_DISABLE                        0x000110E1u
#define EPI_VSS_IVOCPROC_CMD_SET_DEVICE_MUTE_V2             0x0001138Bu
#define EPI_VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT                0x00013198u
#define EPI_VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS      0x00013199u
#define EPI_VSS_ICOMMON_CMD_SET_PARAM_V2                    0x0001133Du
#define EPI_VSS_IVOLUME_CMD_SET_STEP                        0x000112C2u

// CVP media format & channel info v2 module/param IDs (verified from q6_dlkm.ko 0x465d8..0x46cc8)
// NOTE: voc_set_device_config 0x3a0cc + CVP_CREATE_V3 0x40fe4 confirm:
//   0x0e4/0x0f4/0x0b4/0x0b8/0x0ba = RX (PRIMARY_MI2S_RX 0x1000)
//   0x12c/0x13c/0x0fc/0x100/0x102 = TX (TX_CDC_DMA_TX_3 0xB037)
#define EPI_VSS_MODULE_MEDIA_FMT                            0x0001316Eu
#define EPI_VSS_PARAM_MEDIA_FMT_TX                          0x00013253u // 0x1316E + 0xE5 (q6_dlkm.ko 0x46664)
#define EPI_VSS_PARAM_MEDIA_FMT_RX                          0x00013254u // 0x1316E + 0xE6 (q6_dlkm.ko 0x46600)
#define EPI_VSS_PARAM_MEDIA_FMT_EC_REF                      0x00013255u // 0x1316E + 0xE7 (q6_dlkm.ko 0x46648)
#define EPI_VSS_PARAM_CH_INFO_TX                            0x0001328Eu // 0x1316E + 0x120 (q6_dlkm.ko 0x46ca0)
#define EPI_VSS_PARAM_CH_INFO_RX                            0x0001328Fu // 0x1316E + 0x121 (q6_dlkm.ko 0x46c74)
#define EPI_VSS_PARAM_CH_INFO_EC_REF                        0x00013290u // 0x1316E + 0x122 (q6_dlkm.ko 0x46c7c)

// CVP stereo MFC module/param IDs (verified from q6_dlkm.ko 0x3e0b0..0x3e5b4)
#define EPI_VSS_MODULE_MFC                                  0x00010912u
#define EPI_VSS_PARAM_MFC_CH_MIXER                          0x00010342u // 0x10912 - 0x5D0 (0x3e270)
#define EPI_VSS_PARAM_MFC_CONFIG                            0x00010913u // 0x10912 + 1     (0x3e560)

// Linux ALSA SNDRV_PCM_FORMAT_* values (platform_dlkm.ko 0x34f24 __ffs(FMTBIT))
#define EPI_ALSA_FMT_S16_LE                                 2u
#define EPI_ALSA_FMT_S24_LE                                 6u
#define EPI_ALSA_FMT_S32_LE                                 10u

// CVD parameters & constants (verified from q6_dlkm.ko)
#define EPI_VSS_NETWORK_ID_DEFAULT                          0x0001135Eu
#define EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE                   0x00010F70u
#define EPI_VSS_IVOCPROC_TOPOLOGY_ID_TX_DEFAULT             0x00010F77u
#define EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING         0x00010F7Cu
#define EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING         0x00010F7Du
#define EPI_VSS_IVOCPROC_PORT_ID_NONE                       0xFFFFu
#define EPI_VSS_IVOCPROC_DIRECTION_RX_TX                    2u
#define EPI_VSS_DIRECTION_TX                                0u
#define EPI_VSS_DIRECTION_RX                                1u
#define EPI_VSS_MUTE_RAMP_MS                                20u
#define EPI_VSS_VOL_RAMP_MS                                 20u
#define EPI_VSS_MAX_VOLUME_STEP                             100u
#define EPI_VSS_CVD_VERSION_MAX                             32u

// ---------------------------------------------------------------------------------------------------------------
// Packed wire structures (exact byte-for-byte match with q6_dlkm.ko)
// ---------------------------------------------------------------------------------------------------------------
#pragma pack(push, 1)

// MVM & CVS create passive control session (0x28 = 40 bytes)
typedef struct _EPI_PKT_VSS_CREATE_PASSIVE
{
    EPI_APR_HDR Hdr;
    char        Name[EPI_VOICE_SESSION_NAME_BYTES];
} EPI_PKT_VSS_CREATE_PASSIVE;

// MVM attach/detach stream or vocproc (0x16 = 22 bytes)
typedef struct _EPI_PKT_VSS_MVM_ATTACH
{
    EPI_APR_HDR Hdr;
    UINT16      Handle;
} EPI_PKT_VSS_MVM_ATTACH;

// MVM set cal network / media type (0x18 = 24 bytes)
typedef struct _EPI_PKT_VSS_MVM_SET_CAL_ID
{
    EPI_APR_HDR Hdr;
    UINT32      Id;
} EPI_PKT_VSS_MVM_SET_CAL_ID;

// CVP create full control session V2 (0x112BF) / V3 (0x13169) (0x40 = 64 bytes)
typedef struct _EPI_PKT_VSS_CVP_CREATE
{
    EPI_APR_HDR Hdr;
    UINT16      Direction;
    UINT16      TxPortId;
    UINT32      TxTopologyId;
    UINT16      RxPortId;
    UINT32      RxTopologyId;
    UINT32      ProfileId;
    UINT32      VocprocMode;
    UINT16      EcRefPortId;
    char        SessionName[EPI_VOICE_SESSION_NAME_BYTES];
} EPI_PKT_VSS_CVP_CREATE;

// CVP set device V2 (0x112C6) / V3 (0x1316A) (0x26 = 38 bytes)
typedef struct _EPI_PKT_VSS_CVP_SET_DEVICE
{
    EPI_APR_HDR Hdr;
    UINT16      TxPortId;
    UINT32      TxTopologyId;
    UINT16      RxPortId;
    UINT32      RxTopologyId;
    UINT32      VocprocMode;
    UINT16      EcRefPortId;
} EPI_PKT_VSS_CVP_SET_DEVICE;

// CVS stream / CVP device set mute V2 (0x1138B) (0x1A = 26 bytes)
typedef struct _EPI_PKT_VSS_SET_MUTE_V2
{
    EPI_APR_HDR Hdr;
    UINT16      Direction;
    UINT16      MuteFlag;
    UINT16      RampDurationMs;
} EPI_PKT_VSS_SET_MUTE_V2;

// CVP volume set step (0x112C2) (0x1C = 28 bytes)
typedef struct _EPI_PKT_VSS_VOL_SET_STEP
{
    EPI_APR_HDR Hdr;
    UINT16      Direction;
    UINT32      Step;
    UINT16      RampDurationMs;
} EPI_PKT_VSS_VOL_SET_STEP;

// CVP topology set device channels (0x18 = 24 bytes; q6_dlkm.ko 0x3da34..0x3dc10)
typedef struct _EPI_PKT_VSS_CVP_DEV_CHANNELS
{
    EPI_APR_HDR Hdr;
    UINT16      NumChannels;
    UINT16      ChannelType;
} EPI_PKT_VSS_CVP_DEV_CHANNELS;

// MVM set policy dual control (0x15 = 21 bytes; q6_dlkm.ko 0x40c00..0x40d44)
typedef struct _EPI_PKT_VSS_MVM_DUAL_CONTROL
{
    EPI_APR_HDR Hdr;
    UINT8       Enable;
} EPI_PKT_VSS_MVM_DUAL_CONTROL;

// CVP media format via VSS_ICOMMON_CMD_SET_PARAM_V2 (0x5C = 92 bytes; q6_dlkm.ko 0x46568, platform_dlkm.ko 0x2fed4)
typedef struct _EPI_PKT_VSS_CVP_MEDIA_FMT
{
    EPI_APR_HDR Hdr;
    UINT32      MemHandle;
    UINT32      MemAddrLsw;
    UINT32      MemAddrMsw;
    UINT32      DataSize;           // 0x38 = 12B param hdr + 44B payload
    UINT32      ModuleId;           // 0x0001316E
    UINT32      ParamId;            // 0x00013254 (RX), 0x00013253 (TX), 0x00013255 (EC_REF)
    UINT16      ParamSize;          // 0x2C
    UINT16      Reserved;
    UINT32      PortId;             // 0x1000 (RX) or 0xB037 (TX)
    UINT16      NumChannels;
    UINT16      AlsaFormat;         // SNDRV_PCM_FORMAT_* (S16_LE=2, S32_LE=10)
    UINT32      SampleRate;         // 48000
    UINT8       ChannelMap[32];
} EPI_PKT_VSS_CVP_MEDIA_FMT;

// CVP channel info v2 via SET_PARAM_V2 (0x58 = 88 bytes; q6_dlkm.ko 0x46a80..0x46cc8, cvp_api_version > 1)
typedef struct _EPI_PKT_VSS_CVP_CH_INFO_V2
{
    EPI_APR_HDR Hdr;
    UINT32      MemHandle;
    UINT32      MemAddrLsw;
    UINT32      MemAddrMsw;
    UINT32      DataSize;           // 0x34 = 12B param hdr + 40B payload
    UINT32      ModuleId;           // 0x0001316E
    UINT32      ParamId;            // 0x0001328F (RX), 0x0001328E (TX), 0x00013290 (EC_REF)
    UINT16      ParamSize;          // 0x28
    UINT16      Reserved;
    UINT32      NumChannels;
    UINT32      AlsaFormat;         // zero-extended u16 SNDRV_PCM_FORMAT_* (S16_LE=2, S32_LE=10)
    UINT8       ChannelMap[32];
} EPI_PKT_VSS_CVP_CH_INFO_V2;

// CVP stereo MFC channel mixer v2 (0x44 = 68 bytes; q6_dlkm.ko 0x3e0f4..0x3e2b8)
typedef struct _EPI_PKT_VSS_CVP_CH_MIXER_V2
{
    EPI_APR_HDR Hdr;
    UINT32      MemHandle;
    UINT32      MemAddrLsw;
    UINT32      MemAddrMsw;
    UINT32      DataSize;           // 0x20 = 12B param hdr + 20B payload
    UINT32      ModuleId;           // 0x00010912
    UINT32      ParamId;            // 0x00010342
    UINT16      ParamSize;          // 0x14
    UINT16      Reserved;
    UINT32      Reserved2;
    UINT16      NumOutChannels;
    UINT16      Map[4];             // {1, 1, 2, 1}
    UINT16      Weights[2];         // {0x4000, 0x4000}
    UINT16      Pad;
} EPI_PKT_VSS_CVP_CH_MIXER_V2;

// CVP stereo MFC config v2 (0x78 = 120 bytes; q6_dlkm.ko 0x3e384..0x3e5b4)
typedef struct _EPI_PKT_VSS_CVP_MFC_CONFIG_V2
{
    EPI_APR_HDR Hdr;
    UINT32      MemHandle;
    UINT32      MemAddrLsw;
    UINT32      MemAddrMsw;
    UINT32      DataSize;           // 0x54 = 12B param hdr + 72B payload
    UINT32      ModuleId;           // 0x00010912
    UINT32      ParamId;            // 0x00010913
    UINT16      ParamSize;          // 0x48
    UINT16      Reserved;
    UINT32      SampleRate;         // 48000
    UINT16      BitsPerSample;      // 16 (q6_dlkm.ko 0x3e57c)
    UINT16      NumChannels;
    UINT16      ChannelMap[32];
} EPI_PKT_VSS_CVP_MFC_CONFIG_V2;

#pragma pack(pop)

static_assert(sizeof(EPI_PKT_VSS_CREATE_PASSIVE) == 0x28, "VSS create passive size");
static_assert(offsetof(EPI_PKT_VSS_CREATE_PASSIVE, Name) == 0x14, "VSS create passive name");
static_assert(sizeof(EPI_PKT_VSS_MVM_ATTACH) == 0x16, "VSS MVM attach size");
static_assert(offsetof(EPI_PKT_VSS_MVM_ATTACH, Handle) == 0x14, "VSS MVM attach handle");
static_assert(sizeof(EPI_PKT_VSS_MVM_SET_CAL_ID) == 0x18, "VSS MVM cal id size");
static_assert(offsetof(EPI_PKT_VSS_MVM_SET_CAL_ID, Id) == 0x14, "VSS MVM cal id");
static_assert(sizeof(EPI_PKT_VSS_CVP_CREATE) == 0x40, "VSS CVP create size");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, Direction) == 0x14, "CVP create Direction");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, TxPortId) == 0x16, "CVP create TxPortId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, TxTopologyId) == 0x18, "CVP create TxTopologyId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, RxPortId) == 0x1C, "CVP create RxPortId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, RxTopologyId) == 0x1E, "CVP create RxTopologyId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, ProfileId) == 0x22, "CVP create ProfileId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, VocprocMode) == 0x26, "CVP create VocprocMode");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, EcRefPortId) == 0x2A, "CVP create EcRefPortId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CREATE, SessionName) == 0x2C, "CVP create SessionName");
static_assert(sizeof(EPI_PKT_VSS_CVP_SET_DEVICE) == 0x26, "VSS CVP set device size");
static_assert(offsetof(EPI_PKT_VSS_CVP_SET_DEVICE, TxPortId) == 0x14, "CVP set device TxPortId");
static_assert(offsetof(EPI_PKT_VSS_CVP_SET_DEVICE, TxTopologyId) == 0x16, "CVP set device TxTopologyId");
static_assert(offsetof(EPI_PKT_VSS_CVP_SET_DEVICE, RxPortId) == 0x1A, "CVP set device RxPortId");
static_assert(offsetof(EPI_PKT_VSS_CVP_SET_DEVICE, RxTopologyId) == 0x1C, "CVP set device RxTopologyId");
static_assert(offsetof(EPI_PKT_VSS_CVP_SET_DEVICE, VocprocMode) == 0x20, "CVP set device VocprocMode");
static_assert(offsetof(EPI_PKT_VSS_CVP_SET_DEVICE, EcRefPortId) == 0x24, "CVP set device EcRefPortId");
static_assert(sizeof(EPI_PKT_VSS_SET_MUTE_V2) == 0x1A, "VSS set mute v2 size");
static_assert(offsetof(EPI_PKT_VSS_SET_MUTE_V2, Direction) == 0x14, "set mute Direction");
static_assert(offsetof(EPI_PKT_VSS_SET_MUTE_V2, MuteFlag) == 0x16, "set mute MuteFlag");
static_assert(offsetof(EPI_PKT_VSS_SET_MUTE_V2, RampDurationMs) == 0x18, "set mute RampDurationMs");
static_assert(sizeof(EPI_PKT_VSS_VOL_SET_STEP) == 0x1C, "VSS vol set step size");
static_assert(offsetof(EPI_PKT_VSS_VOL_SET_STEP, Direction) == 0x14, "vol step Direction");
static_assert(offsetof(EPI_PKT_VSS_VOL_SET_STEP, Step) == 0x16, "vol step Step");
static_assert(offsetof(EPI_PKT_VSS_VOL_SET_STEP, RampDurationMs) == 0x1A, "vol step RampDurationMs");
static_assert(sizeof(EPI_PKT_VSS_CVP_DEV_CHANNELS) == 0x18, "CVP dev channels size");
static_assert(offsetof(EPI_PKT_VSS_CVP_DEV_CHANNELS, NumChannels) == 0x14, "CVP dev ch NumChannels");
static_assert(offsetof(EPI_PKT_VSS_CVP_DEV_CHANNELS, ChannelType) == 0x16, "CVP dev ch ChannelType");
static_assert(sizeof(EPI_PKT_VSS_MVM_DUAL_CONTROL) == 0x15, "MVM dual control size");
static_assert(offsetof(EPI_PKT_VSS_MVM_DUAL_CONTROL, Enable) == 0x14, "MVM dual control Enable");
static_assert(sizeof(EPI_PKT_VSS_CVP_MEDIA_FMT) == 0x5C, "CVP media fmt size");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, DataSize) == 0x20, "CVP media fmt DataSize");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, ModuleId) == 0x24, "CVP media fmt ModuleId");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, ParamId) == 0x28, "CVP media fmt ParamId");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, ParamSize) == 0x2C, "CVP media fmt ParamSize");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, PortId) == 0x30, "CVP media fmt PortId");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, NumChannels) == 0x34, "CVP media fmt NumChannels");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, AlsaFormat) == 0x36, "CVP media fmt AlsaFormat");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, SampleRate) == 0x38, "CVP media fmt SampleRate");
static_assert(offsetof(EPI_PKT_VSS_CVP_MEDIA_FMT, ChannelMap) == 0x3C, "CVP media fmt ChannelMap");
static_assert(sizeof(EPI_PKT_VSS_CVP_CH_INFO_V2) == 0x58, "CVP ch info v2 size");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, DataSize) == 0x20, "CVP ch info v2 DataSize");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, ModuleId) == 0x24, "CVP ch info v2 ModuleId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, ParamId) == 0x28, "CVP ch info v2 ParamId");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, ParamSize) == 0x2C, "CVP ch info v2 ParamSize");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, NumChannels) == 0x30, "CVP ch info v2 NumChannels");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, AlsaFormat) == 0x34, "CVP ch info v2 AlsaFormat");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_INFO_V2, ChannelMap) == 0x38, "CVP ch info v2 ChannelMap");
static_assert(sizeof(EPI_PKT_VSS_CVP_CH_MIXER_V2) == 0x44, "CVP ch mixer v2 size");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_MIXER_V2, NumOutChannels) == 0x34, "CVP ch mixer NumOutChannels");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_MIXER_V2, Map) == 0x36, "CVP ch mixer Map");
static_assert(offsetof(EPI_PKT_VSS_CVP_CH_MIXER_V2, Weights) == 0x3E, "CVP ch mixer Weights");
static_assert(sizeof(EPI_PKT_VSS_CVP_MFC_CONFIG_V2) == 0x78, "CVP mfc config v2 size");
static_assert(offsetof(EPI_PKT_VSS_CVP_MFC_CONFIG_V2, SampleRate) == 0x30, "CVP mfc SampleRate");
static_assert(offsetof(EPI_PKT_VSS_CVP_MFC_CONFIG_V2, BitsPerSample) == 0x34, "CVP mfc BitsPerSample");
static_assert(offsetof(EPI_PKT_VSS_CVP_MFC_CONFIG_V2, NumChannels) == 0x36, "CVP mfc NumChannels");
static_assert(offsetof(EPI_PKT_VSS_CVP_MFC_CONFIG_V2, ChannelMap) == 0x38, "CVP mfc ChannelMap");

// ---------------------------------------------------------------------------------------------------------------
// Session descriptor helpers & pure packet builders
// ---------------------------------------------------------------------------------------------------------------
const char* EpiVoiceSessionName(UINT32 SessionId);
UINT16      EpiVoiceSessionPort(UINT32 SessionId);
// Maps CVD version string ("0.0"->1, "2.1"->2, "2.2"->3, "2.3"->4, "2.4"->5); 0 if unknown.
UINT32      EpiVoiceParseCvdIntVersion(const char* Version);

UINT32 EpiVoiceBuildMvmGetCvdVersion(void* Buf, UINT32 Cap, UINT16 SrcPort);
UINT32 EpiVoiceBuildMvmCreatePassive(void* Buf, UINT32 Cap, UINT32 SessionId);
UINT32 EpiVoiceBuildCvsCreatePassive(void* Buf, UINT32 Cap, UINT32 SessionId);
UINT32 EpiVoiceBuildCvpCreateFull(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 TxPortId, UINT16 RxPortId,
                                  UINT32 TxTopologyId, UINT32 RxTopologyId, UINT32 ProfileId,
                                  UINT32 VocprocMode, UINT16 EcRefPortId, BOOLEAN UseV3);
UINT32 EpiVoiceBuildCvpSetDevice(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                 UINT16 TxPortId, UINT16 RxPortId, UINT32 TxTopologyId, UINT32 RxTopologyId,
                                 UINT32 VocprocMode, UINT16 EcRefPortId, BOOLEAN UseV3);
UINT32 EpiVoiceBuildMvmAttachStream(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle);
UINT32 EpiVoiceBuildMvmDetachStream(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle);
UINT32 EpiVoiceBuildMvmAttachVocproc(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle);
UINT32 EpiVoiceBuildMvmDetachVocproc(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle);
UINT32 EpiVoiceBuildMvmSetCalNetwork(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT32 NetworkId);
UINT32 EpiVoiceBuildMvmSetCalMediaType(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, UINT32 MediaTypeId);
UINT32 EpiVoiceBuildMvmDualControl(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle, BOOLEAN Enable);
UINT32 EpiVoiceBuildMvmStartVoice(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle);
UINT32 EpiVoiceBuildMvmStopVoice(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 MvmHandle);
UINT32 EpiVoiceBuildCvpTopologyCommit(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle);
UINT32 EpiVoiceBuildCvpDevChannels(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                   UINT16 NumChannels, UINT16 ChannelType = 1u);
UINT32 EpiVoiceBuildCvpMediaFormat(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                   UINT32 ParamId, UINT32 PortId, UINT16 NumChannels,
                                   UINT16 AlsaFormat, UINT32 SampleRate);
UINT32 EpiVoiceBuildCvpChInfoV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                UINT32 ParamId, UINT32 NumChannels, UINT32 AlsaFormat);
UINT32 EpiVoiceBuildCvpChMixerV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                 UINT16 NumOutChannels);
UINT32 EpiVoiceBuildCvpMfcConfigV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                  UINT32 SampleRate, UINT16 NumChannels, UINT16 BitsPerSample = 16u);
UINT32 EpiVoiceBuildCvpSetMuteV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                 UINT16 Direction, UINT16 MuteFlag, UINT16 RampMs);
UINT32 EpiVoiceBuildCvpEnable(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle);
UINT32 EpiVoiceBuildCvpDisable(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle);
UINT32 EpiVoiceBuildDestroySession(void* Buf, UINT32 Cap, UINT8 Svc, UINT32 SessionId, UINT16 Handle);
UINT32 EpiVoiceBuildStreamSetMuteV2(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvsHandle,
                                    UINT16 Direction, UINT16 MuteFlag, UINT16 RampMs);
UINT32 EpiVoiceBuildVolumeSetStep(void* Buf, UINT32 Cap, UINT32 SessionId, UINT16 CvpHandle,
                                  UINT16 Direction, UINT32 Step, UINT16 RampMs);

// ---------------------------------------------------------------------------------------------------------------
// Synchronous CVD V2/V2.4 service calls (PASSIVE_LEVEL)
// ---------------------------------------------------------------------------------------------------------------
EPI_APR_STATUS EpiVoiceGetCvdVersion(EpiQ6Apr* Apr, UINT32 SessionId, char (&OutVersion)[EPI_VSS_CVD_VERSION_MAX],
                                     UINT32* OutIntVersion, UINT32* DspStatus = nullptr,
                                     UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceCreateMvmSession(EpiQ6Apr* Apr, UINT32 SessionId, UINT16* OutHandle,
                                        UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceCreateCvsSession(EpiQ6Apr* Apr, UINT32 SessionId, UINT16* OutHandle,
                                        UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceCreateCvpSession(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 TxPortId, UINT16 RxPortId,
                                        BOOLEAN UseV3, UINT16* OutHandle, UINT32* DspStatus = nullptr,
                                        UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceCreateCvpSessionEx(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 TxPortId, UINT16 RxPortId,
                                          UINT32 TxTopologyId, UINT32 RxTopologyId, UINT32 ProfileId,
                                          UINT32 VocprocMode, UINT16 EcRefPortId, BOOLEAN UseV3,
                                          UINT16* OutHandle, UINT32* DspStatus = nullptr,
                                          UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCvpDevChannels(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                         UINT16 NumChannels, UINT16 ChannelType = 1u,
                                         UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCvpMediaFormat(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                         UINT32 ParamId, UINT32 PortId, UINT16 NumChannels,
                                         UINT16 AlsaFormat, UINT32 SampleRate,
                                         UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCvpChInfoV2(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                      UINT32 ParamId, UINT32 NumChannels, UINT32 AlsaFormat,
                                      UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCvpChMixerV2(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                       UINT16 NumOutChannels, UINT32* DspStatus = nullptr,
                                       UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCvpMfcConfigV2(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                        UINT32 SampleRate, UINT16 NumChannels, UINT16 BitsPerSample = 16u,
                                        UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetMvmDualControl(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, BOOLEAN Enable,
                                         UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetDeviceMute(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle, UINT16 Direction,
                                     BOOLEAN Mute, UINT16 RampMs = EPI_VSS_MUTE_RAMP_MS,
                                     UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceCommitCvpTopology(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                         UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCvpDevice(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle, UINT16 TxPortId,
                                    UINT16 RxPortId, BOOLEAN UseV3, UINT32* DspStatus = nullptr,
                                    UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceAttachStream(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle,
                                    UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceDetachStream(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvsHandle,
                                    UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceAttachVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle,
                                     UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceDetachVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT16 CvpHandle,
                                     UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCalNetwork(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT32 NetworkId,
                                     UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetCalMediaType(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle, UINT32 MediaTypeId,
                                       UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceEnableVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                     UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceDisableVocproc(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle,
                                      UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceStart(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle,
                             UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceStop(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 MvmHandle,
                            UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceDestroySession(EpiQ6Apr* Apr, UINT8 Svc, UINT32 SessionId, UINT16 Handle,
                                      UINT32* DspStatus = nullptr, UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetStreamMute(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvsHandle, BOOLEAN Mute,
                                     UINT16 RampMs = EPI_VSS_MUTE_RAMP_MS, UINT32* DspStatus = nullptr,
                                     UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
EPI_APR_STATUS EpiVoiceSetRxVolumeStep(EpiQ6Apr* Apr, UINT32 SessionId, UINT16 CvpHandle, UINT32 Step,
                                       UINT16 RampMs = EPI_VSS_VOL_RAMP_MS, UINT32* DspStatus = nullptr,
                                       UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);
