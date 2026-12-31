// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - Q6APR v2 protocol layer: Q6Core / Q6AFE / Q6ADM / Q6ASM.
//
// Independent OSS implementation based on reverse engineering: only interface facts (opcodes, field layouts,
// port conventions) were taken from the public Linux headers, no code. See GLINK_APR_SPEC.md for the source
// of every number, and WCD938X_MIC_SPEC.md for the capture direction.
//
// The same file compiles in a WDK ARM64 kernel build (_KERNEL_MODE) and in a user-mode host test.
#pragma once

#ifdef _KERNEL_MODE
#include <ntddk.h>
#else
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#include <stddef.h>
#include "audio_soc_profile.hxx"

// ---------------------------------------------------------------------------------------------------------------
// APR framing
// ---------------------------------------------------------------------------------------------------------------

// Domain IDs (dt-bindings/soc/qcom,apr.h). APPS is 5; 4 is the ADSP.
#define EPI_APR_DOMAIN_MODEM        3
#define EPI_APR_DOMAIN_ADSP         4
#define EPI_APR_DOMAIN_APPS         5
#define EPI_APR_DOMAIN_MAX          6

// ADSP service IDs
#define EPI_APR_SVC_ADSP_CORE       3
#define EPI_APR_SVC_AFE             4
#define EPI_APR_SVC_ASM             7
#define EPI_APR_SVC_ADM             8
#define EPI_APR_SVC_MAX             0x17

// hdr_field: version [3:0], header size in 32-bit words [7:4], message type [9:8]
#define EPI_APR_VERSION             0
#define EPI_APR_HDR_WORDS           5
#define EPI_APR_TYPE_EVENT          0
#define EPI_APR_TYPE_CMD_RSP        1
#define EPI_APR_TYPE_SEQ_CMD        2       // every host command uses this one
#define EPI_APR_TYPE_NSEQ_CMD       3
#define EPI_APR_HDR_FIELD(type)     ((UINT16)(((type) << 8) | (EPI_APR_HDR_WORDS << 4) | EPI_APR_VERSION))
#define EPI_APR_FIELD_VER(h)        ((UINT32)(h) & 0xF)
#define EPI_APR_FIELD_HDR_BYTES(h)  ((((UINT32)(h) >> 4) & 0xF) * 4)
#define EPI_APR_FIELD_TYPE(h)       (((UINT32)(h) >> 8) & 0x3)

#define EPI_APR_BASIC_RSP_RESULT    0x000110E8
#define EPI_APR_RSP_ACCEPTED        0x000100BE

// ---------------------------------------------------------------------------------------------------------------
// Opcodes
// ---------------------------------------------------------------------------------------------------------------

// Q6Core
#define EPI_AVCS_GET_VERSIONS               0x00012905
#define EPI_AVCS_GET_VERSIONS_RSP           0x00012906
#define EPI_AVCS_CMD_GET_FWK_VERSION        0x0001292C
#define EPI_AVCS_CMDRSP_GET_FWK_VERSION     0x0001292D

// Q6AFE
#define EPI_AFE_PORT_CMD_DEVICE_START       0x000100E5
#define EPI_AFE_PORT_CMD_DEVICE_STOP        0x000100E6
#define EPI_AFE_PORT_CMD_SET_PARAM_V2       0x000100EF
#define EPI_AFE_SVC_CMD_SET_PARAM           0x000100F3      // service-wide parameters: this is how clocks are set
#define EPI_AFE_CMD_LPASS_HW_VOTE           0x000100F4      // AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST
#define EPI_AFE_CMDRSP_LPASS_HW_VOTE        0x000100F5      // its answer: the handle that the release needs
#define EPI_AFE_CMD_LPASS_HW_DEVOTE         0x000100F6
#define EPI_AFE_MODULE_AUDIO_DEV_INTERFACE  0x0001020C
#define EPI_AFE_PARAM_ID_I2S_CONFIG         0x0001020D
#define EPI_AFE_PARAM_ID_CODEC_DMA_CONFIG   0x000102B8
#define EPI_AFE_MODULE_CLOCK_SET            0x0001028F
#define EPI_AFE_PARAM_ID_CLOCK_SET          0x00010290

#define EPI_AFE_PORT_PRIMARY_MI2S_RX        0x1000
#define EPI_AFE_PORT_RX_CODEC_DMA_RX_0      0xB030
#define EPI_AFE_PORT_TX_CODEC_DMA_TX_3      0xB037
#define EPI_AFE_PORT_TX_CODEC_DMA_TX_4      0xB039

// LPASS hardware blocks. Both votes are needed before APPS may touch an LPASS register.
#define EPI_AFE_HW_BLOCK_MACRO              3       // core domain and register bus
#define EPI_AFE_HW_BLOCK_DCODEC             4       // digital codec domain: macros, SoundWire masters
#define EPI_AFE_HW_VOTE_CLIENT              "LPASS_H"       // a label only; this is what stock sends for both

#define EPI_AFE_CLK_PRI_MI2S_IBIT           0x100
#define EPI_AFE_CLK_PRI_MI2S_EBIT           0x101
#define EPI_AFE_CLK_MCLK_1                  0x300
#define EPI_AFE_CLK_MCLK_2                  0x301
#define EPI_AFE_CLK_MCLK_3                  0x302
#define EPI_AFE_CLK_TX_CORE_MCLK            0x30C
#define EPI_AFE_CLK_TX_CORE_NPL_MCLK        0x30D
#define EPI_AFE_CLK_RX_CORE_MCLK            0x30E
#define EPI_AFE_CLK_RX_CORE_NPL_MCLK        0x30F
#define EPI_AFE_CLK_ATTR_COUPLE_NO          1
#define EPI_AFE_CLK_ROOT_DEFAULT            0
#define EPI_AFE_API_VERSION_CLOCK_SET       1

#define EPI_AFE_API_VERSION_I2S_CONFIG      1
#define EPI_AFE_API_VERSION_CODEC_DMA       1
#define EPI_AFE_I2S_SD0                     1       // channel_mode values
#define EPI_AFE_I2S_SD1                     2
#define EPI_AFE_I2S_SD2                     3
#define EPI_AFE_I2S_SD3                     4
#define EPI_AFE_I2S_MONO                    0
#define EPI_AFE_I2S_STEREO                  1
#define EPI_AFE_I2S_WS_SRC_EXTERNAL         0
#define EPI_AFE_I2S_WS_SRC_INTERNAL         1
#define EPI_AFE_LINEAR_PCM_DATA             0

// Spacewar speaker path (TFA9873 on PRIMARY_MI2S): playback leaves on SD1 (GPIO99); SD0 (GPIO98) is the current-sense
// return. 48 kHz, S32_LE, stereo, bit clock 64 fs = 3.072 MHz, word select driven by the ADSP.
#define EPI_SPACEWAR_SPK_PORT               EPI_AFE_PORT_PRIMARY_MI2S_RX
#define EPI_SPACEWAR_SPK_SD_LINE            EPI_AFE_I2S_SD1
#define EPI_SPACEWAR_SPK_WS_SRC             EPI_AFE_I2S_WS_SRC_INTERNAL
#define EPI_SPACEWAR_SPK_BCLK_HZ            3072000
#define EPI_SPACEWAR_SPK_FORMAT             { 48000, 2, 32 }        // EPI_PCM_FORMAT initializer

// Spacewar microphones: WCD938x -> SoundWire TX -> TX macro -> TX_CDC_DMA_TX_3. 48 kHz, S16_LE. The left
// or only channel comes from DEC1, the right one from DEC2. The channel mask has bit n for DECn, not "the first n channels".
#define EPI_SPACEWAR_MIC_PORT               EPI_AFE_PORT_TX_CODEC_DMA_TX_3
#define EPI_SPACEWAR_MIC_CLK_HZ             19200000
#define EPI_SPACEWAR_MIC_MASK_MONO          0x0002
#define EPI_SPACEWAR_MIC_MASK_STEREO        0x0006

// Spacewar USB-C analog headset:
//   Playback: RX_CDC_DMA_RX_0 (0xB030) -> Bolero RX macro (INT0+INT1) -> SWR RX -> WCD9385 HPHL/HPHR -> FSA4480.
//   Capture:  FSA4480 -> AMIC2 -> ADC2 (INP2) -> TX_CDC_DMA_TX_4 (0xB039, DEC0) or shared TX_CDC_DMA_TX_3 (0xB037, DEC1).
#define EPI_SPACEWAR_HPH_PORT               EPI_AFE_PORT_RX_CODEC_DMA_RX_0
#define EPI_SPACEWAR_HPH_CLK_HZ             22579200
#define EPI_SPACEWAR_HPH_MASK_STEREO        0x0003
#define EPI_SPACEWAR_HSMIC_PORT             EPI_AFE_PORT_TX_CODEC_DMA_TX_4
#define EPI_SPACEWAR_HSMIC_MASK_MONO        0x0001

// Q6ADM
#define EPI_ADM_CMD_MATRIX_MAP_ROUTINGS_V5  0x00010325
#define EPI_ADM_CMD_DEVICE_OPEN_V5          0x00010326
#define EPI_ADM_CMD_DEVICE_CLOSE_V5         0x00010327
#define EPI_ADM_CMDRSP_DEVICE_OPEN_V5       0x00010329
#define EPI_ADM_CMD_DEVICE_OPEN_V8          0x0001036A      // layout: ADSP_SHMEM_SPEC.md section 6.3
#define EPI_ADM_CMDRSP_DEVICE_OPEN_V8       0x0001036B      // same payload as the V5 response
#define EPI_ADM_TOPOLOGY_NULL_COPP          0x00010312
#define EPI_ADM_PATH_PLAYBACK               1
#define EPI_ADM_PATH_LIVE_REC               2
#define EPI_ADM_MATRIX_ID_AUDIO_RX          0
#define EPI_ADM_MATRIX_ID_AUDIO_TX          1
#define EPI_ADM_ENDPOINT_IGNORE             0xFFFF
#define EPI_ADM_INVALID_COPP_ID             0xFF
#define EPI_ADM_MAX_COPPS                   8

// Q6ASM
#define EPI_ASM_STREAM_CMD_CLOSE                0x00010BCD
#define EPI_ASM_STREAM_CMD_SET_ENCDEC_PARAM     0x00010C10
#define EPI_ASM_CMD_SHARED_MEM_MAP_REGIONS      0x00010D92
#define EPI_ASM_CMDRSP_SHARED_MEM_MAP_REGIONS   0x00010D93
#define EPI_ASM_CMD_SHARED_MEM_UNMAP_REGIONS    0x00010D94
#define EPI_ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2    0x00010D98
#define EPI_ASM_DATA_EVENT_WRITE_DONE_V2        0x00010D99
#define EPI_ASM_DATA_EVENT_READ_DONE_V2         0x00010D9A
#define EPI_ASM_PARAM_ID_ENC_CFG_BLK_V2         0x00010DA3
#define EPI_ASM_SESSION_CMD_RUN_V2              0x00010DAA
#define EPI_ASM_DATA_CMD_WRITE_V2               0x00010DAB
#define EPI_ASM_DATA_CMD_READ_V2                0x00010DAC
#define EPI_ASM_STREAM_CMD_OPEN_WRITE_V3        0x00010DB3
#define EPI_ASM_STREAM_CMD_OPEN_READ_V3         0x00010DB4
#define EPI_ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V4  0x0001320C
#define EPI_ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V5  0x00013222
#define EPI_ASM_TOPOLOGY_NULL_POPP              0x00010C68
#define EPI_ASM_END_POINT_DEVICE_MATRIX         0
#define EPI_ASM_MEM_POOL_SHMEM8_4K              3
#define EPI_ASM_API_VERSION_V2                  2   // ASM service version from which the V5 PCM format is accepted
#define EPI_ASM_MAX_REGIONS                     8
#define EPI_ASM_MAX_SESSION                     8

#define EPI_PCM_CHANNEL_FL                      1
#define EPI_PCM_CHANNEL_FR                      2
#define EPI_PCM_CHANNEL_FC                      3   // mono

// ---------------------------------------------------------------------------------------------------------------
// Wire structures (little endian, packed). EPI_PKT_*: a complete packet, header included.
// ---------------------------------------------------------------------------------------------------------------
#pragma pack(push, 1)

typedef struct _EPI_APR_HDR
{
    UINT16 HdrField;
    UINT16 PktSize;                         // bytes, header included
    UINT8  SrcSvc;
    UINT8  SrcDomain;
    UINT16 SrcPort;
    UINT8  DstSvc;
    UINT8  DstDomain;
    UINT16 DstPort;
    UINT32 Token;
    UINT32 Opcode;
} EPI_APR_HDR;

typedef struct _EPI_APR_BASIC_RESULT { UINT32 Opcode; UINT32 Status; } EPI_APR_BASIC_RESULT;

// Q6Core
typedef struct _EPI_AVCS_SVC_INFO { UINT32 ServiceId; UINT32 Version; } EPI_AVCS_SVC_INFO;
typedef struct _EPI_AVCS_RSP_GET_VERSIONS { UINT32 BuildId; UINT32 NumServices; } EPI_AVCS_RSP_GET_VERSIONS;
typedef struct _EPI_AVCS_SVC_API_INFO { UINT32 ServiceId; UINT32 ApiVersion; UINT32 ApiBranchVersion; } EPI_AVCS_SVC_API_INFO;
typedef struct _EPI_AVCS_RSP_GET_FWK_VERSION
{
    UINT32 Major;
    UINT32 Minor;
    UINT32 Branch;
    UINT32 SubBranch;
    UINT32 NumServices;                     // followed by NumServices EPI_AVCS_SVC_API_INFO
} EPI_AVCS_RSP_GET_FWK_VERSION;

// Q6AFE
typedef struct _EPI_AFE_PARAM_HDR { UINT32 ModuleId; UINT32 ParamId; UINT16 ParamSize; UINT16 Reserved; } EPI_AFE_PARAM_HDR;
typedef struct _EPI_AFE_PORT_SET_PARAM_V2
{
    UINT16 PortId;
    UINT16 PayloadSize;
    UINT32 AddrLsw;
    UINT32 AddrMsw;
    UINT32 MemMapHandle;
} EPI_AFE_PORT_SET_PARAM_V2;
typedef struct _EPI_AFE_SVC_SET_PARAM { UINT32 PayloadSize; UINT32 AddrLsw; UINT32 AddrMsw; UINT32 MemMapHandle; } EPI_AFE_SVC_SET_PARAM;
typedef struct _EPI_AFE_CLOCK_SET
{
    UINT32 MinorVersion;
    UINT32 ClkId;
    UINT32 FreqHz;
    UINT16 Attri;
    UINT16 Root;
    UINT32 Enable;
} EPI_AFE_CLOCK_SET;
typedef struct _EPI_AFE_I2S_CONFIG
{
    UINT32 MinorVersion;
    UINT16 BitWidth;
    UINT16 ChannelMode;                     // EPI_AFE_I2S_SDx
    UINT16 MonoStereo;
    UINT16 WsSrc;
    UINT32 SampleRate;
    UINT16 DataFormat;
    UINT16 Reserved;
} EPI_AFE_I2S_CONFIG;
typedef struct _EPI_PKT_AFE_CLOCK_SET { EPI_APR_HDR Hdr; EPI_AFE_SVC_SET_PARAM Cmd; EPI_AFE_PARAM_HDR Param; EPI_AFE_CLOCK_SET Data; } EPI_PKT_AFE_CLOCK_SET;
typedef struct _EPI_PKT_AFE_I2S_CONFIG { EPI_APR_HDR Hdr; EPI_AFE_PORT_SET_PARAM_V2 Cmd; EPI_AFE_PARAM_HDR Param; EPI_AFE_I2S_CONFIG Data; } EPI_PKT_AFE_I2S_CONFIG;
typedef struct _EPI_PKT_AFE_PORT { EPI_APR_HDR Hdr; UINT16 PortId; UINT16 Reserved; } EPI_PKT_AFE_PORT;
typedef struct _EPI_AFE_CODEC_DMA_CONFIG
{
    UINT32 MinorVersion;
    UINT32 SampleRate;
    UINT16 BitWidth;
    UINT16 DataFormat;
    UINT16 Channels;
    UINT16 ActiveChannelsMask;              // bit n: decimator n
} EPI_AFE_CODEC_DMA_CONFIG;
typedef struct _EPI_PKT_AFE_CODEC_DMA_CONFIG { EPI_APR_HDR Hdr; EPI_AFE_PORT_SET_PARAM_V2 Cmd; EPI_AFE_PARAM_HDR Param; EPI_AFE_CODEC_DMA_CONFIG Data; } EPI_PKT_AFE_CODEC_DMA_CONFIG;
typedef struct _EPI_PKT_AFE_HW_VOTE { EPI_APR_HDR Hdr; UINT32 BlockId; char Client[8]; } EPI_PKT_AFE_HW_VOTE;
typedef struct _EPI_PKT_AFE_HW_DEVOTE { EPI_APR_HDR Hdr; UINT32 BlockId; UINT32 Handle; } EPI_PKT_AFE_HW_DEVOTE;

// Q6ADM
typedef struct _EPI_PKT_ADM_OPEN_V5
{
    EPI_APR_HDR Hdr;
    UINT16 Flags;
    UINT16 Mode;
    UINT16 Endpoint1;
    UINT16 Endpoint2;
    UINT32 TopologyId;
    UINT16 Channels;
    UINT16 BitWidth;
    UINT32 SampleRate;
    UINT8  ChannelMap[8];
} EPI_PKT_ADM_OPEN_V5;
typedef struct _EPI_PKT_ADM_OPEN_V8
{
    EPI_APR_HDR Hdr;
    UINT16 Flags;
    UINT16 Mode;
    UINT32 TopologyId;
    UINT16 Endpoint1;
    UINT16 Endpoint2;
    UINT16 Endpoint3;
    UINT16 CompressedDataType;              // 0: PCM
    UINT16 Channels;
    UINT16 BitWidth;
    UINT32 SampleRate;
    UINT8  ChannelMap[32];                  // wire: Channels entries, padded to 32 bits
} EPI_PKT_ADM_OPEN_V8;
typedef struct _EPI_ADM_RSP_OPEN_V5 { UINT32 Status; UINT16 CoppId; UINT16 Reserved; } EPI_ADM_RSP_OPEN_V5;
typedef struct _EPI_PKT_ADM_MATRIX_MAP_V5
{
    EPI_APR_HDR Hdr;
    UINT32 MatrixId;
    UINT32 NumSessions;                     // always 1 here
    UINT16 SessionId;
    UINT16 NumCopps;
    UINT16 CoppIds[EPI_ADM_MAX_COPPS];      // wire: NumCopps entries, padded to 32 bits
} EPI_PKT_ADM_MATRIX_MAP_V5;

// Q6ASM
typedef struct _EPI_ASM_MAP_REGION { UINT32 AddrLsw; UINT32 AddrMsw; UINT32 SizeBytes; } EPI_ASM_MAP_REGION;
typedef struct _EPI_PKT_ASM_MAP_REGIONS
{
    EPI_APR_HDR Hdr;
    UINT16 MemPoolId;
    UINT16 NumRegions;
    UINT32 PropertyFlag;
    EPI_ASM_MAP_REGION Regions[EPI_ASM_MAX_REGIONS];    // wire: NumRegions entries
} EPI_PKT_ASM_MAP_REGIONS;
typedef struct _EPI_PKT_ASM_UNMAP_REGIONS { EPI_APR_HDR Hdr; UINT32 MemMapHandle; } EPI_PKT_ASM_UNMAP_REGIONS;
typedef struct _EPI_PKT_ASM_OPEN_WRITE_V3
{
    EPI_APR_HDR Hdr;
    UINT32 ModeFlags;
    UINT16 SinkEndpoint;
    UINT16 BitsPerSample;
    UINT32 PostProcTopology;
    UINT32 DecFmtId;
} EPI_PKT_ASM_OPEN_WRITE_V3;
typedef struct _EPI_PKT_ASM_PCM_FMT_V4
{
    EPI_APR_HDR Hdr;
    UINT32 FmtBlkSize;
    UINT16 Channels;
    UINT16 BitsPerSample;
    UINT32 SampleRate;
    UINT16 IsSigned;
    UINT16 SampleWordSize;
    UINT8  ChannelMap[8];
    UINT16 Endianness;
    UINT16 Mode;
} EPI_PKT_ASM_PCM_FMT_V4;
typedef struct _EPI_PKT_ASM_PCM_FMT_V5
{
    EPI_APR_HDR Hdr;
    UINT32 FmtBlkSize;
    UINT16 Channels;
    UINT16 BitsPerSample;
    UINT32 SampleRate;
    UINT16 IsSigned;
    UINT16 SampleWordSize;
    UINT16 Endianness;
    UINT16 Mode;
    UINT8  ChannelMap[32];
} EPI_PKT_ASM_PCM_FMT_V5;
typedef struct _EPI_PKT_ASM_RUN_V2 { EPI_APR_HDR Hdr; UINT32 Flags; UINT32 TimeLsw; UINT32 TimeMsw; } EPI_PKT_ASM_RUN_V2;
typedef struct _EPI_PKT_ASM_WRITE_V2
{
    EPI_APR_HDR Hdr;
    UINT32 AddrLsw;
    UINT32 AddrMsw;
    UINT32 MemMapHandle;
    UINT32 SizeBytes;
    UINT32 SeqId;
    UINT32 TimeLsw;
    UINT32 TimeMsw;
    UINT32 Flags;
} EPI_PKT_ASM_WRITE_V2;
typedef struct _EPI_ASM_EVENT_WRITE_DONE_V2 { UINT32 AddrLsw; UINT32 AddrMsw; UINT32 MemMapHandle; UINT32 Status; } EPI_ASM_EVENT_WRITE_DONE_V2;
typedef struct _EPI_PKT_ASM_OPEN_READ_V3
{
    EPI_APR_HDR Hdr;
    UINT32 ModeFlags;                       // 0: no per-frame metadata, relative time
    UINT32 SrcEndpoint;
    UINT32 PreProcTopology;
    UINT32 EncFmtId;
    UINT16 BitsPerSample;
    UINT16 Reserved;
} EPI_PKT_ASM_OPEN_READ_V3;
typedef struct _EPI_PKT_ASM_ENC_PCM_V5
{
    EPI_APR_HDR Hdr;
    UINT32 ParamId;
    UINT32 ParamSize;                       // everything after this field
    UINT32 FramesPerBuf;                    // 0: as many as fit
    UINT32 EncCfgBlkSize;                   // everything after this field
    UINT16 Channels;
    UINT16 BitsPerSample;
    UINT32 SampleRate;
    UINT16 IsSigned;
    UINT16 SampleWordSize;
    UINT16 Endianness;
    UINT16 Mode;
    UINT8  ChannelMap[32];
} EPI_PKT_ASM_ENC_PCM_V5;
typedef struct _EPI_PKT_ASM_READ_V2
{
    EPI_APR_HDR Hdr;
    UINT32 AddrLsw;                         // the buffer address is a multiple of 32 bytes
    UINT32 AddrMsw;
    UINT32 MemMapHandle;
    UINT32 SizeBytes;
    UINT32 SeqId;
} EPI_PKT_ASM_READ_V2;
// The status comes first here, unlike in WRITE_DONE_V2.
typedef struct _EPI_ASM_EVENT_READ_DONE_V2
{
    UINT32 Status;
    UINT32 AddrLsw;
    UINT32 AddrMsw;
    UINT32 MemMapHandle;
    UINT32 EncodedBytes;                    // valid bytes in the buffer
    UINT32 Offset;                          // of the first valid byte
    UINT32 TimeLsw;                         // microseconds, first sample
    UINT32 TimeMsw;
    UINT32 Flags;                           // bit 31: the time is valid
    UINT32 NumFrames;
    UINT32 SeqId;
} EPI_ASM_EVENT_READ_DONE_V2;

#pragma pack(pop)

static_assert(sizeof(EPI_APR_HDR) == 20, "APR header");
static_assert(offsetof(EPI_APR_HDR, PktSize) == 2, "APR header");
static_assert(offsetof(EPI_APR_HDR, SrcSvc) == 4, "APR header");
static_assert(offsetof(EPI_APR_HDR, SrcPort) == 6, "APR header");
static_assert(offsetof(EPI_APR_HDR, DstSvc) == 8, "APR header");
static_assert(offsetof(EPI_APR_HDR, DstPort) == 10, "APR header");
static_assert(offsetof(EPI_APR_HDR, Token) == 12, "APR header");
static_assert(offsetof(EPI_APR_HDR, Opcode) == 16, "APR header");
static_assert(EPI_APR_HDR_FIELD(EPI_APR_TYPE_SEQ_CMD) == 0x250, "APR hdr_field");
static_assert(sizeof(EPI_APR_BASIC_RESULT) == 8, "APR basic result");
static_assert(sizeof(EPI_AVCS_SVC_INFO) == 8, "AVCS");
static_assert(sizeof(EPI_AVCS_RSP_GET_VERSIONS) == 8, "AVCS");
static_assert(sizeof(EPI_AVCS_SVC_API_INFO) == 12, "AVCS");
static_assert(sizeof(EPI_AVCS_RSP_GET_FWK_VERSION) == 20, "AVCS");
static_assert(sizeof(EPI_AFE_PARAM_HDR) == 12, "AFE");
static_assert(sizeof(EPI_AFE_PORT_SET_PARAM_V2) == 16, "AFE");
static_assert(sizeof(EPI_AFE_SVC_SET_PARAM) == 16, "AFE");
static_assert(sizeof(EPI_AFE_CLOCK_SET) == 20, "AFE");
static_assert(sizeof(EPI_AFE_I2S_CONFIG) == 20, "AFE");
static_assert(offsetof(EPI_AFE_I2S_CONFIG, SampleRate) == 12, "AFE");
static_assert(sizeof(EPI_PKT_AFE_CLOCK_SET) == 68, "AFE");
static_assert(sizeof(EPI_PKT_AFE_I2S_CONFIG) == 68, "AFE");
static_assert(sizeof(EPI_PKT_AFE_PORT) == 24, "AFE");
static_assert(sizeof(EPI_PKT_ADM_OPEN_V5) == 48, "ADM");
static_assert(offsetof(EPI_PKT_ADM_OPEN_V5, TopologyId) == 28, "ADM");
static_assert(offsetof(EPI_PKT_ADM_OPEN_V5, SampleRate) == 36, "ADM");
static_assert(offsetof(EPI_PKT_ADM_OPEN_V8, TopologyId) == 0x18, "ADM");
static_assert(offsetof(EPI_PKT_ADM_OPEN_V8, Channels) == 0x24, "ADM");
static_assert(offsetof(EPI_PKT_ADM_OPEN_V8, ChannelMap) == 0x2C, "ADM");
static_assert(sizeof(EPI_ADM_RSP_OPEN_V5) == 8, "ADM");
static_assert(offsetof(EPI_PKT_ADM_MATRIX_MAP_V5, CoppIds) == 32, "ADM");
static_assert(sizeof(EPI_ASM_MAP_REGION) == 12, "ASM");
static_assert(offsetof(EPI_PKT_ASM_MAP_REGIONS, Regions) == 28, "ASM");
static_assert(sizeof(EPI_PKT_ASM_UNMAP_REGIONS) == 24, "ASM");
static_assert(sizeof(EPI_PKT_ASM_OPEN_WRITE_V3) == 36, "ASM");
static_assert(sizeof(EPI_PKT_ASM_PCM_FMT_V4) == 48, "ASM");
static_assert(sizeof(EPI_PKT_ASM_PCM_FMT_V5) == 72, "ASM");
static_assert(sizeof(EPI_PKT_ASM_RUN_V2) == 32, "ASM");
static_assert(sizeof(EPI_PKT_ASM_WRITE_V2) == 52, "ASM");
static_assert(sizeof(EPI_ASM_EVENT_WRITE_DONE_V2) == 16, "ASM");
static_assert(sizeof(EPI_AFE_CODEC_DMA_CONFIG) == 16, "AFE");
static_assert(sizeof(EPI_PKT_AFE_CODEC_DMA_CONFIG) == 64, "AFE");
static_assert(sizeof(EPI_PKT_AFE_HW_VOTE) == 32, "AFE");
static_assert(sizeof(EPI_PKT_AFE_HW_DEVOTE) == 28, "AFE");
static_assert(sizeof(EPI_AFE_HW_VOTE_CLIENT) == 8, "AFE");
static_assert(sizeof(EPI_PKT_ASM_OPEN_READ_V3) == 40, "ASM");
static_assert(sizeof(EPI_PKT_ASM_ENC_PCM_V5) == 84, "ASM");
static_assert(offsetof(EPI_PKT_ASM_ENC_PCM_V5, Channels) == 0x24, "ASM");
static_assert(offsetof(EPI_PKT_ASM_ENC_PCM_V5, ChannelMap) == 0x34, "ASM");
static_assert(sizeof(EPI_PKT_ASM_READ_V2) == 40, "ASM");
static_assert(sizeof(EPI_ASM_EVENT_READ_DONE_V2) == 44, "ASM");

// ---------------------------------------------------------------------------------------------------------------
// Pure packet builders. Each returns the packet size, or 0 when the buffer is too small or an argument is invalid.
// The token is filled in by the transaction engine (WRITE_V2: by the caller).
// ---------------------------------------------------------------------------------------------------------------

typedef struct _EPI_PCM_FORMAT
{
    UINT32 SampleRate;
    UINT16 Channels;                        // 1 or 2
    UINT16 BitsPerSample;                   // 16 or 32 (S16_LE / S32_LE)
} EPI_PCM_FORMAT;

UINT32 EpiAprBuildSimple(void* Buf, UINT32 Cap, UINT8 Svc, UINT16 SrcPort, UINT16 DstPort, UINT32 Opcode);
UINT32 EpiAfeBuildClockSet(void* Buf, UINT32 Cap, UINT32 ClkId, UINT32 FreqHz);     // FreqHz 0 disables the clock
// SdLine (EPI_AFE_I2S_SD0..SD3) has no default: the wrong line is silent on spacewar. Use EPI_SPACEWAR_SPK_SD_LINE.
UINT32 EpiAfeBuildI2sConfig(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 SdLine, UINT16 WsSrc);
UINT32 EpiAfeBuildPortCmd(void* Buf, UINT32 Cap, UINT16 PortId, UINT32 Opcode);
// ActiveChannelsMask: one bit per channel, bit n for decimator n.
UINT32 EpiAfeBuildCodecDmaConfig(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 ActiveChannelsMask);
UINT32 EpiAfeBuildHwVote(void* Buf, UINT32 Cap, UINT32 BlockId);
UINT32 EpiAfeBuildHwDevote(void* Buf, UINT32 Cap, UINT32 BlockId, UINT32 Handle);
// Path: EPI_ADM_PATH_PLAYBACK or EPI_ADM_PATH_LIVE_REC. MatrixId: EPI_ADM_MATRIX_ID_AUDIO_RX or _TX.
UINT32 EpiAdmBuildOpen(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId,
                       UINT16 Path = EPI_ADM_PATH_PLAYBACK);
UINT32 EpiAdmBuildOpenV8(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId,
                         UINT16 Path = EPI_ADM_PATH_PLAYBACK);
UINT32 EpiAdmBuildMatrixMap(void* Buf, UINT32 Cap, UINT16 SessionId, const UINT16* CoppIds, UINT16 NumCopps,
                            UINT32 MatrixId = EPI_ADM_MATRIX_ID_AUDIO_RX);
UINT32 EpiAdmBuildClose(void* Buf, UINT32 Cap, UINT16 PortId, UINT16 CoppId);
UINT32 EpiAsmBuildMapRegions(void* Buf, UINT32 Cap, const EPI_ASM_MAP_REGION* Regions, UINT16 NumRegions);
UINT32 EpiAsmBuildUnmapRegions(void* Buf, UINT32 Cap, UINT32 MemMapHandle);
UINT32 EpiAsmBuildOpenWrite(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample, BOOLEAN UseV5);
UINT32 EpiAsmBuildPcmFormat(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt, BOOLEAN UseV5);
UINT32 EpiAsmBuildRun(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream);
UINT32 EpiAsmBuildWrite(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                        UINT32 SizeBytes, UINT32 SeqId);
// Capture. PCM V5 only, so the ASM service version has to be EPI_ASM_API_VERSION_V2 or later.
UINT32 EpiAsmBuildOpenRead(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample);
UINT32 EpiAsmBuildPcmEncoder(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt);
// Address and size: multiples of 32 bytes.
UINT32 EpiAsmBuildRead(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                       UINT32 SizeBytes, UINT32 SeqId);

// I2S bit clock for a format: rate * 2 slots * slot width (16 or 32 bits).
UINT32 EpiAfeI2sBitClock(const EPI_PCM_FORMAT* Fmt);

// ---------------------------------------------------------------------------------------------------------------
// Transaction engine
// ---------------------------------------------------------------------------------------------------------------

typedef enum _EPI_APR_STATUS
{
    EPI_APR_OK = 0,
    EPI_APR_INVALID_PARAM,
    EPI_APR_NOT_READY,                      // transport not connected
    EPI_APR_BUSY,                           // every transaction slot is in use
    EPI_APR_SEND_FAILED,
    EPI_APR_TIMEOUT,
    EPI_APR_DISCONNECTED,                   // the transport went down while waiting (ADSP restart)
    EPI_APR_DSP_ERROR,                      // the DSP answered with a non-zero status (EPI_APR_RESULT.DspStatus)
    EPI_APR_BAD_RESPONSE                    // malformed or too short response
} EPI_APR_STATUS;

// A validated received packet. Only valid during the callback.
typedef struct _EPI_APR_MSG
{
    const EPI_APR_HDR* Hdr;
    const UINT8*       Payload;
    UINT32             PayloadSize;
} EPI_APR_MSG;

// Parse and validate one packet. Rejects truncated, oversized and misaddressed packets.
BOOLEAN EpiAprParse(const void* Data, size_t Size, EPI_APR_MSG* Msg);

// Copies the packet and queues it for transmission. Called at PASSIVE_LEVEL (IRQL <= APC_LEVEL).
typedef BOOLEAN (*EPI_APR_SEND)(void* Ctx, const void* Data, UINT32 Size);

// ASM data-path event. Called at IRQL <= DISPATCH_LEVEL from the transport receive path; must not send or block.
// Token is the SeqId given to EpiAsmWrite. Status != 0: the buffer was not rendered (error or stream closed).
typedef void (*EPI_ASM_WRITE_DONE)(void* Ctx, UINT8 Session, UINT32 Token, UINT64 DspAddr, UINT32 Status);
// The same for a captured buffer. Event is only valid during the call. When the DSP refused the READ_V2 command itself,
// Event holds nothing but the status.
typedef void (*EPI_ASM_READ_DONE)(void* Ctx, UINT8 Session, UINT32 Token, const EPI_ASM_EVENT_READ_DONE_V2* Event);

#define EPI_APR_MAX_TRANSACTIONS    8
#define EPI_APR_TOKEN_SYNC          0x80000000u     // set on every engine token; clear on WRITE_V2 tokens
#define EPI_APR_TIMEOUT_MS          3000

#ifdef _KERNEL_MODE
typedef KSPIN_LOCK EPI_OS_LOCK;
typedef KEVENT     EPI_OS_EVENT;
#else
typedef SRWLOCK    EPI_OS_LOCK;
typedef HANDLE     EPI_OS_EVENT;
#endif

typedef struct _EPI_APR_TXN
{
    BOOLEAN        InUse;
    BOOLEAN        Done;
    UINT8          Svc;
    UINT32         Token;
    UINT32         CmdOpcode;
    UINT32         RspOpcode;               // 0: the basic result is the answer
    void*          Rsp;                     // caller buffer (non-paged: a stack buffer is fine)
    UINT32         RspCap;
    UINT32         RspSize;                 // full payload size, may exceed RspCap
    UINT32         DspStatus;
    UINT16         RspSrcPort;              // source port of matching reply (CVD session handle on create)
    EPI_APR_STATUS Status;
    EPI_OS_EVENT   Event;
} EPI_APR_TXN;

typedef struct _EPI_APR_RESULT
{
    UINT32 RspSize;                         // payload bytes received; at most RspCap of them were copied
    UINT32 DspStatus;
    UINT16 SrcPort;                         // source port of the matching response header
    UINT16 Reserved;
} EPI_APR_RESULT;

typedef struct _EPI_APR_STATS
{
    UINT32 RxPackets;
    UINT32 RxMalformed;
    UINT32 RxUnmatched;                     // late, duplicate or unknown packets that were dropped
    UINT32 Timeouts;
} EPI_APR_STATS;

// The object must live in non-paged memory.
class EpiQ6Apr
{
public:
    // Init/Uninit: PASSIVE_LEVEL. Uninit needs the transport stopped and no Transact running.
    BOOLEAN Init(EPI_APR_SEND Send, void* SendCtx);
    void    Uninit();
    void    SetWriteDone(EPI_ASM_WRITE_DONE Cb, void* Ctx);
    void    SetReadDone(EPI_ASM_READ_DONE Cb, void* Ctx);

    // Transport state, IRQL <= DISPATCH_LEVEL. Going offline completes every waiter with EPI_APR_DISCONNECTED.
    void SetOnline(BOOLEAN Online);

    // Transport receive entry, IRQL <= DISPATCH_LEVEL. Data is not kept.
    void OnReceive(const void* Data, size_t Size);

    // Send Pkt (Size bytes, header filled by a builder) and wait for the answer. PASSIVE_LEVEL.
    // RspOpcode 0: succeed on a zero-status APR_BASIC_RSP_RESULT. Otherwise wait for RspOpcode; a zero-status basic
    // result before it is only an acknowledgement, a non-zero one fails the call.
    EPI_APR_STATUS Transact(void* Pkt, UINT32 Size, UINT32 RspOpcode, void* Rsp, UINT32 RspCap, EPI_APR_RESULT* Result,
                            UINT32 TimeoutMs = EPI_APR_TIMEOUT_MS);

    // TRUE: Transact() calls of several threads run one after the other. Set it after Init(), before the first command.
    void SetSerialized(BOOLEAN Serialized) { m_Serialized = Serialized; }

    // Send without waiting (WRITE_V2, READ_V2). Its token must not have EPI_APR_TOKEN_SYNC.
    EPI_APR_STATUS Post(const void* Pkt, UINT32 Size);

    EPI_APR_STATS Stats;

private:
    void Complete(EPI_APR_TXN* Txn, EPI_APR_STATUS Status);

    EPI_APR_SEND       m_Send;
    void*              m_SendCtx;
    EPI_ASM_WRITE_DONE m_WriteDone;
    void*              m_WriteDoneCtx;
    EPI_ASM_READ_DONE  m_ReadDone;
    void*              m_ReadDoneCtx;
    EPI_OS_LOCK        m_Lock;
    BOOLEAN            m_Online;
    BOOLEAN            m_Serialized;
    EPI_OS_EVENT       m_Gate;              // auto reset, signalled while no serialized command runs
    UINT32             m_Seq;
    EPI_APR_TXN        m_Txn[EPI_APR_MAX_TRANSACTIONS];
};

// ---------------------------------------------------------------------------------------------------------------
// Service calls (synchronous, PASSIVE_LEVEL, except EpiAsmWrite and EpiAsmRead, which only queue)
// ---------------------------------------------------------------------------------------------------------------

#define EPI_Q6CORE_MAX_SERVICES 24
typedef struct _EPI_Q6CORE_VERSION
{
    UINT32 Major, Minor, Branch, SubBranch; // zero when only AVCS_GET_VERSIONS is supported
    UINT32 BuildId;                         // AVCS_GET_VERSIONS only
    UINT32 NumServices;
    EPI_AVCS_SVC_API_INFO Services[EPI_Q6CORE_MAX_SERVICES];
} EPI_Q6CORE_VERSION;

BOOLEAN EpiCoreParseFwkVersion(const void* Payload, UINT32 Size, EPI_Q6CORE_VERSION* Out);
BOOLEAN EpiCoreParseVersions(const void* Payload, UINT32 Size, EPI_Q6CORE_VERSION* Out);
UINT32  EpiCoreServiceVersion(const EPI_Q6CORE_VERSION* Ver, UINT32 ServiceId);     // 0 when not listed
// Tries AVCS_CMD_GET_FWK_VERSION, then AVCS_GET_VERSIONS.
EPI_APR_STATUS EpiCoreQueryVersion(EpiQ6Apr* Apr, EPI_Q6CORE_VERSION* Out);

EPI_APR_STATUS EpiAfeSetClock(EpiQ6Apr* Apr, UINT32 ClkId, UINT32 FreqHz);
EPI_APR_STATUS EpiAfeConfigI2s(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 SdLine, UINT16 WsSrc);
// Clock on + I2S configuration of the spacewar speaker port, with the EPI_SPACEWAR_SPK_* values.
EPI_APR_STATUS EpiAfeConfigSpacewarSpeaker(EpiQ6Apr* Apr);
EPI_APR_STATUS EpiAfePortStart(EpiQ6Apr* Apr, UINT16 PortId);
EPI_APR_STATUS EpiAfePortStop(EpiQ6Apr* Apr, UINT16 PortId);

// Hold an LPASS block powered (EPI_AFE_HW_BLOCK_*). On success Handle is not 0; the release needs it. After a timeout the
// DSP may hold a vote that nobody can release: only an ADSP restart clears it.
EPI_APR_STATUS EpiAfeVoteHw(EpiQ6Apr* Apr, UINT32 BlockId, UINT32* Handle);
EPI_APR_STATUS EpiAfeDevoteHw(EpiQ6Apr* Apr, UINT32 BlockId, UINT32 Handle);
EPI_APR_STATUS EpiAfeConfigCodecDma(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 ActiveChannelsMask);

EPI_APR_STATUS EpiAdmOpen(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId, UINT16* CoppId,
                          UINT16 Path = EPI_ADM_PATH_PLAYBACK);
// The same with DEVICE_OPEN_V8. The firmware of this phone accepts both.
EPI_APR_STATUS EpiAdmOpenV8(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId, UINT16* CoppId,
                            UINT16 Path = EPI_ADM_PATH_PLAYBACK);
EPI_APR_STATUS EpiAdmMatrixMap(EpiQ6Apr* Apr, UINT16 SessionId, const UINT16* CoppIds, UINT16 NumCopps,
                               UINT32 MatrixId = EPI_ADM_MATRIX_ID_AUDIO_RX);
EPI_APR_STATUS EpiAdmClose(EpiQ6Apr* Apr, UINT16 PortId, UINT16 CoppId);

// DspAddr / region addresses are what the ADSP must use, not necessarily the CPU physical address: see the shared
// memory section of GLINK_APR_SPEC.md. Region addresses and sizes must be 4 KB aligned.
EPI_APR_STATUS EpiAsmMapRegions(EpiQ6Apr* Apr, const EPI_ASM_MAP_REGION* Regions, UINT16 NumRegions, UINT32* MemMapHandle);
EPI_APR_STATUS EpiAsmUnmapRegions(EpiQ6Apr* Apr, UINT32 MemMapHandle);
EPI_APR_STATUS EpiAsmOpenWrite(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample, BOOLEAN UseV5);
EPI_APR_STATUS EpiAsmSetPcmFormat(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt, BOOLEAN UseV5);
EPI_APR_STATUS EpiAsmRun(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream);
EPI_APR_STATUS EpiAsmWrite(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                           UINT32 SizeBytes, UINT32 SeqId);
EPI_APR_STATUS EpiAsmOpenRead(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample);
EPI_APR_STATUS EpiAsmSetPcmEncoder(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt);
// Hand an empty buffer to the DSP. It comes back through EPI_ASM_READ_DONE.
EPI_APR_STATUS EpiAsmRead(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                          UINT32 SizeBytes, UINT32 SeqId);
EPI_APR_STATUS EpiAsmClose(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream);
