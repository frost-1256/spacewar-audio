// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - Q6APR v2 protocol layer: Q6Core / Q6AFE / Q6ADM / Q6ASM.
// See epi_q6apr.hxx and GLINK_APR_SPEC.md.

#include "epi_q6apr.hxx"
#include <string.h>

// ---------------------------------------------------------------------------------------------------------------
// OS layer: a lock usable at IRQL <= DISPATCH_LEVEL and a manual-reset event
// ---------------------------------------------------------------------------------------------------------------
namespace
{
#ifdef _KERNEL_MODE
class OsLockHolder
{
public:
    explicit OsLockHolder(EPI_OS_LOCK* Lock) : m_Lock(Lock) { KeAcquireSpinLock(m_Lock, &m_Irql); }
    ~OsLockHolder() { KeReleaseSpinLock(m_Lock, m_Irql); }
    OsLockHolder(const OsLockHolder&) = delete;
    OsLockHolder& operator=(const OsLockHolder&) = delete;
private:
    EPI_OS_LOCK* m_Lock;
    KIRQL        m_Irql;
};
void OsLockInit(EPI_OS_LOCK* Lock) { KeInitializeSpinLock(Lock); }
BOOLEAN OsEventInit(EPI_OS_EVENT* Ev) { KeInitializeEvent(Ev, NotificationEvent, FALSE); return TRUE; }
void OsEventUninit(EPI_OS_EVENT*) {}
void OsEventClear(EPI_OS_EVENT* Ev) { KeClearEvent(Ev); }
void OsEventSet(EPI_OS_EVENT* Ev) { KeSetEvent(Ev, IO_NO_INCREMENT, FALSE); }
void OsEventWait(EPI_OS_EVENT* Ev, UINT32 Ms)
{
    LARGE_INTEGER due;
    due.QuadPart = -(LONGLONG)Ms * 10000;
    // KernelMode wait: the kernel stack, which may hold the response buffer, is not paged out.
    (void)KeWaitForSingleObject(Ev, Executive, KernelMode, FALSE, &due);
}
BOOLEAN OsGateInit(EPI_OS_EVENT* Gate) { KeInitializeEvent(Gate, SynchronizationEvent, TRUE); return TRUE; }
void OsGateEnter(EPI_OS_EVENT* Gate) { (void)KeWaitForSingleObject(Gate, Executive, KernelMode, FALSE, nullptr); }
#else
class OsLockHolder
{
public:
    explicit OsLockHolder(EPI_OS_LOCK* Lock) : m_Lock(Lock) { AcquireSRWLockExclusive(m_Lock); }
    ~OsLockHolder() { ReleaseSRWLockExclusive(m_Lock); }
    OsLockHolder(const OsLockHolder&) = delete;
    OsLockHolder& operator=(const OsLockHolder&) = delete;
private:
    EPI_OS_LOCK* m_Lock;
};
void OsLockInit(EPI_OS_LOCK* Lock) { InitializeSRWLock(Lock); }
BOOLEAN OsEventInit(EPI_OS_EVENT* Ev) { *Ev = CreateEventW(nullptr, TRUE, FALSE, nullptr); return *Ev != nullptr; }
void OsEventUninit(EPI_OS_EVENT* Ev) { if (*Ev) { CloseHandle(*Ev); *Ev = nullptr; } }
void OsEventClear(EPI_OS_EVENT* Ev) { ResetEvent(*Ev); }
void OsEventSet(EPI_OS_EVENT* Ev) { SetEvent(*Ev); }
void OsEventWait(EPI_OS_EVENT* Ev, UINT32 Ms) { (void)WaitForSingleObject(*Ev, Ms); }
BOOLEAN OsGateInit(EPI_OS_EVENT* Gate) { *Gate = CreateEventW(nullptr, FALSE, TRUE, nullptr); return *Gate != nullptr; }
void OsGateEnter(EPI_OS_EVENT* Gate) { (void)WaitForSingleObject(*Gate, INFINITE); }
#endif

// The wait is bounded, because every holder is: by its timeout, or at once when the channel is lost.
class OsGateHolder
{
public:
    explicit OsGateHolder(EPI_OS_EVENT* Gate) : m_Gate(Gate) { if (m_Gate) OsGateEnter(m_Gate); }
    ~OsGateHolder() { if (m_Gate) OsEventSet(m_Gate); }
    OsGateHolder(const OsGateHolder&) = delete;
    OsGateHolder& operator=(const OsGateHolder&) = delete;
private:
    EPI_OS_EVENT* m_Gate;
};

UINT32 Lsw(UINT64 v) { return (UINT32)(v & 0xFFFFFFFFu); }
UINT32 Msw(UINT64 v) { return (UINT32)(v >> 32); }

void FillHdr(EPI_APR_HDR* Hdr, UINT32 Size, UINT8 Svc, UINT16 SrcPort, UINT16 DstPort, UINT32 Opcode)
{
    Hdr->HdrField = EPI_APR_HDR_FIELD(EPI_APR_TYPE_SEQ_CMD);
    Hdr->PktSize = (UINT16)Size;
    Hdr->SrcSvc = Svc;                      // both ends use the ID of the addressed service
    Hdr->SrcDomain = EPI_APR_DOMAIN_APPS;
    Hdr->SrcPort = SrcPort;
    Hdr->DstSvc = Svc;
    Hdr->DstDomain = EPI_APR_DOMAIN_ADSP;
    Hdr->DstPort = DstPort;
    Hdr->Token = 0;
    Hdr->Opcode = Opcode;
}

// Check the capacity and return a zeroed packet of Size bytes.
template <class T> T* Begin(void* Buf, UINT32 Cap, UINT32 Size = sizeof(T))
{
    if (!Buf || Cap < Size) return nullptr;
    memset(Buf, 0, Size);
    return (T*)Buf;
}

UINT16 AsmPort(UINT8 Session, UINT8 Stream) { return (UINT16)(((UINT16)Session << 8) | Stream); }
BOOLEAN ValidSession(UINT8 Session) { return Session >= 1 && Session <= EPI_ASM_MAX_SESSION; }

BOOLEAN ValidFormat(const EPI_PCM_FORMAT* Fmt)
{
    return Fmt && Fmt->SampleRate && (Fmt->Channels == 1 || Fmt->Channels == 2) &&
           (Fmt->BitsPerSample == 16 || Fmt->BitsPerSample == 32);
}

void FillChannelMap(UINT8* Map, UINT16 Channels)
{
    Map[0] = (Channels == 1) ? EPI_PCM_CHANNEL_FC : EPI_PCM_CHANNEL_FL;
    if (Channels == 2) Map[1] = EPI_PCM_CHANNEL_FR;
}
} // namespace

// ---------------------------------------------------------------------------------------------------------------
// Parser
// ---------------------------------------------------------------------------------------------------------------
BOOLEAN EpiAprParse(const void* Data, size_t Size, EPI_APR_MSG* Msg)
{
    if (!Data || !Msg || Size < sizeof(EPI_APR_HDR)) return FALSE;
    const EPI_APR_HDR* h = (const EPI_APR_HDR*)Data;
    UINT32 hdrBytes = EPI_APR_FIELD_HDR_BYTES(h->HdrField);     // the peer may append header words
    if (EPI_APR_FIELD_VER(h->HdrField) > EPI_APR_VERSION + 1) return FALSE;
    if (hdrBytes < sizeof(EPI_APR_HDR) || h->PktSize < hdrBytes || h->PktSize > Size) return FALSE;
    if (h->SrcDomain != EPI_APR_DOMAIN_ADSP || h->DstDomain != EPI_APR_DOMAIN_APPS) return FALSE;
    if (h->SrcSvc >= EPI_APR_SVC_MAX || h->DstSvc >= EPI_APR_SVC_MAX) return FALSE;
    Msg->Hdr = h;
    Msg->Payload = (const UINT8*)Data + hdrBytes;
    Msg->PayloadSize = h->PktSize - hdrBytes;
    return TRUE;
}

// ---------------------------------------------------------------------------------------------------------------
// Builders
// ---------------------------------------------------------------------------------------------------------------
UINT32 EpiAprBuildSimple(void* Buf, UINT32 Cap, UINT8 Svc, UINT16 SrcPort, UINT16 DstPort, UINT32 Opcode)
{
    EPI_APR_HDR* p = Begin<EPI_APR_HDR>(Buf, Cap);
    if (!p) return 0;
    FillHdr(p, sizeof(*p), Svc, SrcPort, DstPort, Opcode);
    return sizeof(*p);
}

UINT32 EpiAfeI2sBitClock(const EPI_PCM_FORMAT* Fmt)
{
    return ValidFormat(Fmt) ? Fmt->SampleRate * 2u * Fmt->BitsPerSample : 0;    // I2S always has two slots
}

UINT32 EpiAfeBuildClockSet(void* Buf, UINT32 Cap, UINT32 ClkId, UINT32 FreqHz)
{
    auto* p = Begin<EPI_PKT_AFE_CLOCK_SET>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_AFE, 0, 0, EPI_AFE_SVC_CMD_SET_PARAM);
    p->Cmd.PayloadSize = sizeof(p->Param) + sizeof(p->Data);    // address and handle 0: in-band parameters
    p->Param.ModuleId = EPI_AFE_MODULE_CLOCK_SET;
    p->Param.ParamId = EPI_AFE_PARAM_ID_CLOCK_SET;
    p->Param.ParamSize = sizeof(p->Data);
    p->Data.MinorVersion = EPI_AFE_API_VERSION_CLOCK_SET;
    p->Data.ClkId = ClkId;
    p->Data.FreqHz = FreqHz;
    p->Data.Attri = EPI_AFE_CLK_ATTR_COUPLE_NO;
    p->Data.Root = EPI_AFE_CLK_ROOT_DEFAULT;
    p->Data.Enable = FreqHz ? 1 : 0;
    return sizeof(*p);
}

UINT32 EpiAfeBuildI2sConfig(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 SdLine, UINT16 WsSrc)
{
    if (!ValidFormat(Fmt) || SdLine < EPI_AFE_I2S_SD0 || SdLine > EPI_AFE_I2S_SD3 ||
        WsSrc > EPI_AFE_I2S_WS_SRC_INTERNAL) return 0;
    auto* p = Begin<EPI_PKT_AFE_I2S_CONFIG>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_AFE, 0, 0, EPI_AFE_PORT_CMD_SET_PARAM_V2);
    p->Cmd.PortId = PortId;
    p->Cmd.PayloadSize = sizeof(p->Param) + sizeof(p->Data);
    p->Param.ModuleId = EPI_AFE_MODULE_AUDIO_DEV_INTERFACE;
    p->Param.ParamId = EPI_AFE_PARAM_ID_I2S_CONFIG;
    p->Param.ParamSize = sizeof(p->Data);
    p->Data.MinorVersion = EPI_AFE_API_VERSION_I2S_CONFIG;
    p->Data.BitWidth = Fmt->BitsPerSample;
    p->Data.ChannelMode = SdLine;
    p->Data.MonoStereo = (Fmt->Channels == 2) ? EPI_AFE_I2S_STEREO : EPI_AFE_I2S_MONO;
    p->Data.WsSrc = WsSrc;
    p->Data.SampleRate = Fmt->SampleRate;
    p->Data.DataFormat = EPI_AFE_LINEAR_PCM_DATA;
    return sizeof(*p);
}

UINT32 EpiAfeBuildCodecDmaConfig(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 ActiveChannelsMask)
{
    if (!ValidFormat(Fmt) || ActiveChannelsMask > 0xFF) return 0;
    UINT16 bits = 0;
    for (UINT16 m = ActiveChannelsMask; m; m &= (UINT16)(m - 1)) bits++;
    if (bits != Fmt->Channels) return 0;
    auto* p = Begin<EPI_PKT_AFE_CODEC_DMA_CONFIG>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_AFE, 0, 0, EPI_AFE_PORT_CMD_SET_PARAM_V2);
    p->Cmd.PortId = PortId;
    p->Cmd.PayloadSize = sizeof(p->Param) + sizeof(p->Data);
    p->Param.ModuleId = EPI_AFE_MODULE_AUDIO_DEV_INTERFACE;
    p->Param.ParamId = EPI_AFE_PARAM_ID_CODEC_DMA_CONFIG;
    p->Param.ParamSize = sizeof(p->Data);
    p->Data.MinorVersion = EPI_AFE_API_VERSION_CODEC_DMA;
    p->Data.SampleRate = Fmt->SampleRate;
    p->Data.BitWidth = Fmt->BitsPerSample;
    p->Data.DataFormat = EPI_AFE_LINEAR_PCM_DATA;
    p->Data.Channels = Fmt->Channels;
    p->Data.ActiveChannelsMask = ActiveChannelsMask;
    return sizeof(*p);
}

UINT32 EpiAfeBuildHwVote(void* Buf, UINT32 Cap, UINT32 BlockId)
{
    if (BlockId != EPI_AFE_HW_BLOCK_MACRO && BlockId != EPI_AFE_HW_BLOCK_DCODEC) return 0;
    auto* p = Begin<EPI_PKT_AFE_HW_VOTE>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_AFE, 0, 0, EPI_AFE_CMD_LPASS_HW_VOTE);
    p->BlockId = BlockId;
    memcpy(p->Client, EPI_AFE_HW_VOTE_CLIENT, sizeof(p->Client));
    return sizeof(*p);
}

UINT32 EpiAfeBuildHwDevote(void* Buf, UINT32 Cap, UINT32 BlockId, UINT32 Handle)
{
    if ((BlockId != EPI_AFE_HW_BLOCK_MACRO && BlockId != EPI_AFE_HW_BLOCK_DCODEC) || !Handle) return 0;
    auto* p = Begin<EPI_PKT_AFE_HW_DEVOTE>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_AFE, 0, 0, EPI_AFE_CMD_LPASS_HW_DEVOTE);
    p->BlockId = BlockId;
    p->Handle = Handle;
    return sizeof(*p);
}

UINT32 EpiAfeBuildPortCmd(void* Buf, UINT32 Cap, UINT16 PortId, UINT32 Opcode)
{
    if (Opcode != EPI_AFE_PORT_CMD_DEVICE_START && Opcode != EPI_AFE_PORT_CMD_DEVICE_STOP) return 0;
    auto* p = Begin<EPI_PKT_AFE_PORT>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_AFE, 0, 0, Opcode);
    p->PortId = PortId;
    return sizeof(*p);
}

UINT32 EpiAdmBuildOpen(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId, UINT16 Path)
{
    if (!ValidFormat(Fmt) || (Path != EPI_ADM_PATH_PLAYBACK && Path != EPI_ADM_PATH_LIVE_REC)) return 0;
    auto* p = Begin<EPI_PKT_ADM_OPEN_V5>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ADM, PortId, PortId, EPI_ADM_CMD_DEVICE_OPEN_V5);
    p->Mode = Path;
    p->Endpoint1 = PortId;
    p->Endpoint2 = EPI_ADM_ENDPOINT_IGNORE;
    p->TopologyId = TopologyId;
    p->Channels = Fmt->Channels;
    p->BitWidth = Fmt->BitsPerSample;
    p->SampleRate = Fmt->SampleRate;
    FillChannelMap(p->ChannelMap, Fmt->Channels);
    return sizeof(*p);
}

UINT32 EpiAdmBuildOpenV8(void* Buf, UINT32 Cap, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId, UINT16 Path)
{
    if (!ValidFormat(Fmt) || (Path != EPI_ADM_PATH_PLAYBACK && Path != EPI_ADM_PATH_LIVE_REC)) return 0;
    UINT32 size = (UINT32)offsetof(EPI_PKT_ADM_OPEN_V8, ChannelMap) + ((Fmt->Channels + 3u) & ~3u);
    auto* p = Begin<EPI_PKT_ADM_OPEN_V8>(Buf, Cap, size);
    if (!p) return 0;
    FillHdr(&p->Hdr, size, EPI_APR_SVC_ADM, PortId, PortId, EPI_ADM_CMD_DEVICE_OPEN_V8);
    p->Mode = Path;
    p->TopologyId = TopologyId;
    p->Endpoint1 = PortId;
    p->Endpoint2 = EPI_ADM_ENDPOINT_IGNORE;
    p->Endpoint3 = EPI_ADM_ENDPOINT_IGNORE;
    p->Channels = Fmt->Channels;
    p->BitWidth = Fmt->BitsPerSample;
    p->SampleRate = Fmt->SampleRate;
    FillChannelMap(p->ChannelMap, Fmt->Channels);
    return size;
}

UINT32 EpiAdmBuildMatrixMap(void* Buf, UINT32 Cap, UINT16 SessionId, const UINT16* CoppIds, UINT16 NumCopps, UINT32 MatrixId)
{
    if (!CoppIds || NumCopps == 0 || NumCopps > EPI_ADM_MAX_COPPS || MatrixId > EPI_ADM_MATRIX_ID_AUDIO_TX) return 0;
    // The COPP list is 16-bit entries padded to a 32-bit boundary.
    UINT32 size = (UINT32)offsetof(EPI_PKT_ADM_MATRIX_MAP_V5, CoppIds) + ((NumCopps + 1u) & ~1u) * 2u;
    auto* p = Begin<EPI_PKT_ADM_MATRIX_MAP_V5>(Buf, Cap, size);
    if (!p) return 0;
    FillHdr(&p->Hdr, size, EPI_APR_SVC_ADM, 0, 0, EPI_ADM_CMD_MATRIX_MAP_ROUTINGS_V5);
    p->MatrixId = MatrixId;
    p->NumSessions = 1;
    p->SessionId = SessionId;
    p->NumCopps = NumCopps;
    memcpy(p->CoppIds, CoppIds, NumCopps * sizeof(UINT16));
    return size;
}

UINT32 EpiAdmBuildClose(void* Buf, UINT32 Cap, UINT16 PortId, UINT16 CoppId)
{
    return EpiAprBuildSimple(Buf, Cap, EPI_APR_SVC_ADM, PortId, CoppId, EPI_ADM_CMD_DEVICE_CLOSE_V5);
}

UINT32 EpiAsmBuildMapRegions(void* Buf, UINT32 Cap, const EPI_ASM_MAP_REGION* Regions, UINT16 NumRegions)
{
    if (!Regions || NumRegions == 0 || NumRegions > EPI_ASM_MAX_REGIONS) return 0;
    for (UINT16 i = 0; i < NumRegions; i++)
        if (!Regions[i].SizeBytes || (Regions[i].SizeBytes & 0xFFF) || (Regions[i].AddrLsw & 0xFFF)) return 0;
    UINT32 size = (UINT32)(offsetof(EPI_PKT_ASM_MAP_REGIONS, Regions) + NumRegions * sizeof(EPI_ASM_MAP_REGION));
    auto* p = Begin<EPI_PKT_ASM_MAP_REGIONS>(Buf, Cap, size);
    if (!p) return 0;
    FillHdr(&p->Hdr, size, EPI_APR_SVC_ASM, 0, 0, EPI_ASM_CMD_SHARED_MEM_MAP_REGIONS);
    p->MemPoolId = EPI_ASM_MEM_POOL_SHMEM8_4K;
    p->NumRegions = NumRegions;
    memcpy(p->Regions, Regions, NumRegions * sizeof(EPI_ASM_MAP_REGION));
    return size;
}

UINT32 EpiAsmBuildUnmapRegions(void* Buf, UINT32 Cap, UINT32 MemMapHandle)
{
    auto* p = Begin<EPI_PKT_ASM_UNMAP_REGIONS>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, 0, 0, EPI_ASM_CMD_SHARED_MEM_UNMAP_REGIONS);
    p->MemMapHandle = MemMapHandle;
    return sizeof(*p);
}

UINT32 EpiAsmBuildOpenWrite(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample, BOOLEAN UseV5)
{
    if (!ValidSession(Session) || (BitsPerSample != 16 && BitsPerSample != 32)) return 0;
    auto* p = Begin<EPI_PKT_ASM_OPEN_WRITE_V3>(Buf, Cap);
    if (!p) return 0;
    UINT16 port = AsmPort(Session, Stream);
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_STREAM_CMD_OPEN_WRITE_V3);
    p->SinkEndpoint = EPI_ASM_END_POINT_DEVICE_MATRIX;
    p->BitsPerSample = BitsPerSample;
    p->PostProcTopology = EPI_ASM_TOPOLOGY_NULL_POPP;
    p->DecFmtId = UseV5 ? EPI_ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V5 : EPI_ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V4;
    return sizeof(*p);
}

UINT32 EpiAsmBuildPcmFormat(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt, BOOLEAN UseV5)
{
    if (!ValidSession(Session) || !ValidFormat(Fmt)) return 0;
    UINT16 port = AsmPort(Session, Stream);
    // Endianness 0 (little endian) and Mode 0 (default Q format for the bit width) come from the zeroed packet.
    if (UseV5)
    {
        auto* p = Begin<EPI_PKT_ASM_PCM_FMT_V5>(Buf, Cap);
        if (!p) return 0;
        FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2);
        p->FmtBlkSize = sizeof(*p) - (UINT32)offsetof(EPI_PKT_ASM_PCM_FMT_V5, Channels);
        p->Channels = Fmt->Channels;
        p->BitsPerSample = Fmt->BitsPerSample;
        p->SampleRate = Fmt->SampleRate;
        p->IsSigned = 1;
        p->SampleWordSize = Fmt->BitsPerSample;
        FillChannelMap(p->ChannelMap, Fmt->Channels);
        return sizeof(*p);
    }
    auto* p = Begin<EPI_PKT_ASM_PCM_FMT_V4>(Buf, Cap);
    if (!p) return 0;
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2);
    p->FmtBlkSize = sizeof(*p) - (UINT32)offsetof(EPI_PKT_ASM_PCM_FMT_V4, Channels);
    p->Channels = Fmt->Channels;
    p->BitsPerSample = Fmt->BitsPerSample;
    p->SampleRate = Fmt->SampleRate;
    p->IsSigned = 1;
    p->SampleWordSize = Fmt->BitsPerSample;
    FillChannelMap(p->ChannelMap, Fmt->Channels);
    return sizeof(*p);
}

UINT32 EpiAsmBuildRun(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream)
{
    if (!ValidSession(Session)) return 0;
    auto* p = Begin<EPI_PKT_ASM_RUN_V2>(Buf, Cap);
    if (!p) return 0;
    UINT16 port = AsmPort(Session, Stream);
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_SESSION_CMD_RUN_V2);  // flags/time 0: run now
    return sizeof(*p);
}

UINT32 EpiAsmBuildWrite(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                        UINT32 SizeBytes, UINT32 SeqId)
{
    if (!ValidSession(Session) || !SizeBytes || (SeqId & EPI_APR_TOKEN_SYNC)) return 0;
    auto* p = Begin<EPI_PKT_ASM_WRITE_V2>(Buf, Cap);
    if (!p) return 0;
    UINT16 port = AsmPort(Session, Stream);
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_DATA_CMD_WRITE_V2);
    p->Hdr.Token = SeqId;
    p->AddrLsw = Lsw(DspAddr);
    p->AddrMsw = Msw(DspAddr);
    p->MemMapHandle = MemMapHandle;
    p->SizeBytes = SizeBytes;
    p->SeqId = SeqId;
    return sizeof(*p);                      // timestamp and flags 0: no timestamp
}

UINT32 EpiAsmBuildOpenRead(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample)
{
    if (!ValidSession(Session) || (BitsPerSample != 16 && BitsPerSample != 32)) return 0;
    auto* p = Begin<EPI_PKT_ASM_OPEN_READ_V3>(Buf, Cap);
    if (!p) return 0;
    UINT16 port = AsmPort(Session, Stream);
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_STREAM_CMD_OPEN_READ_V3);
    p->SrcEndpoint = EPI_ASM_END_POINT_DEVICE_MATRIX;
    p->PreProcTopology = EPI_ASM_TOPOLOGY_NULL_POPP;
    p->EncFmtId = EPI_ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V5;
    p->BitsPerSample = BitsPerSample;
    return sizeof(*p);
}

UINT32 EpiAsmBuildPcmEncoder(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt)
{
    if (!ValidSession(Session) || !ValidFormat(Fmt)) return 0;
    auto* p = Begin<EPI_PKT_ASM_ENC_PCM_V5>(Buf, Cap);
    if (!p) return 0;
    UINT16 port = AsmPort(Session, Stream);
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_STREAM_CMD_SET_ENCDEC_PARAM);
    p->ParamId = EPI_ASM_PARAM_ID_ENC_CFG_BLK_V2;
    p->ParamSize = sizeof(*p) - (UINT32)offsetof(EPI_PKT_ASM_ENC_PCM_V5, FramesPerBuf);
    p->EncCfgBlkSize = sizeof(*p) - (UINT32)offsetof(EPI_PKT_ASM_ENC_PCM_V5, Channels);
    p->Channels = Fmt->Channels;
    p->BitsPerSample = Fmt->BitsPerSample;
    p->SampleRate = Fmt->SampleRate;
    p->IsSigned = 1;
    p->SampleWordSize = Fmt->BitsPerSample;
    FillChannelMap(p->ChannelMap, Fmt->Channels);
    return sizeof(*p);                      // endianness and mode 0, as for playback
}

UINT32 EpiAsmBuildRead(void* Buf, UINT32 Cap, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                       UINT32 SizeBytes, UINT32 SeqId)
{
    if (!ValidSession(Session) || !SizeBytes || (SizeBytes & 31) || (DspAddr & 31) || (SeqId & EPI_APR_TOKEN_SYNC)) return 0;
    auto* p = Begin<EPI_PKT_ASM_READ_V2>(Buf, Cap);
    if (!p) return 0;
    UINT16 port = AsmPort(Session, Stream);
    FillHdr(&p->Hdr, sizeof(*p), EPI_APR_SVC_ASM, port, port, EPI_ASM_DATA_CMD_READ_V2);
    p->Hdr.Token = SeqId;
    p->AddrLsw = Lsw(DspAddr);
    p->AddrMsw = Msw(DspAddr);
    p->MemMapHandle = MemMapHandle;
    p->SizeBytes = SizeBytes;
    p->SeqId = SeqId;
    return sizeof(*p);
}

// ---------------------------------------------------------------------------------------------------------------
// Transaction engine
// ---------------------------------------------------------------------------------------------------------------
BOOLEAN EpiQ6Apr::Init(EPI_APR_SEND Send, void* SendCtx)
{
    if (!Send) return FALSE;
    m_Send = Send;
    m_SendCtx = SendCtx;
    m_WriteDone = nullptr;
    m_WriteDoneCtx = nullptr;
    m_ReadDone = nullptr;
    m_ReadDoneCtx = nullptr;
    m_Online = FALSE;
    m_Serialized = FALSE;
    m_Seq = 0;
    memset(&Stats, 0, sizeof(Stats));
    memset(m_Txn, 0, sizeof(m_Txn));
    OsLockInit(&m_Lock);
    if (!OsGateInit(&m_Gate)) return FALSE;
    for (UINT32 i = 0; i < EPI_APR_MAX_TRANSACTIONS; i++)
    {
        if (OsEventInit(&m_Txn[i].Event)) continue;
        while (i--) OsEventUninit(&m_Txn[i].Event);
        OsEventUninit(&m_Gate);
        return FALSE;
    }
    return TRUE;
}

void EpiQ6Apr::Uninit()
{
    SetOnline(FALSE);
    for (auto& t : m_Txn) OsEventUninit(&t.Event);
    OsEventUninit(&m_Gate);
}

void EpiQ6Apr::SetWriteDone(EPI_ASM_WRITE_DONE Cb, void* Ctx)
{
    OsLockHolder lock(&m_Lock);
    m_WriteDone = Cb;
    m_WriteDoneCtx = Ctx;
}

void EpiQ6Apr::SetReadDone(EPI_ASM_READ_DONE Cb, void* Ctx)
{
    OsLockHolder lock(&m_Lock);
    m_ReadDone = Cb;
    m_ReadDoneCtx = Ctx;
}

// Lock held. The event is set under the lock, so the waiter cannot recycle the slot while it is still in use here.
void EpiQ6Apr::Complete(EPI_APR_TXN* Txn, EPI_APR_STATUS Status)
{
    Txn->Status = Status;
    Txn->Done = TRUE;
    OsEventSet(&Txn->Event);
}

void EpiQ6Apr::SetOnline(BOOLEAN Online)
{
    OsLockHolder lock(&m_Lock);
    m_Online = Online;
    if (Online) return;
    for (auto& t : m_Txn)
        if (t.InUse && !t.Done) Complete(&t, EPI_APR_DISCONNECTED);
}

void EpiQ6Apr::OnReceive(const void* Data, size_t Size)
{
    EPI_ASM_WRITE_DONE cb = nullptr;
    EPI_ASM_READ_DONE readCb = nullptr;
    EPI_ASM_EVENT_READ_DONE_V2 read = {};
    BOOLEAN isRead = FALSE;
    void* cbCtx = nullptr;
    UINT64 dspAddr = 0;
    UINT32 status = 0;
    EPI_APR_MSG msg = {};
    BOOLEAN valid = EpiAprParse(Data, Size, &msg);
    {
        OsLockHolder lock(&m_Lock);
        Stats.RxPackets++;
        if (!valid) { Stats.RxMalformed++; return; }

        const EPI_APR_HDR* h = msg.Hdr;
        const EPI_APR_BASIC_RESULT* basic = nullptr;
        if (h->Opcode == EPI_APR_BASIC_RSP_RESULT)
        {
            if (msg.PayloadSize < sizeof(*basic)) { Stats.RxMalformed++; return; }
            basic = (const EPI_APR_BASIC_RESULT*)msg.Payload;
        }

        if (h->Token & EPI_APR_TOKEN_SYNC)
        {
            EPI_APR_TXN* t = &m_Txn[h->Token % EPI_APR_MAX_TRANSACTIONS];
            if (!t->InUse || t->Done || t->Token != h->Token || t->Svc != h->SrcSvc) { Stats.RxUnmatched++; return; }
            if (basic)
            {
                if (basic->Opcode != t->CmdOpcode) { Stats.RxUnmatched++; return; }
                t->DspStatus = basic->Status;
                t->RspSrcPort = h->SrcPort;
                if (basic->Status) Complete(t, EPI_APR_DSP_ERROR);
                else if (!t->RspOpcode) Complete(t, EPI_APR_OK);
            }
            else if (t->RspOpcode && h->Opcode == t->RspOpcode)
            {
                t->RspSrcPort = h->SrcPort;
                t->RspSize = msg.PayloadSize;
                UINT32 n = msg.PayloadSize < t->RspCap ? msg.PayloadSize : t->RspCap;
                if (n) memcpy(t->Rsp, msg.Payload, n);
                Complete(t, EPI_APR_OK);
            }
            else if (h->Opcode != EPI_APR_RSP_ACCEPTED) Stats.RxUnmatched++;
            return;
        }

        if (h->SrcSvc == EPI_APR_SVC_ASM && h->Opcode == EPI_ASM_DATA_EVENT_WRITE_DONE_V2)
        {
            if (msg.PayloadSize < sizeof(EPI_ASM_EVENT_WRITE_DONE_V2)) { Stats.RxMalformed++; return; }
            const auto* done = (const EPI_ASM_EVENT_WRITE_DONE_V2*)msg.Payload;
            dspAddr = ((UINT64)done->AddrMsw << 32) | done->AddrLsw;
            status = done->Status;
        }
        else if (h->SrcSvc == EPI_APR_SVC_ASM && basic && basic->Opcode == EPI_ASM_DATA_CMD_WRITE_V2)
        {
            if (!basic->Status) return;     // only an acknowledgement; WRITE_DONE returns the buffer
            status = basic->Status;
        }
        else if (h->SrcSvc == EPI_APR_SVC_ASM && h->Opcode == EPI_ASM_DATA_EVENT_READ_DONE_V2)
        {
            if (msg.PayloadSize != sizeof(read)) { Stats.RxMalformed++; return; }
            memcpy(&read, msg.Payload, sizeof(read));
            isRead = TRUE;
        }
        else if (h->SrcSvc == EPI_APR_SVC_ASM && basic && basic->Opcode == EPI_ASM_DATA_CMD_READ_V2)
        {
            if (!basic->Status) return;     // only an acknowledgement
            read.Status = basic->Status;
            isRead = TRUE;
        }
        else { Stats.RxUnmatched++; return; }
        if (isRead) readCb = m_ReadDone;
        else cb = m_WriteDone;
        cbCtx = isRead ? m_ReadDoneCtx : m_WriteDoneCtx;
    }
    if (readCb) readCb(cbCtx, (UINT8)(msg.Hdr->DstPort >> 8), msg.Hdr->Token, &read);
    if (cb) cb(cbCtx, (UINT8)(msg.Hdr->DstPort >> 8), msg.Hdr->Token, dspAddr, status);
}

EPI_APR_STATUS EpiQ6Apr::Transact(void* Pkt, UINT32 Size, UINT32 RspOpcode, void* Rsp, UINT32 RspCap,
                                  EPI_APR_RESULT* Result, UINT32 TimeoutMs)
{
    EPI_APR_HDR* h = (EPI_APR_HDR*)Pkt;
    if (Result) memset(Result, 0, sizeof(*Result));
    if (!h || Size < sizeof(*h) || h->PktSize != Size || (RspCap && !Rsp)) return EPI_APR_INVALID_PARAM;

    OsGateHolder gate(m_Serialized ? &m_Gate : nullptr);
    EPI_APR_TXN* t = nullptr;
    {
        OsLockHolder lock(&m_Lock);
        if (!m_Online) return EPI_APR_NOT_READY;
        UINT32 i = 0;
        while (i < EPI_APR_MAX_TRANSACTIONS && m_Txn[i].InUse) i++;
        if (i == EPI_APR_MAX_TRANSACTIONS) return EPI_APR_BUSY;
        t = &m_Txn[i];
        // A new token for every use of a slot: a late answer to a timed-out command cannot complete the next one.
        t->Token = EPI_APR_TOKEN_SYNC | (((++m_Seq * EPI_APR_MAX_TRANSACTIONS) + i) & ~EPI_APR_TOKEN_SYNC);
        t->Svc = h->DstSvc;
        t->CmdOpcode = h->Opcode;
        t->RspOpcode = RspOpcode;
        t->Rsp = Rsp;
        t->RspCap = RspCap;
        t->RspSize = 0;
        t->DspStatus = 0;
        t->RspSrcPort = 0;
        t->Status = EPI_APR_TIMEOUT;
        t->Done = FALSE;
        t->InUse = TRUE;
        OsEventClear(&t->Event);
        h->Token = t->Token;
    }

    BOOLEAN sent = m_Send(m_SendCtx, Pkt, Size);
    if (sent) OsEventWait(&t->Event, TimeoutMs);

    OsLockHolder lock(&m_Lock);
    EPI_APR_STATUS status = t->Status;      // may have completed after the wait timed out
    if (!t->Done)
    {
        if (!sent) status = EPI_APR_SEND_FAILED;
        else Stats.Timeouts++;
    }
    if (Result) { Result->RspSize = t->RspSize; Result->DspStatus = t->DspStatus; Result->SrcPort = t->RspSrcPort; }
    t->Rsp = nullptr;
    t->InUse = FALSE;
    return status;
}

EPI_APR_STATUS EpiQ6Apr::Post(const void* Pkt, UINT32 Size)
{
    const EPI_APR_HDR* h = (const EPI_APR_HDR*)Pkt;
    if (!h || Size < sizeof(*h) || h->PktSize != Size || (h->Token & EPI_APR_TOKEN_SYNC)) return EPI_APR_INVALID_PARAM;
    {
        OsLockHolder lock(&m_Lock);
        if (!m_Online) return EPI_APR_NOT_READY;
    }
    return m_Send(m_SendCtx, Pkt, Size) ? EPI_APR_OK : EPI_APR_SEND_FAILED;
}

// ---------------------------------------------------------------------------------------------------------------
// Service calls
// ---------------------------------------------------------------------------------------------------------------
namespace
{
// Size 0 means that a builder rejected its arguments. For commands answered by a basic result.
EPI_APR_STATUS Command(EpiQ6Apr* Apr, void* Pkt, UINT32 Size)
{
    if (!Apr || !Size) return EPI_APR_INVALID_PARAM;
    return Apr->Transact(Pkt, Size, 0, nullptr, 0, nullptr);
}
} // namespace

BOOLEAN EpiCoreParseFwkVersion(const void* Payload, UINT32 Size, EPI_Q6CORE_VERSION* Out)
{
    if (!Payload || !Out || Size < sizeof(EPI_AVCS_RSP_GET_FWK_VERSION)) return FALSE;
    const auto* r = (const EPI_AVCS_RSP_GET_FWK_VERSION*)Payload;
    if (r->NumServices > EPI_Q6CORE_MAX_SERVICES ||
        Size - sizeof(*r) < r->NumServices * sizeof(EPI_AVCS_SVC_API_INFO)) return FALSE;
    memset(Out, 0, sizeof(*Out));
    Out->Major = r->Major;
    Out->Minor = r->Minor;
    Out->Branch = r->Branch;
    Out->SubBranch = r->SubBranch;
    Out->NumServices = r->NumServices;
    memcpy(Out->Services, r + 1, r->NumServices * sizeof(EPI_AVCS_SVC_API_INFO));
    return TRUE;
}

BOOLEAN EpiCoreParseVersions(const void* Payload, UINT32 Size, EPI_Q6CORE_VERSION* Out)
{
    if (!Payload || !Out || Size < sizeof(EPI_AVCS_RSP_GET_VERSIONS)) return FALSE;
    const auto* r = (const EPI_AVCS_RSP_GET_VERSIONS*)Payload;
    if (r->NumServices > EPI_Q6CORE_MAX_SERVICES ||
        Size - sizeof(*r) < r->NumServices * sizeof(EPI_AVCS_SVC_INFO)) return FALSE;
    const auto* s = (const EPI_AVCS_SVC_INFO*)(r + 1);
    memset(Out, 0, sizeof(*Out));
    Out->BuildId = r->BuildId;
    Out->NumServices = r->NumServices;
    for (UINT32 i = 0; i < r->NumServices; i++)
    {
        Out->Services[i].ServiceId = s[i].ServiceId;
        Out->Services[i].ApiVersion = s[i].Version;
    }
    return TRUE;
}

UINT32 EpiCoreServiceVersion(const EPI_Q6CORE_VERSION* Ver, UINT32 ServiceId)
{
    if (!Ver) return 0;
    for (UINT32 i = 0; i < Ver->NumServices && i < EPI_Q6CORE_MAX_SERVICES; i++)
        if (Ver->Services[i].ServiceId == ServiceId) return Ver->Services[i].ApiVersion;
    return 0;
}

EPI_APR_STATUS EpiCoreQueryVersion(EpiQ6Apr* Apr, EPI_Q6CORE_VERSION* Out)
{
    if (!Apr || !Out) return EPI_APR_INVALID_PARAM;
    UINT8 pkt[sizeof(EPI_APR_HDR)];
    UINT8 rsp[sizeof(EPI_AVCS_RSP_GET_FWK_VERSION) + EPI_Q6CORE_MAX_SERVICES * sizeof(EPI_AVCS_SVC_API_INFO)];
    EPI_APR_RESULT res;

    UINT32 n = EpiAprBuildSimple(pkt, sizeof(pkt), EPI_APR_SVC_ADSP_CORE, 0, 0, EPI_AVCS_CMD_GET_FWK_VERSION);
    EPI_APR_STATUS st = Apr->Transact(pkt, n, EPI_AVCS_CMDRSP_GET_FWK_VERSION, rsp, sizeof(rsp), &res);
    if (st == EPI_APR_OK && res.RspSize <= sizeof(rsp) && EpiCoreParseFwkVersion(rsp, res.RspSize, Out)) return EPI_APR_OK;
    if (st != EPI_APR_OK && st != EPI_APR_DSP_ERROR && st != EPI_APR_TIMEOUT) return st;    // transport problem

    n = EpiAprBuildSimple(pkt, sizeof(pkt), EPI_APR_SVC_ADSP_CORE, 0, 0, EPI_AVCS_GET_VERSIONS);
    st = Apr->Transact(pkt, n, EPI_AVCS_GET_VERSIONS_RSP, rsp, sizeof(rsp), &res);
    if (st != EPI_APR_OK) return st;
    return (res.RspSize <= sizeof(rsp) && EpiCoreParseVersions(rsp, res.RspSize, Out)) ? EPI_APR_OK : EPI_APR_BAD_RESPONSE;
}

EPI_APR_STATUS EpiAfeSetClock(EpiQ6Apr* Apr, UINT32 ClkId, UINT32 FreqHz)
{
    EPI_PKT_AFE_CLOCK_SET p;
    return Command(Apr, &p, EpiAfeBuildClockSet(&p, sizeof(p), ClkId, FreqHz));
}

EPI_APR_STATUS EpiAfeConfigI2s(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 SdLine, UINT16 WsSrc)
{
    EPI_PKT_AFE_I2S_CONFIG p;
    return Command(Apr, &p, EpiAfeBuildI2sConfig(&p, sizeof(p), PortId, Fmt, SdLine, WsSrc));
}

EPI_APR_STATUS EpiAfeConfigSpacewarSpeaker(EpiQ6Apr* Apr)
{
    const auto& soc = epi::audio::kActiveAudioSocProfile;
    const EPI_PCM_FORMAT fmt = { soc.spkSampleRate, soc.spkChannels, soc.spkBitsPerSample };
    EPI_APR_STATUS st = EpiAfeSetClock(Apr, soc.spkMi2sClkId, soc.spkMi2sBclkHz);
    if (st != EPI_APR_OK) return st;
    st = EpiAfeConfigI2s(Apr, soc.spkMi2sPortId, &fmt, soc.spkMi2sSdLine, soc.spkMi2sWsSrc);
    if (st != EPI_APR_OK) (void)EpiAfeSetClock(Apr, soc.spkMi2sClkId, 0);
    return st;
}

EPI_APR_STATUS EpiAfePortStart(EpiQ6Apr* Apr, UINT16 PortId)
{
    EPI_PKT_AFE_PORT p;
    return Command(Apr, &p, EpiAfeBuildPortCmd(&p, sizeof(p), PortId, EPI_AFE_PORT_CMD_DEVICE_START));
}

EPI_APR_STATUS EpiAfePortStop(EpiQ6Apr* Apr, UINT16 PortId)
{
    EPI_PKT_AFE_PORT p;
    return Command(Apr, &p, EpiAfeBuildPortCmd(&p, sizeof(p), PortId, EPI_AFE_PORT_CMD_DEVICE_STOP));
}

EPI_APR_STATUS EpiAfeVoteHw(EpiQ6Apr* Apr, UINT32 BlockId, UINT32* Handle)
{
    EPI_PKT_AFE_HW_VOTE p;
    UINT32 handle = 0;
    EPI_APR_RESULT res;
    const UINT32 n = EpiAfeBuildHwVote(&p, sizeof(p), BlockId);
    if (!Apr || !Handle || !n) return EPI_APR_INVALID_PARAM;
    *Handle = 0;
    const EPI_APR_STATUS st = Apr->Transact(&p, n, EPI_AFE_CMDRSP_LPASS_HW_VOTE, &handle, sizeof(handle), &res);
    if (st != EPI_APR_OK) return st;
    if (res.RspSize < sizeof(handle) || !handle) return EPI_APR_BAD_RESPONSE;       // 0 means: no vote
    *Handle = handle;
    return EPI_APR_OK;
}

EPI_APR_STATUS EpiAfeDevoteHw(EpiQ6Apr* Apr, UINT32 BlockId, UINT32 Handle)
{
    EPI_PKT_AFE_HW_DEVOTE p;
    return Command(Apr, &p, EpiAfeBuildHwDevote(&p, sizeof(p), BlockId, Handle));
}

EPI_APR_STATUS EpiAfeConfigCodecDma(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT16 ActiveChannelsMask)
{
    EPI_PKT_AFE_CODEC_DMA_CONFIG p;
    return Command(Apr, &p, EpiAfeBuildCodecDmaConfig(&p, sizeof(p), PortId, Fmt, ActiveChannelsMask));
}

// V5 and V8 have the same response payload.
static EPI_APR_STATUS AdmOpen(EpiQ6Apr* Apr, void* Pkt, UINT32 Size, UINT32 RspOpcode, UINT16* CoppId)
{
    EPI_ADM_RSP_OPEN_V5 rsp;
    EPI_APR_RESULT res;
    if (!Apr || !CoppId || !Size) return EPI_APR_INVALID_PARAM;
    EPI_APR_STATUS st = Apr->Transact(Pkt, Size, RspOpcode, &rsp, sizeof(rsp), &res);
    if (st != EPI_APR_OK) return st;
    if (res.RspSize < sizeof(rsp)) return EPI_APR_BAD_RESPONSE;
    if (rsp.Status || rsp.CoppId == EPI_ADM_INVALID_COPP_ID) return EPI_APR_DSP_ERROR;
    *CoppId = rsp.CoppId;
    return EPI_APR_OK;
}

EPI_APR_STATUS EpiAdmOpen(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId, UINT16* CoppId, UINT16 Path)
{
    EPI_PKT_ADM_OPEN_V5 p;
    return AdmOpen(Apr, &p, EpiAdmBuildOpen(&p, sizeof(p), PortId, Fmt, TopologyId, Path), EPI_ADM_CMDRSP_DEVICE_OPEN_V5, CoppId);
}

EPI_APR_STATUS EpiAdmOpenV8(EpiQ6Apr* Apr, UINT16 PortId, const EPI_PCM_FORMAT* Fmt, UINT32 TopologyId, UINT16* CoppId, UINT16 Path)
{
    EPI_PKT_ADM_OPEN_V8 p;
    return AdmOpen(Apr, &p, EpiAdmBuildOpenV8(&p, sizeof(p), PortId, Fmt, TopologyId, Path), EPI_ADM_CMDRSP_DEVICE_OPEN_V8, CoppId);
}

EPI_APR_STATUS EpiAdmMatrixMap(EpiQ6Apr* Apr, UINT16 SessionId, const UINT16* CoppIds, UINT16 NumCopps, UINT32 MatrixId)
{
    EPI_PKT_ADM_MATRIX_MAP_V5 p;
    return Command(Apr, &p, EpiAdmBuildMatrixMap(&p, sizeof(p), SessionId, CoppIds, NumCopps, MatrixId));
}

EPI_APR_STATUS EpiAdmClose(EpiQ6Apr* Apr, UINT16 PortId, UINT16 CoppId)
{
    EPI_APR_HDR p;
    return Command(Apr, &p, EpiAdmBuildClose(&p, sizeof(p), PortId, CoppId));
}

EPI_APR_STATUS EpiAsmMapRegions(EpiQ6Apr* Apr, const EPI_ASM_MAP_REGION* Regions, UINT16 NumRegions, UINT32* MemMapHandle)
{
    EPI_PKT_ASM_MAP_REGIONS p;
    UINT32 handle = 0;
    EPI_APR_RESULT res;
    UINT32 n = EpiAsmBuildMapRegions(&p, sizeof(p), Regions, NumRegions);
    if (!Apr || !MemMapHandle || !n) return EPI_APR_INVALID_PARAM;
    EPI_APR_STATUS st = Apr->Transact(&p, n, EPI_ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, &handle, sizeof(handle), &res);
    if (st != EPI_APR_OK) return st;
    if (res.RspSize < sizeof(handle) || !handle) return EPI_APR_BAD_RESPONSE;
    *MemMapHandle = handle;
    return EPI_APR_OK;
}

EPI_APR_STATUS EpiAsmUnmapRegions(EpiQ6Apr* Apr, UINT32 MemMapHandle)
{
    EPI_PKT_ASM_UNMAP_REGIONS p;
    return Command(Apr, &p, EpiAsmBuildUnmapRegions(&p, sizeof(p), MemMapHandle));
}

EPI_APR_STATUS EpiAsmOpenWrite(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample, BOOLEAN UseV5)
{
    EPI_PKT_ASM_OPEN_WRITE_V3 p;
    return Command(Apr, &p, EpiAsmBuildOpenWrite(&p, sizeof(p), Session, Stream, BitsPerSample, UseV5));
}

EPI_APR_STATUS EpiAsmSetPcmFormat(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt, BOOLEAN UseV5)
{
    EPI_PKT_ASM_PCM_FMT_V5 p;               // the larger of the two
    return Command(Apr, &p, EpiAsmBuildPcmFormat(&p, sizeof(p), Session, Stream, Fmt, UseV5));
}

EPI_APR_STATUS EpiAsmRun(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream)
{
    EPI_PKT_ASM_RUN_V2 p;
    return Command(Apr, &p, EpiAsmBuildRun(&p, sizeof(p), Session, Stream));
}

EPI_APR_STATUS EpiAsmWrite(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                           UINT32 SizeBytes, UINT32 SeqId)
{
    EPI_PKT_ASM_WRITE_V2 p;
    UINT32 n = EpiAsmBuildWrite(&p, sizeof(p), Session, Stream, MemMapHandle, DspAddr, SizeBytes, SeqId);
    if (!Apr || !n) return EPI_APR_INVALID_PARAM;
    return Apr->Post(&p, n);
}

EPI_APR_STATUS EpiAsmOpenRead(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT16 BitsPerSample)
{
    EPI_PKT_ASM_OPEN_READ_V3 p;
    return Command(Apr, &p, EpiAsmBuildOpenRead(&p, sizeof(p), Session, Stream, BitsPerSample));
}

EPI_APR_STATUS EpiAsmSetPcmEncoder(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, const EPI_PCM_FORMAT* Fmt)
{
    EPI_PKT_ASM_ENC_PCM_V5 p;
    return Command(Apr, &p, EpiAsmBuildPcmEncoder(&p, sizeof(p), Session, Stream, Fmt));
}

EPI_APR_STATUS EpiAsmRead(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream, UINT32 MemMapHandle, UINT64 DspAddr,
                          UINT32 SizeBytes, UINT32 SeqId)
{
    EPI_PKT_ASM_READ_V2 p;
    UINT32 n = EpiAsmBuildRead(&p, sizeof(p), Session, Stream, MemMapHandle, DspAddr, SizeBytes, SeqId);
    if (!Apr || !n) return EPI_APR_INVALID_PARAM;
    return Apr->Post(&p, n);
}

EPI_APR_STATUS EpiAsmClose(EpiQ6Apr* Apr, UINT8 Session, UINT8 Stream)
{
    if (!ValidSession(Session)) return EPI_APR_INVALID_PARAM;
    EPI_APR_HDR p;
    UINT16 port = AsmPort(Session, Stream);
    return Command(Apr, &p, EpiAprBuildSimple(&p, sizeof(p), EPI_APR_SVC_ASM, port, port, EPI_ASM_STREAM_CMD_CLOSE));
}
