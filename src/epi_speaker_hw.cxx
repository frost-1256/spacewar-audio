// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_speaker_hw.hxx"

namespace epi {
namespace audio {
namespace {

constexpr UINT8 kSession = 1;
constexpr UINT8 kStream = 1;
constexpr UINT16 kStreamPort = (static_cast<UINT16>(kSession) << 8) | kStream;
constexpr UINT32 kConnectMs = 3000;
constexpr UINT32 kConnectSliceMs = 20;
constexpr UINT32 kClockSettleMs = 20;
constexpr UINT32 kFirstReadMs = 1000;
constexpr UINT32 kTeardownMs = 1000;
constexpr UINT32 kTeardownSlowMs = 200;
constexpr UINT32 kIntentCount = 16;
constexpr UINT32 kIntentBytes = 4096;

UINT64 NowMs()
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    return static_cast<UINT64>(counter.QuadPart) / (static_cast<UINT64>(frequency.QuadPart) / 1000);
}

LONG Load(const volatile LONG* value) { return InterlockedCompareExchange(const_cast<volatile LONG*>(value), 0, 0); }

// The ADSP may have executed the command: anything but a definite refusal.
bool MayHaveRun(EPI_APR_STATUS status)
{
    return status == EPI_APR_OK || status == EPI_APR_TIMEOUT || status == EPI_APR_DISCONNECTED || status == EPI_APR_BAD_RESPONSE;
}

} // namespace

// ---------------------------------------------------------------------------------------
// GLINK callbacks
// ---------------------------------------------------------------------------------------
void SpeakerHw::OnReceive(void* context, const void* data, size_t size)
{
    static_cast<SpeakerHw*>(context)->apr_.OnReceive(data, size);
}

void SpeakerHw::OnState(void* context, BOOLEAN connected)
{
    auto* self = static_cast<SpeakerHw*>(context);
    // A channel that comes back belongs to a restarted ADSP that knows nothing of this
    // stream, so the count never goes down.
    if (!connected) InterlockedIncrement(&self->disconnects_);
    self->apr_.SetOnline(connected);
    if (!connected) KeSetEvent(self->wake_, IO_NO_INCREMENT, FALSE);
}

// IRQL <= DISPATCH_LEVEL. The ADSP returns the periods in the order they were written.
void SpeakerHw::OnWriteDone(void* context, UINT8, UINT32 token, UINT64 address, UINT32 status)
{
    auto* self = static_cast<SpeakerHw*>(context);
    const LONG done = Load(&self->done_);
    if (status == 0 && token == (static_cast<UINT32>(done) & ~EPI_APR_TOKEN_SYNC) &&
        address == self->dspAddress_ + (token % kHwSlots) * kHwSlotBytes) {
        InterlockedIncrement(&self->done_);
    } else {
        InterlockedExchange(&self->lastWriteStatus_, static_cast<LONG>(status));
        InterlockedIncrement(&self->errors_);
    }
    KeSetEvent(self->wake_, IO_NO_INCREMENT, FALSE);
}

// ---------------------------------------------------------------------------------------
// While running
// ---------------------------------------------------------------------------------------
INT32* SpeakerHw::Slot(UINT32 sequence)
{
    return reinterpret_cast<INT32*>(ring_ + (sequence % kHwSlots) * kHwSlotBytes);
}

bool SpeakerHw::Submit(UINT32 sequence)
{
    _DataSynchronizationBarrier();          // the samples reach memory before the ADSP is told
    return EpiAsmWrite(&apr_, kSession, kStream, mapHandle_, dspAddress_ + (sequence % kHwSlots) * kHwSlotBytes,
                       periodBytes_, sequence & ~EPI_APR_TOKEN_SYNC) == EPI_APR_OK;
}

UINT32 SpeakerHw::Completed() { return static_cast<UINT32>(Load(&done_)); }

HwStatus SpeakerHw::Health()
{
    if (Load(&disconnects_)) return HwStatus::Disconnected;
    if (Load(&errors_)) return HwStatus::WriteFailed;
    return HwStatus::Ok;
}

// ---------------------------------------------------------------------------------------
// Start
// ---------------------------------------------------------------------------------------
HwStatus SpeakerHw::Start(const HwStart& start, const volatile LONG* abort)
{
    const UINT64 begin = NowMs();
    const HwStatus status = DoStart(start, abort);
    if (status != HwStatus::Ok) {
        Stop();
        return status;
    }
    diag_.Step = HwStep::Running;
    diag_.StartMs = static_cast<UINT32>(NowMs() - begin);
    return status;
}

HwStatus SpeakerHw::DoStart(const HwStart& start, const volatile LONG* abort)
{
    periodBytes_ = start.PeriodFrames * kOutFrameBytes;
    if (!start.PeriodFrames || start.PeriodFrames > kPeriodFramesMax || !start.Depth || start.Depth > kDepthMax)
        return HwStatus::StreamFailed;
    if (diag_.KeptBuffers >= kHwMaxKeptBuffers) return HwStatus::Quarantined;

    // Nothing is sent and no pin is touched unless the ADSP can be given memory.
    diag_.Step = HwStep::SmmuBefore;
    diag_.Code = 0;
    SmmuRead(&smmuBefore_);
    diag_.Smmu = smmuBefore_;
    if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;
    diag_.Step = HwStep::Alloc;
    if (!AllocateRing()) return HwStatus::NoMemory;

    HwStatus status = OpenGlink(abort);
    if (status == HwStatus::Ok) status = StartPort();
    if (status == HwStatus::Ok) status = StartAmps(start.Receiver, abort);
    if (status == HwStatus::Ok) status = OpenStream(abort);
    if (status == HwStatus::Ok) status = Prime(start.Depth, abort);
    return status;
}

// Contiguous, write-combined and below 4 GiB: bits 32..35 of an ADSP address select the stream.
bool SpeakerHw::AllocateRing()
{
    PHYSICAL_ADDRESS low, high, boundary;
    low.QuadPart = 0;
    high.QuadPart = 0xFFFFFFFF;
    boundary.QuadPart = 0;
    void* ring = MmAllocateContiguousMemorySpecifyCache(kHwRingBytes, low, high, boundary, MmWriteCombined);
    if (!ring) return false;
    const UINT64 pa = static_cast<UINT64>(MmGetPhysicalAddress(ring).QuadPart);
    diag_.BufferPa = pa;
    if (pa == 0 || (pa & 0xFFF) != 0 || pa + kHwRingBytes > 0x100000000ull) {
        MmFreeContiguousMemorySpecifyCache(ring, kHwRingBytes, MmWriteCombined);
        return false;
    }
    RtlZeroMemory(ring, kHwRingBytes);
    ring_ = static_cast<UINT8*>(ring);
    dspAddress_ = pa | kDspSidBit;
    return true;
}

bool SpeakerHw::Apr(HwStep step, EPI_APR_STATUS status)
{
    diag_.Step = step;
    diag_.Code = status;
    return status == EPI_APR_OK;
}

HwStatus SpeakerHw::OpenGlink(const volatile LONG* abort)
{
    diag_.Step = HwStep::Glink;
    diag_.Code = Release();                 // a close left over from an earlier stream
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::NoTransport;

    InterlockedExchange(&disconnects_, 0);
    InterlockedExchange(&done_, 0);
    InterlockedExchange(&errors_, 0);
    InterlockedExchange(&lastWriteStatus_, 0);
    slowDsp_ = false;
    if (!apr_.Init(EpiGlinkClient::SendThunk, &client_)) return HwStatus::NoMemory;
    aprReady_ = true;
    apr_.SetWriteDone(OnWriteDone, this);

    EPI_GLINK_CLIENT_CONFIG config = {};
    config.Edge = EPI_GLINK_EDGE_LPASS;
    config.Channel = EPI_GLINK_CHANNEL_APR;
    config.IntentCount = kIntentCount;
    config.IntentSize = kIntentBytes;
    config.Ctx = this;
    config.OnReceive = OnReceive;
    config.OnState = OnState;
    glinkStarted_ = true;
    diag_.Code = client_.Start(&config);
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::NoTransport;

    diag_.Step = HwStep::Connect;
    for (UINT32 waited = 0;; waited += kConnectSliceMs) {
        if (Load(abort)) return HwStatus::Aborted;
        diag_.Code = client_.WaitConnected(kConnectSliceMs);
        if (NT_SUCCESS(diag_.Code)) break;
        if (waited >= kConnectMs) return HwStatus::NoTransport;
    }

    // The address format and the packets were read from this firmware only.
    EPI_Q6CORE_VERSION version = {};
    if (!Apr(HwStep::Version, EpiCoreQueryVersion(&apr_, &version))) return HwStatus::StreamFailed;
    if (EpiCoreServiceVersion(&version, EPI_APR_SVC_ASM) != 2 || EpiCoreServiceVersion(&version, EPI_APR_SVC_ADM) != 4)
        return HwStatus::WrongFirmware;
    return HwStatus::Ok;
}

HwStatus SpeakerHw::StartPort()
{
    diag_.Step = HwStep::Pins;
    diag_.Code = mmio_.Map();
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::PinsFailed;
    pinsMapped_ = true;
    if (!pins_.Save() || !pins_.EnableMi2s()) return HwStatus::PinsFailed;
    afeConfigured_ = true;
    if (!Apr(HwStep::AfeConfig, EpiAfeConfigSpacewarSpeaker(&apr_))) return HwStatus::PortFailed;
    portStarted_ = true;
    if (!Apr(HwStep::AfeStart, EpiAfePortStart(&apr_, EPI_SPACEWAR_SPK_PORT))) return HwStatus::PortFailed;
    delay_.SleepMs(kClockSettleMs);
    return HwStatus::Ok;
}

void SpeakerHw::ResetAmps()
{
    (void)pins_.SetReset(true);
    delay_.SleepMs(kTfaResetHoldMs);
    (void)pins_.SetReset(false);
    delay_.SleepMs(kTfaResetSettleMs);
}

// Both amplifiers get the same profile, unlike TfaPair, which leaves the bottom one off
// in receiver mode. The port sends zeros until the stream runs.
HwStatus SpeakerHw::StartAmps(bool receiver, const volatile LONG* abort)
{
    amps_.Attach(&bus_);
    TfaAmp* amps[2] = {&amps_.Top(), &amps_.Bottom()};
    const TfaProfile profile = receiver ? TfaProfile::Receiver : TfaProfile::Speaker;

    if (Load(abort)) return HwStatus::Aborted;
    diag_.Step = HwStep::I2c;
    busBegun_ = true;
    diag_.Code = static_cast<INT32>(i2c_.Begin());
    if (diag_.Code) return HwStatus::AmpFailed;
    ResetAmps();

    diag_.Step = HwStep::AmpProbe;
    for (TfaAmp* amp : amps)
        if ((diag_.Code = static_cast<INT32>(amp->Probe())) != 0) return HwStatus::AmpFailed;
    diag_.Step = HwStep::AmpConfigure;
    for (UINT32 i = 0; i < 2; ++i) {
        if (Load(abort)) return HwStatus::Aborted;
        ampTouched_[i] = true;
        if ((diag_.Code = static_cast<INT32>(amps[i]->ColdConfigure(profile))) != 0) return HwStatus::AmpFailed;
    }
    diag_.Step = HwStep::AmpClocks;
    for (TfaAmp* amp : amps)
        if ((diag_.Code = static_cast<INT32>(amp->PowerUpClocks())) != 0) return HwStatus::AmpFailed;
    diag_.Step = HwStep::AmpEnable;
    for (TfaAmp* amp : amps)
        if ((diag_.Code = static_cast<INT32>(amp->EnableOutput())) != 0) return HwStatus::AmpFailed;
    return HwStatus::Ok;
}

bool SpeakerHw::SmmuStill(HwStep step)
{
    diag_.Step = step;
    diag_.Code = 0;
    SmmuRead(&diag_.Smmu);
    return SmmuUnchanged(smmuBefore_, diag_.Smmu);
}

HwStatus SpeakerHw::OpenStream(const volatile LONG* abort)
{
    static const EPI_PCM_FORMAT format = EPI_SPACEWAR_SPK_FORMAT;   // the same S32_LE from the buffer to the port
    if (Load(abort)) return HwStatus::Aborted;
    const EPI_APR_STATUS opened = EpiAsmOpenWrite(&apr_, kSession, kStream, format.BitsPerSample, TRUE);
    asmOpened_ = MayHaveRun(opened);
    if (!Apr(HwStep::AsmOpen, opened)) return HwStatus::StreamFailed;

    // Another driver may have activated the bank since the first check.
    if (!SmmuStill(HwStep::SmmuAtMap)) return HwStatus::SmmuUnsafe;
    const EPI_ASM_MAP_REGION region = {static_cast<UINT32>(dspAddress_), static_cast<UINT32>(dspAddress_ >> 32), kHwRingBytes};
    if (region.AddrMsw != 1) return HwStatus::SmmuUnsafe;
    const EPI_APR_STATUS mapped = EpiAsmMapRegions(&apr_, &region, 1, &mapHandle_);
    mapSent_ = everMapped_ = MayHaveRun(mapped);
    if (!Apr(HwStep::AsmMap, mapped)) return HwStatus::StreamFailed;
    if (!SmmuStill(HwStep::SmmuMapped)) return HwStatus::MemoryFault;

    if (!Apr(HwStep::AsmFormat, EpiAsmSetPcmFormat(&apr_, kSession, kStream, &format, TRUE))) return HwStatus::StreamFailed;
    EPI_APR_STATUS routed = EpiAdmOpen(&apr_, EPI_SPACEWAR_SPK_PORT, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_);
    // Only after a definite refusal: after a timeout the first device may be open.
    if (routed == EPI_APR_DSP_ERROR)
        routed = EpiAdmOpenV8(&apr_, EPI_SPACEWAR_SPK_PORT, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_);
    if (!Apr(HwStep::AdmOpen, routed)) return HwStatus::StreamFailed;
    if (!Apr(HwStep::AdmMatrix, EpiAdmMatrixMap(&apr_, kSession, &copp_, 1))) return HwStatus::StreamFailed;
    if (!Apr(HwStep::AsmRun, EpiAsmRun(&apr_, kSession, kStream))) return HwStatus::StreamFailed;
    return HwStatus::Ok;
}

// The first WRITE_DONE proves the first memory access of the ADSP. No client sample is
// written before the SMMU agrees that it went well.
HwStatus SpeakerHw::Prime(UINT32 depth, const volatile LONG* abort)
{
    diag_.Step = HwStep::Prime;
    diag_.Code = 0;
    for (UINT32 i = 0; i < depth; ++i)
        if (!Submit(i)) return HwStatus::WriteFailed;

    diag_.Step = HwStep::FirstRead;
    const UINT64 begin = NowMs();
    while (!Load(&done_)) {
        const HwStatus health = Health();
        if (health != HwStatus::Ok) return health;
        if (Load(abort)) return HwStatus::Aborted;
        if (NowMs() - begin >= kFirstReadMs) return HwStatus::Stalled;
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>(kConnectSliceMs) * 10000;
        (void)KeWaitForSingleObject(wake_, Executive, KernelMode, FALSE, &due);
    }
    return SmmuStill(HwStep::SmmuFirstRead) ? HwStatus::Ok : HwStatus::MemoryFault;
}

// ---------------------------------------------------------------------------------------
// Stop: undoes whatever was done, amplifiers first, whatever fails on the way
// ---------------------------------------------------------------------------------------
void SpeakerHw::Stop()
{
    if (!ring_ && !glinkStarted_ && !aprReady_ && !pinsMapped_) return;
    const UINT64 begin = NowMs();
    diag_.LastWriteStatus = static_cast<UINT32>(Load(&lastWriteStatus_));   // the close below adds its own
    StopAmps();
    CloseStream();
    if (busBegun_) i2c_.End();
    busBegun_ = false;
    StopPort();
    if (pinsMapped_) {
        pins_.Restore();
        mmio_.Unmap();
    }
    pinsMapped_ = false;
    (void)Release();
    FreeRing();
    diag_.StopMs = static_cast<UINT32>(NowMs() - begin);
}

void SpeakerHw::StopAmps()
{
    TfaAmp* amps[2] = {&amps_.Top(), &amps_.Bottom()};
    bool reset = false;
    for (UINT32 i = 0; i < 2; ++i) {
        if (!ampTouched_[i]) continue;
        // A chip whose configuration broke off may be in any state: only the reset is certain.
        if (!amps[i]->Configured()) {
            reset = true;
            continue;
        }
        if (amps[i]->Running()) {
            uint16_t value = 0;
            diag_.AmpStatus1[i] = TfaOk(amps[i]->ReadReg(0x11, &value)) ? value : 0xFFFFFFFF;
            diag_.AmpStatus0[i] = TfaOk(amps[i]->ReadReg(0x10, &value)) ? value : 0xFFFFFFFF;
        }
        if (!TfaOk(amps[i]->PowerDown())) reset = true;
    }
    if (reset) {
        ResetAmps();                        // while the bit clock still runs
        diag_.SafetyResets++;
    }
    ampTouched_[0] = ampTouched_[1] = false;
}

bool SpeakerHw::Command(void* packet, UINT32 size)
{
    if (!aprReady_ || !size) return false;
    const EPI_APR_STATUS status = apr_.Transact(packet, size, 0, nullptr, 0, nullptr, slowDsp_ ? kTeardownSlowMs : kTeardownMs);
    if (status == EPI_APR_TIMEOUT) slowDsp_ = true;
    return status == EPI_APR_OK;
}

void SpeakerHw::CloseStream()
{
    bool closed = true;
    bool unmapped = true;
    if (asmOpened_) {
        EPI_APR_HDR packet;
        closed = Command(&packet, EpiAprBuildSimple(&packet, sizeof(packet), EPI_APR_SVC_ASM, kStreamPort, kStreamPort, EPI_ASM_STREAM_CMD_CLOSE));
    }
    if (mapHandle_) {
        EPI_PKT_ASM_UNMAP_REGIONS packet;
        unmapped = Command(&packet, EpiAsmBuildUnmapRegions(&packet, sizeof(packet), mapHandle_));
    }
    if (copp_ != EPI_ADM_INVALID_COPP_ID) {
        EPI_APR_HDR packet;
        (void)Command(&packet, EpiAdmBuildClose(&packet, sizeof(packet), EPI_SPACEWAR_SPK_PORT, copp_));
    }
    // mapSent_ stays set while the ADSP may still use the buffer: see FreeRing().
    if (mapSent_ && mapHandle_ && closed && unmapped) mapSent_ = false;
    asmOpened_ = false;
    mapHandle_ = 0;
    copp_ = EPI_ADM_INVALID_COPP_ID;
}

void SpeakerHw::StopPort()
{
    if (portStarted_) {
        EPI_PKT_AFE_PORT packet;
        (void)Command(&packet, EpiAfeBuildPortCmd(&packet, sizeof(packet), EPI_SPACEWAR_SPK_PORT, EPI_AFE_PORT_CMD_DEVICE_STOP));
    }
    if (afeConfigured_) {
        EPI_PKT_AFE_CLOCK_SET packet;
        (void)Command(&packet, EpiAfeBuildClockSet(&packet, sizeof(packet), EPI_AFE_CLK_PRI_MI2S_IBIT, 0));
    }
    portStarted_ = false;
    afeConfigured_ = false;
}

NTSTATUS SpeakerHw::Release()
{
    if (glinkStarted_) {
        diag_.Release = client_.Stop();
        if (!NT_SUCCESS(diag_.Release)) return diag_.Release;
        glinkStarted_ = false;
    }
    if (aprReady_) apr_.Uninit();
    aprReady_ = false;
    return STATUS_SUCCESS;
}

// Freed only when the ADSP has confirmed that it let go of the buffer and no fault was
// recorded. A leak is better than an ADSP that reads somebody else's memory.
void SpeakerHw::FreeRing()
{
    if (!ring_) return;
    bool keep = mapSent_;
    SmmuState after;
    SmmuRead(&after);
    if (!SmmuUnchanged(smmuBefore_, after)) {
        diag_.Smmu = after;
        if (everMapped_) keep = true;
    }
    if (keep) diag_.KeptBuffers++;
    else MmFreeContiguousMemorySpecifyCache(ring_, kHwRingBytes, MmWriteCombined);
    ring_ = nullptr;
    mapSent_ = false;
    everMapped_ = false;
    dspAddress_ = 0;
}

} // namespace audio
} // namespace epi
