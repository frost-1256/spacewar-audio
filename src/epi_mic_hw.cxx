// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_mic_hw.hxx"

namespace epi {
namespace audio {
namespace {

constexpr UINT8 kMicSession = 2;            // 1 belongs to the speaker
constexpr UINT8 kMicStream = 1;
constexpr UINT16 kMicStreamPort = (static_cast<UINT16>(kMicSession) << 8) | kMicStream;
constexpr UINT32 kMicWaitSliceMs = 20;
constexpr UINT32 kMicFirstWriteMs = 1000;
constexpr UINT8 kMicFill = 0xA5;
constexpr UINT32 kMicFillWord = 0xA5A5A5A5;
constexpr UINT32 kTimeSlackUs = 500;        // time stamps are rounded

UINT64 MicNowMs()
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    return static_cast<UINT64>(counter.QuadPart) / (static_cast<UINT64>(frequency.QuadPart) / 1000);
}

LONG MicLoad(const volatile LONG* value) { return InterlockedCompareExchange(const_cast<volatile LONG*>(value), 0, 0); }

// The ADSP may have executed the command: anything but a definite refusal.
bool MicMayHaveRun(EPI_APR_STATUS status)
{
    return status == EPI_APR_OK || status == EPI_APR_TIMEOUT || status == EPI_APR_DISCONNECTED || status == EPI_APR_BAD_RESPONSE;
}

// Whether write-combined memory still holds the fill pattern. Multiples of 4 bytes.
bool StillFill(const UINT8* data, UINT32 bytes)
{
    const auto* word = reinterpret_cast<const volatile UINT32*>(data);
    for (UINT32 i = 0; i < bytes / 4; ++i)
        if (word[i] != kMicFillWord) return false;
    return true;
}

} // namespace

// ---------------------------------------------------------------------------------------
// Calls of the hub, IRQL <= DISPATCH_LEVEL
// ---------------------------------------------------------------------------------------
void MicHw::OnAprLost()
{
    InterlockedExchange(&powered_, 0);              // no LPASS access after this
    KeSetEvent(wake_, IO_NO_INCREMENT, FALSE);
}

bool MicHw::MayTouch(void* context)
{
    const auto* self = static_cast<const MicHw*>(context);
    return MicLoad(&self->powered_) != 0 && !self->hub_->Lost(self);
}

// The ADSP returns the periods in the order they were queued.
void MicHw::OnReadDone(UINT32 token, const EPI_ASM_EVENT_READ_DONE_V2& event)
{
    if (!MicLoad(&active_)) return;                 // closing returns buffers, too
    const UINT32 done = static_cast<UINT32>(MicLoad(&done_));
    const UINT32 slot = token % kMicSlots;
    const UINT64 address = static_cast<UINT64>(event.AddrMsw) << 32 | event.AddrLsw;
    if (event.Status == 0 && token == (done & ~EPI_APR_TOKEN_SYNC) && address == dspAddress_ + slot * kMicSlotBytes &&
        event.MemMapHandle == mapHandle_ && event.Offset <= periodBytes_ && event.EncodedBytes <= periodBytes_ - event.Offset &&
        event.EncodedBytes != 0 && event.Offset % frameBytes_ == 0 && event.EncodedBytes % frameBytes_ == 0) {
        period_[slot].Offset = event.Offset;
        period_[slot].Bytes = event.EncodedBytes;
        period_[slot].TimeValid = event.Flags >> 31;
        period_[slot].Time = static_cast<UINT64>(event.TimeMsw) << 32 | event.TimeLsw;
        InterlockedIncrement(&done_);
    } else {
        InterlockedExchange(&lastReadStatus_, static_cast<LONG>(event.Status));
        InterlockedIncrement(&errors_);
    }
    KeSetEvent(wake_, IO_NO_INCREMENT, FALSE);
}

// ---------------------------------------------------------------------------------------
// While running
// ---------------------------------------------------------------------------------------
UINT32 MicHw::Completed() { return static_cast<UINT32>(MicLoad(&done_)); }

HwStatus MicHw::Health()
{
    if (hub_->Lost(this)) return HwStatus::Disconnected;
    if (MicLoad(&errors_)) return HwStatus::WriteFailed;
    return HwStatus::Ok;
}

HwStatus MicHw::Poll(bool* settled)
{
    *settled = false;
    const HwStatus health = Health();
    if (health != HwStatus::Ok) return health;
    const UINT64 elapsed = MicNowMs() - inputAt_;
    if (!unmuted_ && elapsed >= kMicUnmuteMs) {
        const HwStatus status = Lpass(MicStep::Unmute, tx_.Unmute());
        if (status != HwStatus::Ok) return status;
        unmuted_ = true;
        diag_.Step = MicStep::Running;
    }
    if (!highPassDone_ && elapsed >= kMicSettleMs) {
        const HwStatus status = Lpass(MicStep::HighPass, tx_.SettleHighPass());
        if (status != HwStatus::Ok) return status;
        highPassDone_ = true;
        diag_.Step = MicStep::Running;
    }
    *settled = highPassDone_ && elapsed >= kMicOpenMs;
    return HwStatus::Ok;
}

HwStatus MicHw::Read(UINT32 sequence, INT16* samples)
{
    const UINT32 index = sequence % kMicSlots;
    UINT8* const slot = ring_ + index * kMicSlotBytes;
    const auto period = period_[index];
    _DataSynchronizationBarrier();                  // READ_DONE was seen before the samples are read

    // Still the fill pattern: the write was lost. Changed behind the period: it went too far.
    const bool lost = StillFill(slot + period.Offset, period.Bytes & ~3u);
    const bool stray = !StillFill(slot + periodBytes_, 64) || !StillFill(slot + kMicSlotBytes - 64, 64);
    if (stray) diag_.StrayWrites++;
    if (lost || stray) return HwStatus::MemoryFault;

    RtlCopyMemory(samples, slot + period.Offset, period.Bytes);
    RtlZeroMemory(reinterpret_cast<UINT8*>(samples) + period.Bytes, periodBytes_ - period.Bytes);
    RtlFillMemory(slot, kMicSlotBytes, kMicFill);

    if (sequence && period.TimeValid) {
        const INT64 drift = static_cast<INT64>(period.Time - lastTime_) - static_cast<INT64>(lastFrames_) * 1000 / static_cast<INT64>(kSampleRate / 1000);
        if (drift > kTimeSlackUs || drift < -static_cast<INT64>(kTimeSlackUs)) diag_.TimeJumps++;
    }
    lastTime_ = period.Time;
    lastFrames_ = period.Bytes / frameBytes_;
    return HwStatus::Ok;
}

bool MicHw::Submit(UINT32 sequence)
{
    _DataSynchronizationBarrier();                  // the fill pattern reaches memory before the ADSP is told
    return EpiAsmRead(&hub_->Apr(), kMicSession, kMicStream, mapHandle_, dspAddress_ + (sequence % kMicSlots) * kMicSlotBytes,
                      periodBytes_, sequence & ~EPI_APR_TOKEN_SYNC) == EPI_APR_OK;
}

// ---------------------------------------------------------------------------------------
// Start
// ---------------------------------------------------------------------------------------
HwStatus MicHw::Start(const MicStart& start, const volatile LONG* abort)
{
    const UINT64 begin = MicNowMs();
    HwStatus status = DoStart(start, abort);
    if (status != HwStatus::Ok) {
        // Whatever failed, it is the lost ADSP that matters.
        if (joined_ && status != HwStatus::Aborted && diag_.Step > MicStep::Version && hub_->Lost(this)) status = HwStatus::Disconnected;
        Stop();
        return status;
    }
    diag_.Step = MicStep::Running;
    diag_.Code = 0;
    diag_.StartMs = static_cast<UINT32>(MicNowMs() - begin);
    return status;
}

HwStatus MicHw::DoStart(const MicStart& start, const volatile LONG* abort)
{
    diag_.Step = MicStep::None;
    diag_.Code = 0;
    if ((start.Channels != 1 && start.Channels != 2) || !start.PeriodFrames || start.PeriodFrames > kPeriodFramesMax ||
        start.PeriodFrames % kMicPeriodStep || !start.Depth || start.Depth > kMicDepth || start.AnalogGain > kMicGainMax)
        return HwStatus::StreamFailed;
    mics_ = WcdMicBit(start.Input[0]);
    if (!mics_) return HwStatus::StreamFailed;
    if (start.Channels == 2) {
        const UINT32 second = WcdMicBit(start.Input[1]);
        if (!second || second == mics_) return HwStatus::StreamFailed;
        mics_ |= second;
    }
    frameBytes_ = start.Channels * sizeof(INT16);
    periodBytes_ = start.PeriodFrames * frameBytes_;
    if (diag_.KeptBuffers >= kMicMaxKeptBuffers) return HwStatus::Quarantined;
    diag_.TimeJumps = 0;
    diag_.SwrReadRetries = 0;

    // Nothing is sent and no register is touched unless the ADSP can be given memory.
    diag_.Step = MicStep::SmmuBefore;
    SmmuRead(&smmuBefore_);
    diag_.Smmu = smmuBefore_;
    if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;
    diag_.Step = MicStep::Alloc;
    if (!AllocateRing()) return HwStatus::NoMemory;

    HwStatus status = JoinHub(abort);
    if (status == HwStatus::Ok) status = PowerOn();
    if (status == HwStatus::Ok) status = StartBus(abort);
    if (status == HwStatus::Ok) status = StartCodec(start);
    if (status == HwStatus::Ok) status = StartPort(start);
    if (status == HwStatus::Ok) status = OpenStream(start, abort);
    if (status == HwStatus::Ok) status = AwaitFirst(abort);
    return status;
}

// Contiguous, write-combined and below 4 GiB: bits 32..35 of an ADSP address select the stream.
bool MicHw::AllocateRing()
{
    PHYSICAL_ADDRESS low, high, boundary;
    low.QuadPart = 0;
    high.QuadPart = 0xFFFFFFFF;
    boundary.QuadPart = 0;
    void* memory = MmAllocateContiguousMemorySpecifyCache(kMicAllocBytes, low, high, boundary, MmWriteCombined);
    if (!memory) return false;
    const UINT64 pa = static_cast<UINT64>(MmGetPhysicalAddress(memory).QuadPart);
    if (pa == 0 || (pa & 0xFFF) != 0 || pa + kMicAllocBytes > 0x100000000ull) {
        MmFreeContiguousMemorySpecifyCache(memory, kMicAllocBytes, MmWriteCombined);
        return false;
    }
    RtlFillMemory(memory, kMicAllocBytes, kMicFill);
    memory_ = static_cast<UINT8*>(memory);
    ring_ = memory_ + kMicGuardBytes;
    diag_.BufferPa = pa + kMicGuardBytes;
    dspAddress_ = diag_.BufferPa | kDspSidBit;
    return true;
}

bool MicHw::Apr(MicStep step, EPI_APR_STATUS status)
{
    diag_.Step = step;
    diag_.Code = status;
    return status == EPI_APR_OK;
}

HwStatus MicHw::Lpass(MicStep step, LpassStatus status)
{
    diag_.Step = step;
    diag_.Code = static_cast<INT32>(status);
    switch (status) {
    case LpassStatus::Ok: return HwStatus::Ok;
    case LpassStatus::BadVersion:
    case LpassStatus::WrongChip:
    case LpassStatus::InUse: return HwStatus::WrongHardware;
    case LpassStatus::Blocked: return hub_->Lost(this) ? HwStatus::Disconnected : HwStatus::CodecFailed;
    default: return HwStatus::CodecFailed;
    }
}

HwStatus MicHw::JoinHub(const volatile LONG* abort)
{
    InterlockedExchange(&powered_, 0);
    InterlockedExchange(&active_, 0);
    InterlockedExchange(&done_, 0);
    InterlockedExchange(&errors_, 0);
    InterlockedExchange(&lastReadStatus_, 0);
    slowDsp_ = false;
    joined_ = true;
    AprAcquire result;
    const NTSTATUS status = hub_->Acquire(this, kMicSession, abort, &result);
    diag_.Step = result.Step == AprStep::Glink ? MicStep::Glink : result.Step == AprStep::Connect ? MicStep::Connect : MicStep::Version;
    diag_.Code = result.Code;
    if (NT_SUCCESS(status)) return HwStatus::Ok;
    if (status == STATUS_CANCELLED) return HwStatus::Aborted;
    if (status == STATUS_REVISION_MISMATCH) return HwStatus::WrongFirmware;
    return result.Step == AprStep::Version ? HwStatus::StreamFailed : HwStatus::NoTransport;
}

HwStatus MicHw::PowerOn()
{
    EpiQ6Apr* apr = &hub_->Apr();
    EPI_APR_STATUS status = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &macroHandle_);
    macroVoted_ = MicMayHaveRun(status);
    if (!Apr(MicStep::VoteMacro, status)) return HwStatus::PowerFailed;
    status = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &dcodecHandle_);
    dcodecVoted_ = MicMayHaveRun(status);
    if (!Apr(MicStep::VoteDcodec, status)) return HwStatus::PowerFailed;
    status = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, kActiveAudioSocProfile.micClkHz);
    mclkOn_ = MicMayHaveRun(status);
    if (!Apr(MicStep::ClockMclk, status)) return HwStatus::PowerFailed;
    status = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, kActiveAudioSocProfile.micClkHz);
    nplOn_ = MicMayHaveRun(status);
    if (!Apr(MicStep::ClockNpl, status)) return HwStatus::PowerFailed;
    InterlockedExchange(&powered_, 1);              // MayTouch() also asks the hub, so a loss just before this counts
    return HwStatus::Ok;
}

LpassStatus MicHw::ResetPin(bool running)
{
    const bool ok = reset_.SetRunning(running);
    delay_.StallUs(reset_.kResetHoldUs);
    return ok ? LpassStatus::Ok : LpassStatus::VerifyFailed;
}

// SoundWire up to the enumeration of the codec.
HwStatus MicHw::StartBus(const volatile LONG* abort)
{
    if (MicLoad(abort)) return HwStatus::Aborted;
    diag_.Step = MicStep::MapRegs;
    diag_.Code = lpass_.Open(LpassAccess::Full);
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::CodecFailed;
    registersOpen_ = true;
    LpassTxVersion version;
    HwStatus status = Lpass(MicStep::Bolero, tx_.CheckVersion(&version));
    if (status == HwStatus::Ok) status = Lpass(MicStep::LpiPins, tx_.EnablePins());
    if (status == HwStatus::Ok) status = Lpass(MicStep::MacroClocks, tx_.EnableClocks());
    if (status == HwStatus::Ok) status = Lpass(MicStep::SwrIdentify, swr_.Identify());
    if (status != HwStatus::Ok) return status;

    diag_.Step = MicStep::MapReset;
    diag_.Code = resetMmio_.Map(true);
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::PinsFailed;
    resetTouched_ = true;
    if (Lpass(MicStep::ResetLow, ResetPin(false)) != HwStatus::Ok) return HwStatus::PinsFailed;
    status = Lpass(MicStep::SwrGate, tx_.DisableSwrGate());
    if (status != HwStatus::Ok) return status;
    swrStarted_ = true;
    status = Lpass(MicStep::SwrStart, swr_.Start());
    if (status != HwStatus::Ok) return status;
    if (Lpass(MicStep::ResetHigh, ResetPin(true)) != HwStatus::Ok) return HwStatus::PinsFailed;
    delay_.SleepMs(kWcdEnumerationMs);
    status = Lpass(MicStep::Enumerate, codec_.Attach());
    diag_.SwrDevice = codec_.Device();
    return status == HwStatus::Ok && MicLoad(abort) ? HwStatus::Aborted : status;
}

HwStatus MicHw::StartCodec(const MicStart& start)
{
    WcdId id = {};
    HwStatus status = Lpass(MicStep::CodecId, codec_.ReadId(&id));
    if (status != HwStatus::Ok) return status;
    diag_.CodecId = WcdChip(id);
    diag_.Variant = WcdVariant(id);
    codecTouched_ = true;
    status = Lpass(MicStep::CodecInit, codec_.Init());          // refuses another chip before the first write
    if (status == HwStatus::Ok) status = Lpass(MicStep::Bias, codec_.EnableBias(mics_));
    if (status == HwStatus::Ok) status = Lpass(MicStep::Converters, codec_.EnableConverters(mics_, start.AnalogGain));
    return status;
}

// AFE port, decimators (still muted; Poll() opens them), SoundWire ports.
HwStatus MicHw::StartPort(const MicStart& start)
{
    const bool stereo = start.Channels == 2;
    const EPI_PCM_FORMAT format = {kSampleRate, static_cast<UINT16>(start.Channels), 16};
    EpiQ6Apr* apr = &hub_->Apr();
    if (!Apr(MicStep::AfeConfig, EpiAfeConfigCodecDma(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &format,
                                                      stereo ? kActiveAudioSocProfile.micMaskStereo : kActiveAudioSocProfile.micMaskMono)))
        return HwStatus::PortFailed;
    const EPI_APR_STATUS started = EpiAfePortStart(apr, kActiveAudioSocProfile.boleroTxDmaPortId);
    portStarted_ = MicMayHaveRun(started);
    if (!Apr(MicStep::AfeStart, started)) return HwStatus::PortFailed;

    unmuted_ = false;
    highPassDone_ = false;
    const uint32_t swrMics[2] = {WcdSwrMic(start.Input[0]), WcdSwrMic(start.Input[1])};
    HwStatus status = Lpass(MicStep::Decimators, tx_.EnableDecimators(swrMics, start.Channels));
    inputAt_ = MicNowMs();
    if (status != HwStatus::Ok) return status;
    portsOn_ = true;
    status = Lpass(MicStep::SwrPorts, codec_.EnablePorts(mics_));
    return status;
}

bool MicHw::SmmuStill(MicStep step)
{
    diag_.Step = step;
    diag_.Code = 0;
    SmmuRead(&diag_.Smmu);
    return SmmuUnchanged(smmuBefore_, diag_.Smmu);
}

HwStatus MicHw::OpenStream(const MicStart& start, const volatile LONG* abort)
{
    if (MicLoad(abort)) return HwStatus::Aborted;
    const EPI_PCM_FORMAT format = {kSampleRate, static_cast<UINT16>(start.Channels), 16};
    EpiQ6Apr* apr = &hub_->Apr();
    const EPI_APR_STATUS opened = EpiAsmOpenRead(apr, kMicSession, kMicStream, format.BitsPerSample);
    asmOpened_ = MicMayHaveRun(opened);
    if (!Apr(MicStep::AsmOpen, opened)) return HwStatus::StreamFailed;
    if (!Apr(MicStep::AsmEncoder, EpiAsmSetPcmEncoder(apr, kMicSession, kMicStream, &format))) return HwStatus::StreamFailed;

    // Another driver may have activated the bank since the first check.
    if (!SmmuStill(MicStep::SmmuAtMap)) return HwStatus::SmmuUnsafe;
    const EPI_ASM_MAP_REGION region = {static_cast<UINT32>(dspAddress_), static_cast<UINT32>(dspAddress_ >> 32), kMicRingBytes};
    if (region.AddrMsw != 1) return HwStatus::SmmuUnsafe;
    const EPI_APR_STATUS mapped = EpiAsmMapRegions(apr, &region, 1, &mapHandle_);
    mapSent_ = everMapped_ = MicMayHaveRun(mapped);
    if (!Apr(MicStep::AsmMap, mapped)) return HwStatus::StreamFailed;
    if (!SmmuStill(MicStep::SmmuMapped)) return HwStatus::MemoryFault;

    EPI_APR_STATUS routed = EpiAdmOpen(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_, EPI_ADM_PATH_LIVE_REC);
    // Only after a definite refusal: after a timeout the first device may be open.
    if (routed == EPI_APR_DSP_ERROR)
        routed = EpiAdmOpenV8(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_, EPI_ADM_PATH_LIVE_REC);
    if (!Apr(MicStep::AdmOpen, routed)) return HwStatus::StreamFailed;
    if (!Apr(MicStep::AdmMatrix, EpiAdmMatrixMap(apr, kMicSession, &copp_, 1, EPI_ADM_MATRIX_ID_AUDIO_TX))) return HwStatus::StreamFailed;

    InterlockedExchange(&active_, 1);
    diag_.Step = MicStep::Queue;
    for (UINT32 i = 0; i < start.Depth; ++i)
        if (!Submit(i)) return HwStatus::WriteFailed;
    return Apr(MicStep::AsmRun, EpiAsmRun(apr, kMicSession, kMicStream)) ? HwStatus::Ok : HwStatus::StreamFailed;
}

// The first READ_DONE proves the first memory access of the ADSP.
HwStatus MicHw::AwaitFirst(const volatile LONG* abort)
{
    diag_.Step = MicStep::FirstWrite;
    diag_.Code = 0;
    const UINT64 begin = MicNowMs();
    while (!MicLoad(&done_)) {
        const HwStatus health = Health();
        if (health != HwStatus::Ok) return health;
        if (MicLoad(abort)) return HwStatus::Aborted;
        if (MicNowMs() - begin >= kMicFirstWriteMs) return HwStatus::Stalled;
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>(kMicWaitSliceMs) * 10000;
        (void)KeWaitForSingleObject(wake_, Executive, KernelMode, FALSE, &due);
    }
    return SmmuStill(MicStep::SmmuFirstWrite) ? HwStatus::Ok : HwStatus::MemoryFault;
}

// ---------------------------------------------------------------------------------------
// Stop: undoes whatever was done, whatever fails on the way
// ---------------------------------------------------------------------------------------
void MicHw::Stop()
{
    if (!memory_ && !joined_) return;
    const UINT64 begin = MicNowMs();
    InterlockedExchange(&active_, 0);
    diag_.LastReadStatus = static_cast<UINT32>(MicLoad(&lastReadStatus_));
    CloseStream();
    StopPort();
    StopBus();
    PowerOff();
    if (joined_) diag_.Release = hub_->Release(this);
    joined_ = false;
    FreeRing();
    diag_.StopMs = static_cast<UINT32>(MicNowMs() - begin);
}

void MicHw::CloseStream()
{
    bool closed = true;
    bool unmapped = true;
    if (asmOpened_) {
        EPI_APR_HDR packet;
        closed = Command(&packet, EpiAprBuildSimple(&packet, sizeof(packet), EPI_APR_SVC_ASM, kMicStreamPort, kMicStreamPort, EPI_ASM_STREAM_CMD_CLOSE));
    }
    if (mapHandle_) {
        EPI_PKT_ASM_UNMAP_REGIONS packet;
        unmapped = Command(&packet, EpiAsmBuildUnmapRegions(&packet, sizeof(packet), mapHandle_));
    }
    if (copp_ != EPI_ADM_INVALID_COPP_ID) {
        EPI_APR_HDR packet;
        (void)Command(&packet, EpiAdmBuildClose(&packet, sizeof(packet), kActiveAudioSocProfile.boleroTxDmaPortId, copp_));
    }
    // mapSent_ stays set while the ADSP may still write into the buffer: see FreeRing().
    if (mapSent_ && mapHandle_ && closed && unmapped) mapSent_ = false;
    asmOpened_ = false;
    mapHandle_ = 0;
    copp_ = EPI_ADM_INVALID_COPP_ID;
}

void MicHw::StopPort()
{
    if (portStarted_) {
        EPI_PKT_AFE_PORT packet;
        (void)Command(&packet, EpiAfeBuildPortCmd(&packet, sizeof(packet), kActiveAudioSocProfile.boleroTxDmaPortId, EPI_AFE_PORT_CMD_DEVICE_STOP));
    }
    portStarted_ = false;
}

// Without the ADSP the registers are left alone: they have lost their values with the
// power. The codec still goes into reset, which needs no LPASS.
void MicHw::StopBus()
{
    const bool lost = hub_->Lost(this);
    bool ok = true;
    if (registersOpen_) tx_.DisableDecimators();
    if (portsOn_) ok = LpassOk(codec_.DisablePorts()) && ok;
    if (codecTouched_) ok = LpassOk(codec_.DisableAnalog()) && ok;
    diag_.SwrReadRetries = swr_.Info().ReadRetries;
    if (resetTouched_) ok = LpassOk(ResetPin(false)) && ok;
    if (swrStarted_) swr_.Stop();
    if (registersOpen_) ok = LpassOk(tx_.Teardown()) && ok;
    if (resetTouched_) reset_.Restore();
    resetMmio_.Unmap();
    lpass_.Close();
    if (!ok && !lost && !hub_->Lost(this)) diag_.UndoFailures++;
    registersOpen_ = resetTouched_ = swrStarted_ = codecTouched_ = portsOn_ = false;
}

// No register is mapped any more.
void MicHw::PowerOff()
{
    InterlockedExchange(&powered_, 0);
    EPI_PKT_AFE_CLOCK_SET clock;
    if (nplOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0));
    if (mclkOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_TX_CORE_MCLK, 0));
    EPI_PKT_AFE_HW_DEVOTE devote;
    const bool dcodec = dcodecHandle_ && Command(&devote, EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_DCODEC, dcodecHandle_));
    const bool macro = macroHandle_ && Command(&devote, EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_MACRO, macroHandle_));
    if (macroVoted_ || dcodecVoted_) {
        // A restarted ADSP has forgotten them.
        const bool lost = hub_->Lost(this);
        diag_.VotesLeft = lost ? 0 : (macroVoted_ && !macro ? 1u : 0u) | (dcodecVoted_ && !dcodec ? 2u : 0u);
    }
    macroVoted_ = dcodecVoted_ = mclkOn_ = nplOn_ = false;
    macroHandle_ = dcodecHandle_ = 0;
}

// Freed only when the ADSP has confirmed that it let go of the buffer, no fault was recorded
// and nothing was written beside it. A leak is better than an ADSP that writes into
// somebody else's memory.
void MicHw::FreeRing()
{
    if (!memory_) return;
    bool keep = mapSent_;
    SmmuState after;
    SmmuRead(&after);
    _DataSynchronizationBarrier();
    const bool guards = StillFill(memory_, kMicGuardBytes) && StillFill(ring_ + kMicRingBytes, kMicGuardBytes);
    if (!guards) diag_.StrayWrites++;
    if (!SmmuUnchanged(smmuBefore_, after)) diag_.Smmu = after;
    if (everMapped_ && (!guards || !SmmuUnchanged(smmuBefore_, after))) keep = true;
    if (keep) diag_.KeptBuffers++;
    else MmFreeContiguousMemorySpecifyCache(memory_, kMicAllocBytes, MmWriteCombined);
    memory_ = nullptr;
    ring_ = nullptr;
    mapSent_ = false;
    everMapped_ = false;
    dspAddress_ = 0;
}

} // namespace audio
} // namespace epi
