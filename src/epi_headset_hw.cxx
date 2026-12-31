// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_headset_hw.hxx"

namespace epi {
namespace audio {
namespace {

constexpr UINT8  kHphStream = 1;
constexpr UINT16 kHphStreamPort = (static_cast<UINT16>(kHeadphonesSession) << 8) | kHphStream;
constexpr UINT8  kHsMicSession = 2;
constexpr UINT8  kHsMicStream = 1;
constexpr UINT16 kHsMicStreamPort = (static_cast<UINT16>(kHsMicSession) << 8) | kHsMicStream;
constexpr UINT32 kHsWaitSliceMs = 20;
constexpr UINT32 kHsFirstIoMs = 1000;
constexpr UINT32 kHsMicSlotBytes = 0x1000;
constexpr UINT32 kHsMicSlots = 16;
constexpr UINT32 kHsMicRingBytes = kHsMicSlotBytes * kHsMicSlots;
constexpr UINT32 kHsMicGuardBytes = 0x1000;
constexpr UINT32 kHsMicAllocBytes = kHsMicRingBytes + 2 * kHsMicGuardBytes;
constexpr UINT8  kHsMicFill = 0xA5;
constexpr UINT32 kHsMicFillWord = 0xA5A5A5A5;
constexpr UINT32 kHsMicOpenMs = 400;

UINT64 HsNowMs()
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    return static_cast<UINT64>(counter.QuadPart) / (static_cast<UINT64>(frequency.QuadPart) / 1000);
}

LONG HsLoad(const volatile LONG* value) { return InterlockedCompareExchange(const_cast<volatile LONG*>(value), 0, 0); }

bool HsMayHaveRun(EPI_APR_STATUS status)
{
    return status == EPI_APR_OK || status == EPI_APR_TIMEOUT || status == EPI_APR_DISCONNECTED || status == EPI_APR_BAD_RESPONSE;
}

bool HsStillFill(const UINT8* data, UINT32 bytes)
{
    const auto* word = reinterpret_cast<const volatile UINT32*>(data);
    for (UINT32 i = 0; i < bytes / 4; ++i)
        if (word[i] != kHsMicFillWord) return false;
    return true;
}

} // namespace

// =======================================================================================
// HeadphonesHw (Session 3, AFE 0xB030, Bolero RX, SWR RX, WCD9385 HPHL/HPHR, FSA4480)
// =======================================================================================

void HeadphonesHw::OnAprLost()
{
    InterlockedExchange(&powered_, 0);
    KeSetEvent(wake_, IO_NO_INCREMENT, FALSE);
}

bool HeadphonesHw::MayTouch(void* context)
{
    const auto* self = static_cast<const HeadphonesHw*>(context);
    return HsLoad(&self->powered_) != 0 && !self->hub_->Lost(self);
}

void HeadphonesHw::OnWriteDone(UINT32 token, UINT64 address, UINT32 status)
{
    const LONG done = HsLoad(&done_);
    if (status == 0 && token == (static_cast<UINT32>(done) & ~EPI_APR_TOKEN_SYNC) &&
        address == dspAddress_ + (token % kHphSlots) * kHphSlotBytes) {
        InterlockedIncrement(&done_);
    } else {
        InterlockedExchange(&lastWriteStatus_, static_cast<LONG>(status));
        InterlockedIncrement(&errors_);
    }
    KeSetEvent(wake_, IO_NO_INCREMENT, FALSE);
}

INT32* HeadphonesHw::Slot(UINT32 /*sequence*/) { return stage_; }

bool HeadphonesHw::Submit(UINT32 sequence)
{
    auto* dst = reinterpret_cast<INT16*>(ring_ + (sequence % kHphSlots) * kHphSlotBytes);
    const UINT32 samples = periodFrames_ * kChannels;
    for (UINT32 i = 0; i < samples; ++i) {
        const INT64 rounded = (static_cast<INT64>(stage_[i]) + 0x8000) >> 16;
        dst[i] = static_cast<INT16>(rounded > 32767 ? 32767 : rounded < -32768 ? -32768 : rounded);
    }
    _DataSynchronizationBarrier();
    return EpiAsmWrite(&hub_->Apr(), kHeadphonesSession, kHphStream, mapHandle_,
                       dspAddress_ + (sequence % kHphSlots) * kHphSlotBytes,
                       periodBytes_, sequence & ~EPI_APR_TOKEN_SYNC) == EPI_APR_OK;
}

UINT32 HeadphonesHw::Completed() { return static_cast<UINT32>(HsLoad(&done_)); }

HwStatus HeadphonesHw::Health()
{
    if (hub_->Lost(this)) return HwStatus::Disconnected;
    if (HsLoad(&errors_)) return HwStatus::WriteFailed;
    return HwStatus::Ok;
}

HwStatus HeadphonesHw::Start(const HwStart& start, const volatile LONG* abort)
{
    const UINT64 begin = HsNowMs();
    if (!Enabled()) {
        diag_.Step = HeadsetStep::Disabled;
        diag_.Code = 0;
        return HwStatus::WrongHardware;
    }
    HwStatus status = DoStart(start, abort);
    if (status != HwStatus::Ok) {
        if (joined_ && status != HwStatus::Aborted && diag_.Step > HeadsetStep::Version && hub_->Lost(this))
            status = HwStatus::Disconnected;
        Stop();
        return status;
    }
    diag_.Step = HeadsetStep::Running;
    diag_.Code = 0;
    diag_.StartMs = static_cast<UINT32>(HsNowMs() - begin);
    return status;
}

HwStatus HeadphonesHw::DoStart(const HwStart& start, const volatile LONG* abort)
{
    periodFrames_ = start.PeriodFrames;
    periodBytes_ = start.PeriodFrames * kChannels * sizeof(INT16);
    if (!start.PeriodFrames || start.PeriodFrames > kPeriodFramesMax || !start.Depth || start.Depth > kDepthMax)
        return HwStatus::StreamFailed;
    if (diag_.KeptBuffers >= kHphMaxKeptBuffers) return HwStatus::Quarantined;

    diag_.Step = HeadsetStep::SmmuBefore;
    diag_.Code = 0;
    SmmuRead(&smmuBefore_);
    diag_.Smmu = smmuBefore_;
    if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;
    diag_.Step = HeadsetStep::Alloc;
    if (!AllocateRing()) return HwStatus::NoMemory;

    HwStatus status = JoinHub(abort);
    if (status == HwStatus::Ok) status = PowerOn();
    if (status == HwStatus::Ok) status = StartFsa();
    if (status == HwStatus::Ok) status = StartBus(abort);
    if (status == HwStatus::Ok) status = StartCodecAndPort();
    if (status == HwStatus::Ok) status = OpenStream(abort);
    if (status == HwStatus::Ok) status = Prime(start.Depth, abort);
    if (status == HwStatus::Ok) status = Lpass(HeadsetStep::RxUnmute, rx_.Unmute());
    return status;
}

bool HeadphonesHw::AllocateRing()
{
    PHYSICAL_ADDRESS low, high, boundary;
    low.QuadPart = 0;
    high.QuadPart = 0xFFFFFFFF;
    boundary.QuadPart = 0;
    void* ring = MmAllocateContiguousMemorySpecifyCache(kHphRingBytes, low, high, boundary, MmWriteCombined);
    if (!ring) return false;
    const UINT64 pa = static_cast<UINT64>(MmGetPhysicalAddress(ring).QuadPart);
    diag_.BufferPa = pa;
    if (pa == 0 || (pa & 0xFFF) != 0 || pa + kHphRingBytes > 0x100000000ull) {
        MmFreeContiguousMemorySpecifyCache(ring, kHphRingBytes, MmWriteCombined);
        return false;
    }
    RtlZeroMemory(ring, kHphRingBytes);
    ring_ = static_cast<UINT8*>(ring);
    dspAddress_ = pa | kDspSidBit;
    return true;
}

bool HeadphonesHw::Apr(HeadsetStep step, EPI_APR_STATUS status)
{
    diag_.Step = step;
    diag_.Code = status;
    return status == EPI_APR_OK;
}

HwStatus HeadphonesHw::Lpass(HeadsetStep step, LpassStatus status)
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

bool HeadphonesHw::SmmuStill(HeadsetStep step)
{
    diag_.Step = step;
    diag_.Code = 0;
    SmmuRead(&diag_.Smmu);
    return SmmuUnchanged(smmuBefore_, diag_.Smmu);
}

LpassStatus HeadphonesHw::ResetPin(bool running)
{
    const bool ok = reset_.SetRunning(running);
    delay_.StallUs(reset_.kResetHoldUs);
    return ok ? LpassStatus::Ok : LpassStatus::VerifyFailed;
}

HwStatus HeadphonesHw::JoinHub(const volatile LONG* abort)
{
    InterlockedExchange(&powered_, 0);
    InterlockedExchange(&done_, 0);
    InterlockedExchange(&errors_, 0);
    InterlockedExchange(&lastWriteStatus_, 0);
    slowDsp_ = false;
    joined_ = true;
    AprAcquire result;
    const NTSTATUS status = hub_->Acquire(this, kHeadphonesSession, abort, &result);
    diag_.Step = result.Step == AprStep::Glink ? HeadsetStep::Glink :
                 result.Step == AprStep::Connect ? HeadsetStep::Connect : HeadsetStep::Version;
    diag_.Code = result.Code;
    if (NT_SUCCESS(status)) return HwStatus::Ok;
    if (status == STATUS_CANCELLED) return HwStatus::Aborted;
    if (status == STATUS_REVISION_MISMATCH) return HwStatus::WrongFirmware;
    return result.Step == AprStep::Version ? HwStatus::StreamFailed : HwStatus::NoTransport;
}

HwStatus HeadphonesHw::PowerOn()
{
    EpiQ6Apr* apr = &hub_->Apr();
    EPI_APR_STATUS status = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &macroHandle_);
    macroVoted_ = HsMayHaveRun(status);
    if (!Apr(HeadsetStep::VoteMacro, status)) return HwStatus::PowerFailed;
    status = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &dcodecHandle_);
    dcodecVoted_ = HsMayHaveRun(status);
    if (!Apr(HeadsetStep::VoteDcodec, status)) return HwStatus::PowerFailed;
    status = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, kActiveAudioSocProfile.micClkHz);
    txMclkOn_ = HsMayHaveRun(status);
    if (!Apr(HeadsetStep::ClockTxMclk, status)) return HwStatus::PowerFailed;
    status = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, kActiveAudioSocProfile.micClkHz);
    txNplOn_ = HsMayHaveRun(status);
    if (!Apr(HeadsetStep::ClockTxNpl, status)) return HwStatus::PowerFailed;
    status = EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_MCLK, kActiveAudioSocProfile.hphClkHz);
    rxMclkOn_ = HsMayHaveRun(status);
    if (!Apr(HeadsetStep::ClockRxMclk, status)) return HwStatus::PowerFailed;
    status = EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_NPL_MCLK, kActiveAudioSocProfile.hphClkHz);
    rxNplOn_ = HsMayHaveRun(status);
    if (!Apr(HeadsetStep::ClockRxNpl, status)) return HwStatus::PowerFailed;
    InterlockedExchange(&powered_, 1);
    return HwStatus::Ok;
}

HwStatus HeadphonesHw::StartFsa()
{
    diag_.Step = HeadsetStep::FsaProbe;
    if (!fsaBus_.Open(HsNowMs() * 1000)) {
        diag_.Code = static_cast<INT32>(FsaStatus::BusError);
        return HwStatus::CodecFailed;
    }
    uint8_t devId = 0;
    FsaStatus st = fsa_.Probe(&devId);
    diag_.FsaDeviceId = devId;
    diag_.Code = static_cast<INT32>(st);
    if (!FsaOk(st)) return st == FsaStatus::WrongChip ? HwStatus::WrongHardware : HwStatus::CodecFailed;

    diag_.Step = HeadsetStep::FsaAudio;
    const FsaMode target = static_cast<FsaMode>(HsLoad(&fsaMode_)) == FsaMode::AudioOmtp
        ? FsaMode::AudioOmtp : FsaMode::AudioCtia;
    st = fsa_.SetMode(target);
    diag_.Code = static_cast<INT32>(st);
    if (!FsaOk(st)) return HwStatus::CodecFailed;
    fsaSwitched_ = true;
    diag_.FsaModeApplied = static_cast<UINT32>(target);
    return HwStatus::Ok;
}

HwStatus HeadphonesHw::StartBus(const volatile LONG* abort)
{
    if (HsLoad(abort)) return HwStatus::Aborted;
    diag_.Step = HeadsetStep::MapRegs;
    diag_.Code = lpass_.Open(LpassAccess::FullWithRx);
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::CodecFailed;
    registersOpen_ = true;

    LpassRxVersion ver;
    HwStatus status = Lpass(HeadsetStep::Bolero, rx_.CheckVersion(&ver));
    if (status == HwStatus::Ok) status = Lpass(HeadsetStep::TxPins, tx_.EnablePins());
    if (status == HwStatus::Ok) status = Lpass(HeadsetStep::TxClocks, tx_.EnableClocks());
    if (status == HwStatus::Ok) status = Lpass(HeadsetStep::RxPins, rx_.EnablePins());
    if (status == HwStatus::Ok) status = Lpass(HeadsetStep::RxClocks, rx_.EnableClocks());
    if (status != HwStatus::Ok) return status;

    diag_.Step = HeadsetStep::MapReset;
    diag_.Code = resetMmio_.Map(true);
    if (!NT_SUCCESS(diag_.Code)) return HwStatus::PinsFailed;
    resetTouched_ = true;
    if (Lpass(HeadsetStep::ResetLow, ResetPin(false)) != HwStatus::Ok) return HwStatus::PinsFailed;

    status = Lpass(HeadsetStep::TxGate, tx_.DisableSwrGate());
    if (status == HwStatus::Ok) {
        txSwrStarted_ = true;
        status = Lpass(HeadsetStep::TxSwrStart, txSwr_.Start());
    }
    if (status == HwStatus::Ok) status = Lpass(HeadsetStep::RxGate, rx_.DisableSwrGate());
    if (status == HwStatus::Ok) {
        rxSwrStarted_ = true;
        status = Lpass(HeadsetStep::RxSwrStart, rxSwr_.Start());
    }
    if (status != HwStatus::Ok) return status;

    if (Lpass(HeadsetStep::ResetHigh, ResetPin(true)) != HwStatus::Ok) return HwStatus::PinsFailed;
    delay_.SleepMs(kWcdEnumerationMs);

    status = Lpass(HeadsetStep::TxEnumerate, codec_.Attach());
    diag_.TxSwrDevice = codec_.Device();
    if (status == HwStatus::Ok) {
        status = Lpass(HeadsetStep::RxEnumerate, rxSlave_.Attach());
        diag_.RxSwrDevice = rxSlave_.Device();
    }
    return status == HwStatus::Ok && HsLoad(abort) ? HwStatus::Aborted : status;
}

HwStatus HeadphonesHw::StartCodecAndPort()
{
    WcdId id = {};
    HwStatus status = Lpass(HeadsetStep::CodecId, codec_.ReadId(&id));
    if (status != HwStatus::Ok) return status;
    diag_.CodecId = WcdChip(id);
    diag_.Variant = WcdVariant(id);

    status = Lpass(HeadsetStep::CodecInit, codec_.Init());
    if (status == HwStatus::Ok) {
        codecHphOn_ = true;
        status = Lpass(HeadsetStep::HphEnable, codec_.EnableHeadphones(kWcdHphDefaultGain));
    }
    if (status != HwStatus::Ok) return status;

    const EPI_PCM_FORMAT format = {kSampleRate, kChannels, 16};
    EpiQ6Apr* apr = &hub_->Apr();
    if (!Apr(HeadsetStep::AfeConfig, EpiAfeConfigCodecDma(apr, kActiveAudioSocProfile.hphRxDmaPortId, &format, kActiveAudioSocProfile.hphMaskStereo)))
        return HwStatus::PortFailed;
    const EPI_APR_STATUS started = EpiAfePortStart(apr, kActiveAudioSocProfile.hphRxDmaPortId);
    portStarted_ = HsMayHaveRun(started);
    if (!Apr(HeadsetStep::AfeStart, started)) return HwStatus::PortFailed;

    status = Lpass(HeadsetStep::RxInterp, rx_.EnableInterpolators(false));
    if (status == HwStatus::Ok) {
        rxPortsOn_ = true;
        status = Lpass(HeadsetStep::RxSwrPorts, rxSlave_.EnablePorts(false));
    }
    return status;
}

HwStatus HeadphonesHw::OpenStream(const volatile LONG* abort)
{
    const EPI_PCM_FORMAT format = {kSampleRate, kChannels, 16};
    if (HsLoad(abort)) return HwStatus::Aborted;
    EpiQ6Apr* apr = &hub_->Apr();
    const EPI_APR_STATUS opened = EpiAsmOpenWrite(apr, kHeadphonesSession, kHphStream, format.BitsPerSample, TRUE);
    asmOpened_ = HsMayHaveRun(opened);
    if (!Apr(HeadsetStep::AsmOpen, opened)) return HwStatus::StreamFailed;

    if (!SmmuStill(HeadsetStep::SmmuAtMap)) return HwStatus::SmmuUnsafe;
    const EPI_ASM_MAP_REGION region = {static_cast<UINT32>(dspAddress_), static_cast<UINT32>(dspAddress_ >> 32), kHphRingBytes};
    if (region.AddrMsw != 1) return HwStatus::SmmuUnsafe;
    const EPI_APR_STATUS mapped = EpiAsmMapRegions(apr, &region, 1, &mapHandle_);
    mapSent_ = everMapped_ = HsMayHaveRun(mapped);
    if (!Apr(HeadsetStep::AsmMap, mapped)) return HwStatus::StreamFailed;
    if (!SmmuStill(HeadsetStep::SmmuMapped)) return HwStatus::MemoryFault;

    if (!Apr(HeadsetStep::AsmFormat, EpiAsmSetPcmFormat(apr, kHeadphonesSession, kHphStream, &format, TRUE)))
        return HwStatus::StreamFailed;
    EPI_APR_STATUS routed = EpiAdmOpen(apr, kActiveAudioSocProfile.hphRxDmaPortId, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_);
    if (routed == EPI_APR_DSP_ERROR)
        routed = EpiAdmOpenV8(apr, kActiveAudioSocProfile.hphRxDmaPortId, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_);
    if (!Apr(HeadsetStep::AdmOpen, routed)) return HwStatus::StreamFailed;
    if (!Apr(HeadsetStep::AdmMatrix, EpiAdmMatrixMap(apr, kHeadphonesSession, &copp_, 1))) return HwStatus::StreamFailed;
    if (!Apr(HeadsetStep::AsmRun, EpiAsmRun(apr, kHeadphonesSession, kHphStream))) return HwStatus::StreamFailed;
    return HwStatus::Ok;
}

HwStatus HeadphonesHw::Prime(UINT32 depth, const volatile LONG* abort)
{
    diag_.Step = HeadsetStep::Prime;
    diag_.Code = 0;
    RtlZeroMemory(stage_, periodFrames_ * kChannels * sizeof(INT32));
    for (UINT32 i = 0; i < depth; ++i)
        if (!Submit(i)) return HwStatus::WriteFailed;

    diag_.Step = HeadsetStep::FirstRead;
    const UINT64 begin = HsNowMs();
    while (!HsLoad(&done_)) {
        const HwStatus health = Health();
        if (health != HwStatus::Ok) return health;
        if (HsLoad(abort)) return HwStatus::Aborted;
        if (HsNowMs() - begin >= kHsFirstIoMs) return HwStatus::Stalled;
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>(kHsWaitSliceMs) * 10000;
        (void)KeWaitForSingleObject(wake_, Executive, KernelMode, FALSE, &due);
    }
    return SmmuStill(HeadsetStep::SmmuFirstRead) ? HwStatus::Ok : HwStatus::MemoryFault;
}

void HeadphonesHw::Stop()
{
    if (!ring_ && !joined_ && !fsaSwitched_) return;
    const UINT64 begin = HsNowMs();
    diag_.LastWriteStatus = static_cast<UINT32>(HsLoad(&lastWriteStatus_));
    if (registersOpen_) (void)rx_.Mute();
    if (codecHphOn_) (void)codec_.DisableHeadphones();
    codecHphOn_ = false;
    CloseStream();
    StopPort();
    StopBus();
    PowerOff();
    if (fsaSwitched_) {
        (void)fsa_.RestoreUsb();
        fsaSwitched_ = false;
    }
    if (fsaBus_.Connected()) fsaBus_.Close();
    if (joined_) diag_.Release = hub_->Release(this);
    joined_ = false;
    FreeRing();
    diag_.StopMs = static_cast<UINT32>(HsNowMs() - begin);
}

void HeadphonesHw::CloseStream()
{
    bool closed = true;
    bool unmapped = true;
    if (asmOpened_) {
        EPI_APR_HDR packet;
        closed = Command(&packet, EpiAprBuildSimple(&packet, sizeof(packet), EPI_APR_SVC_ASM, kHphStreamPort, kHphStreamPort, EPI_ASM_STREAM_CMD_CLOSE));
    }
    if (mapHandle_) {
        EPI_PKT_ASM_UNMAP_REGIONS packet;
        unmapped = Command(&packet, EpiAsmBuildUnmapRegions(&packet, sizeof(packet), mapHandle_));
    }
    if (copp_ != EPI_ADM_INVALID_COPP_ID) {
        EPI_APR_HDR packet;
        (void)Command(&packet, EpiAdmBuildClose(&packet, sizeof(packet), kActiveAudioSocProfile.hphRxDmaPortId, copp_));
    }
    if (mapSent_ && mapHandle_ && closed && unmapped) mapSent_ = false;
    asmOpened_ = false;
    mapHandle_ = 0;
    copp_ = EPI_ADM_INVALID_COPP_ID;
}

void HeadphonesHw::StopPort()
{
    if (portStarted_) {
        EPI_PKT_AFE_PORT packet;
        (void)Command(&packet, EpiAfeBuildPortCmd(&packet, sizeof(packet), kActiveAudioSocProfile.hphRxDmaPortId, EPI_AFE_PORT_CMD_DEVICE_STOP));
    }
    portStarted_ = false;
}

void HeadphonesHw::StopBus()
{
    if (registersOpen_) rx_.DisableInterpolators();
    if (rxPortsOn_) (void)rxSlave_.DisablePorts();
    if (resetTouched_) (void)ResetPin(false);
    if (rxSwrStarted_) rxSwr_.Stop();
    if (txSwrStarted_) txSwr_.Stop();
    if (registersOpen_) {
        (void)rx_.Teardown();
        (void)tx_.Teardown();
    }
    if (resetTouched_) reset_.Restore();
    resetMmio_.Unmap();
    lpass_.Close();
    registersOpen_ = resetTouched_ = txSwrStarted_ = rxSwrStarted_ = rxPortsOn_ = false;
}

void HeadphonesHw::PowerOff()
{
    InterlockedExchange(&powered_, 0);
    EPI_PKT_AFE_CLOCK_SET clock;
    if (rxNplOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_RX_CORE_NPL_MCLK, 0));
    if (rxMclkOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_RX_CORE_MCLK, 0));
    if (txNplOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0));
    if (txMclkOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_TX_CORE_MCLK, 0));
    EPI_PKT_AFE_HW_DEVOTE devote;
    const bool dcodec = dcodecHandle_ && Command(&devote, EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_DCODEC, dcodecHandle_));
    const bool macro = macroHandle_ && Command(&devote, EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_MACRO, macroHandle_));
    if (macroVoted_ || dcodecVoted_) {
        const bool lost = hub_->Lost(this);
        diag_.VotesLeft = lost ? 0 : (macroVoted_ && !macro ? 1u : 0u) | (dcodecVoted_ && !dcodec ? 2u : 0u);
    }
    macroVoted_ = dcodecVoted_ = txMclkOn_ = txNplOn_ = rxMclkOn_ = rxNplOn_ = false;
    macroHandle_ = dcodecHandle_ = 0;
}

void HeadphonesHw::FreeRing()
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
    else MmFreeContiguousMemorySpecifyCache(ring_, kHphRingBytes, MmWriteCombined);
    ring_ = nullptr;
    mapSent_ = false;
    everMapped_ = false;
    dspAddress_ = 0;
}

// =======================================================================================
// HeadsetMicHw (Session 2, AMIC2 -> ADC2 INP2, BIAS2 2.70 V, SWR_MIC1 -> DEC1 on 0xB037)
// =======================================================================================

void HeadsetMicHw::OnAprLost()
{
    InterlockedExchange(&powered_, 0);
    KeSetEvent(wake_, IO_NO_INCREMENT, FALSE);
}

bool HeadsetMicHw::MayTouch(void* context)
{
    const auto* self = static_cast<const HeadsetMicHw*>(context);
    return HsLoad(&self->powered_) != 0 && !self->hub_->Lost(self);
}

void HeadsetMicHw::OnReadDone(UINT32 token, const EPI_ASM_EVENT_READ_DONE_V2& event)
{
    if (!HsLoad(&active_)) return;
    const UINT32 done = static_cast<UINT32>(HsLoad(&done_));
    const UINT32 slot = token % kHsMicSlots;
    const UINT64 address = static_cast<UINT64>(event.AddrMsw) << 32 | event.AddrLsw;
    if (event.Status == 0 && token == (done & ~EPI_APR_TOKEN_SYNC) && address == dspAddress_ + slot * kHsMicSlotBytes &&
        event.MemMapHandle == mapHandle_ && event.Offset <= periodBytes_ && event.EncodedBytes <= periodBytes_ - event.Offset &&
        event.EncodedBytes != 0 && (event.Offset & 1) == 0 && (event.EncodedBytes & 1) == 0) {
        period_[slot].Offset = event.Offset;
        period_[slot].Bytes = event.EncodedBytes;
        InterlockedIncrement(&done_);
    } else {
        InterlockedIncrement(&errors_);
    }
    KeSetEvent(wake_, IO_NO_INCREMENT, FALSE);
}

UINT32 HeadsetMicHw::Completed() { return static_cast<UINT32>(HsLoad(&done_)); }

HwStatus HeadsetMicHw::Poll(bool* settled)
{
    *settled = false;
    if (hub_->Lost(this)) return HwStatus::Disconnected;
    if (HsLoad(&errors_)) return HwStatus::WriteFailed;
    const UINT64 elapsed = HsNowMs() - inputAt_;
    if (!unmuted_ && elapsed >= kMicUnmuteMs) {
        if (!LpassOk(tx_.Unmute())) return HwStatus::CodecFailed;
        unmuted_ = true;
    }
    if (!highPassDone_ && elapsed >= kMicSettleMs) {
        if (!LpassOk(tx_.SettleHighPass())) return HwStatus::CodecFailed;
        highPassDone_ = true;
    }
    *settled = highPassDone_ && elapsed >= kHsMicOpenMs;
    return HwStatus::Ok;
}

HwStatus HeadsetMicHw::Read(UINT32 sequence, INT16* samples)
{
    const UINT32 index = sequence % kHsMicSlots;
    UINT8* const slot = ring_ + index * kHsMicSlotBytes;
    const auto p = period_[index];
    _DataSynchronizationBarrier();
    const bool lost = HsStillFill(slot + p.Offset, p.Bytes & ~3u);
    const bool stray = !HsStillFill(slot + periodBytes_, 64) || !HsStillFill(slot + kHsMicSlotBytes - 64, 64);
    if (lost || stray) return HwStatus::MemoryFault;
    RtlCopyMemory(samples, slot + p.Offset, p.Bytes);
    RtlZeroMemory(reinterpret_cast<UINT8*>(samples) + p.Bytes, periodBytes_ - p.Bytes);
    RtlFillMemory(slot, kHsMicSlotBytes, kHsMicFill);
    return HwStatus::Ok;
}

bool HeadsetMicHw::Submit(UINT32 sequence)
{
    _DataSynchronizationBarrier();
    return EpiAsmRead(&hub_->Apr(), kHsMicSession, kHsMicStream, mapHandle_,
                      dspAddress_ + (sequence % kHsMicSlots) * kHsMicSlotBytes,
                      periodBytes_, sequence & ~EPI_APR_TOKEN_SYNC) == EPI_APR_OK;
}

HwStatus HeadsetMicHw::Start(const MicStart& start, const volatile LONG* abort)
{
    if (!Enabled()) return HwStatus::WrongHardware;
    HwStatus status = DoStart(start, abort);
    if (status != HwStatus::Ok) {
        Stop();
        return status;
    }
    return status;
}

HwStatus HeadsetMicHw::DoStart(const MicStart& start, const volatile LONG* abort)
{
    if (start.Channels != 1 || !start.PeriodFrames || start.PeriodFrames > kPeriodFramesMax ||
        start.PeriodFrames % kMicPeriodStep || !start.Depth || start.Depth > kMicDepth || start.AnalogGain > kMicGainMax)
        return HwStatus::StreamFailed;
    periodBytes_ = start.PeriodFrames * sizeof(INT16);

    SmmuRead(&smmuBefore_);
    if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;
    if (!AllocateRing()) return HwStatus::NoMemory;

    InterlockedExchange(&powered_, 0);
    InterlockedExchange(&active_, 0);
    InterlockedExchange(&done_, 0);
    InterlockedExchange(&errors_, 0);
    slowDsp_ = false;
    joined_ = true;
    AprAcquire res;
    const NTSTATUS acq = hub_->Acquire(this, kHsMicSession, abort, &res);
    if (!NT_SUCCESS(acq)) return acq == STATUS_CANCELLED ? HwStatus::Aborted : HwStatus::NoTransport;

    EpiQ6Apr* apr = &hub_->Apr();
    EPI_APR_STATUS st = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &macroHandle_);
    macroVoted_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK) return HwStatus::PowerFailed;
    st = EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &dcodecHandle_);
    dcodecVoted_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK) return HwStatus::PowerFailed;
    st = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, kActiveAudioSocProfile.micClkHz);
    mclkOn_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK) return HwStatus::PowerFailed;
    st = EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, kActiveAudioSocProfile.micClkHz);
    nplOn_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK) return HwStatus::PowerFailed;
    InterlockedExchange(&powered_, 1);

    if (!NT_SUCCESS(lpass_.Open(LpassAccess::Full))) return HwStatus::CodecFailed;
    registersOpen_ = true;
    LpassTxVersion ver;
    if (!LpassOk(tx_.CheckVersion(&ver)) || !LpassOk(tx_.EnablePins()) || !LpassOk(tx_.EnableClocks()) || !LpassOk(swr_.Identify()))
        return HwStatus::CodecFailed;
    if (!NT_SUCCESS(resetMmio_.Map(true))) return HwStatus::PinsFailed;
    resetTouched_ = true;
    if (!reset_.SetRunning(false)) return HwStatus::PinsFailed;
    delay_.StallUs(reset_.kResetHoldUs);
    if (!LpassOk(tx_.DisableSwrGate())) return HwStatus::CodecFailed;
    swrStarted_ = true;
    if (!LpassOk(swr_.Start())) return HwStatus::CodecFailed;
    if (!reset_.SetRunning(true)) return HwStatus::PinsFailed;
    delay_.SleepMs(kWcdEnumerationMs);
    if (!LpassOk(codec_.Attach())) return HwStatus::CodecFailed;
    codecTouched_ = true;
    if (!LpassOk(codec_.Init()) || !LpassOk(codec_.EnableHeadsetMicBias()) ||
        !LpassOk(codec_.EnableHeadsetMicConverter(start.AnalogGain)))
        return HwStatus::CodecFailed;

    // Route AMIC2 -> ADC2 -> DP1 ch2 -> SWR_MIC1 -> DEC1 -> TX_CDC_DMA_TX_3 (0xB037, mask 0x0002).
    const EPI_PCM_FORMAT format = {kSampleRate, 1, 16};
    if (EpiAfeConfigCodecDma(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &format, kActiveAudioSocProfile.micMaskMono) != EPI_APR_OK)
        return HwStatus::PortFailed;
    st = EpiAfePortStart(apr, kActiveAudioSocProfile.boleroTxDmaPortId);
    portStarted_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK) return HwStatus::PortFailed;

    unmuted_ = false;
    highPassDone_ = false;
    const uint32_t swrMic = 1;          // SWR_MIC1 (DP1 ch2)
    if (!LpassOk(tx_.EnableDecimators(&swrMic, 1))) return HwStatus::CodecFailed;
    inputAt_ = HsNowMs();
    portsOn_ = true;
    if (!LpassOk(codec_.EnableHeadsetMicPort())) return HwStatus::CodecFailed;

    st = EpiAsmOpenRead(apr, kHsMicSession, kHsMicStream, 16);
    asmOpened_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK || EpiAsmSetPcmEncoder(apr, kHsMicSession, kHsMicStream, &format) != EPI_APR_OK)
        return HwStatus::StreamFailed;
    const EPI_ASM_MAP_REGION region = {static_cast<UINT32>(dspAddress_), static_cast<UINT32>(dspAddress_ >> 32), kHsMicRingBytes};
    st = EpiAsmMapRegions(apr, &region, 1, &mapHandle_);
    mapSent_ = everMapped_ = HsMayHaveRun(st);
    if (st != EPI_APR_OK) return HwStatus::StreamFailed;
    st = EpiAdmOpen(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_, EPI_ADM_PATH_LIVE_REC);
    if (st == EPI_APR_DSP_ERROR)
        st = EpiAdmOpenV8(apr, kActiveAudioSocProfile.boleroTxDmaPortId, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp_, EPI_ADM_PATH_LIVE_REC);
    if (st != EPI_APR_OK || EpiAdmMatrixMap(apr, kHsMicSession, &copp_, 1, EPI_ADM_MATRIX_ID_AUDIO_TX) != EPI_APR_OK)
        return HwStatus::StreamFailed;

    InterlockedExchange(&active_, 1);
    for (UINT32 i = 0; i < start.Depth; ++i)
        if (!Submit(i)) return HwStatus::WriteFailed;
    if (EpiAsmRun(apr, kHsMicSession, kHsMicStream) != EPI_APR_OK) return HwStatus::StreamFailed;

    const UINT64 begin = HsNowMs();
    while (!HsLoad(&done_)) {
        if (hub_->Lost(this)) return HwStatus::Disconnected;
        if (HsLoad(&errors_)) return HwStatus::WriteFailed;
        if (HsLoad(abort)) return HwStatus::Aborted;
        if (HsNowMs() - begin >= kHsFirstIoMs) return HwStatus::Stalled;
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>(kHsWaitSliceMs) * 10000;
        (void)KeWaitForSingleObject(wake_, Executive, KernelMode, FALSE, &due);
    }
    return HwStatus::Ok;
}

bool HeadsetMicHw::AllocateRing()
{
    PHYSICAL_ADDRESS low, high, boundary;
    low.QuadPart = 0;
    high.QuadPart = 0xFFFFFFFF;
    boundary.QuadPart = 0;
    void* memory = MmAllocateContiguousMemorySpecifyCache(kHsMicAllocBytes, low, high, boundary, MmWriteCombined);
    if (!memory) return false;
    const UINT64 pa = static_cast<UINT64>(MmGetPhysicalAddress(memory).QuadPart);
    if (pa == 0 || (pa & 0xFFF) != 0 || pa + kHsMicAllocBytes > 0x100000000ull) {
        MmFreeContiguousMemorySpecifyCache(memory, kHsMicAllocBytes, MmWriteCombined);
        return false;
    }
    RtlFillMemory(memory, kHsMicAllocBytes, kHsMicFill);
    memory_ = static_cast<UINT8*>(memory);
    ring_ = memory_ + kHsMicGuardBytes;
    dspAddress_ = (pa + kHsMicGuardBytes) | kDspSidBit;
    return true;
}

void HeadsetMicHw::Stop()
{
    if (!memory_ && !joined_) return;
    InterlockedExchange(&active_, 0);
    CloseStream();
    StopPort();
    StopBus();
    PowerOff();
    if (joined_) (void)hub_->Release(this);
    joined_ = false;
    FreeRing();
}

void HeadsetMicHw::CloseStream()
{
    bool closed = true, unmapped = true;
    if (asmOpened_) {
        EPI_APR_HDR packet;
        closed = Command(&packet, EpiAprBuildSimple(&packet, sizeof(packet), EPI_APR_SVC_ASM, kHsMicStreamPort, kHsMicStreamPort, EPI_ASM_STREAM_CMD_CLOSE));
    }
    if (mapHandle_) {
        EPI_PKT_ASM_UNMAP_REGIONS packet;
        unmapped = Command(&packet, EpiAsmBuildUnmapRegions(&packet, sizeof(packet), mapHandle_));
    }
    if (copp_ != EPI_ADM_INVALID_COPP_ID) {
        EPI_APR_HDR packet;
        (void)Command(&packet, EpiAdmBuildClose(&packet, sizeof(packet), kActiveAudioSocProfile.boleroTxDmaPortId, copp_));
    }
    if (mapSent_ && mapHandle_ && closed && unmapped) mapSent_ = false;
    asmOpened_ = false;
    mapHandle_ = 0;
    copp_ = EPI_ADM_INVALID_COPP_ID;
}

void HeadsetMicHw::StopPort()
{
    if (portStarted_) {
        EPI_PKT_AFE_PORT packet;
        (void)Command(&packet, EpiAfeBuildPortCmd(&packet, sizeof(packet), kActiveAudioSocProfile.boleroTxDmaPortId, EPI_AFE_PORT_CMD_DEVICE_STOP));
    }
    portStarted_ = false;
}

void HeadsetMicHw::StopBus()
{
    if (registersOpen_) tx_.DisableDecimators();
    if (portsOn_) (void)codec_.DisablePorts();
    if (codecTouched_) (void)codec_.DisableHeadsetMicAnalog();
    if (resetTouched_) {
        (void)reset_.SetRunning(false);
        delay_.StallUs(reset_.kResetHoldUs);
    }
    if (swrStarted_) swr_.Stop();
    if (registersOpen_) (void)tx_.Teardown();
    if (resetTouched_) reset_.Restore();
    resetMmio_.Unmap();
    lpass_.Close();
    registersOpen_ = resetTouched_ = swrStarted_ = codecTouched_ = portsOn_ = false;
}

void HeadsetMicHw::PowerOff()
{
    InterlockedExchange(&powered_, 0);
    EPI_PKT_AFE_CLOCK_SET clock;
    if (nplOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0));
    if (mclkOn_) (void)Command(&clock, EpiAfeBuildClockSet(&clock, sizeof(clock), EPI_AFE_CLK_TX_CORE_MCLK, 0));
    EPI_PKT_AFE_HW_DEVOTE devote;
    if (dcodecHandle_) (void)Command(&devote, EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_DCODEC, dcodecHandle_));
    if (macroHandle_) (void)Command(&devote, EpiAfeBuildHwDevote(&devote, sizeof(devote), EPI_AFE_HW_BLOCK_MACRO, macroHandle_));
    macroVoted_ = dcodecVoted_ = mclkOn_ = nplOn_ = false;
    macroHandle_ = dcodecHandle_ = 0;
}

void HeadsetMicHw::FreeRing()
{
    if (!memory_) return;
    SmmuState after;
    SmmuRead(&after);
    _DataSynchronizationBarrier();
    const bool guards = HsStillFill(memory_, kHsMicGuardBytes) && HsStillFill(ring_ + kHsMicRingBytes, kHsMicGuardBytes);
    const bool keep = mapSent_ || (everMapped_ && (!guards || !SmmuUnchanged(smmuBefore_, after)));
    if (!keep) MmFreeContiguousMemorySpecifyCache(memory_, kHsMicAllocBytes, MmWriteCombined);
    memory_ = nullptr;
    ring_ = nullptr;
    mapSent_ = everMapped_ = false;
    dspAddress_ = 0;
}

} // namespace audio
} // namespace epi
