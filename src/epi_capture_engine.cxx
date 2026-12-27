// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_capture_engine.hxx"

namespace epi {
namespace audio {

RingPlan PlanCaptureRing(UINT32 requestedBytes, UINT32 notifications, UINT32 channels)
{
    if (channels != 1 && channels != 2) return {};
    RingPlan plan = PlanFrames(requestedBytes, notifications, FrameBytes({channels, 16}), kMicPeriodStep);
    if (plan.Bytes) plan.Depth = kMicDepth;
    return plan;
}

void CaptureEngine::Init(IAudioPlatform* platform, IMicHw* hw, const VolumeState* volume)
{
    platform_ = platform;
    hw_ = hw;
    volume_ = volume;
}

bool CaptureEngine::SetFormat(UINT32 channels) { return (channels == 1 || channels == 2) && ChangeFormat({channels, 16}); }

CaptureStats CaptureEngine::Stats() const
{
    CaptureStats stats = stats_;
    for (UINT32 c = 0; c < kChannels; ++c) {
        stats.PeakAbs[c] = meter_[c].Peak();
        stats.RmsAbs[c] = meter_[c].Rms();
    }
    return stats;
}

UINT32 CaptureEngine::Pump()
{
    const UINT64 now = platform_->NowUs();
    switch (mode_) {
    case Mode::Idle: return Begin(now);
    case Mode::Streaming: return Stream(now);
    case Mode::Faulted: return Drop(now);
    }
    return kPumpForever;
}

UINT32 CaptureEngine::Begin(UINT64 now)
{
    {
        Guard guard(platform_);
        if (!WantRun()) {
            mode_ = Mode::Idle;
            retries_ = 0;
            return kPumpForever;
        }
        StopClock(now);                             // still set when a fault is retried
        leftRun_ = false;
        InterlockedExchange(&abort_, 0);
        active_ = {plan_.PeriodFrames, plan_.Depth, 1, 0, {}};
        channels_ = format_.Channels;
        activeGeneration_ = generation_;
    }
    config_ = platform_->ReadCaptureConfig();
    if (config_.AnalogGain > kMicGainMax) config_.AnalogGain = kMicGainMax;
    if (config_.BoostDb > kMicBoostMaxDb) config_.BoostDb = kMicBoostMaxDb;
    for (UINT32& input : config_.Input)
        if (!IsMicInput(input)) input = kMicInputDefault;
    active_.AnalogGain = config_.AnalogGain;
    active_.Input[0] = config_.Input[0];
    active_.Input[1] = config_.Input[1];
    if (channels_ == 2 && config_.Input[0] != config_.Input[1]) active_.Channels = 2;
    boost_ = pcmdetail::kBoost.Q12[config_.BoostDb];
    stats_.Config = config_;
    stats_.Channels = channels_;
    for (GainRamp& ramp : ramp_) ramp.Reset();
    for (MicMeter& meter : meter_) meter.Reset();
    settled_ = false;
    starved_ = false;

    const HwStatus status = hw_->Start(active_, &abort_);
    if (status == HwStatus::Aborted) {
        mode_ = Mode::Idle;
        return 0;
    }
    if (status != HwStatus::Ok) return Fault(status);
    mode_ = Mode::Streaming;
    submitted_ = active_.Depth;
    completed_ = 0;
    taken_ = 0;
    progressAt_ = platform_->NowUs();
    stats_.Starts++;
    platform_->Report(EngineEvent::Started, HwStatus::Ok);
    return 0;
}

bool CaptureEngine::Running()
{
    Guard guard(platform_);
    return WantRun() && !leftRun_ && generation_ == activeGeneration_;
}

UINT32 CaptureEngine::Finish()
{
    hw_->Stop();
    {
        Guard guard(platform_);
        leftRun_ = false;
    }
    mode_ = Mode::Idle;
    retries_ = 0;
    platform_->Report(EngineEvent::Stopped, HwStatus::Ok);
    return 0;                                       // the client may want to run again
}

// Takes the oldest returned period, delivers it or not, and hands its buffer back.
HwStatus CaptureEngine::Recycle(bool deliver, UINT64 now)
{
    HwStatus status = hw_->Read(taken_, work_);
    if (status != HwStatus::Ok) return status;
    taken_++;
    if (deliver) {
        // Without the lock, on ordinary memory.
        const UINT32 channels = channels_;
        const UINT32 frames = active_.PeriodFrames;
        if (channels > active_.Channels) DuplicateMono(work_, frames);
        for (UINT32 c = 0; c < channels && settled_; ++c) meter_[c].Add(work_ + c, frames, channels);
        INT32 gain[kChannels];
        bool muted[kChannels];
        for (UINT32 c = 0; c < kChannels; ++c) {
            const bool mute = volume_->Mute[c] != 0 || (channels == 1 && volume_->Mute[1] != 0);
            gain[c] = VolumeGain(volume_->Level[c], mute, 0);
            muted[c] = !settled_ || !gain[c];
        }
        ProcessMicPeriod(work_, frames, channels, ramp_, gain, muted, boost_);

        Guard guard(platform_);
        if (WantRun() && !leftRun_ && generation_ == activeGeneration_) {
            StorePeriod(work_);
            if (NextChunk(now)) SignalAll();
            stats_.Periods++;
            if (!settled_) stats_.SilentPeriods++;
        }
    } else {
        stats_.Overruns++;
    }
    if (hw_->Submit(submitted_)) {
        submitted_++;
        return HwStatus::Ok;
    }
    bool settled = false;
    status = hw_->Poll(&settled);
    return status != HwStatus::Ok ? status : HwStatus::WriteFailed;
}

UINT32 CaptureEngine::Stream(UINT64 now)
{
    if (!Running()) return Finish();
    const HwStatus health = hw_->Poll(&settled_);
    if (health != HwStatus::Ok) return Fault(health);

    const UINT32 done = hw_->Completed();
    if (done != completed_) {
        const UINT64 gap = now - progressAt_;
        if (gap > stats_.LongestGapUs) stats_.LongestGapUs = static_cast<UINT32>(gap);
        completed_ = done;
        progressAt_ = now;
        starved_ = false;
    } else if (now - progressAt_ >= kStallTimeoutUs) {
        return Fault(HwStatus::Stalled);
    }
    if (done == submitted_ && !starved_) {          // the ADSP had nowhere to write to
        starved_ = true;
        stats_.Overruns++;
    }

    // After a long delay of this thread: the client goes on with the newest data.
    while (completed_ - taken_ > kMicBacklogMax) {
        const HwStatus status = Recycle(false, now);
        if (status != HwStatus::Ok) return Fault(status);
    }
    while (completed_ != taken_) {
        {
            Guard guard(platform_);
            if (WantRun() && !clocking_) StartClock(now);
            if (now < readAt_) return static_cast<UINT32>(readAt_ - now);
        }
        const HwStatus status = Recycle(true, now);
        if (status != HwStatus::Ok) return Fault(status);
        now = platform_->NowUs();
        if (!Running()) return Finish();
    }
    const UINT64 waited = now - progressAt_;
    return waited < kStallTimeoutUs ? static_cast<UINT32>(kStallTimeoutUs - waited) : 0;
}

UINT32 CaptureEngine::Fault(HwStatus status)
{
    hw_->Stop();                                    // does nothing after a failed Start()
    mode_ = Mode::Faulted;
    stats_.Faults++;
    stats_.LastFault = status;
    retryAt_ = ~0ull;
    if (HwRetryable(status) && retries_ < kRetryLimit)
        retryAt_ = platform_->NowUs() + (static_cast<UINT64>(kRetryFirstUs) << (2 * retries_));
    platform_->Report(EngineEvent::Fault, status);
    return 0;
}

// No hardware: silence at the nominal rate, so that the client does not hang.
UINT32 CaptureEngine::Drop(UINT64 now)
{
    UINT32 wait = 0;
    if (!PassPeriod(now, retryAt_, &wait, &stats_.DroppedPeriods)) {
        mode_ = Mode::Idle;
        retries_ = 0;
        return 0;
    }
    if (wait) return wait;
    retries_++;
    return Begin(now);
}

} // namespace audio
} // namespace epi
