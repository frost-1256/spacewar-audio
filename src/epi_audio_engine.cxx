// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_audio_engine.hxx"

namespace epi {
namespace audio {

RingPlan PlanRing(UINT32 requestedBytes, UINT32 notifications, UINT32 bitsPerSample)
{
    if (bitsPerSample != 16 && bitsPerSample != 32) return {};
    return PlanFrames(requestedBytes, notifications, PcmFrameBytes(bitsPerSample), kPeriodFramesStep);
}

void AudioEngine::Init(IAudioPlatform* platform, ISpeakerHw* hw, const VolumeState* volume)
{
    platform_ = platform;
    hw_ = hw;
    volume_ = volume;
}

bool AudioEngine::SetFormat(UINT32 bitsPerSample)
{
    return (bitsPerSample == 16 || bitsPerSample == 32) && ChangeFormat({kChannels, bitsPerSample});
}

// ---------------------------------------------------------------------------------------
// Pump
// ---------------------------------------------------------------------------------------
UINT32 AudioEngine::Pump()
{
    const UINT64 now = platform_->NowUs();
    switch (mode_) {
    case Mode::Idle: return Begin(now);
    case Mode::Streaming: return Stream(now);
    case Mode::Faulted: return Drop(now);
    }
    return kPumpForever;
}

UINT32 AudioEngine::Begin(UINT64 now)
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
        active_ = plan_;
        activeGeneration_ = generation_;
    }
    config_ = platform_->ReadConfig();
    config_.CeilingNegDb = ClampCeiling(config_.CeilingNegDb);
    ceiling_ = CeilingGain(config_.CeilingNegDb);
    for (UINT32 c = 0; c < kChannels; ++c) {
        ramp_[c].Reset();
        last_[c] = 0;
    }
    protect_.Reset(config_.Protect, ceiling_);
    trail_ = 0;
    dataLast_ = false;

    const HwStart start = {active_.PeriodFrames, active_.Depth, config_.Receiver};
    const HwStatus status = hw_->Start(start, &abort_);
    if (status == HwStatus::Aborted) {
        mode_ = Mode::Idle;
        return 0;
    }
    if (status != HwStatus::Ok) return Fault(status);
    mode_ = Mode::Streaming;
    submitted_ = active_.Depth;
    completed_ = 0;
    progressAt_ = platform_->NowUs();
    stats_.Starts++;
    platform_->Report(EngineEvent::Started, HwStatus::Ok);
    return 0;
}

AudioEngine::Fill AudioEngine::FillPeriod(INT32* out, UINT64 now, UINT32 inFlight, UINT32* waitUs)
{
    const UINT32 frames = active_.PeriodFrames;
    Guard guard(platform_);
    if (leftRun_) {
        leftRun_ = false;
        PcmFadeOut(out, frames, last_);
        for (GainRamp& ramp : ramp_) ramp.Reset();
        trail_ = kTrailPeriods;
        dataLast_ = false;
        return Fill::Silence;
    }
    if (WantRun() && generation_ == activeGeneration_) {
        if (!clocking_) {
            StartClock(now);
            if (trail_) stats_.Resumes++;
            trail_ = 0;
        }
        if (now < readAt_) {
            // Waiting out the period in which the stream was paused: keep the ADSP fed.
            const bool silent = !ramp_[0].Target() && !ramp_[1].Target() && !last_[0] && !last_[1];
            if (inFlight > 1 || !silent) {
                *waitUs = static_cast<UINT32>(readAt_ - now);
                return Fill::Wait;
            }
            PcmSilence(out, frames);
            return Fill::Silence;
        }
        if (!inFlight && dataLast_) stats_.Underruns++;
        const bool notify = NextChunk(now);
        for (UINT32 c = 0; c < kChannels; ++c)
            ramp_[c].SetTarget(VolumeGain(volume_->Level[c], volume_->Mute[c] != 0, config_.CeilingNegDb));
        PcmConvert({ringBase_, ringBytes_, format_.Bits}, static_cast<UINT32>(base_ % ringBytes_), frames, ramp_, ceiling_, work_, last_);
        if (notify) SignalAll();
        stats_.Periods++;
        dataLast_ = true;
        return Fill::Data;
    }
    if (!trail_) return Fill::Nothing;
    trail_--;
    PcmSilence(out, frames);
    return Fill::Silence;
}

UINT32 AudioEngine::Stream(UINT64 now)
{
    const HwStatus health = hw_->Health();
    if (health != HwStatus::Ok) return Fault(health);

    const UINT32 done = hw_->Completed();
    if (done != completed_) {
        const UINT64 gap = now - progressAt_;
        if (gap > stats_.LongestGapUs) stats_.LongestGapUs = static_cast<UINT32>(gap);
        completed_ = done;
        progressAt_ = now;
    } else if (submitted_ != completed_ && now - progressAt_ >= kStallTimeoutUs) {
        return Fault(HwStatus::Stalled);
    }

    UINT32 wait = kPumpForever;
    while (submitted_ - completed_ < active_.Depth) {
        const UINT32 inFlight = submitted_ - completed_;
        INT32* const slot = hw_->Slot(submitted_);
        const Fill fill = FillPeriod(slot, now, inFlight, &wait);
        if (fill == Fill::Wait) break;
        if (fill == Fill::Nothing) {
            if (inFlight) break;
            if (now - progressAt_ < kDrainUs) return static_cast<UINT32>(kDrainUs - (now - progressAt_));
            hw_->Stop();
            mode_ = Mode::Idle;
            retries_ = 0;
            platform_->Report(EngineEvent::Stopped, HwStatus::Ok);
            return 0;                               // the client may want to run again
        }
        if (fill == Fill::Data) {
            // Without the lock. The slot is write-combined memory: written once, never read.
            const UINT32 samples = kChannels * active_.PeriodFrames;
            protect_.Process(work_, active_.PeriodFrames);
            for (UINT32 i = 0; i < samples; ++i) slot[i] = work_[i];
            for (UINT32 c = 0; c < kChannels; ++c) last_[c] = work_[samples - kChannels + c];
        } else {
            protect_.Rest(active_.PeriodFrames);
        }
        if (!hw_->Submit(submitted_)) {
            const HwStatus reason = hw_->Health();
            return Fault(reason != HwStatus::Ok ? reason : HwStatus::WriteFailed);
        }
        submitted_++;
        if (!inFlight) progressAt_ = now;           // the queue was empty: no gap
        now = platform_->NowUs();
    }
    if (submitted_ != completed_) {
        const UINT64 waited = now - progressAt_;
        const UINT32 left = waited < kStallTimeoutUs ? static_cast<UINT32>(kStallTimeoutUs - waited) : 0;
        if (left < wait) wait = left;
    }
    return wait;
}

UINT32 AudioEngine::Fault(HwStatus status)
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

// No hardware: pass the periods at the nominal rate, so that the client does not hang.
UINT32 AudioEngine::Drop(UINT64 now)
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
