// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_audio_engine.hxx"

namespace epi {
namespace audio {

class AudioEngine::Guard {
public:
    explicit Guard(IAudioPlatform* platform) : platform_(platform), state_(platform->Lock()) {}
    ~Guard() { platform_->Unlock(state_); }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;

private:
    IAudioPlatform* platform_;
    UINT8 state_;
};

// ---------------------------------------------------------------------------------------
// Sizes
// ---------------------------------------------------------------------------------------
RingPlan PlanRing(UINT32 requestedBytes, UINT32 notifications, UINT32 bitsPerSample)
{
    RingPlan plan = {};
    if ((bitsPerSample != 16 && bitsPerSample != 32) || !requestedBytes || notifications > 8) return plan;
    const UINT32 frameBytes = PcmFrameBytes(bitsPerSample);
    const UINT32 parts = notifications ? notifications : 1;

    UINT32 frames = requestedBytes / frameBytes + (requestedBytes % frameBytes ? 1 : 0);
    if (frames > kRingFramesMax) frames = kRingFramesMax;
    UINT32 part = (frames + parts - 1) / parts;
    const UINT32 smallest = parts == 1 ? 2 * kPeriodFramesMin : kPeriodFramesMin;
    if (part < smallest) part = smallest;

    // Every notification interval has to be a whole number of periods. Otherwise the
    // event would come after the engine has begun to read what the client writes next.
    // So take the split closest to 10 ms and round the interval up if it does not fit.
    UINT32 count = (part + kPeriodFramesDefault / 2) / kPeriodFramesDefault;
    if (count < (parts == 1 ? 2u : 1u)) count = parts == 1 ? 2 : 1;
    UINT32 period = 0;
    for (;; ++count) {
        const UINT32 unit = count * kPeriodFramesStep;
        period = (part + unit - 1) / unit * kPeriodFramesStep;
        if (period <= kPeriodFramesMax) break;
    }

    plan.Bytes = period * count * parts * frameBytes;
    plan.PeriodFrames = period;
    plan.Depth = (kQueueFrames + period - 1) / period;
    if (plan.Depth < kDepthMin) plan.Depth = kDepthMin;
    if (plan.Depth > kDepthMax) plan.Depth = kDepthMax;
    return plan;
}

// ---------------------------------------------------------------------------------------
// Client side
// ---------------------------------------------------------------------------------------
void AudioEngine::Init(IAudioPlatform* platform, ISpeakerHw* hw, const VolumeState* volume)
{
    platform_ = platform;
    hw_ = hw;
    volume_ = volume;
}

bool AudioEngine::SetFormat(UINT32 bitsPerSample)
{
    if (bitsPerSample != 16 && bitsPerSample != 32) return false;
    Guard guard(platform_);
    if (ring_.Base) return bitsPerSample == bits_;
    bits_ = bitsPerSample;
    return true;
}

bool AudioEngine::AttachRing(const void* base, const RingPlan& plan, UINT32 notifications)
{
    const UINT32 frameBytes = PcmFrameBytes(bits_);
    if (!base || !plan.Bytes || plan.Bytes % frameBytes || plan.PeriodFrames < kPeriodFramesMin ||
        plan.PeriodFrames > kPeriodFramesMax || plan.PeriodFrames * frameBytes > plan.Bytes ||
        plan.Depth < kDepthMin || plan.Depth > kDepthMax) return false;
    Guard guard(platform_);
    if (ring_.Base || state_ == StreamState::Run) return false;
    ring_.Base = static_cast<const UINT8*>(base);
    ring_.Bytes = plan.Bytes;
    ring_.BitsPerSample = bits_;
    plan_ = plan;
    notifyBytes_ = notifications ? plan.Bytes / notifications : 0;
    generation_++;
    base_ = 0;
    chunk_ = 0;
    elapsedUs_ = 0;
    return true;
}

void AudioEngine::DetachRing()
{
    Guard guard(platform_);
    if (WantRun()) LeaveRun();
    ring_ = {};
    notifyBytes_ = 0;
    base_ = 0;
    chunk_ = 0;
    elapsedUs_ = 0;
}

bool AudioEngine::AddEvent(void* event)
{
    if (!event) return false;
    Guard guard(platform_);
    void** free = nullptr;
    for (void*& slot : events_) {
        if (slot == event) return false;
        if (!slot && !free) free = &slot;
    }
    if (!free) return false;
    *free = event;
    return true;
}

bool AudioEngine::RemoveEvent(void* event)
{
    if (!event) return false;
    Guard guard(platform_);
    for (void*& slot : events_) {
        if (slot != event) continue;
        slot = nullptr;
        return true;
    }
    return false;
}

void AudioEngine::RemoveAllEvents()
{
    Guard guard(platform_);
    for (void*& slot : events_) slot = nullptr;
}

void AudioEngine::SignalAll()
{
    for (void* event : events_)
        if (event) platform_->SignalClient(event);
}

// Lock held. The position stops here and now; the pump does the rest.
void AudioEngine::LeaveRun()
{
    StopClock(platform_->NowUs());
    fadePending_ = true;
    InterlockedExchange(&abort_, 1);
    platform_->WakePump();
}

void AudioEngine::SetState(StreamState state)
{
    Guard guard(platform_);
    if (state == state_) return;
    const bool ran = WantRun();
    if (ran) LeaveRun();
    state_ = state;
    if (state == StreamState::Stop) {
        base_ = 0;
        chunk_ = 0;
        elapsedUs_ = 0;
    }
    if (!ran && WantRun()) platform_->WakePump();
}

void AudioEngine::SetPower(bool on)
{
    Guard guard(platform_);
    if (on == powered_) return;
    if (WantRun()) LeaveRun();
    powered_ = on;
    if (WantRun()) platform_->WakePump();
}

void AudioEngine::GetPosition(UINT64* play, UINT64* write)
{
    Guard guard(platform_);
    *play = 0;
    *write = 0;
    if (!ring_.Bytes) return;
    UINT64 elapsed = elapsedUs_;
    if (clocking_) {
        const UINT64 now = platform_->NowUs();
        elapsed = now > chunkStart_ ? now - chunkStart_ : 0;
    }
    UINT64 inside = chunk_;
    if (elapsed < ChunkUs()) inside = elapsed * (kSampleRate / 1000) / 1000 * PcmFrameBytes(bits_);
    if (inside > chunk_) inside = chunk_;
    *play = (base_ + inside) % ring_.Bytes;
    *write = (base_ + chunk_) % ring_.Bytes;
}

// ---------------------------------------------------------------------------------------
// Position clock. Lock held.
// ---------------------------------------------------------------------------------------
void AudioEngine::StartClock(UINT64 now)
{
    clocking_ = true;
    chunkStart_ = now - elapsedUs_;
    readAt_ = chunk_ ? chunkStart_ + ChunkUs() : now;
}

void AudioEngine::StopClock(UINT64 now)
{
    if (!clocking_) return;
    clocking_ = false;
    const UINT64 elapsed = now - chunkStart_;
    elapsedUs_ = elapsed < ChunkUs() ? static_cast<UINT32>(elapsed) : ChunkUs();
}

// The position enters the next period. True when it passes a notification boundary.
bool AudioEngine::NextChunk(UINT64 now)
{
    const UINT64 before = base_;
    base_ += chunk_;
    chunk_ = plan_.PeriodFrames * PcmFrameBytes(bits_);
    chunkStart_ = now;
    elapsedUs_ = 0;
    // The ADSP may return two periods at once. The client still gets half a period to
    // follow, and the queue absorbs the rest.
    readAt_ = now + ChunkUs() / 2;
    return notifyBytes_ && base_ / notifyBytes_ != before / notifyBytes_;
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
        fadePending_ = false;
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
    if (fadePending_) {
        fadePending_ = false;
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
        PcmConvert(ring_, static_cast<UINT32>(base_ % ring_.Bytes), frames, ramp_, ceiling_, work_, last_);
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
    {
        Guard guard(platform_);
        if (!WantRun() || fadePending_) {           // this Run is over, maybe a new one has begun
            fadePending_ = false;
            mode_ = Mode::Idle;
            retries_ = 0;
            return 0;
        }
        if (now < retryAt_) {
            if (!clocking_) StartClock(now);
            if (!chunk_ || now - chunkStart_ >= ChunkUs()) {
                // One period at a time. After a longer gap (the stall that led here) the
                // lost time is not made up: the client could not follow.
                const bool late = !chunk_ || now - chunkStart_ >= 2 * ChunkUs();
                if (NextChunk(late ? now : chunkStart_ + ChunkUs())) SignalAll();
                stats_.DroppedPeriods++;
            }
            wait = static_cast<UINT32>(chunkStart_ + ChunkUs() - now);
            const UINT64 retryIn = retryAt_ - now;
            if (retryIn < wait) wait = static_cast<UINT32>(retryIn);
        }
    }
    if (wait) return wait;
    retries_++;
    return Begin(now);
}

} // namespace audio
} // namespace epi
