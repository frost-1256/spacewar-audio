// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_stream_client.hxx"

namespace epi {
namespace audio {

RingPlan PlanFrames(UINT32 requestedBytes, UINT32 notifications, UINT32 frameBytes, UINT32 step)
{
    RingPlan plan = {};
    if (!frameBytes || !step || !requestedBytes || notifications > 8) return plan;
    const UINT32 parts = notifications ? notifications : 1;

    UINT32 frames = requestedBytes / frameBytes + (requestedBytes % frameBytes ? 1 : 0);
    if (frames > kRingFramesMax) frames = kRingFramesMax;
    UINT32 part = (frames + parts - 1) / parts;
    const UINT32 smallest = parts == 1 ? 2 * kPeriodFramesMin : kPeriodFramesMin;
    if (part < smallest) part = smallest;

    // Every notification interval has to be a whole number of periods. Otherwise the
    // event would come after the engine has begun with the data of the next interval.
    //
    // The size has to be the requested one whenever that is possible: Windows rounds the
    // buffer of an exclusive stream to whole pages and fails IAudioClient::Initialize()
    // with ERROR_GEN_FAILURE when it gets another size. So take the exact split closest to
    // 10 ms, and round the interval up only when there is none.
    const UINT32 fewest = parts == 1 ? 2 : 1;
    UINT32 count = 0;
    UINT32 period = 0;
    UINT32 best = 0xFFFFFFFF;
    for (UINT32 n = fewest; part / n >= kPeriodFramesMin; ++n) {
        const UINT32 exact = part / n;
        if (exact * n != part || exact % step || exact > kPeriodFramesMax) continue;
        const UINT32 distance = exact > kPeriodFramesDefault ? exact - kPeriodFramesDefault : kPeriodFramesDefault - exact;
        if (distance >= best) continue;
        best = distance;
        count = n;
        period = exact;
    }
    if (!count) {
        count = (part + kPeriodFramesDefault / 2) / kPeriodFramesDefault;
        if (count < fewest) count = fewest;
        for (;; ++count) {
            const UINT32 unit = count * step;
            period = (part + unit - 1) / unit * step;
            if (period <= kPeriodFramesMax) break;
        }
    }

    plan.Bytes = period * count * parts * frameBytes;
    plan.PeriodFrames = period;
    plan.Depth = (kQueueFrames + period - 1) / period;
    if (plan.Depth < kDepthMin) plan.Depth = kDepthMin;
    if (plan.Depth > kDepthMax) plan.Depth = kDepthMax;
    return plan;
}

// ---------------------------------------------------------------------------------------
// Client calls
// ---------------------------------------------------------------------------------------
bool RingClient::ChangeFormat(const StreamFormat& format)
{
    Guard guard(platform_);
    if (ringBase_) return format.Channels == format_.Channels && format.Bits == format_.Bits;
    format_ = format;
    return true;
}

bool RingClient::AttachRing(void* base, const RingPlan& plan, UINT32 notifications)
{
    const UINT32 frameBytes = FrameBytes(format_);
    if (!base || !plan.Bytes || plan.Bytes % frameBytes || plan.PeriodFrames < kPeriodFramesMin ||
        plan.PeriodFrames > kPeriodFramesMax || plan.PeriodFrames * frameBytes > plan.Bytes ||
        plan.Depth < kDepthMin || plan.Depth > kDepthMax) return false;
    Guard guard(platform_);
    if (ringBase_ || state_ == StreamState::Run) return false;
    ringBase_ = static_cast<UINT8*>(base);
    ringBytes_ = plan.Bytes;
    plan_ = plan;
    notifyBytes_ = notifications ? plan.Bytes / notifications : 0;
    generation_++;
    base_ = 0;
    chunk_ = 0;
    elapsedUs_ = 0;
    return true;
}

void RingClient::DetachRing()
{
    Guard guard(platform_);
    if (WantRun()) LeaveRun();
    ringBase_ = nullptr;
    ringBytes_ = 0;
    notifyBytes_ = 0;
    base_ = 0;
    chunk_ = 0;
    elapsedUs_ = 0;
}

bool RingClient::AddEvent(void* event)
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

bool RingClient::RemoveEvent(void* event)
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

void RingClient::RemoveAllEvents()
{
    Guard guard(platform_);
    for (void*& slot : events_) slot = nullptr;
}

void RingClient::SignalAll()
{
    for (void* event : events_)
        if (event) platform_->SignalClient(event);
}

// The position stops here and now; the pump does the rest.
void RingClient::LeaveRun()
{
    StopClock(platform_->NowUs());
    leftRun_ = true;
    InterlockedExchange(&abort_, 1);
    platform_->WakePump();
}

void RingClient::SetState(StreamState state)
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

void RingClient::SetPower(bool on)
{
    Guard guard(platform_);
    if (on == powered_) return;
    if (WantRun()) LeaveRun();
    powered_ = on;
    if (WantRun()) platform_->WakePump();
}

void RingClient::GetPosition(UINT64* play, UINT64* write)
{
    Guard guard(platform_);
    *play = 0;
    *write = 0;
    if (!ringBytes_) return;
    UINT64 elapsed = elapsedUs_;
    if (clocking_) {
        const UINT64 now = platform_->NowUs();
        elapsed = now > chunkStart_ ? now - chunkStart_ : 0;
    }
    UINT64 inside = chunk_;
    if (elapsed < ChunkUs()) inside = elapsed * (kSampleRate / 1000) / 1000 * FrameBytes(format_);
    if (inside > chunk_) inside = chunk_;
    *play = (base_ + inside) % ringBytes_;
    *write = capture_ ? *play : (base_ + chunk_) % ringBytes_;
}

// ---------------------------------------------------------------------------------------
// Position clock. Lock held.
// ---------------------------------------------------------------------------------------
void RingClient::StartClock(UINT64 now)
{
    clocking_ = true;
    chunkStart_ = now - elapsedUs_;
    readAt_ = chunk_ ? chunkStart_ + ChunkUs() : now;
}

void RingClient::StopClock(UINT64 now)
{
    if (!clocking_) return;
    clocking_ = false;
    const UINT64 elapsed = now - chunkStart_;
    elapsedUs_ = elapsed < ChunkUs() ? static_cast<UINT32>(elapsed) : ChunkUs();
}

bool RingClient::NextChunk(UINT64 now)
{
    const UINT64 before = base_;
    base_ += chunk_;
    chunk_ = PeriodBytes();
    chunkStart_ = now;
    elapsedUs_ = 0;
    // The ADSP may return two periods at once. The client still gets half a period to
    // follow, and the queue absorbs the rest.
    readAt_ = now + ChunkUs() / 2;
    return notifyBytes_ && base_ / notifyBytes_ != before / notifyBytes_;
}

void RingClient::StorePeriod(const INT16* samples)
{
    const UINT32 bytes = PeriodBytes();
    const UINT32 at = static_cast<UINT32>((base_ + chunk_) % ringBytes_);
    const UINT32 first = bytes < ringBytes_ - at ? bytes : ringBytes_ - at;
    if (samples) {
        RtlCopyMemory(ringBase_ + at, samples, first);
        RtlCopyMemory(ringBase_, reinterpret_cast<const UINT8*>(samples) + first, bytes - first);
    } else {
        RtlZeroMemory(ringBase_ + at, first);
        RtlZeroMemory(ringBase_, bytes - first);
    }
}

bool RingClient::PassPeriod(UINT64 now, UINT64 retryAt, UINT32* waitUs, UINT32* passed)
{
    Guard guard(platform_);
    *waitUs = 0;
    if (!WantRun() || leftRun_) {                   // this Run is over, maybe a new one has begun
        leftRun_ = false;
        return false;
    }
    if (now >= retryAt) return true;
    if (!clocking_) StartClock(now);
    if (!chunk_ || now - chunkStart_ >= ChunkUs()) {
        // One period at a time. After a longer gap (the stall that led here) the lost time
        // is not made up: the client could not follow.
        const bool late = !chunk_ || now - chunkStart_ >= 2 * ChunkUs();
        if (capture_) StorePeriod(nullptr);
        if (NextChunk(late ? now : chunkStart_ + ChunkUs())) SignalAll();
        (*passed)++;
    }
    *waitUs = static_cast<UINT32>(chunkStart_ + ChunkUs() - now);
    const UINT64 retryIn = retryAt - now;
    if (retryIn < *waitUs) *waitUs = static_cast<UINT32>(retryIn);
    return true;
}

} // namespace audio
} // namespace epi
