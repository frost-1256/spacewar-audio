// SPDX-License-Identifier: MIT
//
// Streaming engine of the speaker driver: a cyclic client buffer (WaveRT) on one side,
// periods for the ADSP on the other. It knows neither PortCls nor the hardware; the
// driver and the host tests supply IAudioPlatform and ISpeakerHw.
//
// Client side (any thread, IRQL <= DISPATCH_LEVEL, never waits for the hardware):
//   SetState, GetPosition, AttachRing, DetachRing, AddEvent, RemoveEvent, SetPower.
// Pump side (one thread, PASSIVE_LEVEL): Pump().
//
// How a period travels
//   When the ADSP returns a period, the engine reads the next one from the ring, scales
//   it, runs the speaker protection and submits it. Reading starts when the reported position enters the period, so
//   the position is always inside data that has been read already, and everything behind
//   it may be overwritten. A notification event is signalled when the position passes a
//   notification boundary. The periods queued at the ADSP are a constant latency.
//
//   The hardware runs only while the client state is Run. Leaving Run freezes the
//   position at once; the pump then leads the last sample to zero, lets the ADSP play
//   out and switches everything off. Returning to Run before that ends resumes with a
//   ramp instead.
//
//   If the hardware fails, the pump switches it off and keeps the client alive: periods
//   are dropped at the nominal rate, events keep coming, and the start is retried a few
//   times where that makes sense.
#pragma once
#include "epi_pcm.hxx"
#include "epi_protect.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kPeriodFramesDefault = 480;        // 10 ms
constexpr UINT32 kPeriodFramesMin = 240;
constexpr UINT32 kPeriodFramesMax = 512;            // one 4 KiB slot
constexpr UINT32 kPeriodFramesStep = 8;
constexpr UINT32 kQueueFrames = 1920;               // 40 ms at the ADSP
constexpr UINT32 kDepthMin = 4;
constexpr UINT32 kDepthMax = 8;
constexpr UINT32 kRingFramesMax = 4 * kSampleRate;
constexpr UINT32 kTrailPeriods = 2;                 // silence behind the last sample
constexpr UINT32 kDrainUs = 20000;                  // what the ADSP still holds after the last WRITE_DONE
constexpr UINT32 kStallTimeoutUs = 1000000;         // no WRITE_DONE for this long: the ADSP is gone
constexpr UINT32 kRetryLimit = 3;                   // per Run
constexpr UINT32 kRetryFirstUs = 1000000;           // then four times as long each time
constexpr UINT32 kMaxEvents = 16;
constexpr UINT32 kPumpForever = 0xFFFFFFFF;

enum class HwStatus : INT32 {
    Ok = 0,
    Aborted = 1,            // the client left Run during the start
    SmmuUnsafe = 2,         // the ADSP must not be given memory
    NoMemory = 3,
    NoTransport = 4,        // GLINK is missing or does not connect
    WrongFirmware = 5,
    PinsFailed = 6,
    PortFailed = 7,         // AFE
    AmpFailed = 8,
    StreamFailed = 9,       // ASM or ADM
    MemoryFault = 10,       // the SMMU recorded a fault while the ADSP had the buffer
    Disconnected = 11,      // the ADSP restarted
    WriteFailed = 12,
    Stalled = 13,           // WRITE_DONE stopped coming
    Quarantined = 14,       // too many buffers had to be left to the ADSP
};
// A fault that a new start could cure. The others stay until the driver or the ADSP
// is restarted, or point at a mistake that must not be repeated.
constexpr bool HwRetryable(HwStatus s)
{
    return s == HwStatus::NoMemory || s == HwStatus::NoTransport || s == HwStatus::AmpFailed || s == HwStatus::PortFailed ||
           s == HwStatus::StreamFailed || s == HwStatus::Disconnected || s == HwStatus::WriteFailed || s == HwStatus::Stalled;
}

struct AudioConfig {
    UINT32 CeilingNegDb;    // kCeilingMinNegDb..kCeilingMaxNegDb
    bool Receiver;          // amplifier profile without the boost converter
    bool Protect;           // SpeakerProtector
};

struct HwStart {
    UINT32 PeriodFrames;
    UINT32 Depth;           // silent periods that Start() submits itself
    bool Receiver;
};

// All calls come from the pump thread.
class ISpeakerHw {
public:
    // Switches everything on and submits `Depth` silent periods, numbered from 0. Returns
    // Ok only after the ADSP has read the first one without a fault. On any other result
    // everything is off again. Gives up soon after *abort becomes nonzero.
    virtual HwStatus Start(const HwStart& start, const volatile LONG* abort) = 0;
    // Buffer of a period. It is free while fewer than kDepthMax periods are in flight.
    virtual INT32* Slot(UINT32 sequence) = 0;
    virtual bool Submit(UINT32 sequence) = 0;
    // Periods returned since Start(), counting the silent ones.
    virtual UINT32 Completed() = 0;
    virtual HwStatus Health() = 0;
    // Amplifiers first. Bounded, also when the ADSP is dead.
    virtual void Stop() = 0;

protected:
    ISpeakerHw() = default;
    ~ISpeakerHw() = default;
};

enum class EngineEvent { Started, Stopped, Fault };

class IAudioPlatform {
public:
    virtual UINT64 NowUs() = 0;                     // monotonic; any IRQL <= DISPATCH_LEVEL
    virtual UINT8 Lock() = 0;                       // spin lock: raises to DISPATCH_LEVEL
    virtual void Unlock(UINT8 state) = 0;
    virtual void SignalClient(void* event) = 0;     // lock held
    virtual void WakePump() = 0;                    // any IRQL <= DISPATCH_LEVEL
    virtual AudioConfig ReadConfig() = 0;           // pump thread
    virtual void Report(EngineEvent event, HwStatus status) = 0;    // pump thread

protected:
    IAudioPlatform() = default;
    ~IAudioPlatform() = default;
};

enum class StreamState : UINT32 { Stop, Acquire, Pause, Run };

struct EngineStats {
    UINT32 Starts;          // successful hardware starts
    UINT32 Resumes;         // Run again before the hardware was off
    UINT32 Faults;
    UINT32 Periods;         // read from the ring and submitted
    UINT32 DroppedPeriods;  // passed without hardware
    UINT32 Underruns;       // the ADSP queue ran empty
    UINT32 LongestGapUs;    // between two returned periods
    HwStatus LastFault;
};

struct RingPlan {
    UINT32 Bytes;           // what the client gets
    UINT32 PeriodFrames;
    UINT32 Depth;
};
// Buffer size and period for a request; the size may be rounded up. `notifications` is 0 without notification.
// Bytes is 0 when the request makes no sense.
RingPlan PlanRing(UINT32 requestedBytes, UINT32 notifications, UINT32 bitsPerSample);

class AudioEngine {
public:
    void Init(IAudioPlatform* platform, ISpeakerHw* hw, const VolumeState* volume);

    // Client side.
    bool SetFormat(UINT32 bitsPerSample);           // 16 or 32; not while a ring is attached
    UINT32 BitsPerSample() const { return bits_; }
    bool AttachRing(const void* base, const RingPlan& plan, UINT32 notifications);  // not while running
    void DetachRing();                              // the ring is not touched after this returns
    bool AddEvent(void* event);                     // false: already there, or too many
    bool RemoveEvent(void* event);                  // the event is not touched after this returns
    void RemoveAllEvents();
    void SetState(StreamState state);
    // Bytes inside the ring. [play, write) has been read already and cannot be changed.
    void GetPosition(UINT64* play, UINT64* write);
    // Off: the pump switches the hardware off, whatever the stream state is.
    void SetPower(bool on);
    // How far the output is behind the position.
    UINT32 LatencyFrames() const { return (plan_.Depth ? plan_.Depth - 1 : kDepthMin - 1) * PeriodFrames(); }
    UINT32 PeriodFrames() const { return plan_.PeriodFrames ? plan_.PeriodFrames : kPeriodFramesDefault; }

    // Pump side. Does what is due and returns the microseconds until it has to be called
    // again, unless WakePump() comes first.
    UINT32 Pump();
    bool Idle() const { return mode_ == Mode::Idle; }       // hardware off, nothing to do
    bool Faulted() const { return mode_ == Mode::Faulted; }
    const EngineStats& Stats() const { return stats_; }
    ProtectStats Protection() const { return protect_.Stats(); }    // since the last hardware start

private:
    enum class Mode { Idle, Streaming, Faulted };
    enum class Fill { Data, Silence, Wait, Nothing };       // Data: in work_, everything else is in place
    class Guard;

    bool WantRun() const { return state_ == StreamState::Run && powered_ && ring_.Base; }
    UINT32 Begin(UINT64 now);
    UINT32 Stream(UINT64 now);
    UINT32 Drop(UINT64 now);
    UINT32 Fault(HwStatus status);
    Fill FillPeriod(INT32* out, UINT64 now, UINT32 inFlight, UINT32* waitUs);
    bool NextChunk(UINT64 now);
    void SignalAll();
    void StartClock(UINT64 now);
    void StopClock(UINT64 now);
    void LeaveRun();
    UINT32 ChunkUs() const { return chunk_ / PcmFrameBytes(bits_) * 1000 / (kSampleRate / 1000); }

    IAudioPlatform* platform_ = nullptr;
    ISpeakerHw* hw_ = nullptr;
    const VolumeState* volume_ = nullptr;

    // Guarded by the lock.
    PcmRing ring_ = {};
    RingPlan plan_ = {};
    UINT32 bits_ = 16;
    UINT32 notifyBytes_ = 0;
    UINT32 generation_ = 0;         // of the ring
    StreamState state_ = StreamState::Stop;
    bool powered_ = true;
    bool fadePending_ = false;      // the ADSP still plays data of an earlier Run
    UINT64 base_ = 0;               // bytes since Stop, up to the period being played
    UINT32 chunk_ = 0;              // bytes of that period, read already
    bool clocking_ = false;
    UINT64 chunkStart_ = 0;
    UINT32 elapsedUs_ = 0;          // into the period, while the clock is stopped
    UINT64 readAt_ = 0;             // earliest time for the next read
    void* events_[kMaxEvents] = {};
    volatile LONG abort_ = 0;

    // Pump thread only.
    Mode mode_ = Mode::Idle;
    RingPlan active_ = {};
    UINT32 activeGeneration_ = 0;
    AudioConfig config_ = {};
    INT32 ceiling_ = 0;
    GainRamp ramp_[kChannels];
    INT32 last_[kChannels] = {};    // the last frame given to the ADSP
    SpeakerProtector protect_;
    INT32 work_[kChannels * kPeriodFramesMax] = {};
    UINT32 trail_ = 0;
    UINT32 submitted_ = 0;
    UINT32 completed_ = 0;
    UINT64 progressAt_ = 0;
    bool dataLast_ = false;         // the newest period in the queue came from the ring
    UINT32 retries_ = 0;
    UINT64 retryAt_ = 0;
    EngineStats stats_ = {};
};

} // namespace audio
} // namespace epi
