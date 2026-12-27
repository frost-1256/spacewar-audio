// SPDX-License-Identifier: MIT
//
// Streaming engine of the speaker driver: a cyclic client buffer (WaveRT) on one side,
// periods for the ADSP on the other. It knows neither PortCls nor the hardware; the
// driver and the host tests supply IAudioPlatform and ISpeakerHw. The client side is
// RingClient. Pump side (one thread, PASSIVE_LEVEL): Pump().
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
#include "epi_stream_client.hxx"
#include "epi_pcm.hxx"
#include "epi_protect.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kTrailPeriods = 2;                 // silence behind the last sample
constexpr UINT32 kDrainUs = 20000;                  // what the ADSP still holds after the last WRITE_DONE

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

RingPlan PlanRing(UINT32 requestedBytes, UINT32 notifications, UINT32 bitsPerSample);

class AudioEngine final : public RingClient {
public:
    AudioEngine() : RingClient(false, {kChannels, 16}) {}
    void Init(IAudioPlatform* platform, ISpeakerHw* hw, const VolumeState* volume);

    bool SetFormat(UINT32 bitsPerSample);           // 16 or 32; not while a ring is attached
    UINT32 BitsPerSample() const { return format_.Bits; }
    // How far the output is behind the position.
    UINT32 LatencyFrames() const { return (plan_.Depth ? plan_.Depth - 1 : kDepthMin - 1) * PeriodFrames(); }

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

    UINT32 Begin(UINT64 now);
    UINT32 Stream(UINT64 now);
    UINT32 Drop(UINT64 now);
    UINT32 Fault(HwStatus status);
    Fill FillPeriod(INT32* out, UINT64 now, UINT32 inFlight, UINT32* waitUs);

    ISpeakerHw* hw_ = nullptr;
    const VolumeState* volume_ = nullptr;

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
