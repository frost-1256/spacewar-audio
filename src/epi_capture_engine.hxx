// SPDX-License-Identifier: MIT
//
// Streaming engine of the microphones: periods from the ADSP on one side, a cyclic client
// buffer (WaveRT) on the other. It knows neither PortCls nor the hardware; the driver and
// the host tests supply IAudioPlatform and IMicHw. The client side is RingClient. Pump
// side (one thread, PASSIVE_LEVEL): Pump().
//
// How a period travels
//   The ADSP writes into a buffer of its own that the client never sees. When it returns a
//   period, the engine copies it, applies volume and mute, writes it into the ring and
//   lets the position run through it. So the position never covers data that is not there.
//   A notification event is signalled when the position passes a notification boundary.
//
//   When both channels are set to the same microphone, only that one is switched on, and
//   the engine copies its samples to both channels.
//
//   The hardware runs only while the client state is Run. Leaving Run freezes the position
//   at once, and the pump switches everything off without delay.
//
//   Until the filters behind the converters have settled the client gets zeros.
//
//   If the hardware fails, the pump switches it off and keeps the client alive with silence
//   at the nominal rate; the start is retried a few times where that makes sense.
#pragma once
#include "epi_mic_pcm.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kMicPeriodStep = 16;               // the ADSP wants multiples of 32 bytes, also in mono
constexpr UINT32 kMicDepth = 8;                     // empty periods at the ADSP: 80 ms
constexpr UINT32 kMicBacklogMax = 3;                // returned periods that wait for the client clock

constexpr CaptureConfig kMicConfigDefault = {kMicGainDefault, kMicBoostDefaultDb, {kMicInputDefault, kMicInputDefault}};

struct MicStart {
    UINT32 PeriodFrames;
    UINT32 Depth;           // empty periods that Start() hands to the ADSP itself
    UINT32 Channels;        // microphones: 1 or 2
    UINT32 AnalogGain;      // 0..kMicGainMax
    UINT32 Input[2];        // AMIC numbers, different if there are two
};

// All calls come from the pump thread.
class IMicHw {
public:
    // Switches everything on. Returns Ok only after the ADSP has written the first period
    // without a fault. On any other result everything is off again. Gives up soon after
    // *abort becomes nonzero.
    virtual HwStatus Start(const MicStart& start, const volatile LONG* abort) = 0;
    // Has to be called at least every 50 ms: it opens the signal path step by step.
    // *settled: the filters are through, the samples are good.
    virtual HwStatus Poll(bool* settled) = 0;
    // Periods returned since Start().
    virtual UINT32 Completed() = 0;
    // Copies a returned period, numbered from 0. Missing frames at the end are zeros.
    virtual HwStatus Read(UINT32 sequence, INT16* samples) = 0;
    // Hands an empty period to the ADSP. At most kMicDepth are there at any time.
    virtual bool Submit(UINT32 sequence) = 0;
    // Everything off. Bounded, also when the ADSP is dead.
    virtual void Stop() = 0;

protected:
    IMicHw() = default;
    ~IMicHw() = default;
};

struct CaptureStats {
    UINT32 Starts;          // successful hardware starts
    UINT32 Faults;
    UINT32 Periods;         // delivered to the client
    UINT32 SilentPeriods;   // of these: zeros, because the filters had not settled
    UINT32 DroppedPeriods;  // passed without hardware
    UINT32 Overruns;        // the ADSP had no empty period left, or returned periods were discarded
    UINT32 LongestGapUs;    // between two returned periods
    HwStatus LastFault;
    UINT32 PeakAbs[kChannels];  // since the last start, 0..32768, before volume and boost
    UINT32 RmsAbs[kChannels];
    CaptureConfig Config;   // of the last start
    UINT32 Channels;
};

RingPlan PlanCaptureRing(UINT32 requestedBytes, UINT32 notifications, UINT32 channels);

class CaptureEngine final : public RingClient {
public:
    CaptureEngine() : RingClient(true, {1, 16}) {}
    void Init(IAudioPlatform* platform, IMicHw* hw, const VolumeState* volume);

    bool SetFormat(UINT32 channels);                // 1 or 2; not while a ring is attached
    // How far the position is behind the sound: the period the ADSP fills, and the one the
    // position runs through.
    UINT32 LatencyFrames() const { return 2 * PeriodFrames(); }

    // Does what is due and returns the microseconds until it has to be called again, unless
    // WakePump() comes first.
    UINT32 Pump();
    bool Idle() const { return mode_ == Mode::Idle; }       // hardware off, nothing to do
    bool Faulted() const { return mode_ == Mode::Faulted; }
    CaptureStats Stats() const;                     // pump thread

private:
    enum class Mode { Idle, Streaming, Faulted };

    UINT32 Begin(UINT64 now);
    UINT32 Stream(UINT64 now);
    UINT32 Drop(UINT64 now);
    UINT32 Fault(HwStatus status);
    UINT32 Finish();
    bool Running();
    HwStatus Recycle(bool deliver, UINT64 now);

    IMicHw* hw_ = nullptr;
    const VolumeState* volume_ = nullptr;

    // Pump thread only.
    Mode mode_ = Mode::Idle;
    MicStart active_ = {};
    UINT32 activeGeneration_ = 0;
    CaptureConfig config_ = {};
    INT32 boost_ = 0;
    GainRamp ramp_[kChannels];
    UINT32 channels_ = 1;           // of the client; active_ has those of the hardware
    MicMeter meter_[kChannels];
    INT16 work_[kChannels * kPeriodFramesMax] = {};
    bool settled_ = false;
    bool starved_ = false;
    UINT32 submitted_ = 0;
    UINT32 completed_ = 0;
    UINT32 taken_ = 0;
    UINT64 progressAt_ = 0;
    UINT32 retries_ = 0;
    UINT64 retryAt_ = 0;
    CaptureStats stats_ = {};
};

} // namespace audio
} // namespace epi
