// SPDX-License-Identifier: MIT
//
// The client side of a WaveRT stream, for playback and capture alike: the cyclic buffer,
// the stream state, the position and the notification events. AudioEngine (speaker) and
// CaptureEngine (microphones) derive from it and move the samples.
//
// Client calls may come from any thread at IRQL <= DISPATCH_LEVEL and never wait for the
// hardware.
#pragma once

namespace epi {
namespace audio {

constexpr UINT32 kSampleRate = 48000;

constexpr UINT32 kPeriodFramesDefault = 480;        // 10 ms
constexpr UINT32 kPeriodFramesMin = 240;
constexpr UINT32 kPeriodFramesMax = 512;            // one 4 KiB slot of S32_LE stereo
constexpr UINT32 kPeriodFramesStep = 8;
constexpr UINT32 kQueueFrames = 1920;               // 40 ms at the ADSP
constexpr UINT32 kDepthMin = 4;
constexpr UINT32 kDepthMax = 8;
constexpr UINT32 kRingFramesMax = 4 * kSampleRate;
constexpr UINT32 kStallTimeoutUs = 1000000;         // no period for this long: the ADSP is gone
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
    MemoryFault = 10,       // the SMMU recorded a fault while the ADSP had the buffer, or a write went astray
    Disconnected = 11,      // the ADSP restarted
    WriteFailed = 12,       // the ADSP refused a buffer
    Stalled = 13,           // the ADSP stopped returning buffers
    Quarantined = 14,       // too many buffers had to be left to the ADSP
    PowerFailed = 15,       // LPASS votes or clocks
    CodecFailed = 16,       // LPASS registers, SoundWire or WCD938x
    WrongHardware = 17,     // not the versions this driver was written for, or somebody else uses them
};
// A fault that a new start could cure. The others stay until the driver or the ADSP
// is restarted, or point at a mistake that must not be repeated.
constexpr bool HwRetryable(HwStatus s)
{
    return s == HwStatus::NoMemory || s == HwStatus::NoTransport || s == HwStatus::AmpFailed || s == HwStatus::PortFailed ||
           s == HwStatus::StreamFailed || s == HwStatus::Disconnected || s == HwStatus::WriteFailed || s == HwStatus::Stalled ||
           s == HwStatus::PowerFailed || s == HwStatus::CodecFailed;
}

struct AudioConfig {
    UINT32 CeilingNegDb;    // kCeilingMinNegDb..kCeilingMaxNegDb
    bool Receiver;          // amplifier profile without the boost converter
    bool Protect;           // SpeakerProtector
};
struct CaptureConfig {
    UINT32 AnalogGain;      // converter gain, 0..kMicGainMax, 1.5 dB per step
    UINT32 BoostDb;         // software gain, 0..kMicBoostMaxDb
    UINT32 Input[2];        // AMIC number for left (and mono) and right: 1, 3 or 5
};

enum class EngineEvent { Started, Stopped, Fault };

class IAudioPlatform {
public:
    virtual UINT64 NowUs() = 0;                     // monotonic; any IRQL <= DISPATCH_LEVEL
    virtual UINT8 Lock() = 0;                       // spin lock: raises to DISPATCH_LEVEL
    virtual void Unlock(UINT8 state) = 0;
    virtual void SignalClient(void* event) = 0;     // lock held
    virtual void WakePump() = 0;                    // any IRQL <= DISPATCH_LEVEL
    virtual AudioConfig ReadConfig() { return {}; }                 // pump thread of the speaker
    virtual CaptureConfig ReadCaptureConfig() { return {}; }        // pump thread of the microphones
    virtual void Report(EngineEvent event, HwStatus status) = 0;    // pump thread

protected:
    IAudioPlatform() = default;
    ~IAudioPlatform() = default;
};

enum class StreamState : UINT32 { Stop, Acquire, Pause, Run };

struct StreamFormat {
    UINT32 Channels;
    UINT32 Bits;
};
constexpr UINT32 FrameBytes(const StreamFormat& format) { return format.Channels * format.Bits / 8; }

struct RingPlan {
    UINT32 Bytes;           // what the client gets
    UINT32 PeriodFrames;
    UINT32 Depth;
};
// Buffer size and period for a request. The size is the requested one if it can be split
// into periods, otherwise it is rounded up. `notifications` is 0 without notification. The period is a multiple of `step` frames. Bytes is 0 when the
// request makes no sense.
RingPlan PlanFrames(UINT32 requestedBytes, UINT32 notifications, UINT32 frameBytes, UINT32 step);

class RingClient {
public:
    bool AttachRing(void* base, const RingPlan& plan, UINT32 notifications);        // not while running
    void DetachRing();                              // the ring is not touched after this returns
    bool AddEvent(void* event);                     // false: already there, or too many
    bool RemoveEvent(void* event);                  // the event is not touched after this returns
    void RemoveAllEvents();
    void SetState(StreamState state);
    // Bytes inside the ring.
    //   Playback: [play, write) has been read already and cannot be changed.
    //   Capture: both are the end of the recorded data.
    void GetPosition(UINT64* play, UINT64* write);
    // Off: the pump switches the hardware off, whatever the stream state is.
    void SetPower(bool on);
    StreamFormat Format() const { return format_; }
    UINT32 PeriodFrames() const { return plan_.PeriodFrames ? plan_.PeriodFrames : kPeriodFramesDefault; }

protected:
    class Guard {
    public:
        explicit Guard(IAudioPlatform* platform) : platform_(platform), state_(platform->Lock()) {}
        ~Guard() { platform_->Unlock(state_); }
        Guard(const Guard&) = delete;
        Guard& operator=(const Guard&) = delete;

    private:
        IAudioPlatform* platform_;
        UINT8 state_;
    };

    RingClient(bool capture, const StreamFormat& format) : capture_(capture), format_(format) {}
    ~RingClient() = default;
    RingClient(const RingClient&) = delete;
    RingClient& operator=(const RingClient&) = delete;

    bool ChangeFormat(const StreamFormat& format);  // not while a ring is attached

    // The rest needs the lock.
    bool WantRun() const { return state_ == StreamState::Run && powered_ && ringBase_; }
    void SignalAll();
    void StartClock(UINT64 now);
    void StopClock(UINT64 now);
    void LeaveRun();
    // The position enters the next period. True when it passes a notification boundary.
    bool NextChunk(UINT64 now);
    UINT32 PeriodBytes() const { return plan_.PeriodFrames * FrameBytes(format_); }
    UINT32 ChunkUs() const { return chunk_ / FrameBytes(format_) * 1000 / (kSampleRate / 1000); }
    // Capture: the next period of the ring, from PCM or zeros.
    void StorePeriod(const INT16* samples);
    // Without hardware: let one period pass when it is due. False: this Run is over.
    // *waitUs is 0 when retryAt has come.
    bool PassPeriod(UINT64 now, UINT64 retryAt, UINT32* waitUs, UINT32* passed);

    IAudioPlatform* platform_ = nullptr;
    const bool capture_;

    StreamFormat format_;
    UINT8* ringBase_ = nullptr;
    UINT32 ringBytes_ = 0;          // a multiple of the frame size
    RingPlan plan_ = {};
    UINT32 notifyBytes_ = 0;
    UINT32 generation_ = 0;         // of the ring
    StreamState state_ = StreamState::Stop;
    bool powered_ = true;
    bool leftRun_ = false;          // set when Run ends; the pump clears it when it has dealt with that
    UINT64 base_ = 0;               // bytes since Stop, up to the current period
    UINT32 chunk_ = 0;              // bytes of the current period: read already, or written already
    bool clocking_ = false;
    UINT64 chunkStart_ = 0;
    UINT32 elapsedUs_ = 0;          // into the period, while the clock is stopped
    UINT64 readAt_ = 0;             // earliest time for the next period
    void* events_[kMaxEvents] = {};
    volatile LONG abort_ = 0;       // tells a hardware start to give up
};

} // namespace audio
} // namespace epi
