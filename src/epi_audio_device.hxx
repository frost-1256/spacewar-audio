// SPDX-License-Identifier: MIT
//
// The two audio devices below PortCls, each an engine, the hardware behind it and a pump
// thread, and AudioCore, which joins them over one ADSP connection. The host tests run
// them as they are.
//
// A thread lives from OpenStream() to CloseStream(). It switches the hardware off before
// it ends.
#pragma once
#include "epi_apr_hub.hxx"
#include "epi_audio_engine.hxx"
#include "epi_capture_engine.hxx"
#include "epi_mic_hw.hxx"
#include "epi_speaker_hw.hxx"

namespace epi {
namespace audio {

// What both devices have in common. PASSIVE_LEVEL, except where noted. The object must
// live in non-paged memory.
class StreamDevice : public IAudioPlatform {
public:
    // One stream at a time.
    NTSTATUS OpenStream(const StreamFormat& format);
    // Stops, detaches the ring, and returns after the hardware is off. Bounded: about 0.3 s
    // normally, some seconds when the ADSP no longer answers.
    void CloseStream();

    // Off: after WaitPowerOff() the hardware is down and the ADSP connection is released.
    // A running stream goes on when the power is back.
    void RequestPower(bool on);
    void WaitPowerOff();
    void SetPower(bool on)
    {
        RequestPower(on);
        if (!on) WaitPowerOff();
    }

    virtual RingClient& Client() = 0;
    virtual bool SetFormat(const StreamFormat& format) = 0;         // not while a ring is attached
    virtual RingPlan PlanBuffer(UINT32 bytes, UINT32 notifications) = 0;
    virtual UINT32 LatencyFrames() = 0;     // between the position and the ADSP
    VolumeState& Volume() { return volume_; }   // lock-free, any IRQL

protected:
    StreamDevice() = default;
    ~StreamDevice() = default;
    void InitPump();
    virtual UINT32 PumpOnce() = 0;
    virtual bool PumpIdle() = 0;

    UINT64 NowUs() override;
    UINT8 Lock() override;
    void Unlock(UINT8 state) override;
    void SignalClient(void* event) override;
    void WakePump() override;

    VolumeState volume_ = {};
    KEVENT wake_ = {};                      // auto reset

private:
    static void ThreadEntry(void* context);
    static void TimerFired(PEX_TIMER timer, void* context);
    void ThreadMain();
    void Wait(UINT32 us);

    KSPIN_LOCK lock_ = {};
    KEVENT idle_ = {};                      // hardware off and nothing to do
    PEX_TIMER timer_ = nullptr;
    void* thread_ = nullptr;
    volatile LONG exit_ = 0;
};

class AudioDevice;
struct AudioDeviceHost {                    // both are called by the pump thread; may be null
    AudioConfig (*ReadConfig)();
    void (*Report)(const AudioDevice& device, EngineEvent event, HwStatus status);
};

// The speakers.
class AudioDevice final : public StreamDevice {
public:
    void Init(const AudioDeviceHost& host, AprHub* hub);
    using StreamDevice::OpenStream;
    NTSTATUS OpenStream(UINT32 bitsPerSample) { return OpenStream(StreamFormat{kChannels, bitsPerSample}); }

    AudioEngine& Engine() { return engine_; }
    const AudioEngine& Engine() const { return engine_; }
    const HwDiag& Diag() const { return hw_.Diag(); }

    RingClient& Client() override { return engine_; }
    bool SetFormat(const StreamFormat& format) override { return format.Channels == kChannels && engine_.SetFormat(format.Bits); }
    RingPlan PlanBuffer(UINT32 bytes, UINT32 notifications) override { return PlanRing(bytes, notifications, engine_.BitsPerSample()); }
    UINT32 LatencyFrames() override { return engine_.LatencyFrames(); }

private:
    UINT32 PumpOnce() override { return engine_.Pump(); }
    bool PumpIdle() override { return engine_.Idle(); }
    AudioConfig ReadConfig() override;
    void Report(EngineEvent event, HwStatus status) override;

    AudioDeviceHost host_ = {};
    AudioEngine engine_;
    SpeakerHw hw_;
};

class CaptureDevice;
struct CaptureDeviceHost {                  // both are called by the pump thread; may be null
    CaptureConfig (*ReadConfig)();
    void (*Report)(const CaptureDevice& device, EngineEvent event, HwStatus status);
};

// The microphones.
class CaptureDevice final : public StreamDevice {
public:
    void Init(const CaptureDeviceHost& host, AprHub* hub);

    CaptureEngine& Engine() { return engine_; }
    const CaptureEngine& Engine() const { return engine_; }
    const MicDiag& Diag() const { return hw_.Diag(); }

    RingClient& Client() override { return engine_; }
    bool SetFormat(const StreamFormat& format) override { return format.Bits == 16 && engine_.SetFormat(format.Channels); }
    RingPlan PlanBuffer(UINT32 bytes, UINT32 notifications) override
    {
        return PlanCaptureRing(bytes, notifications, engine_.Format().Channels);
    }
    UINT32 LatencyFrames() override { return engine_.LatencyFrames(); }

private:
    UINT32 PumpOnce() override { return engine_.Pump(); }
    bool PumpIdle() override { return engine_.Idle(); }
    CaptureConfig ReadCaptureConfig() override;
    void Report(EngineEvent event, HwStatus status) override;

    CaptureDeviceHost host_ = {};
    CaptureEngine engine_;
    MicHw hw_;
};

// Everything the driver owns for one device node.
class AudioCore final {
public:
    void Init(const AudioDeviceHost& speaker, const CaptureDeviceHost& mic);
    AudioDevice& Speaker() { return speaker_; }
    CaptureDevice& Mic() { return mic_; }
    AprHub& Hub() { return hub_; }

    // Off: returns after both devices are down. They stop at the same time.
    void SetPower(bool on);
    void CloseStreams();
    // STATUS_DEVICE_BUSY: GLINK still holds pointers into this object, so it must not be
    // freed and the driver must stay loaded. Needs closed streams.
    NTSTATUS Release() { return hub_.Shutdown(); }

private:
    AprHub hub_;
    AudioDevice speaker_;
    CaptureDevice mic_;
};

} // namespace audio
} // namespace epi
