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
#include "epi_headset_hw.hxx"
#include "epi_mic_hw.hxx"
#include "epi_speaker_hw.hxx"
#include "epi_voice_hw.hxx"
#include "epi_voice_interlock.hxx"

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

class HeadphonesDevice;
struct HeadphonesDeviceHost {
    AudioConfig (*ReadConfig)();
    void (*Report)(const HeadphonesDevice& device, EngineEvent event, HwStatus status);
};

// USB-C analog headphones (Session 3, AFE 0xB030, gated by HeadsetEnable).
class HeadphonesDevice final : public StreamDevice {
public:
    void Init(const HeadphonesDeviceHost& host, AprHub* hub);
    using StreamDevice::OpenStream;
    NTSTATUS OpenStream(UINT32 bitsPerSample) { return OpenStream(StreamFormat{kChannels, bitsPerSample}); }

    AudioEngine& Engine() { return engine_; }
    const AudioEngine& Engine() const { return engine_; }
    const HeadsetDiag& Diag() const { return hw_.Diag(); }
    void SetEnabled(bool enabled) { hw_.SetEnabled(enabled); }
    bool Enabled() const { return hw_.Enabled(); }
    void SetPolarity(FsaMode mode) { hw_.SetPolarity(mode); }

    RingClient& Client() override { return engine_; }
    bool SetFormat(const StreamFormat& format) override { return format.Channels == kChannels && engine_.SetFormat(format.Bits); }
    RingPlan PlanBuffer(UINT32 bytes, UINT32 notifications) override { return PlanRing(bytes, notifications, engine_.BitsPerSample()); }
    UINT32 LatencyFrames() override { return engine_.LatencyFrames(); }

private:
    UINT32 PumpOnce() override { return engine_.Pump(); }
    bool PumpIdle() override { return engine_.Idle(); }
    AudioConfig ReadConfig() override;
    void Report(EngineEvent event, HwStatus status) override;

    HeadphonesDeviceHost host_ = {};
    AudioEngine engine_;
    HeadphonesHw hw_;
};

class HeadsetMicDevice;
struct HeadsetMicDeviceHost {
    CaptureConfig (*ReadConfig)();
    void (*Report)(const HeadsetMicDevice& device, EngineEvent event, HwStatus status);
};

// USB-C analog headset microphone (AMIC2, gated by HeadsetEnable).
class HeadsetMicDevice final : public StreamDevice {
public:
    void Init(const HeadsetMicDeviceHost& host, AprHub* hub);

    CaptureEngine& Engine() { return engine_; }
    const CaptureEngine& Engine() const { return engine_; }
    void SetEnabled(bool enabled) { hw_.SetEnabled(enabled); }
    bool Enabled() const { return hw_.Enabled(); }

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

    HeadsetMicDeviceHost host_ = {};
    CaptureEngine engine_;
    HeadsetMicHw hw_;
};

// Everything the driver owns for one device node.
class AudioCore final {
public:
    void Init(const AudioDeviceHost& speaker, const CaptureDeviceHost& mic,
              const HeadphonesDeviceHost& headphones = {}, const HeadsetMicDeviceHost& headsetMic = {});
    AudioDevice& Speaker() { return speaker_; }
    CaptureDevice& Mic() { return mic_; }
    HeadphonesDevice& Headphones() { return headphones_; }
    HeadsetMicDevice& HeadsetMic() { return headsetMic_; }
    VoiceController& Voice() { return voice_; }
    VoiceInterlock& Interlock() { return voiceInterlock_; }
    AprHub& Hub() { return hub_; }

    void SetHeadsetEnabled(bool enabled);
    bool IsHeadsetEnabled() const { return headphones_.Enabled(); }
    bool IsHeadphonesConnected() const
    {
        return InterlockedCompareExchange(const_cast<volatile LONG*>(&headphonesConnected_), 0, 0) != 0;
    }
    bool IsHeadsetMicConnected() const
    {
        return InterlockedCompareExchange(const_cast<volatile LONG*>(&headsetMicConnected_), 0, 0) != 0;
    }
    bool SetHeadphonesConnected(bool connected)
    {
        return InterlockedExchange(&headphonesConnected_, connected ? 1 : 0) != (connected ? 1 : 0);
    }
    bool SetHeadsetMicConnected(bool connected)
    {
        return InterlockedExchange(&headsetMicConnected_, connected ? 1 : 0) != (connected ? 1 : 0);
    }

    // Off: returns after all devices are down. They stop at the same time.
    void SetPower(bool on);
    void CloseStreams();
    // STATUS_DEVICE_BUSY: GLINK still holds pointers into this object, so it must not be
    // freed and the driver must stay loaded. Needs closed streams.
    NTSTATUS Release();

private:
    static void OnVoiceEnter(void* context);
    static void OnVoiceExit(void* context);
    void ApplyEffectivePower();

    AprHub hub_;
    VoiceInterlock voiceInterlock_;
    VoiceController voice_;
    AudioDevice speaker_;
    CaptureDevice mic_;
    HeadphonesDevice headphones_;
    HeadsetMicDevice headsetMic_;
    volatile LONG systemPowerOn_ = 1;           // D0 by default; updated by SetPower()
    volatile LONG headphonesConnected_ = 0;     // initially disconnected (FALSE)
    volatile LONG headsetMicConnected_ = 0;     // initially disconnected (FALSE)
};

} // namespace audio
} // namespace epi
