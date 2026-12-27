// SPDX-License-Identifier: MIT
//
// One speaker device: the engine, the hardware behind it, and the pump thread. This is
// everything below PortCls, so the host tests run it as it is.
//
// The thread lives from OpenStream() to CloseStream(). It switches the hardware off
// before it ends.
#pragma once
#include "epi_audio_engine.hxx"
#include "epi_speaker_hw.hxx"

namespace epi {
namespace audio {

class AudioDevice;
struct AudioDeviceHost {                    // both are called by the pump thread; may be null
    AudioConfig (*ReadConfig)();
    void (*Report)(const AudioDevice& device, EngineEvent event, HwStatus status);
};

// The object must live in non-paged memory. PASSIVE_LEVEL, except where noted.
class AudioDevice final : public IAudioPlatform {
public:
    void Init(const AudioDeviceHost& host);

    // One stream at a time.
    NTSTATUS OpenStream(UINT32 bitsPerSample);
    // Stops, detaches the ring, and returns after the hardware is off. Bounded: about 0.3 s
    // normally, some seconds when the ADSP no longer answers.
    void CloseStream();
    // Off: returns after the amplifiers are down and GLINK is closed. A running stream
    // goes on when the power is back.
    void SetPower(bool on);
    // STATUS_DEVICE_BUSY: GLINK still holds pointers into this object, so it must not be
    // freed and the driver must stay loaded. Needs a closed stream.
    NTSTATUS Release() { return hw_.Release(); }

    AudioEngine& Engine() { return engine_; }
    const AudioEngine& Engine() const { return engine_; }
    const HwDiag& Diag() const { return hw_.Diag(); }
    VolumeState& Volume() { return volume_; }   // lock-free, any IRQL

private:
    UINT64 NowUs() override;
    UINT8 Lock() override;
    void Unlock(UINT8 state) override;
    void SignalClient(void* event) override;
    void WakePump() override;
    AudioConfig ReadConfig() override;
    void Report(EngineEvent event, HwStatus status) override;

    static void ThreadEntry(void* context);
    static void TimerFired(PEX_TIMER timer, void* context);
    void ThreadMain();
    void Wait(UINT32 us);

    AudioDeviceHost host_ = {};
    AudioEngine engine_;
    SpeakerHw hw_;
    VolumeState volume_ = {};
    KSPIN_LOCK lock_ = {};
    KEVENT wake_ = {};                      // auto reset
    KEVENT idle_ = {};                      // hardware off and nothing to do
    PEX_TIMER timer_ = nullptr;
    void* thread_ = nullptr;
    volatile LONG exit_ = 0;
};

} // namespace audio
} // namespace epi
