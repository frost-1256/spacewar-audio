// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_audio_device.hxx"

namespace epi {
namespace audio {
namespace {

constexpr UINT32 kPowerOffLimitMs = 15000;
constexpr UINT32 kFineWaitUs = 100000;      // shorter waits need the high-resolution timer
constexpr UINT32 kFineSlackUs = 20000;      // fallback behind that timer

LARGE_INTEGER RelativeUs(UINT64 us)
{
    LARGE_INTEGER due;
    due.QuadPart = -static_cast<LONGLONG>(us) * 10;
    return due;
}

} // namespace

void StreamDevice::InitPump()
{
    KeInitializeSpinLock(&lock_);
    KeInitializeEvent(&wake_, SynchronizationEvent, FALSE);
    KeInitializeEvent(&idle_, NotificationEvent, TRUE);
}

// ---------------------------------------------------------------------------------------
// IAudioPlatform, for both devices
// ---------------------------------------------------------------------------------------
UINT64 StreamDevice::NowUs()
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    const UINT64 ticks = static_cast<UINT64>(counter.QuadPart);
    const UINT64 rate = static_cast<UINT64>(frequency.QuadPart);
    return ticks / rate * 1000000 + ticks % rate * 1000000 / rate;
}

UINT8 StreamDevice::Lock()
{
    KIRQL irql;
    KeAcquireSpinLock(&lock_, &irql);
    return irql;
}

void StreamDevice::Unlock(UINT8 state) { KeReleaseSpinLock(&lock_, state); }
void StreamDevice::SignalClient(void* event) { KeSetEvent(static_cast<KEVENT*>(event), IO_NO_INCREMENT, FALSE); }
void StreamDevice::WakePump() { KeSetEvent(&wake_, IO_NO_INCREMENT, FALSE); }

// ---------------------------------------------------------------------------------------
// Pump thread
// ---------------------------------------------------------------------------------------
void StreamDevice::ThreadEntry(void* context)
{
    static_cast<StreamDevice*>(context)->ThreadMain();
    PsTerminateSystemThread(STATUS_SUCCESS);
}

void StreamDevice::ThreadMain()
{
    (void)KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);     // a late refill is audible
    for (;;) {
        const UINT32 wait = PumpOnce();
        if (PumpIdle()) {
            // Only this thread switches the hardware on, so this holds until the next Pump().
            KeSetEvent(&idle_, IO_NO_INCREMENT, FALSE);
            if (wait && InterlockedCompareExchange(&exit_, 0, 0)) return;
        }
        if (wait) Wait(wait);
    }
}

void StreamDevice::TimerFired(PEX_TIMER, void* context) { static_cast<StreamDevice*>(context)->WakePump(); }

void StreamDevice::Wait(UINT32 us)
{
    if (us == kPumpForever) {
        (void)KeWaitForSingleObject(&wake_, Executive, KernelMode, FALSE, nullptr);
        return;
    }
    UINT64 limit = us;
    const bool fine = timer_ && us < kFineWaitUs;
    if (fine) {
        // An ordinary timeout can be a whole clock tick (15.6 ms) late.
        (void)ExSetTimer(timer_, RelativeUs(us).QuadPart, 0, nullptr);
        limit += kFineSlackUs;
    }
    LARGE_INTEGER due = RelativeUs(limit);
    (void)KeWaitForSingleObject(&wake_, Executive, KernelMode, FALSE, &due);
    if (fine) (void)ExCancelTimer(timer_, nullptr);
}

// ---------------------------------------------------------------------------------------
// Stream and power
// ---------------------------------------------------------------------------------------
NTSTATUS StreamDevice::OpenStream(const StreamFormat& format)
{
    if (thread_) return STATUS_DEVICE_BUSY;
    if (!SetFormat(format)) return STATUS_INVALID_PARAMETER;
    InterlockedExchange(&exit_, 0);
    KeClearEvent(&wake_);
    timer_ = ExAllocateTimer(TimerFired, this, EX_TIMER_HIGH_RESOLUTION);       // without it waits are coarser

    HANDLE handle = nullptr;
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, nullptr, OBJ_KERNEL_HANDLE, nullptr, nullptr);
    const NTSTATUS status = PsCreateSystemThread(&handle, THREAD_ALL_ACCESS, &attributes, nullptr, nullptr, ThreadEntry, this);
    if (NT_SUCCESS(status)) {
        const NTSTATUS referenced = ObReferenceObjectByHandle(handle, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, &thread_, nullptr);
        NT_ASSERT(NT_SUCCESS(referenced));  // cannot fail for a handle this function has just created
        (void)referenced;
        ZwClose(handle);
    } else if (timer_) {
        (void)ExDeleteTimer(timer_, TRUE, TRUE, nullptr);
        timer_ = nullptr;
    }
    return status;
}

void StreamDevice::CloseStream()
{
    Client().SetState(StreamState::Stop);
    Client().DetachRing();
    Client().RemoveAllEvents();
    if (!thread_) return;
    InterlockedExchange(&exit_, 1);
    WakePump();
    (void)KeWaitForSingleObject(thread_, Executive, KernelMode, FALSE, nullptr);
    ObDereferenceObject(InterlockedExchangePointer(&thread_, nullptr));
    KeSetEvent(&idle_, IO_NO_INCREMENT, FALSE);     // for a RequestPower() that saw the thread but missed its last word
    if (timer_) (void)ExDeleteTimer(timer_, TRUE, TRUE, nullptr);
    timer_ = nullptr;
}

void StreamDevice::RequestPower(bool on)
{
    Client().SetPower(on);
    if (on) return;
    KeClearEvent(&idle_);
    if (thread_) WakePump();                // the thread confirms, also when it was idle
    else KeSetEvent(&idle_, IO_NO_INCREMENT, FALSE);
}

void StreamDevice::WaitPowerOff()
{
    LARGE_INTEGER due = RelativeUs(kPowerOffLimitMs * 1000ull);
    (void)KeWaitForSingleObject(&idle_, Executive, KernelMode, FALSE, &due);
}

// ---------------------------------------------------------------------------------------
// Speakers
// ---------------------------------------------------------------------------------------
void AudioDevice::Init(const AudioDeviceHost& host, AprHub* hub)
{
    InitPump();
    host_ = host;
    hw_.Init(&wake_, hub);
    engine_.Init(this, &hw_, &volume_);
}

AudioConfig AudioDevice::ReadConfig()
{
    return host_.ReadConfig ? host_.ReadConfig() : AudioConfig{kCeilingDefaultNegDb, false, true};
}

void AudioDevice::Report(EngineEvent event, HwStatus status)
{
    if (host_.Report) host_.Report(*this, event, status);
}

// ---------------------------------------------------------------------------------------
// Microphones
// ---------------------------------------------------------------------------------------
void CaptureDevice::Init(const CaptureDeviceHost& host, AprHub* hub)
{
    InitPump();
    host_ = host;
    hw_.Init(&wake_, hub);
    engine_.Init(this, &hw_, &volume_);
}

CaptureConfig CaptureDevice::ReadCaptureConfig()
{
    return host_.ReadConfig ? host_.ReadConfig() : kMicConfigDefault;
}

void CaptureDevice::Report(EngineEvent event, HwStatus status)
{
    if (host_.Report) host_.Report(*this, event, status);
}

// ---------------------------------------------------------------------------------------
// USB-C analog headset
// ---------------------------------------------------------------------------------------
void HeadphonesDevice::Init(const HeadphonesDeviceHost& host, AprHub* hub)
{
    InitPump();
    host_ = host;
    hw_.Init(&wake_, hub);
    engine_.Init(this, &hw_, &volume_);
}

AudioConfig HeadphonesDevice::ReadConfig()
{
    return host_.ReadConfig ? host_.ReadConfig() : AudioConfig{0, false, false};
}

void HeadphonesDevice::Report(EngineEvent event, HwStatus status)
{
    if (host_.Report) host_.Report(*this, event, status);
}

void HeadsetMicDevice::Init(const HeadsetMicDeviceHost& host, AprHub* hub)
{
    InitPump();
    host_ = host;
    hw_.Init(&wake_, hub);
    engine_.Init(this, &hw_, &volume_);
}

CaptureConfig HeadsetMicDevice::ReadCaptureConfig()
{
    return host_.ReadConfig ? host_.ReadConfig() : kMicConfigDefault;
}

void HeadsetMicDevice::Report(EngineEvent event, HwStatus status)
{
    if (host_.Report) host_.Report(*this, event, status);
}

// ---------------------------------------------------------------------------------------
// All endpoints
// ---------------------------------------------------------------------------------------
void AudioCore::Init(const AudioDeviceHost& speaker, const CaptureDeviceHost& mic,
                     const HeadphonesDeviceHost& headphones, const HeadsetMicDeviceHost& headsetMic)
{
    hub_.Init();
    speaker_.Init(speaker, &hub_);
    mic_.Init(mic, &hub_);
    headphones_.Init(headphones, &hub_);
    headsetMic_.Init(headsetMic, &hub_);
    voice_.Init(&hub_, &voiceInterlock_, {this, OnVoiceEnter, OnVoiceExit});
    InterlockedExchange(&systemPowerOn_, 1);
    InterlockedExchange(&headphonesConnected_, 0);
    InterlockedExchange(&headsetMicConnected_, 0);
}

void AudioCore::SetHeadsetEnabled(bool enabled)
{
    headphones_.SetEnabled(enabled);
    headsetMic_.SetEnabled(enabled);
}

void AudioCore::ApplyEffectivePower()
{
    const bool on = InterlockedCompareExchange(const_cast<volatile LONG*>(&systemPowerOn_), 0, 0) != 0 &&
                    voiceInterlock_.CanStartWasapi();
    speaker_.RequestPower(on);
    mic_.RequestPower(on);
    headphones_.RequestPower(on);
    headsetMic_.RequestPower(on);
    if (on) return;
    speaker_.WaitPowerOff();
    mic_.WaitPowerOff();
    headphones_.WaitPowerOff();
    headsetMic_.WaitPowerOff();
}

void AudioCore::OnVoiceEnter(void* context)
{
    static_cast<AudioCore*>(context)->ApplyEffectivePower();
}

void AudioCore::OnVoiceExit(void* context)
{
    static_cast<AudioCore*>(context)->ApplyEffectivePower();
}

void AudioCore::SetPower(bool on)
{
    InterlockedExchange(&systemPowerOn_, on ? 1 : 0);
    if (!on) (void)voice_.Stop(nullptr);
    ApplyEffectivePower();
}

void AudioCore::CloseStreams()
{
    (void)voice_.Stop(nullptr);
    speaker_.CloseStream();
    mic_.CloseStream();
    headphones_.CloseStream();
    headsetMic_.CloseStream();
}

NTSTATUS AudioCore::Release()
{
    const NTSTATUS voiceStatus = voice_.Release();
    const NTSTATUS hubStatus = hub_.Shutdown();
    return NT_SUCCESS(voiceStatus) ? hubStatus : voiceStatus;
}

} // namespace audio
} // namespace epi
