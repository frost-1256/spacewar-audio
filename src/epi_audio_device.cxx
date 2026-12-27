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

void AudioDevice::Init(const AudioDeviceHost& host)
{
    host_ = host;
    KeInitializeSpinLock(&lock_);
    KeInitializeEvent(&wake_, SynchronizationEvent, FALSE);
    KeInitializeEvent(&idle_, NotificationEvent, TRUE);
    hw_.Init(&wake_);
    engine_.Init(this, &hw_, &volume_);
}

// ---------------------------------------------------------------------------------------
// IAudioPlatform
// ---------------------------------------------------------------------------------------
UINT64 AudioDevice::NowUs()
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    const UINT64 ticks = static_cast<UINT64>(counter.QuadPart);
    const UINT64 rate = static_cast<UINT64>(frequency.QuadPart);
    return ticks / rate * 1000000 + ticks % rate * 1000000 / rate;
}

UINT8 AudioDevice::Lock()
{
    KIRQL irql;
    KeAcquireSpinLock(&lock_, &irql);
    return irql;
}

void AudioDevice::Unlock(UINT8 state) { KeReleaseSpinLock(&lock_, state); }
void AudioDevice::SignalClient(void* event) { KeSetEvent(static_cast<KEVENT*>(event), IO_NO_INCREMENT, FALSE); }
void AudioDevice::WakePump() { KeSetEvent(&wake_, IO_NO_INCREMENT, FALSE); }

AudioConfig AudioDevice::ReadConfig()
{
    return host_.ReadConfig ? host_.ReadConfig() : AudioConfig{kCeilingDefaultNegDb, false, true};
}

void AudioDevice::Report(EngineEvent event, HwStatus status)
{
    if (host_.Report) host_.Report(*this, event, status);
}

// ---------------------------------------------------------------------------------------
// Pump thread
// ---------------------------------------------------------------------------------------
void AudioDevice::ThreadEntry(void* context)
{
    static_cast<AudioDevice*>(context)->ThreadMain();
    PsTerminateSystemThread(STATUS_SUCCESS);
}

void AudioDevice::ThreadMain()
{
    (void)KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);     // a late refill is audible
    for (;;) {
        const UINT32 wait = engine_.Pump();
        if (engine_.Idle()) {
            // Only this thread switches the hardware on, so this holds until the next Pump().
            KeSetEvent(&idle_, IO_NO_INCREMENT, FALSE);
            if (wait && InterlockedCompareExchange(&exit_, 0, 0)) return;
        }
        if (wait) Wait(wait);
    }
}

void AudioDevice::TimerFired(PEX_TIMER, void* context) { static_cast<AudioDevice*>(context)->WakePump(); }

void AudioDevice::Wait(UINT32 us)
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
NTSTATUS AudioDevice::OpenStream(UINT32 bitsPerSample)
{
    if (thread_) return STATUS_DEVICE_BUSY;
    if (!engine_.SetFormat(bitsPerSample)) return STATUS_INVALID_PARAMETER;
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

void AudioDevice::CloseStream()
{
    engine_.SetState(StreamState::Stop);
    engine_.DetachRing();
    engine_.RemoveAllEvents();
    if (!thread_) return;
    InterlockedExchange(&exit_, 1);
    WakePump();
    (void)KeWaitForSingleObject(thread_, Executive, KernelMode, FALSE, nullptr);
    ObDereferenceObject(InterlockedExchangePointer(&thread_, nullptr));
    KeSetEvent(&idle_, IO_NO_INCREMENT, FALSE);     // for a SetPower() that saw the thread but missed its last word
    if (timer_) (void)ExDeleteTimer(timer_, TRUE, TRUE, nullptr);
    timer_ = nullptr;
}

void AudioDevice::SetPower(bool on)
{
    engine_.SetPower(on);
    if (on) return;
    KeClearEvent(&idle_);
    if (!thread_) {
        KeSetEvent(&idle_, IO_NO_INCREMENT, FALSE);
        return;
    }
    WakePump();                             // the thread confirms, also when it was idle
    LARGE_INTEGER due = RelativeUs(kPowerOffLimitMs * 1000ull);
    (void)KeWaitForSingleObject(&idle_, Executive, KernelMode, FALSE, &due);
}

} // namespace audio
} // namespace epi
