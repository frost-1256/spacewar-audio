// SPDX-License-Identifier: MIT
//
// Ref-counted VoiceInterlock governing hardware arbitration between PortCls WASAPI ASM
// streams and an active Q6Voice cellular call (PRIMARY_MI2S_RX + TX_CDC_DMA_TX_3 +
// TFA9873 + WCD9385). When refcount == 0, WASAPI runs 100% untouched.
//
// Freestanding: compiles identically in WDK ARM64 kernel builds and host unit tests.
#pragma once
#ifdef _KERNEL_MODE
#include <ntddk.h>
#else
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace epi {
namespace audio {

enum class VoiceRoute : UINT32 {
    Handset = 0,        // TFA9873 top earpiece (0x34) only, bottom (0x35) in Powerdown
    Speaker = 1,        // TFA9873 both amps (0x34 + 0x35)
};

constexpr bool IsValidVoiceSessionId(UINT32 sessionId) { return sessionId <= 1; }
constexpr bool IsValidVoiceRoute(UINT32 route) { return route <= static_cast<UINT32>(VoiceRoute::Speaker); }
constexpr bool IsValidVoiceMute(UINT32 txMute) { return txMute <= 1; }
constexpr bool IsValidVoiceVolume(UINT32 step) { return step <= 100; }

class VoiceInterlock final {
public:
    VoiceInterlock() = default;
    VoiceInterlock(const VoiceInterlock&) = delete;
    VoiceInterlock& operator=(const VoiceInterlock&) = delete;

    // Increments active voice reference count. Returns true when transitioning 0 -> 1.
    bool Acquire()
    {
        return InterlockedIncrement(&refs_) == 1;
    }

    // Decrements active voice reference count safely (never underflows below 0).
    // Returns true when transitioning 1 -> 0; *released (optional) is false on underflow.
    bool Release(bool* released = nullptr)
    {
        for (;;) {
            const LONG cur = InterlockedCompareExchange(&refs_, 0, 0);
            if (cur <= 0) {
                if (released) *released = false;
                return false;
            }
            if (InterlockedCompareExchange(&refs_, cur - 1, cur) == cur) {
                if (released) *released = true;
                return cur == 1;
            }
        }
    }

    LONG RefCount() const
    {
        return InterlockedCompareExchange(const_cast<volatile LONG*>(&refs_), 0, 0);
    }

    bool Active() const { return RefCount() > 0; }
    bool CanStartWasapi() const { return !Active(); }

private:
    volatile LONG refs_ = 0;
};

} // namespace audio
} // namespace epi
