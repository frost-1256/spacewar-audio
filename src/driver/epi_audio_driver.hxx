// SPDX-License-Identifier: MIT
//
// EpiAudio.sys (Akatsuki Project): PortCls WaveRT driver for the stereo speakers and the
// two microphones of the Nothing Phone (1) (SM7325). Shared declarations of the PortCls side.
//
//   driver.cxx     entry points, PnP and power, registry
//   wave.cxx       WaveRT miniports and streams: the subdevices "Wave" and "WaveMic"
//   topology.cxx   volume and mute: the subdevices "Topology" and "TopologyMic"
//
// Everything below PortCls is in src/epi_audio_device.* and is tested on the host.
#pragma once
#include <ntddk.h>
#include <windef.h>
#define _NEW_DELETE_OPERATORS_          // ours are in driver.cxx
#include <portcls.h>
#include <stdunk.h>
#include <ksdebug.h>
#include "../epi_audio_device.hxx"

#define EPIAUDIO_TAG 'uApE'
#define EpiLog(fmt, ...) DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_WARNING_LEVEL, "EpiAudio: " fmt "\n", __VA_ARGS__)

// Non-paged, zeroed. nullptr without memory.
void* __cdecl operator new(size_t size, POOL_FLAGS flags, ULONG tag) noexcept;
void __cdecl operator delete(void* p, size_t size) noexcept;
void __cdecl operator delete(void* p, POOL_FLAGS flags, ULONG tag) noexcept;

// Pin numbers. The bridge pins are connected with each other by StartDevice().
enum : ULONG { kWavePinSink = 0, kWavePinBridge = 1 };
enum : ULONG { kTopologyPinBridge = 0, kTopologyPinSpeaker = 1, kTopologyPinHeadphones = 1 };
enum : ULONG { kMicTopologyPinMicrophone = 0, kMicTopologyPinHeadsetMic = 0, kMicTopologyPinBridge = 1 };
enum : ULONG { kMicWavePinBridge = 0, kMicWavePinCapture = 1 };

enum class Endpoint : ULONG { Speaker = 0, Mic = 1, Headphones = 2, HeadsetMic = 3 };
constexpr ULONG kEndpointCount = 4;

constexpr bool IsCaptureEndpoint(Endpoint endpoint)
{
    return endpoint == Endpoint::Mic || endpoint == Endpoint::HeadsetMic;
}
constexpr bool IsDynamicJackEndpoint(Endpoint endpoint)
{
    return endpoint == Endpoint::Headphones || endpoint == Endpoint::HeadsetMic;
}
constexpr ULONG JackPinOf(Endpoint endpoint)
{
    return IsCaptureEndpoint(endpoint) ? ULONG(kMicTopologyPinMicrophone) : ULONG(kTopologyPinSpeaker);
}

// Owns the device. The miniports and PortCls (for power management) hold references.
class Adapter final : public IAdapterPowerManagement3, public CUnknown {
public:
    DECLARE_STD_UNKNOWN();
    IMP_IAdapterPowerManagement3;

    static NTSTATUS Create(PDEVICE_OBJECT owner, Adapter** out);
    ~Adapter();

    epi::audio::AudioCore& Core() { return *core_; }
    epi::audio::StreamDevice& Device(Endpoint endpoint)
    {
        switch (endpoint) {
        case Endpoint::Mic: return core_->Mic();
        case Endpoint::Headphones: return core_->Headphones();
        case Endpoint::HeadsetMic: return core_->HeadsetMic();
        default: return core_->Speaker();
        }
    }
    PDEVICE_OBJECT Owner() const { return owner_; }
    // One stream at a time for each endpoint.
    bool ClaimStream(Endpoint endpoint) { return InterlockedCompareExchange(&streams_[ULONG(endpoint)], 1, 0) == 0; }
    void ReturnStream(Endpoint endpoint) { InterlockedExchange(&streams_[ULONG(endpoint)], 0); }

    // Dynamic jack state and PortCls KSEVENT_PINCAPS_JACKINFOCHANGE notification.
    bool IsJackConnected(Endpoint endpoint) const;
    void RegisterJackEvents(Endpoint endpoint, PPORTEVENTS portEvents);
    void UnregisterJackEvents(Endpoint endpoint);
    void SetJackConnected(Endpoint endpoint, bool connected);

private:
    Adapter() : CUnknown(nullptr) { KeInitializeSpinLock(&jackLock_); }
    void SetPower(DEVICE_POWER_STATE state);

    PDEVICE_OBJECT owner_ = nullptr;
    epi::audio::AudioCore* core_ = nullptr;
    volatile LONG streams_[kEndpointCount] = {};
    KSPIN_LOCK jackLock_ = {};
    PPORTEVENTS jackEvents_[kEndpointCount] = {};
};

#ifdef EPI_AUDIO_HOST_GLUE
// Exposed only for host glue tests to exercise live jack transitions through PortCls.
Adapter* EpiAudioCurrentAdapter();
#endif

NTSTATUS CreateWaveMiniport(Adapter* adapter, Endpoint endpoint, PUNKNOWN* out);
NTSTATUS CreateTopologyMiniport(Adapter* adapter, Endpoint endpoint, PUNKNOWN* out);

// Answers KSPROPERTY_TYPE_BASICSUPPORT with access flags only.
NTSTATUS AnswerAccessFlags(PPCPROPERTY_REQUEST request, ULONG flags);
