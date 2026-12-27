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
enum : ULONG { kTopologyPinBridge = 0, kTopologyPinSpeaker = 1 };
enum : ULONG { kMicTopologyPinMicrophone = 0, kMicTopologyPinBridge = 1 };
enum : ULONG { kMicWavePinBridge = 0, kMicWavePinCapture = 1 };

enum class Endpoint : ULONG { Speaker, Mic };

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
        if (endpoint == Endpoint::Mic) return core_->Mic();
        return core_->Speaker();
    }
    PDEVICE_OBJECT Owner() const { return owner_; }
    // One stream at a time for each endpoint.
    bool ClaimStream(Endpoint endpoint) { return InterlockedCompareExchange(&streams_[ULONG(endpoint)], 1, 0) == 0; }
    void ReturnStream(Endpoint endpoint) { InterlockedExchange(&streams_[ULONG(endpoint)], 0); }

private:
    Adapter() : CUnknown(nullptr) {}
    void SetPower(DEVICE_POWER_STATE state);

    PDEVICE_OBJECT owner_ = nullptr;
    epi::audio::AudioCore* core_ = nullptr;
    volatile LONG streams_[2] = {};
};

NTSTATUS CreateWaveMiniport(Adapter* adapter, Endpoint endpoint, PUNKNOWN* out);
NTSTATUS CreateTopologyMiniport(Adapter* adapter, Endpoint endpoint, PUNKNOWN* out);

// Answers KSPROPERTY_TYPE_BASICSUPPORT with access flags only.
NTSTATUS AnswerAccessFlags(PPCPROPERTY_REQUEST request, ULONG flags);
