// SPDX-License-Identifier: MIT
//
// Entry points, PnP and power management, registry. See epi_audio_driver.hxx.
//
// StartDevice() touches no hardware: the ADSP channel, the pins, the amplifiers and the
// codec are used only while a stream runs, and for the fade-out behind a playback.
#include <initguid.h>
#include "epi_audio_driver.hxx"

using namespace epi::audio;

extern "C" DRIVER_INITIALIZE DriverEntry;
static DRIVER_ADD_DEVICE AddDevice;
static DRIVER_UNLOAD DriverUnload;
_Dispatch_type_(IRP_MJ_PNP) static DRIVER_DISPATCH DispatchPnp;
static NTSTATUS StartDevice(PDEVICE_OBJECT DeviceObject, PIRP Irp, PRESOURCELIST ResourceList);

namespace {

constexpr ULONG kMaxSubdevices = 8;
constexpr UINT32 kRetryMs = 100;
constexpr UINT32 kPreviousDeviceMs = 2000;
constexpr UINT32 kUnloadRetryMs = 1000;

PDRIVER_UNLOAD g_PortClsUnload;
UNICODE_STRING g_ServiceKey;                // null-terminated copy
Adapter* volatile g_Adapter;                // no reference: the destructor clears it
AudioCore* volatile g_Orphan;               // GLINK never confirmed its close

void SleepMs(UINT32 ms) { KernelDelay().SleepMs(ms); }

// ---------------------------------------------------------------------------------------
// Registry: HKLM\SYSTEM\CurrentControlSet\Services\EpiAudio
// ---------------------------------------------------------------------------------------
HANDLE OpenServiceKey()
{
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &g_ServiceKey, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, nullptr, nullptr);
    HANDLE key = nullptr;
    return NT_SUCCESS(ZwOpenKey(&key, KEY_READ | KEY_CREATE_SUB_KEY, &attributes)) ? key : nullptr;
}

UINT32 ReadDword(HANDLE key, PCWSTR name, UINT32 fallback)
{
    UNICODE_STRING value;
    RtlInitUnicodeString(&value, name);
    struct {
        KEY_VALUE_PARTIAL_INFORMATION Info;
        UCHAR Data[8];
    } buffer = {};
    ULONG length = 0;
    if (!NT_SUCCESS(ZwQueryValueKey(key, &value, KeyValuePartialInformation, &buffer, sizeof(buffer), &length)) ||
        buffer.Info.Type != REG_DWORD || buffer.Info.DataLength != sizeof(UINT32)) return fallback;
    UINT32 result = 0;
    RtlCopyMemory(&result, buffer.Info.Data, sizeof(result));
    return result;
}

HANDLE OpenParameters()
{
    const HANDLE service = OpenServiceKey();
    if (!service) return nullptr;
    UNICODE_STRING name = RTL_CONSTANT_STRING(L"Parameters");
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, service, nullptr);
    HANDLE key = nullptr;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_READ, &attributes))) key = nullptr;
    ZwClose(service);
    return key;
}

// Pump threads, before every hardware start: a change is used from the next stream on.
AudioConfig ReadConfig()
{
    AudioConfig config = {kCeilingDefaultNegDb, false, true};
    if (const HANDLE key = OpenParameters()) {
        config.CeilingNegDb = ClampCeiling(ReadDword(key, L"MaxCeilingNegDb", kCeilingDefaultNegDb));
        config.Receiver = ReadDword(key, L"UseReceiverProfile", 0) != 0;
        config.Protect = ReadDword(key, L"ProtectEnable", 1) != 0;
        ZwClose(key);
    }
    return config;
}

// The engine limits the values.
CaptureConfig ReadMicConfig()
{
    CaptureConfig config = kMicConfigDefault;
    if (const HANDLE key = OpenParameters()) {
        config.AnalogGain = ReadDword(key, L"MicAnalogGain", kMicGainDefault);
        config.BoostDb = ReadDword(key, L"MicBoostDb", kMicBoostDefaultDb);
        config.Input[0] = ReadDword(key, L"MicInputLeft", kMicInputDefault);
        config.Input[1] = ReadDword(key, L"MicInputRight", kMicInputDefault);
        ZwClose(key);
    }
    return config;
}

// There is no kernel debugger on the phone, so the last results can be read with
//   reg query HKLM\SYSTEM\CurrentControlSet\Services\EpiAudio\Status
//   reg query HKLM\SYSTEM\CurrentControlSet\Services\EpiAudio\MicStatus
// The keys are volatile and hold nothing the driver ever reads back.
struct StatusValue { PCWSTR Name; UINT32 Value; };
void WriteValues(PCWSTR subkey, const StatusValue* values, ULONG count)
{
    const HANDLE service = OpenServiceKey();
    if (!service) return;
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, subkey);
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, service, nullptr);
    HANDLE key = nullptr;
    if (NT_SUCCESS(ZwCreateKey(&key, KEY_WRITE, &attributes, 0, nullptr, REG_OPTION_VOLATILE, nullptr))) {
        for (ULONG i = 0; i < count; ++i) {
            RtlInitUnicodeString(&name, values[i].Name);
            UINT32 data = values[i].Value;
            (void)ZwSetValueKey(key, &name, 0, REG_DWORD, &data, sizeof(data));
        }
        ZwClose(key);
    }
    ZwClose(service);
}

void WriteStatus(const AudioDevice& device, EngineEvent event, HwStatus status)
{
    const EngineStats& stats = device.Engine().Stats();
    const HwDiag& diag = device.Diag();
    const ProtectStats protect = device.Engine().Protection();
    EpiLog("%s, status %d, step %u, code 0x%08X, periods %u, underruns %u, longest gap %u us, SMMU blockers 0x%X, kept buffers %d",
           event == EngineEvent::Started ? "started" : event == EngineEvent::Stopped ? "stopped" : "FAULT", static_cast<INT32>(status),
           static_cast<UINT32>(diag.Step), static_cast<UINT32>(diag.Code), stats.Periods, stats.Underruns, stats.LongestGapUs,
           diag.Smmu.Blockers, diag.KeptBuffers);

    const StatusValue values[] = {
        {L"Event", static_cast<UINT32>(event)},             // 0 started, 1 stopped, 2 fault
        {L"Starts", stats.Starts},
        {L"Resumes", stats.Resumes},
        {L"Faults", stats.Faults},
        {L"LastFault", static_cast<UINT32>(stats.LastFault)},       // HwStatus
        {L"Step", static_cast<UINT32>(diag.Step)},                  // HwStep
        {L"Code", static_cast<UINT32>(diag.Code)},
        {L"Periods", stats.Periods},
        {L"DroppedPeriods", stats.DroppedPeriods},
        {L"Underruns", stats.Underruns},
        {L"LongestGapUs", stats.LongestGapUs},
        {L"StartMs", diag.StartMs},
        {L"StopMs", diag.StopMs},
        {L"SmmuBlockers", diag.Smmu.Blockers},
        {L"SmmuFsr", diag.Smmu.Cb22Fsr},
        {L"SmmuFar", diag.Smmu.Cb22FarLo},
        {L"TopStatus0", diag.AmpStatus0[0]},                // registers 0x10 and 0x11 before the last power-down
        {L"TopStatus1", diag.AmpStatus1[0]},
        {L"BottomStatus0", diag.AmpStatus0[1]},
        {L"BottomStatus1", diag.AmpStatus1[1]},
        {L"SafetyResets", diag.SafetyResets},
        {L"LastWriteStatus", diag.LastWriteStatus},
        {L"KeptBuffers", static_cast<UINT32>(diag.KeptBuffers)},
        {L"ProtectEnabled", protect.Enabled ? 1u : 0u},     // speaker protection since the last start
        {L"ProtectMaxCutMilliDb", protect.MaxCutMilliDb},
        {L"ProtectLimiterHits", protect.LimiterHits},       // frames above the threshold
        {L"ProtectThermalPeakPermille", protect.ThermalPeakPermille},
        {L"GlinkRelease", static_cast<UINT32>(diag.Release)},
    };
    WriteValues(L"Status", values, ARRAYSIZE(values));
}

void WriteMicStatus(const CaptureDevice& device, EngineEvent event, HwStatus status)
{
    const CaptureStats stats = device.Engine().Stats();
    const MicDiag& diag = device.Diag();
    EpiLog("mic %s, status %d, step %u, code 0x%08X, periods %u, overruns %u, longest gap %u us, SMMU blockers 0x%X, kept buffers %d",
           event == EngineEvent::Started ? "started" : event == EngineEvent::Stopped ? "stopped" : "FAULT", static_cast<INT32>(status),
           static_cast<UINT32>(diag.Step), static_cast<UINT32>(diag.Code), stats.Periods, stats.Overruns, stats.LongestGapUs,
           diag.Smmu.Blockers, diag.KeptBuffers);
    const StatusValue values[] = {
        {L"Event", static_cast<UINT32>(event)},             // 0 started, 1 stopped, 2 fault
        {L"Starts", stats.Starts},
        {L"Faults", stats.Faults},
        {L"LastFault", static_cast<UINT32>(stats.LastFault)},       // HwStatus
        {L"Step", static_cast<UINT32>(diag.Step)},                  // MicStep
        {L"Code", static_cast<UINT32>(diag.Code)},
        {L"Periods", stats.Periods},
        {L"SilentPeriods", stats.SilentPeriods},
        {L"DroppedPeriods", stats.DroppedPeriods},
        {L"Overruns", stats.Overruns},
        {L"TimeJumps", diag.TimeJumps},
        {L"LongestGapUs", stats.LongestGapUs},
        {L"StartMs", diag.StartMs},
        {L"StopMs", diag.StopMs},
        {L"CodecId", diag.CodecId},                         // 0x010D
        {L"Variant", diag.Variant},                         // 5: WCD9385
        {L"Channels", stats.Channels},
        {L"AnalogGain", stats.Config.AnalogGain},
        {L"BoostDb", stats.Config.BoostDb},
        {L"InputLeft", stats.Config.Input[0]},              // AMIC number, also of the mono channel
        {L"InputRight", stats.Config.Input[1]},
        {L"PeakAbs", stats.PeakAbs[0]},                     // of the last recording, before volume and boost
        {L"RmsAbs", stats.RmsAbs[0]},
        {L"PeakAbsRight", stats.PeakAbs[1]},                // 0 for a mono recording
        {L"RmsAbsRight", stats.RmsAbs[1]},
        {L"SwrReadRetries", diag.SwrReadRetries},
        {L"SmmuBlockers", diag.Smmu.Blockers},
        {L"SmmuFsr", diag.Smmu.Cb22Fsr},
        {L"LastReadStatus", diag.LastReadStatus},
        {L"StrayWrites", diag.StrayWrites},
        {L"KeptBuffers", static_cast<UINT32>(diag.KeptBuffers)},
        {L"VotesLeft", diag.VotesLeft},                     // bit 0: block 3, bit 1: block 4
        {L"UndoFailures", diag.UndoFailures},
        {L"GlinkRelease", static_cast<UINT32>(diag.Release)},
    };
    WriteValues(L"MicStatus", values, ARRAYSIZE(values));
}

// Opt-in registry gate for USB-C analog headset hardware (default 0 until live Stage 0 verifies L17 + Bolero RX).
bool ReadHeadsetEnable()
{
    bool enabled = false;
    if (const HANDLE key = OpenParameters()) {
        enabled = ReadDword(key, L"HeadsetEnable", 0) != 0;
        ZwClose(key);
    }
    return enabled;
}

AudioConfig ReadHeadphonesConfig()
{
    if (Adapter* adapter = g_Adapter) adapter->Core().SetHeadsetEnabled(ReadHeadsetEnable());
    return {0, false, false};
}

CaptureConfig ReadHeadsetMicConfig()
{
    if (Adapter* adapter = g_Adapter) adapter->Core().SetHeadsetEnabled(ReadHeadsetEnable());
    CaptureConfig config = ReadMicConfig();
    config.Input[0] = config.Input[1] = kMicInputDefault;
    return config;
}

void WriteHeadphonesStatus(const HeadphonesDevice& device, EngineEvent event, HwStatus status)
{
    const EngineStats& stats = device.Engine().Stats();
    const HeadsetDiag& diag = device.Diag();
    EpiLog("headphones %s, status %d, step %u, code 0x%08X, periods %u, underruns %u, kept buffers %d",
           event == EngineEvent::Started ? "started" : event == EngineEvent::Stopped ? "stopped" : "FAULT",
           static_cast<INT32>(status), static_cast<UINT32>(diag.Step), static_cast<UINT32>(diag.Code),
           stats.Periods, stats.Underruns, diag.KeptBuffers);
    const StatusValue values[] = {
        {L"Event", static_cast<UINT32>(event)},
        {L"Starts", stats.Starts},
        {L"Faults", stats.Faults},
        {L"LastFault", static_cast<UINT32>(stats.LastFault)},
        {L"Step", static_cast<UINT32>(diag.Step)},
        {L"Code", static_cast<UINT32>(diag.Code)},
        {L"Periods", stats.Periods},
        {L"DroppedPeriods", stats.DroppedPeriods},
        {L"Underruns", stats.Underruns},
        {L"FsaDeviceId", diag.FsaDeviceId},
        {L"FsaMode", diag.FsaModeApplied},
        {L"CodecId", diag.CodecId},
        {L"Variant", diag.Variant},
        {L"TxSwrDevice", diag.TxSwrDevice},
        {L"RxSwrDevice", diag.RxSwrDevice},
        {L"VotesLeft", diag.VotesLeft},
        {L"KeptBuffers", static_cast<UINT32>(diag.KeptBuffers)},
    };
    WriteValues(L"HeadsetStatus", values, ARRAYSIZE(values));
}

void WriteHeadsetMicStatus(const HeadsetMicDevice&, EngineEvent, HwStatus) {}

// TRUE when GLINK has let go of an earlier device.
bool ReleaseOrphan()
{
    AudioCore* orphan = g_Orphan;
    if (!orphan) return true;
    if (!NT_SUCCESS(orphan->Release())) return false;
    g_Orphan = nullptr;
    delete orphan;
    return true;
}

// Creates a port with its miniport and registers the pair. *Port gets a reference.
NTSTATUS InstallSubdevice(PDEVICE_OBJECT DeviceObject, PIRP Irp, PRESOURCELIST Resources, Adapter* Owner, PCWSTR Name,
                          REFGUID PortClass, Endpoint Kind, NTSTATUS (*Create)(Adapter*, Endpoint, PUNKNOWN*), PPORT* Port)
{
    PPORT port = nullptr;
    PUNKNOWN miniport = nullptr;
    NTSTATUS status = PcNewPort(&port, PortClass);
    if (NT_SUCCESS(status)) status = Create(Owner, Kind, &miniport);
    if (NT_SUCCESS(status)) status = port->Init(DeviceObject, Irp, miniport, static_cast<PADAPTERPOWERMANAGEMENT3>(Owner), Resources);
    if (NT_SUCCESS(status)) status = PcRegisterSubdevice(DeviceObject, const_cast<PWSTR>(Name), port);
    if (miniport) miniport->Release();      // the port keeps its own
    if (NT_SUCCESS(status)) *Port = port;
    else if (port) port->Release();
    if (!NT_SUCCESS(status)) EpiLog("subdevice %ls failed 0x%08X", Name, static_cast<UINT32>(status));
    return status;
}

} // namespace

// ---------------------------------------------------------------------------------------
// Memory
// ---------------------------------------------------------------------------------------
void* __cdecl operator new(size_t size, POOL_FLAGS flags, ULONG tag) noexcept { return ExAllocatePool2(flags, size, tag); }
// operator delete(void*) comes from stdunk.lib.
void __cdecl operator delete(void* p, size_t) noexcept { if (p) ExFreePoolWithTag(p, EPIAUDIO_TAG); }
void __cdecl operator delete(void* p, POOL_FLAGS, ULONG) noexcept { if (p) ExFreePoolWithTag(p, EPIAUDIO_TAG); }

// ---------------------------------------------------------------------------------------
// Adapter
// ---------------------------------------------------------------------------------------
NTSTATUS Adapter::Create(PDEVICE_OBJECT owner, Adapter** out)
{
    auto* adapter = new (POOL_FLAG_NON_PAGED, EPIAUDIO_TAG) Adapter();
    if (!adapter) return STATUS_INSUFFICIENT_RESOURCES;
    adapter->AddRef();
    adapter->owner_ = owner;
    adapter->core_ = new (POOL_FLAG_NON_PAGED, EPIAUDIO_TAG) AudioCore();
    if (!adapter->core_) {
        adapter->Release();
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    adapter->core_->Init({ReadConfig, WriteStatus}, {ReadMicConfig, WriteMicStatus},
                         {ReadHeadphonesConfig, WriteHeadphonesStatus}, {ReadHeadsetMicConfig, WriteHeadsetMicStatus});
    adapter->core_->SetHeadsetEnabled(ReadHeadsetEnable());
    // Two devices would fight over the same pins.
    if (InterlockedCompareExchangePointer(reinterpret_cast<PVOID volatile*>(&g_Adapter), adapter, nullptr)) {
        adapter->Release();
        return STATUS_DEVICE_BUSY;
    }
    *out = adapter;
    return STATUS_SUCCESS;
}

Adapter::~Adapter()
{
    for (ULONG i = 0; i < kEndpointCount; ++i) UnregisterJackEvents(static_cast<Endpoint>(i));
    if (core_) {
        core_->CloseStreams();              // done already: every stream holds a reference to this object
        // GLINK may still call into a channel that it has not closed. The device then
        // stays, and DriverUnload() waits for it.
        if (NT_SUCCESS(core_->Release())) delete core_;
        else g_Orphan = core_;
    }
    (void)InterlockedCompareExchangePointer(reinterpret_cast<PVOID volatile*>(&g_Adapter), nullptr, this);
}

bool Adapter::IsJackConnected(Endpoint endpoint) const
{
    if (!core_) return false;
    switch (endpoint) {
    case Endpoint::Headphones: return core_->IsHeadphonesConnected();
    case Endpoint::HeadsetMic: return core_->IsHeadsetMicConnected();
    default: return true;
    }
}

void Adapter::RegisterJackEvents(Endpoint endpoint, PPORTEVENTS portEvents)
{
    const ULONG index = static_cast<ULONG>(endpoint);
    if (index >= kEndpointCount || !portEvents) return;
    KIRQL irql;
    KeAcquireSpinLock(&jackLock_, &irql);
    jackEvents_[index] = portEvents;
    KeReleaseSpinLock(&jackLock_, irql);
}

void Adapter::UnregisterJackEvents(Endpoint endpoint)
{
    const ULONG index = static_cast<ULONG>(endpoint);
    if (index >= kEndpointCount) return;
    KIRQL irql;
    KeAcquireSpinLock(&jackLock_, &irql);
    jackEvents_[index] = nullptr;
    KeReleaseSpinLock(&jackLock_, irql);
}

void Adapter::SetJackConnected(Endpoint endpoint, bool connected)
{
    if (!core_ || !IsDynamicJackEndpoint(endpoint)) return;
    const bool changed = endpoint == Endpoint::Headphones
        ? core_->SetHeadphonesConnected(connected)
        : core_->SetHeadsetMicConnected(connected);
    if (!changed) return;

    const ULONG index = static_cast<ULONG>(endpoint);
    KIRQL irql;
    KeAcquireSpinLock(&jackLock_, &irql);
    // IPortEvents::GenerateEventList is documented callable at IRQL <= DISPATCH_LEVEL.
    // Calling under jackLock_ guarantees the non-owning pointer cannot be unregistered mid-call.
    if (PPORTEVENTS events = jackEvents_[index]) {
        events->GenerateEventList(const_cast<GUID*>(&KSEVENTSETID_PinCapsChange),
                                  KSEVENT_PINCAPS_JACKINFOCHANGE,
                                  TRUE,
                                  JackPinOf(endpoint),
                                  FALSE,
                                  ULONG(-1));
    }
    KeReleaseSpinLock(&jackLock_, irql);
}

#ifdef EPI_AUDIO_HOST_GLUE
Adapter* EpiAudioCurrentAdapter() { return g_Adapter; }
#endif

STDMETHODIMP_(NTSTATUS) Adapter::NonDelegatingQueryInterface(REFIID iid, PVOID* object)
{
    if (IsEqualGUID(iid, IID_IUnknown)) *object = PVOID(PUNKNOWN(PADAPTERPOWERMANAGEMENT3(this)));
    else if (IsEqualGUID(iid, IID_IAdapterPowerManagement)) *object = PVOID(PADAPTERPOWERMANAGEMENT3(this));     // same first methods
    else if (IsEqualGUID(iid, IID_IAdapterPowerManagement2)) *object = PVOID(PADAPTERPOWERMANAGEMENT3(this));
    else if (IsEqualGUID(iid, IID_IAdapterPowerManagement3)) *object = PVOID(PADAPTERPOWERMANAGEMENT3(this));
    else {
        *object = nullptr;
        return STATUS_INVALID_PARAMETER;
    }
    PUNKNOWN(*object)->AddRef();
    return STATUS_SUCCESS;
}

// PASSIVE_LEVEL. D1..D3: returns after the amplifiers and the codec are down, both streams
// are closed and GLINK is released. D0: streams that are still in KSSTATE_RUN start again by
// themselves.
void Adapter::SetPower(DEVICE_POWER_STATE state) { core_->SetPower(state == PowerDeviceD0); }

STDMETHODIMP_(void) Adapter::PowerChangeState(POWER_STATE NewState) { SetPower(NewState.DeviceState); }
STDMETHODIMP_(void) Adapter::PowerChangeState2(DEVICE_POWER_STATE NewDeviceState, SYSTEM_POWER_STATE) { SetPower(NewDeviceState); }
STDMETHODIMP_(void) Adapter::PowerChangeState3(DEVICE_POWER_STATE NewDeviceState, SYSTEM_POWER_STATE, PC_EXIT_LATENCY)
{
    SetPower(NewDeviceState);
}
STDMETHODIMP_(NTSTATUS) Adapter::QueryPowerChangeState(POWER_STATE) { return STATUS_SUCCESS; }
STDMETHODIMP_(NTSTATUS) Adapter::QueryDeviceCapabilities(PDEVICE_CAPABILITIES) { return STATUS_SUCCESS; }
STDMETHODIMP_(NTSTATUS) Adapter::D3ExitLatencyChanged(PC_EXIT_LATENCY) { return STATUS_SUCCESS; }

// ---------------------------------------------------------------------------------------
// Properties
// ---------------------------------------------------------------------------------------
NTSTATUS AnswerAccessFlags(PPCPROPERTY_REQUEST request, ULONG flags)
{
    if (request->ValueSize >= sizeof(KSPROPERTY_DESCRIPTION)) {
        auto* description = static_cast<PKSPROPERTY_DESCRIPTION>(request->Value);
        RtlZeroMemory(description, sizeof(*description));
        description->AccessFlags = flags;
        description->DescriptionSize = sizeof(*description);
        request->ValueSize = sizeof(*description);
        return STATUS_SUCCESS;
    }
    if (request->ValueSize >= sizeof(ULONG)) {
        *static_cast<ULONG*>(request->Value) = flags;
        request->ValueSize = sizeof(ULONG);
        return STATUS_SUCCESS;
    }
    if (request->ValueSize) return STATUS_BUFFER_TOO_SMALL;
    request->ValueSize = sizeof(KSPROPERTY_DESCRIPTION);
    return STATUS_BUFFER_OVERFLOW;
}

// ---------------------------------------------------------------------------------------
// PnP
// ---------------------------------------------------------------------------------------
static NTSTATUS AddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT PhysicalDeviceObject)
{
    return PcAddAdapterDevice(DriverObject, PhysicalDeviceObject, StartDevice, kMaxSubdevices, 0);
}

static NTSTATUS StartDevice(PDEVICE_OBJECT DeviceObject, PIRP Irp, PRESOURCELIST ResourceList)
{
    if (!ReleaseOrphan()) return STATUS_DEVICE_BUSY;
    // After a stop or a quick disable/enable the last references may still be on their way.
    for (UINT32 waited = 0; g_Adapter && waited < kPreviousDeviceMs; waited += kRetryMs) SleepMs(kRetryMs);

    Adapter* adapter = nullptr;
    NTSTATUS status = Adapter::Create(DeviceObject, &adapter);
    if (!NT_SUCCESS(status)) {
        EpiLog("start failed 0x%08X", static_cast<UINT32>(status));
        return status;
    }
    const PUNKNOWN unknown = static_cast<PADAPTERPOWERMANAGEMENT3>(adapter);
    status = PcRegisterAdapterPowerManagement(unknown, DeviceObject);
    const bool power = NT_SUCCESS(status);

    // The names are those of the INF.
    PPORT topology = nullptr;
    PPORT wave = nullptr;
    PPORT topologyMic = nullptr;
    PPORT waveMic = nullptr;
    PPORT topologyHeadphones = nullptr;
    PPORT waveHeadphones = nullptr;
    PPORT topologyHeadsetMic = nullptr;
    PPORT waveHeadsetMic = nullptr;
    const auto install = [&](PCWSTR name, REFGUID port, Endpoint endpoint, NTSTATUS (*create)(Adapter*, Endpoint, PUNKNOWN*), PPORT* out) {
        if (NT_SUCCESS(status)) status = InstallSubdevice(DeviceObject, Irp, ResourceList, adapter, name, port, endpoint, create, out);
    };
    install(L"Topology", CLSID_PortTopology, Endpoint::Speaker, CreateTopologyMiniport, &topology);
    install(L"Wave", CLSID_PortWaveRT, Endpoint::Speaker, CreateWaveMiniport, &wave);
    install(L"TopologyMic", CLSID_PortTopology, Endpoint::Mic, CreateTopologyMiniport, &topologyMic);
    install(L"WaveMic", CLSID_PortWaveRT, Endpoint::Mic, CreateWaveMiniport, &waveMic);
    install(L"TopologyHeadphones", CLSID_PortTopology, Endpoint::Headphones, CreateTopologyMiniport, &topologyHeadphones);
    install(L"WaveHeadphones", CLSID_PortWaveRT, Endpoint::Headphones, CreateWaveMiniport, &waveHeadphones);
    install(L"TopologyHeadsetMic", CLSID_PortTopology, Endpoint::HeadsetMic, CreateTopologyMiniport, &topologyHeadsetMic);
    install(L"WaveHeadsetMic", CLSID_PortWaveRT, Endpoint::HeadsetMic, CreateWaveMiniport, &waveHeadsetMic);
    if (NT_SUCCESS(status)) status = PcRegisterPhysicalConnection(DeviceObject, wave, kWavePinBridge, topology, kTopologyPinBridge);
    if (NT_SUCCESS(status))
        status = PcRegisterPhysicalConnection(DeviceObject, topologyMic, kMicTopologyPinBridge, waveMic, kMicWavePinBridge);
    if (NT_SUCCESS(status))
        status = PcRegisterPhysicalConnection(DeviceObject, waveHeadphones, kWavePinBridge, topologyHeadphones, kTopologyPinBridge);
    if (NT_SUCCESS(status))
        status = PcRegisterPhysicalConnection(DeviceObject, topologyHeadsetMic, kMicTopologyPinBridge, waveHeadsetMic, kMicWavePinBridge);
    const PPORT ports[] = {topology, wave, topologyMic, waveMic, topologyHeadphones, waveHeadphones, topologyHeadsetMic, waveHeadsetMic};
    for (PPORT port : ports)
        if (port) port->Release();
    if (!NT_SUCCESS(status) && power) (void)PcUnregisterAdapterPowerManagement(DeviceObject);
    adapter->Release();                     // PortCls and the miniports keep theirs
    EpiLog("device start: 0x%08X", static_cast<UINT32>(status));
    return status;
}

static NTSTATUS DispatchPnp(PDEVICE_OBJECT DeviceObject, PIRP Irp)
{
    const UCHAR minor = IoGetCurrentIrpStackLocation(Irp)->MinorFunction;
    if (minor == IRP_MN_REMOVE_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL || minor == IRP_MN_STOP_DEVICE) {
        // PnP requests of one device come one at a time, and the power registration below
        // holds a reference until it is taken back.
        Adapter* adapter = g_Adapter;
        if (adapter && adapter->Owner() == DeviceObject) {
            adapter->AddRef();
            adapter->Core().SetPower(false);
            (void)PcUnregisterAdapterPowerManagement(DeviceObject);
            const NTSTATUS status = PcDispatchIrp(DeviceObject, Irp);
            adapter->Release();
            return status;
        }
    }
    return PcDispatchIrp(DeviceObject, Irp);
}

// Every device is gone. If GLINK still holds pointers into the image, waiting is the
// only safe choice.
static void DriverUnload(PDRIVER_OBJECT DriverObject)
{
    while (!ReleaseOrphan()) {
        EpiLog("%s", "unload is waiting for GLINK to confirm the close");
        SleepMs(kUnloadRetryMs);
    }
    if (g_PortClsUnload) g_PortClsUnload(DriverObject);
    if (g_ServiceKey.Buffer) ExFreePoolWithTag(g_ServiceKey.Buffer, EPIAUDIO_TAG);
    g_ServiceKey.Buffer = nullptr;
}

extern "C" NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    const USHORT capacity = RegistryPath->Length + sizeof(WCHAR);
    g_ServiceKey.Buffer = static_cast<PWCH>(ExAllocatePool2(POOL_FLAG_NON_PAGED, capacity, EPIAUDIO_TAG));
    if (!g_ServiceKey.Buffer) return STATUS_INSUFFICIENT_RESOURCES;
    g_ServiceKey.MaximumLength = capacity;
    RtlCopyUnicodeString(&g_ServiceKey, RegistryPath);

    const NTSTATUS status = PcInitializeAdapterDriver(DriverObject, RegistryPath, AddDevice);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(g_ServiceKey.Buffer, EPIAUDIO_TAG);
        g_ServiceKey.Buffer = nullptr;
        return status;
    }
    DriverObject->MajorFunction[IRP_MJ_PNP] = DispatchPnp;
    g_PortClsUnload = DriverObject->DriverUnload;
    DriverObject->DriverUnload = DriverUnload;
    EpiLog("%s", "loaded");
    return STATUS_SUCCESS;
}
