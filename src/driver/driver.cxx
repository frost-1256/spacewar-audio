// SPDX-License-Identifier: MIT
//
// Entry points, PnP and power management, registry. See epi_audio_driver.hxx.
//
// StartDevice() touches no hardware: the ADSP channel, the pins and the amplifiers are
// used only between KSSTATE_RUN and the end of the fade-out behind it.
#include <initguid.h>
#include "epi_audio_driver.hxx"

using namespace epi::audio;

extern "C" DRIVER_INITIALIZE DriverEntry;
static DRIVER_ADD_DEVICE AddDevice;
static DRIVER_UNLOAD DriverUnload;
_Dispatch_type_(IRP_MJ_PNP) static DRIVER_DISPATCH DispatchPnp;
static NTSTATUS StartDevice(PDEVICE_OBJECT DeviceObject, PIRP Irp, PRESOURCELIST ResourceList);

namespace {

constexpr ULONG kMaxSubdevices = 2;
constexpr UINT32 kRetryMs = 100;
constexpr UINT32 kPreviousDeviceMs = 2000;
constexpr UINT32 kUnloadRetryMs = 1000;

PDRIVER_UNLOAD g_PortClsUnload;
UNICODE_STRING g_ServiceKey;                // null-terminated copy
Adapter* volatile g_Adapter;                // no reference: the destructor clears it
AudioDevice* volatile g_Orphan;             // GLINK never confirmed its close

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

// Pump thread, before every hardware start: a change is used from the next playback on.
AudioConfig ReadConfig()
{
    AudioConfig config = {kCeilingDefaultNegDb, false, true};
    const HANDLE service = OpenServiceKey();
    if (!service) return config;
    UNICODE_STRING name = RTL_CONSTANT_STRING(L"Parameters");
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, service, nullptr);
    HANDLE key = nullptr;
    if (NT_SUCCESS(ZwOpenKey(&key, KEY_READ, &attributes))) {
        config.CeilingNegDb = ClampCeiling(ReadDword(key, L"MaxCeilingNegDb", kCeilingDefaultNegDb));
        config.Receiver = ReadDword(key, L"UseReceiverProfile", 0) != 0;
        config.Protect = ReadDword(key, L"ProtectEnable", 1) != 0;
        ZwClose(key);
    }
    ZwClose(service);
    return config;
}

// There is no kernel debugger on the phone, so the last result can be read with
//   reg query HKLM\SYSTEM\CurrentControlSet\Services\EpiAudio\Status
// The key is volatile and holds nothing the driver ever reads back.
void WriteStatus(const AudioDevice& device, EngineEvent event, HwStatus status)
{
    const EngineStats& stats = device.Engine().Stats();
    const HwDiag& diag = device.Diag();
    const ProtectStats protect = device.Engine().Protection();
    EpiLog("%s, status %d, step %u, code 0x%08X, periods %u, underruns %u, longest gap %u us, SMMU blockers 0x%X, kept buffers %d",
           event == EngineEvent::Started ? "started" : event == EngineEvent::Stopped ? "stopped" : "FAULT", static_cast<INT32>(status),
           static_cast<UINT32>(diag.Step), static_cast<UINT32>(diag.Code), stats.Periods, stats.Underruns, stats.LongestGapUs,
           diag.Smmu.Blockers, diag.KeptBuffers);

    const HANDLE service = OpenServiceKey();
    if (!service) return;
    UNICODE_STRING name = RTL_CONSTANT_STRING(L"Status");
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, service, nullptr);
    HANDLE key = nullptr;
    if (NT_SUCCESS(ZwCreateKey(&key, KEY_WRITE, &attributes, 0, nullptr, REG_OPTION_VOLATILE, nullptr))) {
        const struct { PCWSTR Name; UINT32 Value; } values[] = {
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
        for (const auto& value : values) {
            UNICODE_STRING valueName;
            RtlInitUnicodeString(&valueName, value.Name);
            UINT32 data = value.Value;
            (void)ZwSetValueKey(key, &valueName, 0, REG_DWORD, &data, sizeof(data));
        }
        ZwClose(key);
    }
    ZwClose(service);
}

// TRUE when GLINK has let go of an earlier device.
bool ReleaseOrphan()
{
    AudioDevice* orphan = g_Orphan;
    if (!orphan) return true;
    if (!NT_SUCCESS(orphan->Release())) return false;
    g_Orphan = nullptr;
    delete orphan;
    return true;
}

// Creates a port with its miniport and registers the pair. *Port gets a reference.
NTSTATUS InstallSubdevice(PDEVICE_OBJECT DeviceObject, PIRP Irp, PRESOURCELIST Resources, Adapter* Owner, PCWSTR Name,
                          REFGUID PortClass, NTSTATUS (*Create)(Adapter*, PUNKNOWN*), PPORT* Port)
{
    PPORT port = nullptr;
    PUNKNOWN miniport = nullptr;
    NTSTATUS status = PcNewPort(&port, PortClass);
    if (NT_SUCCESS(status)) status = Create(Owner, &miniport);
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
    adapter->device_ = new (POOL_FLAG_NON_PAGED, EPIAUDIO_TAG) AudioDevice();
    if (!adapter->device_) {
        adapter->Release();
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    adapter->device_->Init({ReadConfig, WriteStatus});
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
    if (device_) {
        device_->CloseStream();             // done already: every stream holds a reference to this object
        // GLINK may still call into a channel that it has not closed. The device then
        // stays, and DriverUnload() waits for it.
        if (NT_SUCCESS(device_->Release())) delete device_;
        else g_Orphan = device_;
    }
    (void)InterlockedCompareExchangePointer(reinterpret_cast<PVOID volatile*>(&g_Adapter), nullptr, this);
}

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

// PASSIVE_LEVEL. D1..D3: returns after the amplifiers are down, the stream is closed and
// GLINK is released. D0: a stream that is still in KSSTATE_RUN starts again by itself.
void Adapter::SetPower(DEVICE_POWER_STATE state) { device_->SetPower(state == PowerDeviceD0); }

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

    PPORT topology = nullptr;
    PPORT wave = nullptr;
    if (NT_SUCCESS(status))
        status = InstallSubdevice(DeviceObject, Irp, ResourceList, adapter, L"Topology", CLSID_PortTopology, CreateTopologyMiniport, &topology);
    if (NT_SUCCESS(status))
        status = InstallSubdevice(DeviceObject, Irp, ResourceList, adapter, L"Wave", CLSID_PortWaveRT, CreateWaveMiniport, &wave);
    if (NT_SUCCESS(status)) status = PcRegisterPhysicalConnection(DeviceObject, wave, kWavePinBridge, topology, kTopologyPinBridge);
    if (topology) topology->Release();
    if (wave) wave->Release();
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
            adapter->Device().SetPower(false);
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
