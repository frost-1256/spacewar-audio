// SPDX-License-Identifier: MIT
//
// Host test of the PortCls side of EpiAudio.sys: the real driver.cxx, wave.cxx and
// topology.cxx, compiled with the kernel headers for x64 and linked with stub kernel
// and PortCls functions (portcls_stubs.cxx and the fake port below). It covers what
// PortCls and the audio service see: descriptors, formats, properties, buffers,
// interface queries, references, power and removal. The hardware is not involved.
// Build and run with src/probe/build_host_tests.cmd portcls_glue_test.
#include "../src/driver/epi_audio_driver.hxx"
#pragma warning(disable : 4273)         // the header imports what this file defines

using namespace epi::audio;

extern int g_pool, g_threads, g_objects, g_timers, g_setEvents, g_sleeps;
void TestPrint(const char* text);
void TestPrintNumber(unsigned long long n);
void* TestAlloc(size_t n);
void TestFree(void* p);
extern void (*g_onWait)();
extern void (*g_threadStart)(void*);
extern void* g_threadContext;
void RegClear();
void RegSet(const wchar_t* name, unsigned data);
bool RegWritten(const wchar_t* name, unsigned* data);
extern "C" DRIVER_INITIALIZE DriverEntry;

static unsigned long long g_checks = 0, g_failures = 0;
#define CHECK(c) do { g_checks++; if (!(c)) { g_failures++; TestPrint("  FAILED line "); TestPrintNumber(__LINE__); TestPrint(": " #c "\n"); } } while (0)

// ---------------------------------------------------------------------------------------
// PortCls
// ---------------------------------------------------------------------------------------
static PDRIVER_ADD_DEVICE g_addDevice;
static PCPFNSTARTDEVICE g_startDevice;
static PDRIVER_OBJECT g_driver;
static DEVICE_OBJECT g_device, g_otherDevice;
static int g_unloads = 0, g_dispatched = 0, g_ports = 0;
static PADAPTERPOWERMANAGEMENT3 g_power;
static int g_failStep = 0, g_step = 0;      // the n-th PortCls call fails

static bool Fails() { return ++g_step == g_failStep; }

struct FakePort final : IPort, IPortEvents {
    void* operator new(size_t n) noexcept { return TestAlloc(n); }
    void operator delete(void* p) { TestFree(p); }
    LONG Refs = 1;
    GUID Class;
    PUNKNOWN Miniport = nullptr;
    PMINIPORTWAVERT Wave = nullptr;
    PMINIPORTTOPOLOGY Topology = nullptr;
    PPCFILTER_DESCRIPTOR Filter = nullptr;
    PCWSTR Name = nullptr;
    int AddedEvents = 0;
    int GeneratedEvents = 0;
    GUID LastEventSet = {};
    ULONG LastEventId = 0;
    BOOLEAN LastPinEvent = FALSE;
    ULONG LastPinId = 0;

    STDMETHODIMP_(NTSTATUS) QueryInterface(REFIID iid, PVOID* p) override
    {
        if (IsEqualGUID(iid, IID_IUnknown) || IsEqualGUID(iid, IID_IPort)) {
            *p = static_cast<IPort*>(this);
            AddRef();
            return STATUS_SUCCESS;
        }
        if (IsEqualGUID(iid, IID_IPortEvents)) {
            *p = static_cast<IPortEvents*>(this);
            AddRef();
            return STATUS_SUCCESS;
        }
        *p = nullptr;
        return STATUS_INVALID_PARAMETER;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return ++Refs; }
    STDMETHODIMP_(ULONG) Release() override
    {
        const LONG left = --Refs;
        if (left) return left;
        if (Wave) Wave->Release();
        if (Topology) Topology->Release();
        if (Miniport) Miniport->Release();
        g_ports--;
        delete this;
        return 0;
    }
    STDMETHODIMP_(void) AddEventToEventList(PKSEVENT_ENTRY entry) override
    {
        CHECK(entry != nullptr);
        AddedEvents++;
    }
    STDMETHODIMP_(void) GenerateEventList(GUID* EventSet, ULONG EventId, BOOL PinEvent, ULONG PinId, BOOL NodeEvent, ULONG NodeId) override
    {
        CHECK(EventSet != nullptr && !NodeEvent && NodeId == ULONG(-1));
        LastEventSet = *EventSet;
        LastEventId = EventId;
        LastPinEvent = PinEvent ? TRUE : FALSE;
        LastPinId = PinId;
        GeneratedEvents++;
    }
    STDMETHODIMP_(NTSTATUS) Init(PDEVICE_OBJECT device, PIRP, PUNKNOWN miniport, PUNKNOWN adapter, PRESOURCELIST) override
    {
        if (Fails()) return STATUS_UNSUCCESSFUL;
        CHECK(device == &g_device && adapter);
        Miniport = miniport;
        Miniport->AddRef();
        PMINIPORT base = nullptr;
        CHECK(NT_SUCCESS(miniport->QueryInterface(IID_IMiniport, (PVOID*)&base)) && base);
        CHECK(NT_SUCCESS(base->GetDescription(&Filter)));
        base->Release();
        if (IsEqualGUID(Class, CLSID_PortWaveRT)) {
            CHECK(NT_SUCCESS(miniport->QueryInterface(IID_IMiniportWaveRT, (PVOID*)&Wave)));
            CHECK(NT_SUCCESS(Wave->Init(adapter, nullptr, nullptr)));
            DEVICE_DESCRIPTION description;
            CHECK(NT_SUCCESS(Wave->GetDeviceDescription(&description)) && description.Master);
        } else {
            CHECK(NT_SUCCESS(miniport->QueryInterface(IID_IMiniportTopology, (PVOID*)&Topology)));
            // Pass ourselves as PPORTTOPOLOGY so TopologyMiniport can QI IID_IPortEvents.
            CHECK(NT_SUCCESS(Topology->Init(adapter, nullptr, reinterpret_cast<PPORTTOPOLOGY>(static_cast<IPort*>(this)))));
        }
        return STATUS_SUCCESS;
    }
    STDMETHODIMP_(NTSTATUS) GetDeviceProperty(DEVICE_REGISTRY_PROPERTY, ULONG, PVOID, PULONG) override { return STATUS_NOT_SUPPORTED; }
    STDMETHODIMP_(NTSTATUS) NewRegistryKey(PREGISTRYKEY*, PUNKNOWN, ULONG, ACCESS_MASK, POBJECT_ATTRIBUTES, ULONG, PULONG) override { return STATUS_NOT_SUPPORTED; }
};

// In the order of the driver. The names are those of the INF.
enum {
    kTopology, kWave, kTopologyMic, kWaveMic,
    kTopologyHeadphones, kWaveHeadphones, kTopologyHeadsetMic, kWaveHeadsetMic,
    kSubdevices
};
static const PCWSTR kNames[kSubdevices] = {
    L"Topology", L"Wave", L"TopologyMic", L"WaveMic",
    L"TopologyHeadphones", L"WaveHeadphones", L"TopologyHeadsetMic", L"WaveHeadsetMic"
};
static FakePort* g_registered[kSubdevices];
static int g_connections = 0;

static void FakeUnload(PDRIVER_OBJECT) { g_unloads++; }
static NTSTATUS FakeDispatch(PDEVICE_OBJECT, PIRP) { return STATUS_SUCCESS; }

extern "C" {
NTSTATUS PcInitializeAdapterDriver(PDRIVER_OBJECT driver, PUNICODE_STRING, PDRIVER_ADD_DEVICE add)
{
    g_addDevice = add;
    driver->DriverUnload = FakeUnload;
    driver->MajorFunction[IRP_MJ_PNP] = FakeDispatch;
    return STATUS_SUCCESS;
}
NTSTATUS PcAddAdapterDevice(PDRIVER_OBJECT, PDEVICE_OBJECT, PCPFNSTARTDEVICE start, ULONG objects, ULONG)
{
    CHECK(objects == kSubdevices);
    g_startDevice = start;
    return STATUS_SUCCESS;
}
static void ReleaseSubdevices()
{
    for (FakePort*& port : g_registered) if (port) { port->Release(); port = nullptr; }
}
NTSTATUS PcDispatchIrp(PDEVICE_OBJECT device, PIRP irp)
{
    g_dispatched++;
    if (device == &g_device && IoGetCurrentIrpStackLocation(irp)->MinorFunction == IRP_MN_REMOVE_DEVICE) ReleaseSubdevices();
    return STATUS_SUCCESS;
}
NTSTATUS PcNewPort(PPORT* port, REFCLSID id)
{
    *port = nullptr;
    if (Fails()) return STATUS_INSUFFICIENT_RESOURCES;
    auto* p = new FakePort;
    p->Class = id;
    g_ports++;
    *port = p;
    return STATUS_SUCCESS;
}
NTSTATUS PcRegisterSubdevice(PDEVICE_OBJECT, PWSTR name, PUNKNOWN unknown)
{
    if (Fails()) return STATUS_UNSUCCESSFUL;
    auto* port = static_cast<FakePort*>(static_cast<PPORT>(unknown));
    port->Name = name;
    for (int i = 0; i < kSubdevices; i++) {
        if (wcscmp(name, kNames[i])) continue;
        const bool isWave = i == kWave || i == kWaveMic || i == kWaveHeadphones || i == kWaveHeadsetMic;
        CHECK(!g_registered[i] && (port->Wave != nullptr) == isWave);
        port->AddRef();
        g_registered[i] = port;
        return STATUS_SUCCESS;
    }
    CHECK(!"unknown subdevice");
    return STATUS_UNSUCCESSFUL;
}
NTSTATUS PcRegisterPhysicalConnection(PDEVICE_OBJECT, PUNKNOWN from, ULONG fromPin, PUNKNOWN to, ULONG toPin)
{
    if (Fails()) return STATUS_UNSUCCESSFUL;
    FakePort* source = nullptr;
    FakePort* sink = nullptr;
    if (from == static_cast<PPORT>(g_registered[kWave])) { source = g_registered[kWave]; sink = g_registered[kTopology]; }
    else if (from == static_cast<PPORT>(g_registered[kTopologyMic])) { source = g_registered[kTopologyMic]; sink = g_registered[kWaveMic]; }
    else if (from == static_cast<PPORT>(g_registered[kWaveHeadphones])) { source = g_registered[kWaveHeadphones]; sink = g_registered[kTopologyHeadphones]; }
    else if (from == static_cast<PPORT>(g_registered[kTopologyHeadsetMic])) { source = g_registered[kTopologyHeadsetMic]; sink = g_registered[kWaveHeadsetMic]; }
    CHECK(source && sink && from == static_cast<PPORT>(source) && to == static_cast<PPORT>(sink));
    const KSPIN_DESCRIPTOR& out = source->Filter->Pins[fromPin].KsPinDescriptor;
    const KSPIN_DESCRIPTOR& in = sink->Filter->Pins[toPin].KsPinDescriptor;
    CHECK(out.DataFlow == KSPIN_DATAFLOW_OUT && out.Communication == KSPIN_COMMUNICATION_NONE && IsEqualGUID(*out.Category, KSCATEGORY_AUDIO));
    CHECK(in.DataFlow == KSPIN_DATAFLOW_IN && in.Communication == KSPIN_COMMUNICATION_NONE && IsEqualGUID(*in.Category, KSCATEGORY_AUDIO));
    g_connections++;
    return STATUS_SUCCESS;
}
NTSTATUS PcRegisterAdapterPowerManagement(PUNKNOWN unknown, PVOID device)
{
    CHECK(device == &g_device && !g_power);
    if (Fails()) return STATUS_UNSUCCESSFUL;
    PADAPTERPOWERMANAGEMENT one = nullptr;
    CHECK(NT_SUCCESS(unknown->QueryInterface(IID_IAdapterPowerManagement, (PVOID*)&one)));
    CHECK(one->QueryPowerChangeState(POWER_STATE{}) == STATUS_SUCCESS);
    one->Release();
    return unknown->QueryInterface(IID_IAdapterPowerManagement3, (PVOID*)&g_power);
}
NTSTATUS PcUnregisterAdapterPowerManagement(PDEVICE_OBJECT)
{
    if (!g_power) return STATUS_UNSUCCESSFUL;
    g_power->Release();
    g_power = nullptr;
    return STATUS_SUCCESS;
}
}

struct FakePortStream final : IPortWaveRTStream {
    LONG Refs = 1;
    int Mdls = 0, Maps = 0;
    bool NoPages = false, NoMap = false;
    PVOID Memory = nullptr;
    MDL Mdl = {};
    STDMETHODIMP_(NTSTATUS) QueryInterface(REFIID, PVOID* p) override { *p = nullptr; return STATUS_INVALID_PARAMETER; }
    STDMETHODIMP_(ULONG) AddRef() override { return ++Refs; }
    STDMETHODIMP_(ULONG) Release() override { return --Refs; }
    STDMETHODIMP_(PMDL) AllocatePagesForMdl(PHYSICAL_ADDRESS, SIZE_T bytes) override
    {
        if (NoPages) return nullptr;
        Mdls++;
        Mdl.ByteCount = (ULONG)((bytes + 4095) & ~4095ull);
        return &Mdl;
    }
    STDMETHODIMP_(PMDL) AllocateContiguousPagesForMdl(PHYSICAL_ADDRESS, PHYSICAL_ADDRESS, SIZE_T) override { return nullptr; }
    STDMETHODIMP_(PVOID) MapAllocatedPages(PMDL mdl, MEMORY_CACHING_TYPE cache) override
    {
        CHECK(mdl == &Mdl && cache == MmCached);
        if (NoMap) return nullptr;
        Maps++;
        return Memory = TestAlloc(Mdl.ByteCount);
    }
    STDMETHODIMP_(VOID) UnmapAllocatedPages(PVOID base, PMDL mdl) override { CHECK(base == Memory && mdl == &Mdl); Maps--; TestFree(Memory); }
    STDMETHODIMP_(VOID) FreePagesFromMdl(PMDL mdl) override { CHECK(mdl == &Mdl && Maps == 0); Mdls--; }
    STDMETHODIMP_(ULONG) GetPhysicalPagesCount(PMDL) override { return 0; }
    STDMETHODIMP_(PHYSICAL_ADDRESS) GetPhysicalPageAddress(PMDL, ULONG) override { return {}; }
};

// ---------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------
static NTSTATUS Start(int failStep = 0)
{
    g_step = 0;
    g_failStep = failStep;
    CHECK(NT_SUCCESS(g_addDevice(g_driver, nullptr)));
    return g_startDevice(&g_device, nullptr, nullptr);
}
static void Pnp(PDEVICE_OBJECT device, UCHAR minor)
{
    struct { IRP Irp; IO_STACK_LOCATION Stack; } packet = {};
    packet.Stack.MinorFunction = minor;
    packet.Irp.Tail.Overlay.CurrentStackLocation = &packet.Stack;
    CHECK(NT_SUCCESS(g_driver->MajorFunction[IRP_MJ_PNP](device, &packet.Irp)));
}

struct Format { KSDATAFORMAT Header; WAVEFORMATEXTENSIBLE Wave; };
static Format Make(WORD tag, WORD bits, WORD channels = 2, DWORD rate = 48000)
{
    Format f = {};
    f.Header.FormatSize = sizeof(KSDATAFORMAT) + (tag == WAVE_FORMAT_EXTENSIBLE ? sizeof(WAVEFORMATEXTENSIBLE) : sizeof(WAVEFORMATEX));
    f.Header.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
    f.Header.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
    f.Header.Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;
    f.Wave.Format = {tag, channels, rate, rate * channels * bits / 8, (WORD)(channels * bits / 8), bits, (WORD)(tag == WAVE_FORMAT_EXTENSIBLE ? 22 : 0)};
    if (tag == WAVE_FORMAT_EXTENSIBLE) {
        f.Wave.Samples.wValidBitsPerSample = bits;
        f.Wave.dwChannelMask = 3;
        f.Wave.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
    }
    return f;
}

static const PCPROPERTY_ITEM* Find(const PCAUTOMATION_TABLE* table, const GUID& set, ULONG id)
{
    if (!table) return nullptr;
    CHECK(table->PropertyItemSize == sizeof(PCPROPERTY_ITEM));
    for (ULONG i = 0; i < table->PropertyCount; i++)
        if (IsEqualGUID(*table->Properties[i].Set, set) && table->Properties[i].Id == id) return &table->Properties[i];
    return nullptr;
}
// PortCls hands the handler what follows the KSPROPERTY or KSNODEPROPERTY.
static NTSTATUS Ask(FakePort* port, ULONG node, const PCPROPERTY_ITEM* item, ULONG verb, void* instance, ULONG instanceSize, void* value, ULONG* size)
{
    if (!item) return STATUS_NOT_FOUND;
    PCPROPERTY_REQUEST r = {};
    r.MajorTarget = port->Topology ? static_cast<PUNKNOWN>(port->Topology) : static_cast<PUNKNOWN>(port->Wave);
    r.Node = node;
    r.PropertyItem = item;
    r.Verb = verb;
    r.Instance = instance;
    r.InstanceSize = instanceSize;
    r.Value = value;
    r.ValueSize = *size;
    const NTSTATUS status = item->Handler(&r);
    *size = r.ValueSize;
    return status;
}

// ---------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------
static void CheckFilter(const PCFILTER_DESCRIPTOR* f, ULONG pins, ULONG nodes)
{
    CHECK(f->Version == 0 && f->PinSize == sizeof(PCPIN_DESCRIPTOR) && f->PinCount == pins && f->NodeSize == sizeof(PCNODE_DESCRIPTOR) && f->NodeCount == nodes);
    // One unbroken path from the input pin to the output pin through every node.
    ULONG node = PCFILTER_NODE, pin = 0, steps = 0;
    CHECK(f->Pins[0].KsPinDescriptor.DataFlow == KSPIN_DATAFLOW_IN && f->Pins[1].KsPinDescriptor.DataFlow == KSPIN_DATAFLOW_OUT);
    for (;; steps++) {
        const PCCONNECTION_DESCRIPTOR* next = nullptr;
        for (ULONG i = 0; i < f->ConnectionCount; i++)
            if (f->Connections[i].FromNode == node && f->Connections[i].FromNodePin == pin) next = &f->Connections[i];
        if (!next || steps > 8) break;
        node = next->ToNode;
        CHECK(node == PCFILTER_NODE ? next->ToNodePin == 1 : next->ToNodePin == 1 && node < nodes);
        if (node == PCFILTER_NODE) { steps++; break; }
        pin = 0;
    }
    CHECK(node == PCFILTER_NODE && steps == nodes + 1 && f->ConnectionCount == nodes + 1);
    for (ULONG i = 0; i < pins; i++) {
        const KSPIN_DESCRIPTOR& k = f->Pins[i].KsPinDescriptor;
        CHECK(k.DataRangesCount && k.Category);
        for (ULONG r = 0; r < k.DataRangesCount; r++) CHECK(k.DataRanges[r]->FormatSize >= sizeof(KSDATARANGE) && IsEqualGUID(k.DataRanges[r]->MajorFormat, KSDATAFORMAT_TYPE_AUDIO));
    }
}

static void TestDescriptors()
{
    const PCFILTER_DESCRIPTOR* wave = g_registered[kWave]->Filter;
    const PCFILTER_DESCRIPTOR* topology = g_registered[0]->Filter;
    CheckFilter(wave, 2, 1);
    CheckFilter(topology, 2, 2);
    CHECK(wave->CategoryCount == 3 && topology->CategoryCount == 2 && g_connections == 4);
    CHECK(wave->Pins[0].MaxGlobalInstanceCount == 1 && wave->Pins[0].KsPinDescriptor.Communication == KSPIN_COMMUNICATION_SINK);
    CHECK(wave->Pins[1].KsPinDescriptor.Communication == KSPIN_COMMUNICATION_NONE);
    CHECK(IsEqualGUID(*topology->Pins[1].KsPinDescriptor.Category, KSNODETYPE_SPEAKER));
    CHECK(IsEqualGUID(*topology->Nodes[0].Type, KSNODETYPE_VOLUME) && IsEqualGUID(*topology->Nodes[1].Type, KSNODETYPE_MUTE));
    CHECK(!wcscmp(g_registered[1]->Name, L"Wave") && !wcscmp(g_registered[0]->Name, L"Topology"));      // as in the INF
}

static void TestMicDescriptors()
{
    const PCFILTER_DESCRIPTOR* wave = g_registered[kWaveMic]->Filter;
    const PCFILTER_DESCRIPTOR* topology = g_registered[kTopologyMic]->Filter;
    CheckFilter(wave, 2, 1);
    CheckFilter(topology, 2, 2);
    CHECK(wave->CategoryCount == 3 && IsEqualGUID(wave->Categories[1], KSCATEGORY_CAPTURE) && topology->CategoryCount == 2);
    // What the capture pins of the PortCls drivers on a Windows PC report: OUT, SINK, "Recording Control".
    const KSPIN_DESCRIPTOR& capture = wave->Pins[kMicWavePinCapture].KsPinDescriptor;
    CHECK(capture.DataFlow == KSPIN_DATAFLOW_OUT && capture.Communication == KSPIN_COMMUNICATION_SINK && wave->Pins[kMicWavePinCapture].MaxGlobalInstanceCount == 1);
    CHECK(IsEqualGUID(*capture.Category, KSCATEGORY_AUDIO) && capture.Name && IsEqualGUID(*capture.Name, KSAUDFNAME_RECORDING_CONTROL));
    CHECK(wave->Pins[kMicWavePinBridge].KsPinDescriptor.Communication == KSPIN_COMMUNICATION_NONE && wave->Pins[kMicWavePinBridge].MaxGlobalInstanceCount == 0);
    CHECK(IsEqualGUID(*wave->Nodes[0].Type, KSNODETYPE_ADC));
    CHECK(IsEqualGUID(*topology->Pins[kMicTopologyPinMicrophone].KsPinDescriptor.Category, KSNODETYPE_MICROPHONE));
    CHECK(IsEqualGUID(*topology->Nodes[0].Type, KSNODETYPE_VOLUME) && IsEqualGUID(*topology->Nodes[1].Type, KSNODETYPE_MUTE));
    CHECK(IsEqualGUID(*topology->Nodes[0].Name, KSAUDFNAME_MIC_VOLUME) && IsEqualGUID(*topology->Nodes[1].Name, KSAUDFNAME_MIC_MUTE));
}

static bool WindowsSupports(FakePort* port, ULONG pin, KSDATAFORMAT* format, ULONG bytes);
static void TestMicFormats()
{
    FakePort* port = g_registered[kWaveMic];
    const PCPROPERTY_ITEM* propose = Find(port->Filter->AutomationTable, KSPROPSETID_Pin, KSPROPERTY_PIN_PROPOSEDATAFORMAT);
    auto accepted = [&](Format f, ULONG pin = kMicWavePinCapture) {
        ULONG size = f.Header.FormatSize;
        return Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, sizeof(pin), &f, &size);
    };
    static const WORD tags[] = {WAVE_FORMAT_PCM, WAVE_FORMAT_EXTENSIBLE};
    for (WORD tag : tags) {
        for (WORD channels = 0; channels <= 8; channels++) CHECK(accepted(Make(tag, 16, channels)) == (channels == 1 || channels == 2 ? STATUS_SUCCESS : STATUS_NO_MATCH));
        static const WORD depths[] = {8, 24, 32};
        for (WORD bits : depths) CHECK(accepted(Make(tag, bits, 1)) == STATUS_NO_MATCH && accepted(Make(tag, bits, 2)) == STATUS_NO_MATCH);
        static const DWORD rates[] = {8000, 16000, 44100, 96000};
        for (DWORD rate : rates) CHECK(accepted(Make(tag, 16, 1, rate)) == STATUS_NO_MATCH && accepted(Make(tag, 16, 2, rate)) == STATUS_NO_MATCH);
        CHECK(accepted(Make(tag, 16, 1), kMicWavePinBridge) == STATUS_INVALID_PARAMETER);
    }
    Format f = Make(WAVE_FORMAT_EXTENSIBLE, 16, 1);
    static const DWORD masks[] = {0, KSAUDIO_SPEAKER_MONO, 1, 3};
    for (DWORD mask : masks) { f.Wave.dwChannelMask = mask; CHECK(accepted(f) == STATUS_SUCCESS); }
    f = Make(WAVE_FORMAT_EXTENSIBLE, 16, 2);
    f.Wave.dwChannelMask = 0x33;
    CHECK(accepted(f) == STATUS_NO_MATCH);
    f = Make(WAVE_FORMAT_EXTENSIBLE, 16, 1);
    f.Wave.SubFormat = KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
    CHECK(accepted(f) == STATUS_NO_MATCH);

    // The bare 64 bytes of AudioEndpointBuilder, and every other size that is too short to judge.
    ULONG pin = kMicWavePinCapture;
    for (ULONG bytes = 0; bytes < sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEX); bytes++) {
        f = Make(WAVE_FORMAT_PCM, 16, 1);
        f.Header.FormatSize = bytes;
        ULONG size = bytes;
        CHECK(Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, sizeof(pin), &f, &size) == STATUS_BUFFER_TOO_SMALL);
    }
    KSDATAFORMAT bare = {};
    bare.FormatSize = sizeof(bare);
    bare.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
    bare.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
    bare.Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;
    CHECK(WindowsSupports(port, kMicWavePinCapture, &bare, sizeof(bare)));
    bare.SubFormat.Data1 = 0x0092;
    CHECK(!WindowsSupports(port, kMicWavePinCapture, &bare, sizeof(bare)));

    // Data intersection: every result must be a format that the pin accepts.
    const KSPIN_DESCRIPTOR& capture = port->Filter->Pins[kMicWavePinCapture].KsPinDescriptor;
    CHECK(capture.DataRangesCount == 2);
    ULONG seen = 0;
    for (ULONG r = 0; r < capture.DataRangesCount; r++) {
        KSDATARANGE_AUDIO asked = *reinterpret_cast<const KSDATARANGE_AUDIO*>(capture.DataRanges[r]);
        const ULONG channels = asked.MaximumChannels;
        seen |= channels;
        asked.MinimumBitsPerSample = 8, asked.MaximumBitsPerSample = 32, asked.MinimumSampleFrequency = 8000, asked.MaximumSampleFrequency = 192000, asked.MaximumChannels = 8;
        Format result = {};
        ULONG length = 0;
        auto intersect = [&](ULONG onPin, ULONG room) { return port->Wave->DataRangeIntersection(onPin, &asked.DataRange, capture.DataRanges[r], room, &result, &length); };
        CHECK(intersect(kMicWavePinCapture, 0) == STATUS_BUFFER_OVERFLOW && length == sizeof(result) && intersect(kMicWavePinCapture, length) == STATUS_SUCCESS);
        CHECK(result.Wave.Format.nChannels == channels && result.Wave.Format.wBitsPerSample == 16 && result.Wave.Format.nBlockAlign == 2 * channels);
        CHECK(result.Wave.dwChannelMask == (channels == 1 ? 4u : 3u) && result.Header.SampleSize == 2 * channels && accepted(result) == STATUS_SUCCESS);
        CHECK(intersect(kMicWavePinBridge, sizeof(result)) == STATUS_NO_MATCH);
        asked.MaximumChannels = 1;
        CHECK(intersect(kMicWavePinCapture, sizeof(result)) == (channels == 1 ? STATUS_SUCCESS : STATUS_NO_MATCH));
    }
    CHECK(seen == 3);
}

static void TestFormats()
{
    FakePort* port = g_registered[1];
    const PCPROPERTY_ITEM* propose = Find(port->Filter->AutomationTable, KSPROPSETID_Pin, KSPROPERTY_PIN_PROPOSEDATAFORMAT);
    auto accepted = [&](Format f) {
        ULONG pin = 0, size = f.Header.FormatSize;
        return Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, sizeof(pin), &f, &size);
    };
    static const WORD depths[] = {16, 32}, tags[] = {WAVE_FORMAT_PCM, WAVE_FORMAT_EXTENSIBLE};
    for (WORD bits : depths)
        for (WORD tag : tags) {
            CHECK(accepted(Make(tag, bits)) == STATUS_SUCCESS);
            CHECK(accepted(Make(tag, bits, 1)) == STATUS_NO_MATCH && accepted(Make(tag, bits, 6)) == STATUS_NO_MATCH);
            CHECK(accepted(Make(tag, bits, 2, 44100)) == STATUS_NO_MATCH && accepted(Make(tag, bits, 2, 96000)) == STATUS_NO_MATCH);
        }
    CHECK(accepted(Make(WAVE_FORMAT_PCM, 24)) == STATUS_NO_MATCH && accepted(Make(WAVE_FORMAT_PCM, 8)) == STATUS_NO_MATCH);
    Format f = Make(WAVE_FORMAT_EXTENSIBLE, 32);
    f.Wave.SubFormat = KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
    CHECK(accepted(f) == STATUS_NO_MATCH);
    f = Make(3, 32);                        // WAVE_FORMAT_IEEE_FLOAT
    CHECK(accepted(f) == STATUS_NO_MATCH);
    f = Make(WAVE_FORMAT_EXTENSIBLE, 16);
    f.Header.FormatSize = sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEX);      // cut off
    CHECK(accepted(f) == STATUS_NO_MATCH);
    f = Make(WAVE_FORMAT_PCM, 16);
    f.Header.FormatSize = sizeof(KSDATAFORMAT);
    CHECK(accepted(f) == STATUS_BUFFER_TOO_SMALL);
    f = Make(WAVE_FORMAT_EXTENSIBLE, 16);
    f.Wave.Format.nBlockAlign = 8;
    CHECK(accepted(f) == STATUS_NO_MATCH);

    f = Make(WAVE_FORMAT_EXTENSIBLE, 32);   // only the rate is wrong
    f.Wave.Format.nSamplesPerSec = 44100;
    CHECK(accepted(f) == STATUS_NO_MATCH);
    f = Make(WAVE_FORMAT_EXTENSIBLE, 32);
    f.Wave.Samples.wValidBitsPerSample = 24;
    CHECK(accepted(f) == STATUS_NO_MATCH);

    // The size of the format must not be believed, nor another pin accepted.
    f = Make(WAVE_FORMAT_EXTENSIBLE, 16);
    ULONG pin = 0, size = f.Header.FormatSize - 1;
    CHECK(Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, 4, &f, &size) == STATUS_INVALID_PARAMETER);
    size = 8;
    CHECK(Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, 4, &f, &size) == STATUS_BUFFER_TOO_SMALL);
    pin = 1, size = f.Header.FormatSize;
    CHECK(Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, 4, &f, &size) == STATUS_INVALID_PARAMETER);
    CHECK(Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, nullptr, 0, &f, &size) == STATUS_INVALID_PARAMETER);

    // Data intersection: every result must be a format that the pin accepts.
    const KSPIN_DESCRIPTOR& sink = port->Filter->Pins[0].KsPinDescriptor;
    CHECK(sink.DataRangesCount == 2);
    for (ULONG r = 0; r < sink.DataRangesCount; r++) {
        KSDATARANGE_AUDIO asked = *reinterpret_cast<const KSDATARANGE_AUDIO*>(sink.DataRanges[r]);
        const ULONG bits = asked.MaximumBitsPerSample;
        asked.MinimumBitsPerSample = 8, asked.MinimumSampleFrequency = 8000, asked.MaximumSampleFrequency = 192000, asked.MaximumChannels = 8;
        Format result;
        RtlFillMemory(&result, sizeof(result), 0xCC);
        ULONG length = 0;
        auto intersect = [&](ULONG onPin, ULONG room) { return port->Wave->DataRangeIntersection(onPin, &asked.DataRange, sink.DataRanges[r], room, &result, &length); };
        CHECK(intersect(0, 0) == STATUS_BUFFER_OVERFLOW && length == sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEXTENSIBLE));
        CHECK(intersect(0, length - 1) == STATUS_BUFFER_TOO_SMALL);
        CHECK(intersect(0, length) == STATUS_SUCCESS && result.Wave.Format.wBitsPerSample == bits && result.Wave.dwChannelMask == 3);
        CHECK(accepted(result) == STATUS_SUCCESS);
        CHECK(intersect(1, length) == STATUS_NO_MATCH);
        asked.MaximumSampleFrequency = 44100;
        CHECK(intersect(0, sizeof(result)) == STATUS_NO_MATCH);
        asked.MaximumSampleFrequency = 192000, asked.MaximumBitsPerSample = 8;
        CHECK(intersect(0, sizeof(result)) == STATUS_NO_MATCH);
        asked.MaximumBitsPerSample = 32, asked.MaximumChannels = 1;
        CHECK(intersect(0, sizeof(result)) == STATUS_NO_MATCH);
        asked.MaximumChannels = 2, asked.DataRange.FormatSize = sizeof(KSDATARANGE);
        CHECK(intersect(0, sizeof(result)) == STATUS_NO_MATCH);
    }
}

// Whether Windows counts the pin as able to play a format: CAudioFormatSupport::IsFormatSupported() and
// InferSupportFromDataRanges() in MMDevAPI.dll, read from 10.0.22621.1485, .1584 and 10.0.29683.
//   success               supported
//   STATUS_NO_MATCH, STATUS_INSUFFICIENT_RESOURCES    not supported, and nothing else is tried
//   any other error       the data ranges decide; for a bare KSDATAFORMAT the three GUIDs are enough
// (With other sizes the data ranges are compared in more detail; that case is not modelled.)
static bool WindowsSupports(FakePort* port, ULONG pin, KSDATAFORMAT* format, ULONG bytes)
{
    const PCPROPERTY_ITEM* propose = Find(port->Filter->AutomationTable, KSPROPSETID_Pin, KSPROPERTY_PIN_PROPOSEDATAFORMAT);
    ULONG size = bytes;
    const NTSTATUS status = Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, sizeof(pin), format, &size);
    if (NT_SUCCESS(status)) return true;
    if (status == STATUS_NO_MATCH || status == STATUS_INSUFFICIENT_RESOURCES) return false;
    CHECK(bytes == sizeof(KSDATAFORMAT));
    const KSPIN_DESCRIPTOR& k = port->Filter->Pins[pin].KsPinDescriptor;
    for (ULONG i = 0; i < k.DataRangesCount; i++)
        if (IsEqualGUID(k.DataRanges[i]->MajorFormat, format->MajorFormat) && IsEqualGUID(k.DataRanges[i]->SubFormat, format->SubFormat) &&
            IsEqualGUID(k.DataRanges[i]->Specifier, format->Specifier)) return true;
    return false;
}

// AudioEndpointBuilder looks for the host connector of a speaker with a 64-byte KSDATAFORMAT that has no
// WAVEFORMATEX behind it (CAvEndpointBuilder::FindAndCacheHostConnectors). Version 1.0.0.1 answered
// STATUS_NO_MATCH, so the wave pin was not found and the endpoint stayed DEVICE_STATE_NOTPRESENT.
static void TestHostConnector()
{
    FakePort* port = g_registered[1];
    static const WORD tags[] = {0x0001, 0x0092, 0x0164};    // arFormatsWeCareAbout: PCM, and two compressed ones
    for (WORD tag : tags) {
        KSDATAFORMAT* bare = static_cast<KSDATAFORMAT*>(TestAlloc(sizeof(KSDATAFORMAT)));
        bare->FormatSize = sizeof(KSDATAFORMAT);
        bare->MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
        bare->SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
        bare->SubFormat.Data1 = tag;
        bare->Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;
        CHECK(sizeof(KSDATAFORMAT) == 0x40 && bare->SampleSize == 0);
        CHECK(WindowsSupports(port, kWavePinSink, bare, sizeof(KSDATAFORMAT)) == (tag == 0x0001));
        const PCPROPERTY_ITEM* propose = Find(port->Filter->AutomationTable, KSPROPSETID_Pin, KSPROPERTY_PIN_PROPOSEDATAFORMAT);
        ULONG pin = kWavePinSink;
        for (ULONG bytes = 0; bytes < sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEX); bytes++) {
            // Too short to judge, whatever it says about itself: never a definite no.
            Format f = Make(WAVE_FORMAT_PCM, 16);
            f.Header.FormatSize = bytes;
            ULONG size = bytes;
            CHECK(Ask(port, (ULONG)-1, propose, KSPROPERTY_TYPE_SET, &pin, sizeof(pin), &f, &size) == STATUS_BUFFER_TOO_SMALL);
        }
        TestFree(bare);
    }
    // Complete formats still get a definite answer.
    Format good = Make(WAVE_FORMAT_EXTENSIBLE, 32), cd = Make(WAVE_FORMAT_EXTENSIBLE, 16, 2, 44100);
    CHECK(WindowsSupports(port, kWavePinSink, &good.Header, good.Header.FormatSize));
    CHECK(!WindowsSupports(port, kWavePinSink, &cd.Header, cd.Header.FormatSize));
}

static void TestNode(FakePort* port, ULONG node, const GUID& set, ULONG id, ULONG type, LONG minimum, LONG maximum, LONG step, LONG first, LONG second)
{
    const PCPROPERTY_ITEM* item = Find(port->Filter->Nodes[node].AutomationTable, set, id);
    struct { KSPROPERTY_DESCRIPTION D; KSPROPERTY_MEMBERSHEADER M; KSPROPERTY_STEPPING_LONG R[2]; ULONG Guard; } range;
    RtlFillMemory(&range, sizeof(range), 0xCC);
    ULONG size = 0;
    LONG channel = 0;
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_BASICSUPPORT, &channel, 4, nullptr, &size) == STATUS_BUFFER_OVERFLOW && size == offsetof(decltype(range), Guard));
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_BASICSUPPORT, &channel, 4, &range, &size) == STATUS_SUCCESS && size == offsetof(decltype(range), Guard));
    CHECK(range.D.DescriptionSize == size && range.D.PropTypeSet.Id == type && range.D.MembersListCount == 1 && range.M.MembersCount == 2);
    CHECK(range.M.MembersSize == sizeof(KSPROPERTY_STEPPING_LONG) && range.M.MembersFlags == KSPROPERTY_MEMBER_STEPPEDRANGES && range.Guard == 0xCCCCCCCC);
    for (auto& r : range.R) CHECK(r.Bounds.SignedMinimum == minimum && r.Bounds.SignedMaximum == maximum && r.SteppingDelta == (ULONG)step);
    RtlFillMemory(&range, sizeof(range), 0xCC);
    size = sizeof(KSPROPERTY_DESCRIPTION);
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_BASICSUPPORT, &channel, 4, &range, &size) == STATUS_SUCCESS && size == sizeof(KSPROPERTY_DESCRIPTION));
    CHECK(range.D.DescriptionSize == offsetof(decltype(range), Guard) && range.M.MembersCount == 0xCCCCCCCC);
    size = 4;
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_BASICSUPPORT, &channel, 4, &range, &size) == STATUS_SUCCESS && size == 4 && (range.D.AccessFlags & 3) == 3);

    auto set1 = [&](LONG c, LONG v) { ULONG n = 4; return Ask(port, node, item, KSPROPERTY_TYPE_SET, &c, 4, &v, &n); };
    auto get1 = [&](LONG c) { ULONG n = 4; LONG v = 0x12345678; CHECK(Ask(port, node, item, KSPROPERTY_TYPE_GET, &c, 4, &v, &n) == STATUS_SUCCESS && n == 4); return v; };
    CHECK(set1(0, first) == STATUS_SUCCESS && set1(1, second) == STATUS_SUCCESS && get1(0) == first && get1(1) == second && get1(-1) == first);
    CHECK(set1(-1, second) == STATUS_SUCCESS && get1(0) == second && get1(1) == second);
    CHECK(set1(0, first) == STATUS_SUCCESS && get1(0) == first && get1(1) == second);
    CHECK(set1(2, first) == STATUS_INVALID_PARAMETER && set1(-2, first) == STATUS_INVALID_PARAMETER);
    LONG value = 0;
    size = 0;
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_GET, &channel, 4, &value, &size) == STATUS_BUFFER_OVERFLOW && size == 4);
    size = 2;
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_GET, &channel, 4, &value, &size) == STATUS_BUFFER_TOO_SMALL);
    size = 4;
    CHECK(Ask(port, node, item, KSPROPERTY_TYPE_GET, &channel, 2, &value, &size) == STATUS_INVALID_PARAMETER);
    CHECK(Ask(port, node ^ 1, item, KSPROPERTY_TYPE_GET, &channel, 4, &value, &size) == STATUS_INVALID_DEVICE_REQUEST);
    const PCPROPERTY_ITEM* cpu = Find(port->Filter->Nodes[node].AutomationTable, KSPROPSETID_Audio, KSPROPERTY_AUDIO_CPU_RESOURCES);
    CHECK(Ask(port, node, cpu, KSPROPERTY_TYPE_GET, nullptr, 0, &value, &size) == STATUS_SUCCESS && value == KSAUDIO_CPU_RESOURCES_HOST_CPU);
}

static void TestTopology()
{
    TestNode(g_registered[kTopology], 0, KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL, 3, -96 * 65536, 0, 0x8000, -0x18000, -0x500000);
    TestNode(g_registered[kTopology], 1, KSPROPSETID_Audio, KSPROPERTY_AUDIO_MUTE, 11, 0, 1, 1, 1, 0);
    FakePort* port = g_registered[0];
    const PCPROPERTY_ITEM* volume = Find(port->Filter->Nodes[0].AutomationTable, KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL);
    LONG channel = -1, value = 0x7FFFFFFF;
    ULONG size = 4;
    CHECK(NT_SUCCESS(Ask(port, 0, volume, KSPROPERTY_TYPE_SET, &channel, 4, &value, &size)));
    CHECK(NT_SUCCESS(Ask(port, 0, volume, KSPROPERTY_TYPE_GET, &channel, 4, &value, &size)) && value == 0);
    value = MINLONG;
    CHECK(NT_SUCCESS(Ask(port, 0, volume, KSPROPERTY_TYPE_SET, &channel, 4, &value, &size)));
    CHECK(NT_SUCCESS(Ask(port, 0, volume, KSPROPERTY_TYPE_GET, &channel, 4, &value, &size)) && value == -96 * 65536);

    const PCPROPERTY_ITEM* jack = Find(port->Filter->AutomationTable, KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION);
    struct { KSMULTIPLE_ITEM H; KSJACK_DESCRIPTION J; } answer = {};
    ULONG pin = kTopologyPinSpeaker;
    size = 0;
    CHECK(Ask(port, (ULONG)-1, jack, KSPROPERTY_TYPE_GET, &pin, 4, nullptr, &size) == STATUS_BUFFER_OVERFLOW && size == sizeof(answer));
    CHECK(Ask(port, (ULONG)-1, jack, KSPROPERTY_TYPE_GET, &pin, 4, &answer, &size) == STATUS_SUCCESS && answer.H.Size == sizeof(answer) && answer.H.Count == 1);
    CHECK(answer.J.IsConnected && answer.J.ChannelMapping == 3 && answer.J.PortConnection == ePortConnIntegratedDevice);
    pin = kTopologyPinBridge;
    CHECK(Ask(port, (ULONG)-1, jack, KSPROPERTY_TYPE_GET, &pin, 4, &answer, &size) == STATUS_INVALID_PARAMETER);
}

static LONG NodeValue(FakePort* port, ULONG node, ULONG id, LONG channel)
{
    const PCPROPERTY_ITEM* item = Find(port->Filter->Nodes[node].AutomationTable, KSPROPSETID_Audio, id);
    LONG value = 0x12345678;
    ULONG size = 4;
    CHECK(NT_SUCCESS(Ask(port, node, item, KSPROPERTY_TYPE_GET, &channel, 4, &value, &size)));
    return value;
}
static void SetNodeValue(FakePort* port, ULONG node, ULONG id, LONG value)
{
    const PCPROPERTY_ITEM* item = Find(port->Filter->Nodes[node].AutomationTable, KSPROPSETID_Audio, id);
    LONG channel = -1;
    ULONG size = 4;
    CHECK(NT_SUCCESS(Ask(port, node, item, KSPROPERTY_TYPE_SET, &channel, 4, &value, &size)));
}

static void TestMicTopology()
{
    FakePort* mic = g_registered[kTopologyMic];
    FakePort* speaker = g_registered[kTopology];
    TestNode(mic, 0, KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL, 3, -96 * 65536, 0, 0x8000, -0x18000, -0x500000);
    TestNode(mic, 1, KSPROPSETID_Audio, KSPROPERTY_AUDIO_MUTE, 11, 0, 1, 1, 1, 0);
    // The settings of the two endpoints are independent.
    SetNodeValue(speaker, 0, KSPROPERTY_AUDIO_VOLUMELEVEL, -10 * 65536);
    SetNodeValue(mic, 0, KSPROPERTY_AUDIO_VOLUMELEVEL, -20 * 65536);
    SetNodeValue(speaker, 1, KSPROPERTY_AUDIO_MUTE, FALSE);
    SetNodeValue(mic, 1, KSPROPERTY_AUDIO_MUTE, TRUE);
    for (LONG channel = 0; channel < 2; channel++) {
        CHECK(NodeValue(speaker, 0, KSPROPERTY_AUDIO_VOLUMELEVEL, channel) == -10 * 65536 && NodeValue(mic, 0, KSPROPERTY_AUDIO_VOLUMELEVEL, channel) == -20 * 65536);
        CHECK(!NodeValue(speaker, 1, KSPROPERTY_AUDIO_MUTE, channel) && NodeValue(mic, 1, KSPROPERTY_AUDIO_MUTE, channel) == TRUE);
    }
    SetNodeValue(speaker, 0, KSPROPERTY_AUDIO_VOLUMELEVEL, 0);
    SetNodeValue(mic, 0, KSPROPERTY_AUDIO_VOLUMELEVEL, 0);
    SetNodeValue(mic, 1, KSPROPERTY_AUDIO_MUTE, FALSE);

    const PCPROPERTY_ITEM* jack = Find(mic->Filter->AutomationTable, KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION);
    struct { KSMULTIPLE_ITEM H; KSJACK_DESCRIPTION J; } answer = {};
    ULONG pin = kMicTopologyPinMicrophone, size = 0;
    CHECK(Ask(mic, (ULONG)-1, jack, KSPROPERTY_TYPE_GET, &pin, 4, nullptr, &size) == STATUS_BUFFER_OVERFLOW && size == sizeof(answer));
    CHECK(Ask(mic, (ULONG)-1, jack, KSPROPERTY_TYPE_GET, &pin, 4, &answer, &size) == STATUS_SUCCESS && answer.H.Count == 1);
    CHECK(answer.J.IsConnected && answer.J.PortConnection == ePortConnIntegratedDevice && answer.J.GenLocation == eGenLocPrimaryBox);
    pin = kMicTopologyPinBridge;
    CHECK(Ask(mic, (ULONG)-1, jack, KSPROPERTY_TYPE_GET, &pin, 4, &answer, &size) == STATUS_INVALID_PARAMETER);
}

// The capture stream, with a playback stream open beside it.
static void TestMicStream()
{
    PMINIPORTWAVERT wave = g_registered[kWaveMic]->Wave;
    FakePortStream port, speakerPort;
    PMINIPORTWAVERTSTREAM speaker = nullptr, stream = nullptr, second = nullptr;
    Format play = Make(WAVE_FORMAT_EXTENSIBLE, 32), mono = Make(WAVE_FORMAT_EXTENSIBLE, 16, 1), stereo = Make(WAVE_FORMAT_PCM, 16, 2);
    CHECK(g_registered[kWave]->Wave->NewStream(&speaker, &speakerPort, kWavePinSink, FALSE, &play.Header) == STATUS_SUCCESS);
    CHECK(wave->NewStream(&stream, &port, kMicWavePinCapture, TRUE, &play.Header) == STATUS_NO_MATCH && !stream);
    CHECK(wave->NewStream(&stream, &port, kMicWavePinBridge, TRUE, &mono.Header) == STATUS_INVALID_PARAMETER);
    CHECK(wave->NewStream(&stream, &port, kMicWavePinCapture, FALSE, &mono.Header) == STATUS_INVALID_PARAMETER);
    CHECK(wave->NewStream(&stream, &port, kMicWavePinCapture, TRUE, &mono.Header) == STATUS_SUCCESS && stream);
    CHECK(wave->NewStream(&second, &port, kMicWavePinCapture, TRUE, &mono.Header) == STATUS_DEVICE_BUSY && !second);
    CHECK(g_objects == 2 && g_timers == 2);
    PMINIPORTWAVERTSTREAMNOTIFICATION n = nullptr;
    CHECK(stream->QueryInterface(IID_IMiniportWaveRTStreamNotification, (PVOID*)&n) == STATUS_SUCCESS && n);

    PMDL mdl = nullptr;
    ULONG actual = 0, offset = 99;
    MEMORY_CACHING_TYPE cache = MmNonCached;
    CHECK(n->AllocateBufferWithNotification(2, 1920, &mdl, &actual, &offset, &cache) == STATUS_SUCCESS);       // 2 x 10 ms mono
    CHECK(mdl == &port.Mdl && actual == 1920 && offset == 0 && cache == MmCached);
    KSRTAUDIO_HWLATENCY latency = {};
    n->GetHWLatency(&latency);
    CHECK(latency.FifoSize == 2 * 480 * 2);
    KEVENT event = {};
    CHECK(n->RegisterNotificationEvent(&event) == STATUS_SUCCESS && n->UnregisterNotificationEvent(&event) == STATUS_SUCCESS);
    KSAUDIO_POSITION position = {1, 1};
    CHECK(n->GetPosition(&position) == STATUS_SUCCESS && !position.PlayOffset && !position.WriteOffset);
    static const KSSTATE states[] = {KSSTATE_ACQUIRE, KSSTATE_PAUSE, KSSTATE_RUN, KSSTATE_PAUSE, KSSTATE_RUN, KSSTATE_STOP};
    for (KSSTATE state : states) CHECK(n->SetState(state) == STATUS_SUCCESS);
    CHECK(n->SetFormat(&mono.Header) == STATUS_SUCCESS && !NT_SUCCESS(n->SetFormat(&stereo.Header)));       // a mono buffer exists
    g_power->PowerChangeState3(PowerDeviceD3, PowerSystemWorking, PcExitLatencyFast);
    g_power->PowerChangeState3(PowerDeviceD0, PowerSystemWorking, PcExitLatencyFast);
    n->FreeBufferWithNotification(mdl, actual);
    // Windows rounds an exclusive buffer to whole pages and fails Initialize() when it gets another size. The second
    // one is IAudioClient::Initialize(EXCLUSIVE, hnsBufferDuration = 0) in mono: 50 ms, that is two pages, 4096 frames.
    for (ULONG pages = 1; pages <= 90; pages++) {
        CHECK(n->AllocateAudioBuffer(4096 * pages, &mdl, &actual, &offset, &cache) == STATUS_SUCCESS && actual == 4096 * pages);
        n->FreeAudioBuffer(mdl, actual);
        CHECK(n->AllocateBufferWithNotification(2, 4096 * pages, &mdl, &actual, &offset, &cache) == STATUS_SUCCESS && actual == 4096 * pages);
        n->FreeBufferWithNotification(mdl, actual);
    }
    CHECK(!port.Mdls && !port.Maps && n->SetFormat(&stereo.Header) == STATUS_SUCCESS);
    CHECK(n->AllocateBufferWithNotification(2, 3840, &mdl, &actual, &offset, &cache) == STATUS_SUCCESS && actual == 3840);
    speaker->Release();                     // the other endpoint does not mind
    CHECK(g_objects == 1 && g_timers == 1 && speakerPort.Refs == 1);
    n->Release();
    stream->Release();
    CHECK(!port.Mdls && !port.Maps && port.Refs == 1 && !g_objects && !g_timers);
}

static void TestStream()
{
    PMINIPORTWAVERT wave = g_registered[1]->Wave;
    FakePortStream port;
    PMINIPORTWAVERTSTREAM stream = nullptr, second = nullptr;
    Format good = Make(WAVE_FORMAT_EXTENSIBLE, 32), bad = Make(WAVE_FORMAT_EXTENSIBLE, 32, 2, 44100);
    CHECK(wave->NewStream(&stream, &port, 0, FALSE, &bad.Header) == STATUS_NO_MATCH && !stream);
    CHECK(wave->NewStream(&stream, &port, 1, FALSE, &good.Header) == STATUS_INVALID_PARAMETER);
    CHECK(wave->NewStream(&stream, &port, 0, TRUE, &good.Header) == STATUS_INVALID_PARAMETER);
    CHECK(wave->NewStream(&stream, &port, 0, FALSE, &good.Header) == STATUS_SUCCESS && stream);
    CHECK(wave->NewStream(&second, &port, 0, FALSE, &good.Header) == STATUS_DEVICE_BUSY && !second);
    CHECK(g_objects == 1 && g_timers == 1);

    PMINIPORTWAVERTSTREAMNOTIFICATION n = nullptr;
    PUNKNOWN nothing = nullptr;
    CHECK(stream->QueryInterface(IID_IMiniportWaveRTStreamNotification, (PVOID*)&n) == STATUS_SUCCESS && n);
    CHECK(!NT_SUCCESS(stream->QueryInterface(IID_IMiniportWaveRTInputStream, (PVOID*)&nothing)) && !nothing);

    PMDL mdl = nullptr;
    ULONG actual = 0, offset = 99;
    MEMORY_CACHING_TYPE cache = MmNonCached;
    CHECK(!NT_SUCCESS(n->AllocateBufferWithNotification(0, 7680, &mdl, &actual, &offset, &cache)));
    CHECK(!NT_SUCCESS(n->AllocateBufferWithNotification(2, 0, &mdl, &actual, &offset, &cache)));
    port.NoPages = true;
    CHECK(n->AllocateBufferWithNotification(2, 7680, &mdl, &actual, &offset, &cache) == STATUS_INSUFFICIENT_RESOURCES);
    port.NoPages = false, port.NoMap = true;
    CHECK(n->AllocateBufferWithNotification(2, 7680, &mdl, &actual, &offset, &cache) == STATUS_INSUFFICIENT_RESOURCES && !port.Mdls);
    port.NoMap = false;
    CHECK(n->AllocateBufferWithNotification(2, 7680, &mdl, &actual, &offset, &cache) == STATUS_SUCCESS);
    CHECK(mdl == &port.Mdl && actual == 7680 && offset == 0 && cache == MmCached && port.Maps == 1);
    CHECK(!NT_SUCCESS(n->AllocateAudioBuffer(7680, &mdl, &actual, &offset, &cache)));       // one buffer only

    KSRTAUDIO_HWLATENCY latency = {};
    n->GetHWLatency(&latency);
    const ULONG total = latency.FifoSize / 8 * 625 / 3 + latency.ChipsetDelay + latency.CodecDelay;      // 100 ns
    CHECK(total >= 200000 && total <= 400000);                                              // 20..40 ms
    KSRTAUDIO_HWREGISTER reg = {};
    CHECK(n->GetPositionRegister(&reg) == STATUS_NOT_SUPPORTED && n->GetClockRegister(&reg) == STATUS_NOT_SUPPORTED);

    KEVENT events[2] = {};
    CHECK(n->RegisterNotificationEvent(&events[0]) == STATUS_SUCCESS && !NT_SUCCESS(n->RegisterNotificationEvent(&events[0])));
    CHECK(n->RegisterNotificationEvent(&events[1]) == STATUS_SUCCESS && n->UnregisterNotificationEvent(&events[1]) == STATUS_SUCCESS);
    CHECK(!NT_SUCCESS(n->UnregisterNotificationEvent(&events[1])));

    KSAUDIO_POSITION position = {1, 1};
    CHECK(n->GetPosition(&position) == STATUS_SUCCESS && !position.PlayOffset && !position.WriteOffset);
    static const KSSTATE states[] = {KSSTATE_ACQUIRE, KSSTATE_PAUSE, KSSTATE_RUN, KSSTATE_PAUSE, KSSTATE_RUN, KSSTATE_STOP};
    for (KSSTATE state : states) CHECK(n->SetState(state) == STATUS_SUCCESS);
    CHECK(n->SetState((KSSTATE)9) == STATUS_INVALID_PARAMETER);
    CHECK(n->SetFormat(&good.Header) == STATUS_SUCCESS && !NT_SUCCESS(n->SetFormat(&bad.Header)));
    Format other = Make(WAVE_FORMAT_PCM, 16);
    CHECK(!NT_SUCCESS(n->SetFormat(&other.Header)));        // a buffer of the old format exists

    g_power->PowerChangeState3(PowerDeviceD3, PowerSystemWorking, PcExitLatencyFast);
    g_power->PowerChangeState3(PowerDeviceD0, PowerSystemWorking, PcExitLatencyFast);
    g_power->PowerChangeState2(PowerDeviceD3, PowerSystemSleeping3);
    POWER_STATE d0;
    d0.DeviceState = PowerDeviceD0;
    g_power->PowerChangeState(d0);

    n->FreeBufferWithNotification(mdl, actual);
    CHECK(!port.Mdls && !port.Maps);
    CHECK(n->SetFormat(&other.Header) == STATUS_SUCCESS);
    CHECK(n->AllocateAudioBuffer(1000, &mdl, &actual, &offset, &cache) == STATUS_SUCCESS && actual >= 1000 && actual % 4 == 0);
    n->Release();
    stream->Release();                      // the buffer is still allocated
    CHECK(!port.Mdls && !port.Maps && port.Refs == 1 && !g_objects && !g_timers);
    CHECK(wave->NewStream(&second, &port, 0, FALSE, &other.Header) == STATUS_SUCCESS);      // the slot is free again
    second->Release();
}

// The pump thread runs once with the real registry code: the parameters are read before the hardware
// start, which fails here (no register can be mapped), and the status is written.
static PMINIPORTWAVERTSTREAM g_running;
static int g_waits;
static void TestRegistry()
{
    struct Case { int Protect; unsigned Enabled; };         // -1: no value
    static const Case cases[] = {{-1, 1}, {1, 1}, {0, 0}, {7, 1}};
    for (const Case& c : cases) {
        RegClear();
        RegSet(L"MaxCeilingNegDb", 0);
        if (c.Protect >= 0) RegSet(L"ProtectEnable", (unsigned)c.Protect);
        FakePortStream port;
        Format format = Make(WAVE_FORMAT_EXTENSIBLE, 32);
        CHECK(NT_SUCCESS(g_registered[1]->Wave->NewStream(&g_running, &port, 0, FALSE, &format.Header)));
        PMDL mdl = nullptr;
        ULONG actual = 0, offset = 0;
        MEMORY_CACHING_TYPE cache = MmCached;
        CHECK(NT_SUCCESS(g_running->AllocateAudioBuffer(7680, &mdl, &actual, &offset, &cache)));
        CHECK(g_running->SetState(KSSTATE_RUN) == STATUS_SUCCESS);
        g_waits = 0;
        g_onWait = [] {
            if (++g_waits != 5) return;
            g_onWait = nullptr;
            g_running->Release();                           // ends the thread
        };
        g_threadStart(g_threadContext);
        CHECK(g_waits == 5 && !g_onWait && port.Refs == 1 && !port.Mdls);
        unsigned value = 99;
        CHECK(RegWritten(L"ProtectEnabled", &value) && value == c.Enabled);
        CHECK(RegWritten(L"ProtectMaxCutMilliDb", &value) && value == 0);
        CHECK(RegWritten(L"ProtectLimiterHits", &value) && value == 0);
        CHECK(RegWritten(L"ProtectThermalPeakPermille", &value) && value == 0);
        CHECK(RegWritten(L"Event", &value) && value == 2 && RegWritten(L"LastFault", &value) && value == (unsigned)HwStatus::SmmuUnsafe);
    }
    RegClear();
}

// As above for the microphones: the parameters of a start, which fails here, and MicStatus.
static void RunMicOnce()
{
    FakePortStream port;
    Format format = Make(WAVE_FORMAT_EXTENSIBLE, 16, 2);
    CHECK(NT_SUCCESS(g_registered[kWaveMic]->Wave->NewStream(&g_running, &port, kMicWavePinCapture, TRUE, &format.Header)));
    PMDL mdl = nullptr;
    ULONG actual = 0, offset = 0;
    MEMORY_CACHING_TYPE cache = MmCached;
    CHECK(NT_SUCCESS(g_running->AllocateAudioBuffer(3840, &mdl, &actual, &offset, &cache)));
    CHECK(g_running->SetState(KSSTATE_RUN) == STATUS_SUCCESS);
    g_waits = 0;
    g_onWait = [] {
        if (++g_waits != 5) return;
        g_onWait = nullptr;
        g_running->Release();                           // ends the thread
    };
    g_threadStart(g_threadContext);
    CHECK(g_waits == 5 && !g_onWait && port.Refs == 1 && !port.Mdls);
}
static void TestMicRegistry()
{
    struct Case { int Gain, Boost; unsigned UsedGain, UsedBoost; };         // -1: no value
    static const Case cases[] = {{-1, -1, 18, 6}, {0, 0, 0, 0}, {0, 7, 0, 7}, {20, 30, 20, 30}, {21, 31, 20, 30}, {0x7FFFFFFF, 0x7FFFFFFF, 20, 30}};
    for (const Case& c : cases) {
        RegClear();
        if (c.Gain >= 0) RegSet(L"MicAnalogGain", (unsigned)c.Gain);
        if (c.Boost >= 0) RegSet(L"MicBoostDb", (unsigned)c.Boost);
        RunMicOnce();
        unsigned value = 99;
        CHECK(RegWritten(L"AnalogGain", &value) && value == c.UsedGain && RegWritten(L"BoostDb", &value) && value == c.UsedBoost);
        CHECK(RegWritten(L"Channels", &value) && value == 2 && RegWritten(L"Event", &value) && value == 2);
        CHECK(RegWritten(L"LastFault", &value) && value == (unsigned)HwStatus::SmmuUnsafe && RegWritten(L"Step", &value) && value == (unsigned)MicStep::SmmuBefore);
        static const PCWSTR names[] = {L"Starts", L"Faults", L"Code", L"Periods", L"Overruns", L"StartMs", L"StopMs", L"CodecId", L"Variant",
                                       L"SmmuBlockers", L"KeptBuffers", L"PeakAbs", L"RmsAbs", L"VotesLeft"};
        for (PCWSTR name : names) CHECK(RegWritten(name, &value));
    }
    RegClear();
    struct InputCase { int Left, Right; unsigned UsedLeft, UsedRight; };
    static const InputCase inputs[] = {{-1, -1, 5, 5}, {1, 3, 1, 3}, {3, -1, 3, 5}, {0, 2, 5, 5}, {5, 0x7FFFFFFF, 5, 5}};
    for (const InputCase& c : inputs) {
        RegClear();
        if (c.Left >= 0) RegSet(L"MicInputLeft", (unsigned)c.Left);
        if (c.Right >= 0) RegSet(L"MicInputRight", (unsigned)c.Right);
        RunMicOnce();
        unsigned value = 99;
        CHECK(RegWritten(L"InputLeft", &value) && value == c.UsedLeft && RegWritten(L"InputRight", &value) && value == c.UsedRight);
        CHECK(RegWritten(L"PeakAbsRight", &value) && !value && RegWritten(L"RmsAbsRight", &value) && !value);
    }
    RegClear();
}

static void TestHeadsetEndpoints()
{
    FakePort* hphWave = g_registered[kWaveHeadphones];
    FakePort* hphTop = g_registered[kTopologyHeadphones];
    FakePort* hsMicWave = g_registered[kWaveHeadsetMic];
    FakePort* hsMicTop = g_registered[kTopologyHeadsetMic];
    CheckFilter(hphWave->Filter, 2, 1);
    CheckFilter(hphTop->Filter, 2, 2);
    CheckFilter(hsMicWave->Filter, 2, 1);
    CheckFilter(hsMicTop->Filter, 2, 2);
    CHECK(IsEqualGUID(*hphTop->Filter->Pins[kTopologyPinHeadphones].KsPinDescriptor.Category, KSNODETYPE_HEADPHONES));
    CHECK(IsEqualGUID(*hsMicTop->Filter->Pins[kMicTopologyPinHeadsetMic].KsPinDescriptor.Category, KSNODETYPE_HEADSET_MICROPHONE));

    // Check KSPROPERTY_JACK_DESCRIPTION (initially FALSE) and KSPROPERTY_JACK_DESCRIPTION2 (PRESENCE_DETECT_CAPABILITY).
    const auto queryJack = [](FakePort* port, ULONG pin, KSJACK_DESCRIPTION* out) {
        const PCPROPERTY_ITEM* item = Find(port->Filter->AutomationTable, KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION);
        struct { KSMULTIPLE_ITEM H; KSJACK_DESCRIPTION J; } ans = {};
        ULONG size = sizeof(ans);
        CHECK(Ask(port, ULONG(-1), item, KSPROPERTY_TYPE_GET, &pin, 4, &ans, &size) == STATUS_SUCCESS && ans.H.Count == 1);
        *out = ans.J;
    };
    const auto queryJack2 = [](FakePort* port, ULONG pin, KSJACK_DESCRIPTION2* out) {
        const PCPROPERTY_ITEM* item = Find(port->Filter->AutomationTable, KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION2);
        struct { KSMULTIPLE_ITEM H; KSJACK_DESCRIPTION2 J2; } ans = {};
        ULONG size = 0;
        CHECK(Ask(port, ULONG(-1), item, KSPROPERTY_TYPE_GET, &pin, 4, nullptr, &size) == STATUS_BUFFER_OVERFLOW && size == sizeof(ans));
        CHECK(Ask(port, ULONG(-1), item, KSPROPERTY_TYPE_GET, &pin, 4, &ans, &size) == STATUS_SUCCESS && ans.H.Count == 1);
        *out = ans.J2;
    };

    KSJACK_DESCRIPTION j = {};
    KSJACK_DESCRIPTION2 j2 = {};
    queryJack(hphTop, kTopologyPinHeadphones, &j);
    CHECK(!j.IsConnected && j.ChannelMapping == KSAUDIO_SPEAKER_STEREO && j.PortConnection == ePortConnJack && j.GeoLocation == eGeoLocBottom);
    queryJack2(hphTop, kTopologyPinHeadphones, &j2);
    CHECK(j2.DeviceStateInfo == 0 && j2.JackCapabilities == JACKDESC2_PRESENCE_DETECT_CAPABILITY);

    queryJack(hsMicTop, kMicTopologyPinHeadsetMic, &j);
    CHECK(!j.IsConnected && j.ChannelMapping == 0 && j.PortConnection == ePortConnJack && j.GeoLocation == eGeoLocBottom);
    queryJack2(hsMicTop, kMicTopologyPinHeadsetMic, &j2);
    CHECK(j2.DeviceStateInfo == 0 && j2.JackCapabilities == JACKDESC2_PRESENCE_DETECT_CAPABILITY);

    // Speakers and internal mic have JackCapabilities == 0 (static integrated devices).
    queryJack2(g_registered[kTopology], kTopologyPinSpeaker, &j2);
    CHECK(j2.JackCapabilities == 0);
    queryJack2(g_registered[kTopologyMic], kMicTopologyPinMicrophone, &j2);
    CHECK(j2.JackCapabilities == 0);

    // KSEVENT_PINCAPS_JACKINFOCHANGE on both pin and filter automation tables.
    const PCAUTOMATION_TABLE* hphPinAuto = hphTop->Filter->Pins[kTopologyPinHeadphones].AutomationTable;
    const PCAUTOMATION_TABLE* hsMicPinAuto = hsMicTop->Filter->Pins[kMicTopologyPinHeadsetMic].AutomationTable;
    CHECK(hphPinAuto && hphPinAuto->EventCount == 1 && IsEqualGUID(*hphPinAuto->Events[0].Set, KSEVENTSETID_PinCapsChange) &&
          hphPinAuto->Events[0].Id == KSEVENT_PINCAPS_JACKINFOCHANGE);
    CHECK(hsMicPinAuto && hsMicPinAuto->EventCount == 1 && IsEqualGUID(*hsMicPinAuto->Events[0].Set, KSEVENTSETID_PinCapsChange) &&
          hsMicPinAuto->Events[0].Id == KSEVENT_PINCAPS_JACKINFOCHANGE);

    KSEVENT_ENTRY dummyEntry = {};
    PCEVENT_REQUEST evReq = {};
    evReq.MajorTarget = static_cast<PUNKNOWN>(hphTop->Topology);
    evReq.EventItem = &hphPinAuto->Events[0];
    evReq.EventEntry = &dummyEntry;
    evReq.Verb = PCEVENT_VERB_ADD;
    CHECK(hphPinAuto->Events[0].Handler(&evReq) == STATUS_SUCCESS && hphTop->AddedEvents == 1);

    // Plug/unplug transitions flip IsConnected and fire IPortEvents::GenerateEventList.
    Adapter* adapter = EpiAudioCurrentAdapter();
    CHECK(adapter != nullptr);
    adapter->SetJackConnected(Endpoint::Headphones, true);
    queryJack(hphTop, kTopologyPinHeadphones, &j);
    CHECK(j.IsConnected == TRUE && hphTop->GeneratedEvents == 1 && hphTop->LastPinEvent &&
          hphTop->LastPinId == kTopologyPinHeadphones && hphTop->LastEventId == KSEVENT_PINCAPS_JACKINFOCHANGE &&
          IsEqualGUID(hphTop->LastEventSet, KSEVENTSETID_PinCapsChange));
    // Redundant set does not spam events.
    adapter->SetJackConnected(Endpoint::Headphones, true);
    CHECK(hphTop->GeneratedEvents == 1);
    adapter->SetJackConnected(Endpoint::Headphones, false);
    queryJack(hphTop, kTopologyPinHeadphones, &j);
    CHECK(j.IsConnected == FALSE && hphTop->GeneratedEvents == 2);

    adapter->SetJackConnected(Endpoint::HeadsetMic, true);
    queryJack(hsMicTop, kMicTopologyPinHeadsetMic, &j);
    CHECK(j.IsConnected == TRUE && hsMicTop->GeneratedEvents == 1 && hsMicTop->LastPinId == kMicTopologyPinHeadsetMic);
    adapter->SetJackConnected(Endpoint::HeadsetMic, false);
    queryJack(hsMicTop, kMicTopologyPinHeadsetMic, &j);
    CHECK(j.IsConnected == FALSE && hsMicTop->GeneratedEvents == 2);

    // Opt-in gate: HeadsetEnable defaults to 0, so Headphones stream never touches hardware.
    CHECK(!adapter->Core().IsHeadsetEnabled());
}

int main()
{
    static DRIVER_OBJECT driver;
    g_driver = &driver;
    UNICODE_STRING path = RTL_CONSTANT_STRING(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\EpiAudio");
    CHECK(NT_SUCCESS(DriverEntry(&driver, &path)) && driver.DriverUnload != FakeUnload);
    const int base = g_pool;

    CHECK(NT_SUCCESS(Start()));
    const int steps = g_step;
    CHECK(g_power && g_ports == kSubdevices && g_threads == 0);
    for (FakePort* port : g_registered) CHECK(port != nullptr);
    TestDescriptors();
    TestFormats();
    TestHostConnector();
    TestTopology();
    TestStream();
    TestRegistry();
    TestMicDescriptors();
    TestMicFormats();
    TestMicTopology();
    TestMicStream();
    TestMicRegistry();
    TestHeadsetEndpoints();

    // A second device does not disturb the first one.
    CHECK(!NT_SUCCESS(g_startDevice(&g_otherDevice, nullptr, nullptr)) && g_power);
    Pnp(&g_otherDevice, IRP_MN_REMOVE_DEVICE);
    CHECK(g_power != nullptr);              // its removal is not ours
    Pnp(&g_device, IRP_MN_SURPRISE_REMOVAL);
    CHECK(!g_power);
    Pnp(&g_device, IRP_MN_REMOVE_DEVICE);
    CHECK(!g_ports && g_pool == base);

    // Every PortCls call fails once: nothing leaks and nothing stays registered.
    CHECK(steps == 29);                     // power, 3 for each of 8 subdevices, 4 connections
    for (int i = 1; i <= steps; i++) {
        CHECK(!NT_SUCCESS(Start(i)) && !g_power);
        ReleaseSubdevices();
        CHECK(!g_ports && g_pool == base);
    }
    for (int i = 0; i < 3; i++) {           // disable and enable
        CHECK(NT_SUCCESS(Start()));
        TestStream();
        TestMicStream();
        Pnp(&g_device, IRP_MN_START_DEVICE);
        CHECK(g_power != nullptr);
        Pnp(&g_device, IRP_MN_REMOVE_DEVICE);
        CHECK(!g_power && !g_ports && g_pool == base);
    }
    driver.DriverUnload(&driver);
    CHECK(g_unloads == 1 && g_pool == 0);

    TestPrint(g_failures ? "FAIL: " : "PASS: ");
    TestPrintNumber(g_checks);
    TestPrint(" checks, ");
    TestPrintNumber(g_failures);
    TestPrint(" failures\n");
    return g_failures ? 1 : 0;
}
