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

struct FakePort final : IPort {
    void* operator new(size_t n) noexcept { return TestAlloc(n); }
    void operator delete(void* p) { TestFree(p); }
    LONG Refs = 1;
    GUID Class;
    PUNKNOWN Miniport = nullptr;
    PMINIPORTWAVERT Wave = nullptr;
    PMINIPORTTOPOLOGY Topology = nullptr;
    PPCFILTER_DESCRIPTOR Filter = nullptr;
    PCWSTR Name = nullptr;

    STDMETHODIMP_(NTSTATUS) QueryInterface(REFIID, PVOID* p) override { *p = nullptr; return STATUS_INVALID_PARAMETER; }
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
            CHECK(NT_SUCCESS(Topology->Init(adapter, nullptr, nullptr)));
        }
        return STATUS_SUCCESS;
    }
    STDMETHODIMP_(NTSTATUS) GetDeviceProperty(DEVICE_REGISTRY_PROPERTY, ULONG, PVOID, PULONG) override { return STATUS_NOT_SUPPORTED; }
    STDMETHODIMP_(NTSTATUS) NewRegistryKey(PREGISTRYKEY*, PUNKNOWN, ULONG, ACCESS_MASK, POBJECT_ATTRIBUTES, ULONG, PULONG) override { return STATUS_NOT_SUPPORTED; }
};

static FakePort* g_registered[2];           // topology, wave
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
    CHECK(objects >= 2);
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
    port->AddRef();
    g_registered[port->Wave ? 1 : 0] = port;
    return STATUS_SUCCESS;
}
NTSTATUS PcRegisterPhysicalConnection(PDEVICE_OBJECT, PUNKNOWN from, ULONG fromPin, PUNKNOWN to, ULONG toPin)
{
    if (Fails()) return STATUS_UNSUCCESSFUL;
    CHECK(from == static_cast<PPORT>(g_registered[1]) && to == static_cast<PPORT>(g_registered[0]));
    CHECK(g_registered[1]->Filter->Pins[fromPin].KsPinDescriptor.DataFlow == KSPIN_DATAFLOW_OUT);
    CHECK(g_registered[0]->Filter->Pins[toPin].KsPinDescriptor.DataFlow == KSPIN_DATAFLOW_IN);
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
    const PCFILTER_DESCRIPTOR* wave = g_registered[1]->Filter;
    const PCFILTER_DESCRIPTOR* topology = g_registered[0]->Filter;
    CheckFilter(wave, 2, 1);
    CheckFilter(topology, 2, 2);
    CHECK(wave->CategoryCount == 3 && topology->CategoryCount == 2 && g_connections == 1);
    CHECK(wave->Pins[0].MaxGlobalInstanceCount == 1 && wave->Pins[0].KsPinDescriptor.Communication == KSPIN_COMMUNICATION_SINK);
    CHECK(wave->Pins[1].KsPinDescriptor.Communication == KSPIN_COMMUNICATION_NONE);
    CHECK(IsEqualGUID(*topology->Pins[1].KsPinDescriptor.Category, KSNODETYPE_SPEAKER));
    CHECK(IsEqualGUID(*topology->Nodes[0].Type, KSNODETYPE_VOLUME) && IsEqualGUID(*topology->Nodes[1].Type, KSNODETYPE_MUTE));
    CHECK(!wcscmp(g_registered[1]->Name, L"Wave") && !wcscmp(g_registered[0]->Name, L"Topology"));      // as in the INF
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

static void TestNode(ULONG node, const GUID& set, ULONG id, ULONG type, LONG minimum, LONG maximum, LONG step, LONG first, LONG second)
{
    FakePort* port = g_registered[0];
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
    TestNode(0, KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL, 3, -96 * 65536, 0, 0x8000, -0x18000, -0x500000);
    TestNode(1, KSPROPSETID_Audio, KSPROPERTY_AUDIO_MUTE, 11, 0, 1, 1, 1, 0);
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

int main()
{
    static DRIVER_OBJECT driver;
    g_driver = &driver;
    UNICODE_STRING path = RTL_CONSTANT_STRING(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\EpiAudio");
    CHECK(NT_SUCCESS(DriverEntry(&driver, &path)) && driver.DriverUnload != FakeUnload);
    const int base = g_pool;

    CHECK(NT_SUCCESS(Start()));
    const int steps = g_step;
    CHECK(g_power && g_registered[0] && g_registered[1] && g_ports == 2 && g_threads == 0);
    TestDescriptors();
    TestFormats();
    TestHostConnector();
    TestTopology();
    TestStream();
    TestRegistry();

    // A second device does not disturb the first one.
    CHECK(!NT_SUCCESS(g_startDevice(&g_otherDevice, nullptr, nullptr)) && g_power);
    Pnp(&g_otherDevice, IRP_MN_REMOVE_DEVICE);
    CHECK(g_power != nullptr);              // its removal is not ours
    Pnp(&g_device, IRP_MN_SURPRISE_REMOVAL);
    CHECK(!g_power);
    Pnp(&g_device, IRP_MN_REMOVE_DEVICE);
    CHECK(!g_ports && g_pool == base);

    // Every PortCls call fails once: nothing leaks and nothing stays registered.
    CHECK(steps == 8);
    for (int i = 1; i <= steps; i++) {
        CHECK(!NT_SUCCESS(Start(i)) && !g_power);
        ReleaseSubdevices();
        CHECK(!g_ports && g_pool == base);
    }
    for (int i = 0; i < 3; i++) {           // disable and enable
        CHECK(NT_SUCCESS(Start()));
        TestStream();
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
