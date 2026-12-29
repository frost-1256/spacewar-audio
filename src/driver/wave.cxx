// SPDX-License-Identifier: MIT
//
// WaveRT miniports, 48 kHz PCM:
//   "Wave"      one render pin, stereo, 16 or 32 bit
//   "WaveMic"   one capture pin, mono or stereo, 16 bit
// The cyclic buffer is ordinary memory that only the pump thread and the client use; the
// ADSP never sees it. Position, state and events are handled by RingClient and the engines.
#include "epi_audio_driver.hxx"

using namespace epi::audio;

namespace {

constexpr ULONG kAdspDelay = 50000;         // 100 ns units: what the ADSP holds beyond the queued periods
constexpr ULONG kCodecDelay = 10000;

// ---------------------------------------------------------------------------------------
// Formats
// ---------------------------------------------------------------------------------------
constexpr KSDATARANGE_AUDIO PcmRange(ULONG channels, ULONG bits)
{
    return {{sizeof(KSDATARANGE_AUDIO), 0, 0, 0, STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO), STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM),
             STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)},
            channels, bits, bits, kSampleRate, kSampleRate};
}
KSDATARANGE_AUDIO g_Range16 = PcmRange(kChannels, 16);
KSDATARANGE_AUDIO g_Range32 = PcmRange(kChannels, 32);
PKSDATARANGE g_SinkRanges[] = {PKSDATARANGE(&g_Range16), PKSDATARANGE(&g_Range32)};
KSDATARANGE_AUDIO g_MicRangeStereo = PcmRange(2, 16);
KSDATARANGE_AUDIO g_MicRangeMono = PcmRange(1, 16);
PKSDATARANGE g_CaptureRanges[] = {PKSDATARANGE(&g_MicRangeStereo), PKSDATARANGE(&g_MicRangeMono)};

KSDATARANGE g_BridgeRange = {sizeof(KSDATARANGE), 0, 0, 0, STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO), STATICGUIDOF(KSDATAFORMAT_SUBTYPE_ANALOG),
                             STATICGUIDOF(KSDATAFORMAT_SPECIFIER_NONE)};
PKSDATARANGE g_BridgeRanges[] = {&g_BridgeRange};

struct ExtensibleFormat {
    KSDATAFORMAT Header;
    WAVEFORMATEXTENSIBLE Wave;
};

constexpr ULONG StreamPin(Endpoint endpoint) { return IsCaptureEndpoint(endpoint) ? ULONG(kMicWavePinCapture) : ULONG(kWavePinSink); }
constexpr bool Supported(Endpoint endpoint, const StreamFormat& format)
{
    return IsCaptureEndpoint(endpoint) ? (format.Channels == 1 || format.Channels == 2) && format.Bits == 16
                                       : format.Channels == kChannels && (format.Bits == 16 || format.Bits == 32);
}
constexpr DWORD ChannelMask(UINT32 channels) { return channels == 1 ? KSAUDIO_SPEAKER_MONO : KSAUDIO_SPEAKER_STEREO; }

// Bits is 0 for a format that this endpoint does not have. `format` has at least FormatSize bytes.
StreamFormat ParseFormat(Endpoint endpoint, const KSDATAFORMAT* format)
{
    if (format->FormatSize < sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEX) || !IsEqualGUID(format->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) ||
        !IsEqualGUID(format->Specifier, KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)) return {};
    const auto* wave = reinterpret_cast<const WAVEFORMATEX*>(format + 1);
    const StreamFormat asked = {wave->nChannels, wave->wBitsPerSample};
    if (!Supported(endpoint, asked) || wave->nSamplesPerSec != kSampleRate || wave->nBlockAlign != FrameBytes(asked) ||
        wave->nAvgBytesPerSec != kSampleRate * FrameBytes(asked)) return {};
    if (wave->wFormatTag == WAVE_FORMAT_PCM) return asked;
    if (wave->wFormatTag != WAVE_FORMAT_EXTENSIBLE || format->FormatSize < sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEXTENSIBLE) ||
        wave->cbSize < sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX)) return {};
    const auto* extensible = reinterpret_cast<const WAVEFORMATEXTENSIBLE*>(wave);
    if (!IsEqualGUID(extensible->SubFormat, KSDATAFORMAT_SUBTYPE_PCM) || extensible->Samples.wValidBitsPerSample != asked.Bits) return {};
    // A single channel has no position worth arguing about.
    if (extensible->dwChannelMask && asked.Channels != 1 && extensible->dwChannelMask != ChannelMask(asked.Channels)) return {};
    return asked;
}

// KSPROPERTY_PIN_PROPOSEDATAFORMAT: does the pin have this format? Windows asks before it opens it.
//
// STATUS_NO_MATCH is a definite no: Windows does not look at the data ranges any more. It is
// only right for a complete format. AudioEndpointBuilder also asks with a bare KSDATAFORMAT
// (64 bytes, no WAVEFORMATEX) when it looks for the wave pin behind a speaker or microphone. That needs
// STATUS_BUFFER_TOO_SMALL, which makes Windows compare the data ranges. With a no here, the
// endpoint stays DEVICE_STATE_NOTPRESENT.
NTSTATUS ProposeFormat(Endpoint endpoint, PPCPROPERTY_REQUEST request)
{
    if (request->Verb & KSPROPERTY_TYPE_BASICSUPPORT)
        return AnswerAccessFlags(request, KSPROPERTY_TYPE_BASICSUPPORT | KSPROPERTY_TYPE_SET);
    if (!(request->Verb & KSPROPERTY_TYPE_SET)) return STATUS_INVALID_DEVICE_REQUEST;
    if (request->InstanceSize < sizeof(ULONG) || !request->Instance) return STATUS_INVALID_PARAMETER;
    if (*static_cast<const ULONG*>(request->Instance) != StreamPin(endpoint)) return STATUS_INVALID_PARAMETER;
    constexpr ULONG smallest = sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEX);
    if (request->ValueSize < smallest) return STATUS_BUFFER_TOO_SMALL;
    const auto* format = static_cast<const KSDATAFORMAT*>(request->Value);
    if (format->FormatSize < smallest) return STATUS_BUFFER_TOO_SMALL;
    if (request->ValueSize < format->FormatSize) return STATUS_INVALID_PARAMETER;
    return ParseFormat(endpoint, format).Bits ? STATUS_SUCCESS : STATUS_NO_MATCH;
}
NTSTATUS ProposeSpeakerFormat(PPCPROPERTY_REQUEST request) { return ProposeFormat(Endpoint::Speaker, request); }
NTSTATUS ProposeMicFormat(PPCPROPERTY_REQUEST request) { return ProposeFormat(Endpoint::Mic, request); }

// ---------------------------------------------------------------------------------------
// Speaker filter: sink pin -> DAC -> bridge pin
// ---------------------------------------------------------------------------------------
const PCPROPERTY_ITEM g_FilterProperties[] = {
    {&KSPROPSETID_Pin, KSPROPERTY_PIN_PROPOSEDATAFORMAT, KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT, ProposeSpeakerFormat},
};
DEFINE_PCAUTOMATION_TABLE_PROP(g_FilterAutomation, g_FilterProperties);

const PCPIN_DESCRIPTOR g_Pins[] = {
    {1, 1, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_SinkRanges), g_SinkRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_SINK, &KSCATEGORY_AUDIO, nullptr, 0}},
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0}},
};
const PCNODE_DESCRIPTOR g_Nodes[] = {{0, nullptr, &KSNODETYPE_DAC, nullptr}};
const PCCONNECTION_DESCRIPTOR g_Connections[] = {       // on a node, pin 1 is the input and pin 0 the output
    {PCFILTER_NODE, kWavePinSink, 0, 1},
    {0, 0, PCFILTER_NODE, kWavePinBridge},
};
const GUID g_Categories[] = {STATICGUIDOF(KSCATEGORY_AUDIO), STATICGUIDOF(KSCATEGORY_RENDER), STATICGUIDOF(KSCATEGORY_REALTIME)};
PCFILTER_DESCRIPTOR g_Filter = {
    0, &g_FilterAutomation, sizeof(PCPIN_DESCRIPTOR), SIZEOF_ARRAY(g_Pins), g_Pins, sizeof(PCNODE_DESCRIPTOR), SIZEOF_ARRAY(g_Nodes), g_Nodes,
    SIZEOF_ARRAY(g_Connections), g_Connections, SIZEOF_ARRAY(g_Categories), g_Categories};

// ---------------------------------------------------------------------------------------
// Microphone filter: bridge pin -> ADC -> capture pin
// ---------------------------------------------------------------------------------------
const PCPROPERTY_ITEM g_MicFilterProperties[] = {
    {&KSPROPSETID_Pin, KSPROPERTY_PIN_PROPOSEDATAFORMAT, KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT, ProposeMicFormat},
};
DEFINE_PCAUTOMATION_TABLE_PROP(g_MicFilterAutomation, g_MicFilterProperties);

// The capture pin is a KSPIN_COMMUNICATION_SINK too: that says who sends the requests, not
// where the samples go. User mode cannot open a KSPIN_COMMUNICATION_SOURCE pin.
const PCPIN_DESCRIPTOR g_MicPins[] = {
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0}},
    {1, 1, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_CaptureRanges), g_CaptureRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_SINK, &KSCATEGORY_AUDIO,
      &KSAUDFNAME_RECORDING_CONTROL, 0}},
};
const PCNODE_DESCRIPTOR g_MicNodes[] = {{0, nullptr, &KSNODETYPE_ADC, nullptr}};
const PCCONNECTION_DESCRIPTOR g_MicConnections[] = {
    {PCFILTER_NODE, kMicWavePinBridge, 0, 1},
    {0, 0, PCFILTER_NODE, kMicWavePinCapture},
};
const GUID g_MicCategories[] = {STATICGUIDOF(KSCATEGORY_AUDIO), STATICGUIDOF(KSCATEGORY_CAPTURE), STATICGUIDOF(KSCATEGORY_REALTIME)};
PCFILTER_DESCRIPTOR g_MicFilter = {
    0, &g_MicFilterAutomation, sizeof(PCPIN_DESCRIPTOR), SIZEOF_ARRAY(g_MicPins), g_MicPins, sizeof(PCNODE_DESCRIPTOR), SIZEOF_ARRAY(g_MicNodes),
    g_MicNodes, SIZEOF_ARRAY(g_MicConnections), g_MicConnections, SIZEOF_ARRAY(g_MicCategories), g_MicCategories};

class WaveMiniport final : public IMiniportWaveRT, public CUnknown {
public:
    DECLARE_STD_UNKNOWN();
    IMP_IMiniportWaveRT;
    WaveMiniport(Adapter* adapter, Endpoint endpoint) : CUnknown(nullptr), adapter_(adapter), endpoint_(endpoint)
    {
        adapter_->GetOuterUnknown()->AddRef();
    }
    ~WaveMiniport() { adapter_->GetOuterUnknown()->Release(); }
    Adapter& Owner() { return *adapter_; }
    Endpoint Kind() const { return endpoint_; }

private:
    Adapter* adapter_;
    const Endpoint endpoint_;
};

// ---------------------------------------------------------------------------------------
// Stream
// ---------------------------------------------------------------------------------------
class WaveStream final : public IMiniportWaveRTStreamNotification, public CUnknown {
public:
    DECLARE_STD_UNKNOWN();
    IMP_IMiniportWaveRTStream;
    IMP_IMiniportWaveRTStreamNotification;

    // The caller has claimed the adapter's stream; the destructor returns it.
    WaveStream(WaveMiniport* miniport, PPORTWAVERTSTREAM port) : CUnknown(nullptr), miniport_(miniport), port_(port)
    {
        miniport_->AddRef();
        port_->AddRef();
    }
    ~WaveStream();
    NTSTATUS Open(const StreamFormat& format) { return Device().OpenStream(format); }

private:
    StreamDevice& Device() { return miniport_->Owner().Device(miniport_->Kind()); }
    RingClient& Client() { return Device().Client(); }
    NTSTATUS Allocate(ULONG notifications, ULONG requested, PMDL* mdl, ULONG* actual, ULONG* offset, MEMORY_CACHING_TYPE* cache);
    void Free();

    WaveMiniport* miniport_;
    PPORTWAVERTSTREAM port_;
    PMDL mdl_ = nullptr;
    PVOID buffer_ = nullptr;
};

WaveStream::~WaveStream()
{
    Device().CloseStream();                 // the hardware is off when this returns
    Free();
    miniport_->Owner().ReturnStream(miniport_->Kind());
    port_->Release();
    miniport_->Release();
}

STDMETHODIMP_(NTSTATUS) WaveStream::NonDelegatingQueryInterface(REFIID iid, PVOID* object)
{
    if (IsEqualGUID(iid, IID_IUnknown)) *object = PVOID(PUNKNOWN(PMINIPORTWAVERTSTREAMNOTIFICATION(this)));
    else if (IsEqualGUID(iid, IID_IMiniportWaveRTStream)) *object = PVOID(PMINIPORTWAVERTSTREAM(this));
    else if (IsEqualGUID(iid, IID_IMiniportWaveRTStreamNotification)) *object = PVOID(PMINIPORTWAVERTSTREAMNOTIFICATION(this));
    else {
        *object = nullptr;
        return STATUS_INVALID_PARAMETER;
    }
    PUNKNOWN(*object)->AddRef();
    return STATUS_SUCCESS;
}

NTSTATUS WaveStream::Allocate(ULONG notifications, ULONG requested, PMDL* mdl, ULONG* actual, ULONG* offset, MEMORY_CACHING_TYPE* cache)
{
    if (mdl_) return STATUS_INVALID_DEVICE_STATE;
    const RingPlan plan = Device().PlanBuffer(requested, notifications);
    if (!plan.Bytes) return STATUS_INVALID_PARAMETER;

    PHYSICAL_ADDRESS high;
    high.QuadPart = 0xFFFFFFFF;
    mdl_ = port_->AllocatePagesForMdl(high, plan.Bytes);
    if (!mdl_) return STATUS_INSUFFICIENT_RESOURCES;
    if (MmGetMdlByteCount(mdl_) >= plan.Bytes) buffer_ = port_->MapAllocatedPages(mdl_, MmCached);
    if (buffer_) {
        // The pages go to user mode.
        RtlZeroMemory(buffer_, MmGetMdlByteCount(mdl_));
        if (Client().AttachRing(buffer_, plan, notifications)) {
            *mdl = mdl_;
            *actual = plan.Bytes;
            *offset = 0;
            *cache = MmCached;
            return STATUS_SUCCESS;
        }
    }
    Free();
    return STATUS_INSUFFICIENT_RESOURCES;
}

void WaveStream::Free()
{
    Client().DetachRing();                  // the pump does not touch the memory after this
    if (buffer_) port_->UnmapAllocatedPages(buffer_, mdl_);
    if (mdl_) port_->FreePagesFromMdl(mdl_);
    buffer_ = nullptr;
    mdl_ = nullptr;
}

STDMETHODIMP_(NTSTATUS) WaveStream::AllocateAudioBuffer(ULONG RequestedSize, PMDL* AudioBufferMdl, ULONG* ActualSize,
                                                        ULONG* OffsetFromFirstPage, MEMORY_CACHING_TYPE* CacheType)
{
    return Allocate(0, RequestedSize, AudioBufferMdl, ActualSize, OffsetFromFirstPage, CacheType);
}

STDMETHODIMP_(NTSTATUS) WaveStream::AllocateBufferWithNotification(ULONG NotificationCount, ULONG RequestedSize, PMDL* AudioBufferMdl,
                                                                   ULONG* ActualSize, ULONG* OffsetFromFirstPage, MEMORY_CACHING_TYPE* CacheType)
{
    if (!NotificationCount) return STATUS_INVALID_PARAMETER;
    return Allocate(NotificationCount, RequestedSize, AudioBufferMdl, ActualSize, OffsetFromFirstPage, CacheType);
}

STDMETHODIMP_(VOID) WaveStream::FreeAudioBuffer(PMDL, ULONG) { Free(); }
STDMETHODIMP_(VOID) WaveStream::FreeBufferWithNotification(PMDL, ULONG) { Free(); }

STDMETHODIMP_(NTSTATUS) WaveStream::RegisterNotificationEvent(PKEVENT NotificationEvent)
{
    return Client().AddEvent(NotificationEvent) ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
}

STDMETHODIMP_(NTSTATUS) WaveStream::UnregisterNotificationEvent(PKEVENT NotificationEvent)
{
    return Client().RemoveEvent(NotificationEvent) ? STATUS_SUCCESS : STATUS_NOT_FOUND;
}

STDMETHODIMP_(NTSTATUS) WaveStream::SetFormat(PKSDATAFORMAT DataFormat)
{
    const StreamFormat format = ParseFormat(miniport_->Kind(), DataFormat);
    if (!format.Bits) return STATUS_NO_MATCH;
    return Device().SetFormat(format) ? STATUS_SUCCESS : STATUS_INVALID_DEVICE_STATE;
}

// Never waits for the hardware. A hardware fault does not fail the state change: the
// engine keeps the position and the events going and tries again.
STDMETHODIMP_(NTSTATUS) WaveStream::SetState(KSSTATE State)
{
    switch (State) {
    case KSSTATE_STOP: Client().SetState(StreamState::Stop); return STATUS_SUCCESS;
    case KSSTATE_ACQUIRE: Client().SetState(StreamState::Acquire); return STATUS_SUCCESS;
    case KSSTATE_PAUSE: Client().SetState(StreamState::Pause); return STATUS_SUCCESS;
    case KSSTATE_RUN: Client().SetState(StreamState::Run); return STATUS_SUCCESS;
    }
    return STATUS_INVALID_PARAMETER;
}

// IRQL <= DISPATCH_LEVEL.
STDMETHODIMP_(NTSTATUS) WaveStream::GetPosition(PKSAUDIO_POSITION Position)
{
    UINT64 play = 0;
    UINT64 write = 0;
    Client().GetPosition(&play, &write);
    Position->PlayOffset = play;
    Position->WriteOffset = write;
    return STATUS_SUCCESS;
}

STDMETHODIMP_(VOID) WaveStream::GetHWLatency(KSRTAUDIO_HWLATENCY* hwLatency)
{
    hwLatency->FifoSize = Device().LatencyFrames() * FrameBytes(Client().Format());
    hwLatency->ChipsetDelay = kAdspDelay;
    hwLatency->CodecDelay = kCodecDelay;
}

// PortCls then uses GetPosition().
STDMETHODIMP_(NTSTATUS) WaveStream::GetPositionRegister(KSRTAUDIO_HWREGISTER*) { return STATUS_NOT_SUPPORTED; }
STDMETHODIMP_(NTSTATUS) WaveStream::GetClockRegister(KSRTAUDIO_HWREGISTER*) { return STATUS_NOT_SUPPORTED; }

// ---------------------------------------------------------------------------------------
// Miniport
// ---------------------------------------------------------------------------------------
STDMETHODIMP_(NTSTATUS) WaveMiniport::NonDelegatingQueryInterface(REFIID iid, PVOID* object)
{
    if (IsEqualGUID(iid, IID_IUnknown)) *object = PVOID(PUNKNOWN(PMINIPORTWAVERT(this)));
    else if (IsEqualGUID(iid, IID_IMiniport)) *object = PVOID(PMINIPORT(this));
    else if (IsEqualGUID(iid, IID_IMiniportWaveRT)) *object = PVOID(PMINIPORTWAVERT(this));
    else {
        *object = nullptr;
        return STATUS_INVALID_PARAMETER;
    }
    PUNKNOWN(*object)->AddRef();
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS) WaveMiniport::Init(PUNKNOWN, PRESOURCELIST, PPORTWAVERT) { return STATUS_SUCCESS; }

STDMETHODIMP_(NTSTATUS) WaveMiniport::GetDescription(PPCFILTER_DESCRIPTOR* Description)
{
    *Description = IsCaptureEndpoint(endpoint_) ? &g_MicFilter : &g_Filter;
    return STATUS_SUCCESS;
}

// The engine does the DMA with memory of its own, so this only has to be plausible.
STDMETHODIMP_(NTSTATUS) WaveMiniport::GetDeviceDescription(PDEVICE_DESCRIPTION DeviceDescription)
{
    RtlZeroMemory(DeviceDescription, sizeof(*DeviceDescription));
    DeviceDescription->Version = DEVICE_DESCRIPTION_VERSION;
    DeviceDescription->Master = TRUE;
    DeviceDescription->ScatterGather = TRUE;
    DeviceDescription->Dma32BitAddresses = TRUE;
    DeviceDescription->InterfaceType = PCIBus;
    DeviceDescription->MaximumLength = 0xFFFFFFFF;
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS) WaveMiniport::DataRangeIntersection(ULONG PinId, PKSDATARANGE DataRange, PKSDATARANGE MatchingDataRange,
                                                            ULONG OutputBufferLength, PVOID ResultantFormat, PULONG ResultantFormatLength)
{
    *ResultantFormatLength = 0;
    if (PinId != StreamPin(endpoint_)) return STATUS_NO_MATCH;
    if (DataRange->FormatSize < sizeof(KSDATARANGE_AUDIO) || !IsEqualGUID(DataRange->Specifier, KSDATAFORMAT_SPECIFIER_WAVEFORMATEX))
        return STATUS_NO_MATCH;
    const auto* asked = reinterpret_cast<const KSDATARANGE_AUDIO*>(DataRange);
    const auto* ours = reinterpret_cast<const KSDATARANGE_AUDIO*>(MatchingDataRange);
    const UINT32 bits = ours->MaximumBitsPerSample;
    const UINT32 channels = ours->MaximumChannels;
    const UINT32 frameBytes = FrameBytes({channels, bits});
    if (asked->MaximumChannels < channels || asked->MinimumBitsPerSample > bits || asked->MaximumBitsPerSample < bits ||
        asked->MinimumSampleFrequency > kSampleRate || asked->MaximumSampleFrequency < kSampleRate) return STATUS_NO_MATCH;

    constexpr ULONG size = sizeof(KSDATAFORMAT) + sizeof(WAVEFORMATEXTENSIBLE);
    *ResultantFormatLength = size;
    if (!OutputBufferLength) return STATUS_BUFFER_OVERFLOW;
    if (OutputBufferLength < size || !ResultantFormat) return STATUS_BUFFER_TOO_SMALL;

    auto* out = static_cast<ExtensibleFormat*>(ResultantFormat);
    RtlZeroMemory(out, size);
    out->Header.FormatSize = size;
    out->Header.SampleSize = frameBytes;
    out->Header.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
    out->Header.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
    out->Header.Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;
    out->Wave.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
    out->Wave.Format.nChannels = static_cast<WORD>(channels);
    out->Wave.Format.nSamplesPerSec = kSampleRate;
    out->Wave.Format.nAvgBytesPerSec = kSampleRate * frameBytes;
    out->Wave.Format.nBlockAlign = static_cast<WORD>(frameBytes);
    out->Wave.Format.wBitsPerSample = static_cast<WORD>(bits);
    out->Wave.Format.cbSize = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
    out->Wave.Samples.wValidBitsPerSample = static_cast<WORD>(bits);
    out->Wave.dwChannelMask = ChannelMask(channels);
    out->Wave.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS) WaveMiniport::NewStream(PMINIPORTWAVERTSTREAM* Stream, PPORTWAVERTSTREAM PortStream, ULONG Pin, BOOLEAN Capture,
                                                PKSDATAFORMAT DataFormat)
{
    *Stream = nullptr;
    if (Pin != StreamPin(endpoint_) || (Capture != FALSE) != IsCaptureEndpoint(endpoint_)) return STATUS_INVALID_PARAMETER;
    const StreamFormat format = ParseFormat(endpoint_, DataFormat);
    if (!format.Bits) return STATUS_NO_MATCH;
    if (!adapter_->ClaimStream(endpoint_)) return STATUS_DEVICE_BUSY;
    auto* stream = new (POOL_FLAG_NON_PAGED, EPIAUDIO_TAG) WaveStream(this, PortStream);
    if (!stream) {
        adapter_->ReturnStream(endpoint_);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    stream->AddRef();
    const NTSTATUS status = stream->Open(format);
    if (NT_SUCCESS(status)) *Stream = static_cast<PMINIPORTWAVERTSTREAM>(stream);
    else stream->Release();
    return status;
}

} // namespace

NTSTATUS CreateWaveMiniport(Adapter* adapter, Endpoint endpoint, PUNKNOWN* out)
{
    auto* miniport = new (POOL_FLAG_NON_PAGED, EPIAUDIO_TAG) WaveMiniport(adapter, endpoint);
    if (!miniport) return STATUS_INSUFFICIENT_RESOURCES;
    miniport->AddRef();
    *out = static_cast<PMINIPORTWAVERT>(miniport);
    return STATUS_SUCCESS;
}
