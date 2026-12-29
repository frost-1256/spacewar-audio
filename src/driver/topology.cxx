// SPDX-License-Identifier: MIT
//
// Topology miniports. The nodes only store their settings in VolumeState; the pump threads
// apply them in software.
//   "Topology"            bridge pin -> volume -> mute -> speaker pin (static jack)
//   "TopologyMic"         microphone pin -> volume -> mute -> bridge pin (static jack)
//   "TopologyHeadphones"  bridge pin -> volume -> mute -> headphones pin (dynamic jack)
//   "TopologyHeadsetMic"  headset mic pin -> volume -> mute -> bridge pin (dynamic jack)
//
// Dynamic jack endpoints expose:
//   - KSPROPERTY_JACK_DESCRIPTION   (live IsConnected, initially FALSE)
//   - KSPROPERTY_JACK_DESCRIPTION2  (JACKDESC2_PRESENCE_DETECT_CAPABILITY = 0x1)
//   - KSEVENT_PINCAPS_JACKINFOCHANGE (KSEVENTSETID_PinCapsChange via IPortEvents)
#include "epi_audio_driver.hxx"

using namespace epi::audio;

namespace {

enum : ULONG { kNodeVolume = 0, kNodeMute = 1 };
constexpr LONG kAllChannels = -1;
constexpr ULONG kVtI4 = 3;                  // VARENUM
constexpr ULONG kVtBool = 11;

NTSTATUS VolumeHandler(PPCPROPERTY_REQUEST request);
NTSTATUS MuteHandler(PPCPROPERTY_REQUEST request);
NTSTATUS CpuHandler(PPCPROPERTY_REQUEST request);
NTSTATUS JackHandler(PPCPROPERTY_REQUEST request);
NTSTATUS JackDescription2Handler(PPCPROPERTY_REQUEST request);
NTSTATUS JackEventHandler(PPCEVENT_REQUEST request);

KSDATARANGE g_BridgeRange = {sizeof(KSDATARANGE), 0, 0, 0, STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO), STATICGUIDOF(KSDATAFORMAT_SUBTYPE_ANALOG),
                             STATICGUIDOF(KSDATAFORMAT_SPECIFIER_NONE)};
PKSDATARANGE g_BridgeRanges[] = {&g_BridgeRange};

constexpr ULONG kGetSet = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
constexpr ULONG kGet = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT;

const PCPROPERTY_ITEM g_VolumeProperties[] = {
    {&KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL, kGetSet, VolumeHandler},
    {&KSPROPSETID_Audio, KSPROPERTY_AUDIO_CPU_RESOURCES, kGet, CpuHandler},
};
const PCPROPERTY_ITEM g_MuteProperties[] = {
    {&KSPROPSETID_Audio, KSPROPERTY_AUDIO_MUTE, kGetSet, MuteHandler},
    {&KSPROPSETID_Audio, KSPROPERTY_AUDIO_CPU_RESOURCES, kGet, CpuHandler},
};
const PCPROPERTY_ITEM g_JackFilterProperties[] = {
    {&KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION, kGet, JackHandler},
    {&KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION2, kGet, JackDescription2Handler},
};
const PCEVENT_ITEM g_JackEvents[] = {
    {&KSEVENTSETID_PinCapsChange, KSEVENT_PINCAPS_JACKINFOCHANGE,
     PCEVENT_ITEM_FLAG_ENABLE | PCEVENT_ITEM_FLAG_BASICSUPPORT, JackEventHandler},
};

DEFINE_PCAUTOMATION_TABLE_PROP(g_VolumeAutomation, g_VolumeProperties);
DEFINE_PCAUTOMATION_TABLE_PROP(g_MuteAutomation, g_MuteProperties);
DEFINE_PCAUTOMATION_TABLE_PROP(g_StaticFilterAutomation, g_JackFilterProperties);
DEFINE_PCAUTOMATION_TABLE_PROP_EVENT(g_DynamicFilterAutomation, g_JackFilterProperties, g_JackEvents);
DEFINE_PCAUTOMATION_TABLE_EVENT(g_JackPinAutomation, g_JackEvents);

const GUID g_Categories[] = {STATICGUIDOF(KSCATEGORY_AUDIO), STATICGUIDOF(KSCATEGORY_TOPOLOGY)};

// ---------------------------------------------------------------------------------------
// Speakers (static integrated device)
// ---------------------------------------------------------------------------------------
const PCPIN_DESCRIPTOR g_Pins[] = {
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0}},
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSNODETYPE_SPEAKER, nullptr, 0}},
};
const PCNODE_DESCRIPTOR g_Nodes[] = {
    {0, &g_VolumeAutomation, &KSNODETYPE_VOLUME, &KSAUDFNAME_MASTER_VOLUME},
    {0, &g_MuteAutomation, &KSNODETYPE_MUTE, &KSAUDFNAME_MASTER_MUTE},
};
const PCCONNECTION_DESCRIPTOR g_Connections[] = {       // on a node, pin 1 is the input and pin 0 the output
    {PCFILTER_NODE, kTopologyPinBridge, kNodeVolume, 1},
    {kNodeVolume, 0, kNodeMute, 1},
    {kNodeMute, 0, PCFILTER_NODE, kTopologyPinSpeaker},
};
PCFILTER_DESCRIPTOR g_Filter = {
    0, &g_StaticFilterAutomation, sizeof(PCPIN_DESCRIPTOR), SIZEOF_ARRAY(g_Pins), g_Pins, sizeof(PCNODE_DESCRIPTOR), SIZEOF_ARRAY(g_Nodes), g_Nodes,
    SIZEOF_ARRAY(g_Connections), g_Connections, SIZEOF_ARRAY(g_Categories), g_Categories};

// ---------------------------------------------------------------------------------------
// Internal Microphones (static integrated device)
// ---------------------------------------------------------------------------------------
const PCPIN_DESCRIPTOR g_MicPins[] = {
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSNODETYPE_MICROPHONE, nullptr, 0}},
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0}},
};
const PCNODE_DESCRIPTOR g_MicNodes[] = {
    {0, &g_VolumeAutomation, &KSNODETYPE_VOLUME, &KSAUDFNAME_MIC_VOLUME},
    {0, &g_MuteAutomation, &KSNODETYPE_MUTE, &KSAUDFNAME_MIC_MUTE},
};
const PCCONNECTION_DESCRIPTOR g_MicConnections[] = {
    {PCFILTER_NODE, kMicTopologyPinMicrophone, kNodeVolume, 1},
    {kNodeVolume, 0, kNodeMute, 1},
    {kNodeMute, 0, PCFILTER_NODE, kMicTopologyPinBridge},
};
PCFILTER_DESCRIPTOR g_MicFilter = {
    0, &g_StaticFilterAutomation, sizeof(PCPIN_DESCRIPTOR), SIZEOF_ARRAY(g_MicPins), g_MicPins, sizeof(PCNODE_DESCRIPTOR), SIZEOF_ARRAY(g_MicNodes),
    g_MicNodes, SIZEOF_ARRAY(g_MicConnections), g_MicConnections, SIZEOF_ARRAY(g_Categories), g_Categories};

// ---------------------------------------------------------------------------------------
// USB-C Analog Headphones (dynamic jack presence detection)
// ---------------------------------------------------------------------------------------
const PCPIN_DESCRIPTOR g_HeadphonesPins[] = {
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0}},
    {0, 0, 0, &g_JackPinAutomation,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSNODETYPE_HEADPHONES, nullptr, 0}},
};
PCFILTER_DESCRIPTOR g_HeadphonesFilter = {
    0, &g_DynamicFilterAutomation, sizeof(PCPIN_DESCRIPTOR), SIZEOF_ARRAY(g_HeadphonesPins), g_HeadphonesPins, sizeof(PCNODE_DESCRIPTOR),
    SIZEOF_ARRAY(g_Nodes), g_Nodes, SIZEOF_ARRAY(g_Connections), g_Connections, SIZEOF_ARRAY(g_Categories), g_Categories};

// ---------------------------------------------------------------------------------------
// USB-C Analog Headset Microphone (dynamic jack presence detection)
// ---------------------------------------------------------------------------------------
const PCPIN_DESCRIPTOR g_HeadsetMicPins[] = {
    {0, 0, 0, &g_JackPinAutomation,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSNODETYPE_HEADSET_MICROPHONE, nullptr, 0}},
    {0, 0, 0, nullptr,
     {0, nullptr, 0, nullptr, SIZEOF_ARRAY(g_BridgeRanges), g_BridgeRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0}},
};
PCFILTER_DESCRIPTOR g_HeadsetMicFilter = {
    0, &g_DynamicFilterAutomation, sizeof(PCPIN_DESCRIPTOR), SIZEOF_ARRAY(g_HeadsetMicPins), g_HeadsetMicPins, sizeof(PCNODE_DESCRIPTOR),
    SIZEOF_ARRAY(g_MicNodes), g_MicNodes, SIZEOF_ARRAY(g_MicConnections), g_MicConnections, SIZEOF_ARRAY(g_Categories), g_Categories};

class TopologyMiniport final : public IMiniportTopology, public CUnknown {
public:
    DECLARE_STD_UNKNOWN();
    IMP_IMiniportTopology;
    TopologyMiniport(Adapter* adapter, Endpoint endpoint) : CUnknown(nullptr), adapter_(adapter), endpoint_(endpoint)
    {
        adapter_->GetOuterUnknown()->AddRef();
    }
    ~TopologyMiniport()
    {
        adapter_->UnregisterJackEvents(endpoint_);
        portEvents_ = nullptr;
        adapter_->GetOuterUnknown()->Release();
    }
    VolumeState& Volume() { return adapter_->Device(endpoint_).Volume(); }
    Adapter& Owner() { return *adapter_; }
    Endpoint Kind() const { return endpoint_; }
    void AddEvent(PKSEVENT_ENTRY entry)
    {
        if (portEvents_ && entry) portEvents_->AddEventToEventList(entry);
    }

private:
    Adapter* adapter_;
    const Endpoint endpoint_;
    PPORTEVENTS portEvents_ = nullptr;
};

TopologyMiniport* MiniportOf(PUNKNOWN target)
{
    return static_cast<TopologyMiniport*>(PMINIPORTTOPOLOGY(target));
}

VolumeState& VolumeOf(PPCPROPERTY_REQUEST request)
{
    return MiniportOf(request->MajorTarget)->Volume();
}

// ---------------------------------------------------------------------------------------
// Node properties
// ---------------------------------------------------------------------------------------

// The range of a per-channel value: description, one member list, one entry per channel.
NTSTATUS AnswerRange(PPCPROPERTY_REQUEST request, ULONG type, LONG minimum, LONG maximum, LONG step)
{
    struct Answer {
        KSPROPERTY_DESCRIPTION Description;
        KSPROPERTY_MEMBERSHEADER Members;
        KSPROPERTY_STEPPING_LONG Range[kChannels];
    };
    if (request->ValueSize == 0) {
        request->ValueSize = sizeof(Answer);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (request->ValueSize >= sizeof(KSPROPERTY_DESCRIPTION)) {
        const bool all = request->ValueSize >= sizeof(Answer);
        auto* answer = static_cast<Answer*>(request->Value);
        answer->Description.AccessFlags = kGetSet;
        answer->Description.DescriptionSize = sizeof(Answer);
        answer->Description.PropTypeSet.Set = KSPROPTYPESETID_General;
        answer->Description.PropTypeSet.Id = type;
        answer->Description.PropTypeSet.Flags = 0;
        answer->Description.MembersListCount = 1;
        answer->Description.Reserved = 0;
        if (all) {
            answer->Members.MembersFlags = KSPROPERTY_MEMBER_STEPPEDRANGES;
            answer->Members.MembersSize = sizeof(KSPROPERTY_STEPPING_LONG);
            answer->Members.MembersCount = kChannels;
            answer->Members.Flags = KSPROPERTY_MEMBER_FLAG_BASICSUPPORT_MULTICHANNEL;
            for (auto& range : answer->Range) {
                range.SteppingDelta = static_cast<ULONG>(step);
                range.Reserved = 0;
                range.Bounds.SignedMinimum = minimum;
                range.Bounds.SignedMaximum = maximum;
            }
        }
        request->ValueSize = all ? sizeof(Answer) : sizeof(KSPROPERTY_DESCRIPTION);
        return STATUS_SUCCESS;
    }
    return AnswerAccessFlags(request, kGetSet);
}

// Get or set one LONG per channel. Channel -1 means all of them.
NTSTATUS ChannelValue(PPCPROPERTY_REQUEST request, volatile LONG (&values)[kChannels], LONG (*accept)(LONG))
{
    if (request->InstanceSize < sizeof(LONG) || !request->Instance) return STATUS_INVALID_PARAMETER;
    const LONG channel = *static_cast<const LONG*>(request->Instance);
    if (channel != kAllChannels && (channel < 0 || channel >= static_cast<LONG>(kChannels))) return STATUS_INVALID_PARAMETER;
    if (request->ValueSize == 0) {
        request->ValueSize = sizeof(LONG);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (request->ValueSize < sizeof(LONG)) return STATUS_BUFFER_TOO_SMALL;
    auto* value = static_cast<LONG*>(request->Value);
    if (request->Verb & KSPROPERTY_TYPE_GET) {
        *value = InterlockedCompareExchange(&values[channel == kAllChannels ? 0 : channel], 0, 0);
        request->ValueSize = sizeof(LONG);
        return STATUS_SUCCESS;
    }
    if (!(request->Verb & KSPROPERTY_TYPE_SET)) return STATUS_INVALID_DEVICE_REQUEST;
    const LONG accepted = accept(*value);
    for (LONG c = 0; c < static_cast<LONG>(kChannels); ++c)
        if (channel == kAllChannels || channel == c) InterlockedExchange(&values[c], accepted);
    return STATUS_SUCCESS;
}

NTSTATUS VolumeHandler(PPCPROPERTY_REQUEST request)
{
    if (request->Node != kNodeVolume) return STATUS_INVALID_DEVICE_REQUEST;
    if (request->Verb & KSPROPERTY_TYPE_BASICSUPPORT) return AnswerRange(request, kVtI4, kVolumeMin, kVolumeMax, kVolumeStep);
    return ChannelValue(request, VolumeOf(request).Level, [](LONG v) { return QuantizeVolume(v); });
}

NTSTATUS MuteHandler(PPCPROPERTY_REQUEST request)
{
    if (request->Node != kNodeMute) return STATUS_INVALID_DEVICE_REQUEST;
    if (request->Verb & KSPROPERTY_TYPE_BASICSUPPORT) return AnswerRange(request, kVtBool, 0, 1, 1);
    return ChannelValue(request, VolumeOf(request).Mute, [](LONG v) -> LONG { return v ? TRUE : FALSE; });
}

NTSTATUS CpuHandler(PPCPROPERTY_REQUEST request)
{
    if (request->Verb & KSPROPERTY_TYPE_BASICSUPPORT) return AnswerAccessFlags(request, kGet);
    if (!(request->Verb & KSPROPERTY_TYPE_GET)) return STATUS_INVALID_DEVICE_REQUEST;
    if (request->ValueSize == 0) {
        request->ValueSize = sizeof(ULONG);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (request->ValueSize < sizeof(ULONG)) return STATUS_BUFFER_TOO_SMALL;
    *static_cast<ULONG*>(request->Value) = KSAUDIO_CPU_RESOURCES_HOST_CPU;
    request->ValueSize = sizeof(ULONG);
    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------------------
// Jack description & presence detection events
// ---------------------------------------------------------------------------------------
NTSTATUS JackHandler(PPCPROPERTY_REQUEST request)
{
    if (request->Verb & KSPROPERTY_TYPE_BASICSUPPORT) return AnswerAccessFlags(request, kGet);
    if (!(request->Verb & KSPROPERTY_TYPE_GET)) return STATUS_INVALID_DEVICE_REQUEST;
    if (request->InstanceSize < sizeof(ULONG) || !request->Instance) return STATUS_INVALID_PARAMETER;
    TopologyMiniport* miniport = MiniportOf(request->MajorTarget);
    const Endpoint endpoint = miniport->Kind();
    if (*static_cast<const ULONG*>(request->Instance) != JackPinOf(endpoint)) return STATUS_INVALID_PARAMETER;

    struct Answer {
        KSMULTIPLE_ITEM Header;
        KSJACK_DESCRIPTION Jack;
    };
    if (request->ValueSize == 0) {
        request->ValueSize = sizeof(Answer);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (request->ValueSize < sizeof(Answer)) return STATUS_BUFFER_TOO_SMALL;

    auto* answer = static_cast<Answer*>(request->Value);
    answer->Header.Size = sizeof(Answer);
    answer->Header.Count = 1;
    answer->Jack.ChannelMapping = IsCaptureEndpoint(endpoint) ? 0 : KSAUDIO_SPEAKER_STEREO;
    answer->Jack.Color = 0;
    if (IsDynamicJackEndpoint(endpoint)) {
        answer->Jack.ConnectionType = eConnTypeOtherDigital;
        answer->Jack.GeoLocation = eGeoLocBottom;
        answer->Jack.GenLocation = eGenLocPrimaryBox;
        answer->Jack.PortConnection = ePortConnJack;
        answer->Jack.IsConnected = miniport->Owner().IsJackConnected(endpoint) ? TRUE : FALSE;
    } else {
        answer->Jack.ConnectionType = eConnTypeAtapiInternal;
        answer->Jack.GeoLocation = endpoint == Endpoint::Speaker ? eGeoLocFront : eGeoLocBottom;
        answer->Jack.GenLocation = eGenLocPrimaryBox;
        answer->Jack.PortConnection = ePortConnIntegratedDevice;
        answer->Jack.IsConnected = TRUE;
    }
    request->ValueSize = sizeof(Answer);
    return STATUS_SUCCESS;
}

NTSTATUS JackDescription2Handler(PPCPROPERTY_REQUEST request)
{
    if (request->Verb & KSPROPERTY_TYPE_BASICSUPPORT) return AnswerAccessFlags(request, kGet);
    if (!(request->Verb & KSPROPERTY_TYPE_GET)) return STATUS_INVALID_DEVICE_REQUEST;
    if (request->InstanceSize < sizeof(ULONG) || !request->Instance) return STATUS_INVALID_PARAMETER;
    TopologyMiniport* miniport = MiniportOf(request->MajorTarget);
    const Endpoint endpoint = miniport->Kind();
    if (*static_cast<const ULONG*>(request->Instance) != JackPinOf(endpoint)) return STATUS_INVALID_PARAMETER;

    struct Answer {
        KSMULTIPLE_ITEM Header;
        KSJACK_DESCRIPTION2 Jack2;
    };
    if (request->ValueSize == 0) {
        request->ValueSize = sizeof(Answer);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (request->ValueSize < sizeof(Answer)) return STATUS_BUFFER_TOO_SMALL;

    auto* answer = static_cast<Answer*>(request->Value);
    answer->Header.Size = sizeof(Answer);
    answer->Header.Count = 1;
    answer->Jack2.DeviceStateInfo = 0;
    answer->Jack2.JackCapabilities = IsDynamicJackEndpoint(endpoint) ? JACKDESC2_PRESENCE_DETECT_CAPABILITY : 0;
    request->ValueSize = sizeof(Answer);
    return STATUS_SUCCESS;
}

NTSTATUS JackEventHandler(PPCEVENT_REQUEST request)
{
    if (!request || !request->MajorTarget) return STATUS_INVALID_PARAMETER;
    if (request->Verb == PCEVENT_VERB_ADD) {
        if (!request->EventEntry) return STATUS_INVALID_PARAMETER;
        MiniportOf(request->MajorTarget)->AddEvent(request->EventEntry);
        return STATUS_SUCCESS;
    }
    if (request->Verb == PCEVENT_VERB_SUPPORT) return STATUS_SUCCESS;
    return STATUS_INVALID_DEVICE_REQUEST;
}

// ---------------------------------------------------------------------------------------
// Miniport
// ---------------------------------------------------------------------------------------
STDMETHODIMP_(NTSTATUS) TopologyMiniport::NonDelegatingQueryInterface(REFIID iid, PVOID* object)
{
    if (IsEqualGUID(iid, IID_IUnknown)) *object = PVOID(PUNKNOWN(PMINIPORTTOPOLOGY(this)));
    else if (IsEqualGUID(iid, IID_IMiniport)) *object = PVOID(PMINIPORT(this));
    else if (IsEqualGUID(iid, IID_IMiniportTopology)) *object = PVOID(PMINIPORTTOPOLOGY(this));
    else {
        *object = nullptr;
        return STATUS_INVALID_PARAMETER;
    }
    PUNKNOWN(*object)->AddRef();
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS) TopologyMiniport::Init(PUNKNOWN, PRESOURCELIST, PPORTTOPOLOGY Port)
{
    if (Port && IsDynamicJackEndpoint(endpoint_)) {
        PPORTEVENTS events = nullptr;
        if (NT_SUCCESS(Port->QueryInterface(IID_IPortEvents, reinterpret_cast<PVOID*>(&events))) && events) {
            // Do not keep a circular COM reference on the owning Port object: Port outlives
            // this miniport, and ~TopologyMiniport() unregisters under jackLock_ before Port frees.
            portEvents_ = events;
            adapter_->RegisterJackEvents(endpoint_, portEvents_);
            events->Release();
        }
    }
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS) TopologyMiniport::GetDescription(PPCFILTER_DESCRIPTOR* Description)
{
    switch (endpoint_) {
    case Endpoint::Mic:        *Description = &g_MicFilter; break;
    case Endpoint::Headphones: *Description = &g_HeadphonesFilter; break;
    case Endpoint::HeadsetMic: *Description = &g_HeadsetMicFilter; break;
    default:                   *Description = &g_Filter; break;
    }
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS) TopologyMiniport::DataRangeIntersection(ULONG, PKSDATARANGE, PKSDATARANGE, ULONG, PVOID, PULONG)
{
    return STATUS_NOT_IMPLEMENTED;          // the bridge pins carry no data
}

} // namespace

NTSTATUS CreateTopologyMiniport(Adapter* adapter, Endpoint endpoint, PUNKNOWN* out)
{
    auto* miniport = new (POOL_FLAG_NON_PAGED, EPIAUDIO_TAG) TopologyMiniport(adapter, endpoint);
    if (!miniport) return STATUS_INSUFFICIENT_RESOURCES;
    miniport->AddRef();
    *out = static_cast<PMINIPORTTOPOLOGY>(miniport);
    return STATUS_SUCCESS;
}
