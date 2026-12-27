// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - client for the GLINK kernel interface of qcglink7325.sys.
// See epi_glink.hxx and GLINK_APR_SPEC.md.

#include "epi_glink.hxx"

#if defined(_KERNEL_MODE) || defined(EPI_GLINK_HOST_SHIM)

#define EPI_GLINK_TAG               'lGpE'
#define EPI_GLINK_CLOSE_TIMEOUT_MS  5000
#define EPI_GLINK_DRAIN_TIMEOUT_MS  1000
#define EPI_GLINK_RETRY_MS          1000        // glink_open failed although the link is up
#define EPI_GLINK_INTENT_TIMEOUT_MS 1000        // bounds glink_tx, and with it how long an offline transition can take
#define EPI_GLINK_MAX_PACKET        0x4000      // tx size and peer-requested intent size
#define EPI_GLINK_MAX_EXTRA_INTENTS 32

#define EpiGlinkLog(fmt, ...) DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_WARNING_LEVEL, "epi_glink: " fmt "\n", __VA_ARGS__)

namespace
{
BOOLEAN CopyName(char (&Dst)[EPI_GLINK_MAX_NAME], const char* Src)
{
    if (!Src || !Src[0]) return FALSE;
    for (UINT32 i = 0; i < EPI_GLINK_MAX_NAME; i++)
    {
        Dst[i] = Src[i];
        if (!Src[i]) return TRUE;
    }
    return FALSE;                           // glink_open copies the name into a 32-byte field
}

LARGE_INTEGER RelativeMs(UINT32 Ms)
{
    LARGE_INTEGER t;
    t.QuadPart = -(LONGLONG)Ms * 10000;
    return t;
}

BOOLEAN WaitMs(KEVENT* Event, UINT32 Ms)
{
    LARGE_INTEGER due = RelativeMs(Ms);
    return KeWaitForSingleObject(Event, Executive, KernelMode, FALSE, &due) == STATUS_SUCCESS;
}
} // namespace

struct EpiGlinkClient::TX_BUFFER
{
    UINT32 Size;
    UINT32 Reserved;
    UINT8  Data[1];
};

// Every callback holds one, so Stop can tell when the last one has left the object.
struct EpiGlinkClient::CbGuard
{
    explicit CbGuard(EpiGlinkClient* Client) : m_Client(Client) { InterlockedIncrement(&m_Client->m_ActiveCallbacks); }
    ~CbGuard() { InterlockedDecrement(&m_Client->m_ActiveCallbacks); }
    CbGuard(const CbGuard&) = delete;
    CbGuard& operator=(const CbGuard&) = delete;
    EpiGlinkClient* m_Client;
};

// ---------------------------------------------------------------------------------------------------------------
// GLINK callbacks, IRQL <= DISPATCH_LEVEL
// ---------------------------------------------------------------------------------------------------------------

// Runs with a GLINK spin lock held (also from inside glink_register_link_state_cb): only record and wake.
void EpiGlinkClient::OnLinkState(GLINK_LINK_INFO* Info, void* Priv)
{
    auto* self = (EpiGlinkClient*)Priv;
    CbGuard guard(self);
    InterlockedExchange(&self->m_LinkUp, Info->LinkState == GLINK_LINK_UP);
    if (Info->LinkState != GLINK_LINK_UP && self->m_Cfg.OnLost) self->m_Cfg.OnLost(self->m_Cfg.Ctx);
    KeSetEvent(&self->m_WakeEvent, IO_NO_INCREMENT, FALSE);
}

void EpiGlinkClient::OnChannelState(GLINK_HANDLE, void* Priv, UINT32 Event)
{
    auto* self = (EpiGlinkClient*)Priv;
    CbGuard guard(self);
    switch (Event)
    {
    case GLINK_EVENT_CONNECTED:
        InterlockedExchange(&self->m_RemoteOpened, 1);
        KeSetEvent(&self->m_WakeEvent, IO_NO_INCREMENT, FALSE);
        break;
    case GLINK_EVENT_REMOTE_DISCONNECTED:
        InterlockedExchange(&self->m_NeedClose, 1);
        if (self->m_Cfg.OnLost) self->m_Cfg.OnLost(self->m_Cfg.Ctx);
        KeSetEvent(&self->m_WakeEvent, IO_NO_INCREMENT, FALSE);
        break;
    case GLINK_EVENT_LOCAL_DISCONNECTED:
        KeSetEvent(&self->m_ClosedEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&self->m_WakeEvent, IO_NO_INCREMENT, FALSE);     // a late confirmation lets the thread reopen
        break;
    default:
        break;
    }
}

void EpiGlinkClient::OnRx(GLINK_HANDLE Handle, void* Priv, void*, void* Ptr, size_t Size, size_t)
{
    auto* self = (EpiGlinkClient*)Priv;
    CbGuard guard(self);
    if (Ptr && Size) self->m_Cfg.OnReceive(self->m_Cfg.Ctx, Ptr, Size);
    // Reuse: GLINK queues the same buffer as an intent again.
    if (Ptr) (void)self->m_If.RxDone(Handle, Ptr, TRUE);
}

void EpiGlinkClient::OnTxDone(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void*, size_t)
{
    OnTxAbort(Handle, Priv, PktPriv);       // sent or aborted, the buffer comes back exactly once
}

void EpiGlinkClient::OnTxAbort(GLINK_HANDLE, void* Priv, void* PktPriv)
{
    auto* self = (EpiGlinkClient*)Priv;
    CbGuard guard(self);
    if (!PktPriv) return;
    ExFreePoolWithTag(PktPriv, EPI_GLINK_TAG);
    InterlockedDecrement(&self->m_PendingTx);
}

BOOLEAN EpiGlinkClient::OnRxIntentReq(GLINK_HANDLE Handle, void* Priv, size_t ReqSize)
{
    auto* self = (EpiGlinkClient*)Priv;
    CbGuard guard(self);
    if (ReqSize == 0 || ReqSize > EPI_GLINK_MAX_PACKET) return FALSE;
    // Intents are reused, so a peer that keeps asking is misbehaving: do not let it drain non-paged pool.
    if (InterlockedIncrement(&self->m_ExtraIntents) <= EPI_GLINK_MAX_EXTRA_INTENTS &&
        self->m_If.QueueRxIntent(Handle, self, ReqSize) == GLINK_STATUS_SUCCESS) return TRUE;
    InterlockedDecrement(&self->m_ExtraIntents);
    return FALSE;
}

void EpiGlinkClient::OnRxIntent(GLINK_HANDLE, void*, size_t) {}
void EpiGlinkClient::OnRxSigs(GLINK_HANDLE, void*, UINT32, UINT32) {}
void EpiGlinkClient::OnRxAbort(GLINK_HANDLE, void*, void*) {}      // GLINK owns the intent buffers

// ---------------------------------------------------------------------------------------------------------------
// Client thread: the only place that opens and closes the channel
// ---------------------------------------------------------------------------------------------------------------
void EpiGlinkClient::ThreadEntry(void* Ctx)
{
    ((EpiGlinkClient*)Ctx)->ThreadMain();
    PsTerminateSystemThread(STATUS_SUCCESS);
}

void EpiGlinkClient::ThreadMain()
{
    BOOLEAN closeFailed = FALSE;
    for (;;)
    {
        void* objects[2] = { &m_StopEvent, &m_WakeEvent };
        LARGE_INTEGER retry = RelativeMs(EPI_GLINK_RETRY_MS);
        BOOLEAN retryOpen = !m_ChannelOpen && m_LinkUp;
        if (KeWaitForMultipleObjects(2, objects, WaitAny, Executive, KernelMode, FALSE, retryOpen ? &retry : nullptr,
                                     nullptr) == STATUS_WAIT_0) break;
        if (closeFailed)
        {
            // GLINK may still confirm the old channel; it must not be mistaken for a new one.
            if (!KeReadStateEvent(&m_ClosedEvent)) continue;
            closeFailed = FALSE;
            m_ChannelOpen = FALSE;
        }
        if (m_ChannelOpen && m_NeedClose) closeFailed = !CloseChannel();
        if (!m_ChannelOpen && m_LinkUp) m_ChannelOpen = OpenChannel();
        if (m_ChannelOpen && !m_Online && m_RemoteOpened && !m_NeedClose) GoOnline();
    }
    if (m_ChannelOpen && !closeFailed) (void)CloseChannel();
}

BOOLEAN EpiGlinkClient::OpenChannel()
{
    GLINK_OPEN_CONFIG cfg = {};
    cfg.Transport = EPI_GLINK_XPORT_SMEM;
    cfg.RemoteSs = m_Edge;
    cfg.Name = m_Channel;
    cfg.Priv = this;
    cfg.NotifyRx = OnRx;
    cfg.NotifyTxDone = OnTxDone;
    cfg.NotifyState = OnChannelState;
    cfg.NotifyRxIntentReq = OnRxIntentReq;
    cfg.NotifyRxIntent = OnRxIntent;
    cfg.NotifyRxSigs = OnRxSigs;
    cfg.NotifyRxAbort = OnRxAbort;
    cfg.NotifyTxAbort = OnTxAbort;
    cfg.RxIntentReqTimeoutMs = EPI_GLINK_INTENT_TIMEOUT_MS;

    // Before glink_open: CONNECTED can arrive before it returns.
    InterlockedExchange(&m_RemoteOpened, 0);
    InterlockedExchange(&m_NeedClose, 0);
    InterlockedExchange(&m_ExtraIntents, 0);
    KeClearEvent(&m_ClosedEvent);
    GLINK_STATUS rc = m_If.Open(&cfg, &m_Handle);
    if (rc == GLINK_STATUS_SUCCESS) return TRUE;
    EpiGlinkLog("open %s/%s failed %d", m_Edge, m_Channel, rc);
    m_Handle = nullptr;
    return FALSE;
}

void EpiGlinkClient::GoOnline()
{
    UINT32 queued = 0;
    while (queued < m_Cfg.IntentCount && m_If.QueueRxIntent(m_Handle, this, m_Cfg.IntentSize) == GLINK_STATUS_SUCCESS)
        queued++;
    if (queued < m_Cfg.IntentCount) EpiGlinkLog("queued %u of %u rx intents", queued, m_Cfg.IntentCount);

    ExReInitializeRundownProtection(&m_TxRundown);
    m_Online = TRUE;
    if (m_Cfg.OnState) m_Cfg.OnState(m_Cfg.Ctx, TRUE);
    KeSetEvent(&m_OnlineEvent, IO_NO_INCREMENT, FALSE);
}

void EpiGlinkClient::GoOffline()
{
    if (!m_Online) return;
    m_Online = FALSE;
    KeClearEvent(&m_OnlineEvent);
    ExWaitForRundownProtectionRelease(&m_TxRundown);    // no sender uses m_Handle after this
    if (m_Cfg.OnState) m_Cfg.OnState(m_Cfg.Ctx, FALSE);
}

// TRUE when GLINK confirmed the close. Pending tx buffers are returned by OnTxAbort before the confirmation.
BOOLEAN EpiGlinkClient::CloseChannel()
{
    GoOffline();
    GLINK_STATUS rc = m_If.Close(m_Handle);
    if (rc != GLINK_STATUS_SUCCESS) EpiGlinkLog("close failed %d", rc);
    if (!WaitMs(&m_ClosedEvent, EPI_GLINK_CLOSE_TIMEOUT_MS))
    {
        EpiGlinkLog("close of %s not confirmed", m_Channel);
        return FALSE;
    }
    m_Handle = nullptr;
    m_ChannelOpen = FALSE;
    return TRUE;
}

// ---------------------------------------------------------------------------------------------------------------
// Public calls
// ---------------------------------------------------------------------------------------------------------------
NTSTATUS EpiGlinkClient::Start(const EPI_GLINK_CLIENT_CONFIG* Cfg)
{
    if (m_State != StateIdle) return STATUS_INVALID_DEVICE_STATE;
    if (!Cfg || !Cfg->OnReceive || !Cfg->IntentCount || !Cfg->IntentSize || Cfg->IntentSize > EPI_GLINK_MAX_PACKET ||
        !CopyName(m_Edge, Cfg->Edge) || !CopyName(m_Channel, Cfg->Channel)) return STATUS_INVALID_PARAMETER;
    m_Cfg = *Cfg;
    m_Thread = nullptr;
    m_Link = nullptr;
    m_Handle = nullptr;
    m_LinkUp = m_RemoteOpened = m_NeedClose = m_ActiveCallbacks = m_PendingTx = m_ExtraIntents = 0;
    m_ChannelOpen = FALSE;
    m_Online = FALSE;
    KeInitializeEvent(&m_WakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&m_StopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&m_OnlineEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&m_ClosedEvent, NotificationEvent, FALSE);
    ExInitializeRundownProtection(&m_TxRundown);
    ExWaitForRundownProtectionRelease(&m_TxRundown);    // offline: senders are refused

    NTSTATUS st = EpiGlinkAcquireInterface(&m_If, &m_Target);
    if (!NT_SUCCESS(st)) return st;

    HANDLE thread = nullptr;
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, nullptr, OBJ_KERNEL_HANDLE, nullptr, nullptr);
    st = PsCreateSystemThread(&thread, THREAD_ALL_ACCESS, &oa, nullptr, nullptr, ThreadEntry, this);
    if (!NT_SUCCESS(st)) { ReleaseInterface(); return st; }
    st = ObReferenceObjectByHandle(thread, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, &m_Thread, nullptr);
    NT_ASSERT(NT_SUCCESS(st));              // cannot fail for a handle this function has just created
    ZwClose(thread);
    m_State = StateRunning;

    GLINK_LINK_ID link = {};
    link.Version = EPI_GLINK_LINK_ID_VERSION;
    link.Xport = EPI_GLINK_XPORT_SMEM;
    link.RemoteSs = m_Edge;
    link.LinkNotifier = OnLinkState;
    GLINK_STATUS rc = m_If.RegisterLinkStateCb(&link, this);    // calls OnLinkState at once when the link is up
    if (rc != GLINK_STATUS_SUCCESS)
    {
        EpiGlinkLog("register link callback for %s failed %d", m_Edge, rc);
        (void)Stop();
        return STATUS_UNSUCCESSFUL;
    }
    m_Link = link.Handle;
    return STATUS_SUCCESS;
}

NTSTATUS EpiGlinkClient::Stop()
{
    if (m_State == StateIdle) return STATUS_SUCCESS;
    m_State = StateStopping;
    if (m_Link)
    {
        // Takes the lock under which GLINK runs the notifier: no OnLinkState after it returns.
        (void)m_If.DeregisterLinkStateCb(m_Link);
        m_Link = nullptr;
    }
    if (m_Thread)
    {
        KeSetEvent(&m_StopEvent, IO_NO_INCREMENT, FALSE);
        (void)KeWaitForSingleObject(m_Thread, Executive, KernelMode, FALSE, nullptr);
        ObDereferenceObject(m_Thread);
        m_Thread = nullptr;
    }
    if (m_ChannelOpen)                      // the thread gave up waiting for LOCAL_DISCONNECTED
    {
        if (!KeReadStateEvent(&m_ClosedEvent)) return STATUS_DEVICE_BUSY;
        m_ChannelOpen = FALSE;
    }
    if (!Drained(EPI_GLINK_DRAIN_TIMEOUT_MS)) return STATUS_DEVICE_BUSY;
    ReleaseInterface();
    m_State = StateIdle;
    return STATUS_SUCCESS;
}

BOOLEAN EpiGlinkClient::Drained(UINT32 TimeoutMs)
{
    for (UINT32 ms = 0;; ms++)
    {
        if (!InterlockedCompareExchange(&m_ActiveCallbacks, 0, 0) && !InterlockedCompareExchange(&m_PendingTx, 0, 0)) return TRUE;
        if (ms >= TimeoutMs) return FALSE;
        LARGE_INTEGER one = RelativeMs(1);
        KeDelayExecutionThread(KernelMode, FALSE, &one);
    }
}

void EpiGlinkClient::ReleaseInterface()
{
    if (m_If.InterfaceDereference) m_If.InterfaceDereference(m_If.Context);
    if (m_Target) EpiGlinkReleaseTarget(m_Target);
    m_Target = nullptr;
}

NTSTATUS EpiGlinkClient::WaitConnected(UINT32 TimeoutMs)
{
    if (m_State != StateRunning) return STATUS_INVALID_DEVICE_STATE;
    return WaitMs(&m_OnlineEvent, TimeoutMs) ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
}

NTSTATUS EpiGlinkClient::Send(const void* Data, UINT32 Size)
{
    if (!Data || !Size || Size > EPI_GLINK_MAX_PACKET) return STATUS_INVALID_PARAMETER;
    if (KeGetCurrentIrql() > APC_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    if (!ExAcquireRundownProtection(&m_TxRundown)) return STATUS_DEVICE_NOT_CONNECTED;

    NTSTATUS st = STATUS_INSUFFICIENT_RESOURCES;
    auto* tx = (TX_BUFFER*)ExAllocatePool2(POOL_FLAG_NON_PAGED, offsetof(TX_BUFFER, Data) + Size, EPI_GLINK_TAG);
    if (tx)
    {
        tx->Size = Size;
        RtlCopyMemory(tx->Data, Data, Size);
        InterlockedIncrement(&m_PendingTx);
        GLINK_STATUS rc = m_If.Tx(m_Handle, tx, tx->Data, Size, GLINK_TX_REQ_INTENT);
        st = STATUS_SUCCESS;
        if (rc != GLINK_STATUS_SUCCESS)     // not queued: no callback will return the buffer
        {
            ExFreePoolWithTag(tx, EPI_GLINK_TAG);
            InterlockedDecrement(&m_PendingTx);
            st = STATUS_UNSUCCESSFUL;
        }
    }
    ExReleaseRundownProtection(&m_TxRundown);
    return st;
}

BOOLEAN EpiGlinkClient::SendThunk(void* Client, const void* Data, UINT32 Size)
{
    return NT_SUCCESS(((EpiGlinkClient*)Client)->Send(Data, Size));
}

#endif // client

// ---------------------------------------------------------------------------------------------------------------
// Device access
// ---------------------------------------------------------------------------------------------------------------
#ifdef _KERNEL_MODE

static NTSTATUS OpenGlinkDevice(FILE_OBJECT** File, DEVICE_OBJECT** Device)
{
    UNICODE_STRING name = RTL_CONSTANT_STRING(EPI_GLINK_DEVICE_NAME);
    NTSTATUS st = IoGetDeviceObjectPointer(&name, FILE_READ_DATA, File, Device);
    if (NT_SUCCESS(st)) return st;

    static const GUID deviceClass = EPI_GLINK_DEVICE_CLASS_GUID;
    PWSTR links = nullptr;
    if (!NT_SUCCESS(IoGetDeviceInterfaces(&deviceClass, nullptr, 0, &links))) return st;
    if (links[0])
    {
        RtlInitUnicodeString(&name, links);
        st = IoGetDeviceObjectPointer(&name, FILE_READ_DATA, File, Device);
    }
    ExFreePool(links);
    return st;
}

// Same request as WdfIoTargetQueryForInterface(target, guid, &if, 0xC0, 1, NULL), usable without a WDF device.
NTSTATUS EpiGlinkAcquireInterface(GLINK_INTERFACE* If, void** Target)
{
    PAGED_CODE();
    static const GUID interfaceType = EPI_GLINK_INTERFACE_GUID;
    FILE_OBJECT* file = nullptr;
    DEVICE_OBJECT* device = nullptr;
    *Target = nullptr;
    RtlZeroMemory(If, sizeof(*If));
    NTSTATUS st = OpenGlinkDevice(&file, &device);
    if (!NT_SUCCESS(st)) return st;

    KEVENT done;
    IO_STATUS_BLOCK iosb = {};
    KeInitializeEvent(&done, NotificationEvent, FALSE);
    IRP* irp = IoBuildSynchronousFsdRequest(IRP_MJ_PNP, device, nullptr, 0, nullptr, &done, &iosb);
    if (!irp) { ObDereferenceObject(file); return STATUS_INSUFFICIENT_RESOURCES; }
    irp->IoStatus.Status = STATUS_NOT_SUPPORTED;    // required initial status of a PnP IRP
    IO_STACK_LOCATION* sp = IoGetNextIrpStackLocation(irp);
    sp->MinorFunction = IRP_MN_QUERY_INTERFACE;
    sp->Parameters.QueryInterface.InterfaceType = &interfaceType;
    sp->Parameters.QueryInterface.Size = sizeof(*If);
    sp->Parameters.QueryInterface.Version = EPI_GLINK_INTERFACE_VERSION;
    sp->Parameters.QueryInterface.Interface = (PINTERFACE)If;
    sp->Parameters.QueryInterface.InterfaceSpecificData = nullptr;
    st = IoCallDriver(device, irp);
    if (st == STATUS_PENDING)
    {
        KeWaitForSingleObject(&done, Executive, KernelMode, FALSE, nullptr);
        st = iosb.Status;
    }
    // The provider overwrites the header with its own Size (0xC0) and Version (0).
    if (NT_SUCCESS(st) &&
        (If->Size < sizeof(*If) || !If->RegisterLinkStateCb || !If->DeregisterLinkStateCb || !If->Open || !If->Close ||
         !If->Tx || !If->QueueRxIntent || !If->RxDone)) st = STATUS_REVISION_MISMATCH;
    if (!NT_SUCCESS(st))
    {
        EpiGlinkLog("query interface failed 0x%08X", (UINT32)st);
        ObDereferenceObject(file);
        return st;
    }
    *Target = file;                         // keeps the GLINK device object alive
    return STATUS_SUCCESS;
}

void EpiGlinkReleaseTarget(void* Target)
{
    ObDereferenceObject(Target);
}

#endif
