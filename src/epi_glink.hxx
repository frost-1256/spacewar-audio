// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - client for the GLINK kernel interface of qcglink7325.sys.
//
// Independent OSS implementation based on reverse engineering: the binary interface below was read from the
// disassembly of qcglink7325.sys (provider) and of qcpmicglink7325.sys / qcadcm7325.sys (clients).
// GLINK_APR_SPEC.md lists the address of each fact.
//
// The ABI part compiles everywhere. The client needs a kernel build, or a host test that defines
// EPI_GLINK_HOST_SHIM and supplies the few kernel primitives it uses.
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
#include <stddef.h>

// ---------------------------------------------------------------------------------------------------------------
// ABI
// ---------------------------------------------------------------------------------------------------------------

#define EPI_GLINK_DEVICE_NAME       L"\\Device\\GLINK"

// PnP device interface class of the GLINK device: {f9d15453-8335-434c-aa72-fcd925f135f3}
#define EPI_GLINK_DEVICE_CLASS_GUID { 0xf9d15453, 0x8335, 0x434c, { 0xaa, 0x72, 0xfc, 0xd9, 0x25, 0xf1, 0x35, 0xf3 } }
// IRP_MN_QUERY_INTERFACE type: {dc424aec-4d0f-4a41-8ea6-b33f4ccadf28}
#define EPI_GLINK_INTERFACE_GUID    { 0xdc424aec, 0x4d0f, 0x4a41, { 0x8e, 0xa6, 0xb3, 0x3f, 0x4c, 0xca, 0xdf, 0x28 } }

#define EPI_GLINK_INTERFACE_VERSION 1       // both shipping clients query with this
#define EPI_GLINK_LINK_ID_VERSION   1       // glink_register_link_state_cb rejects anything else
#define EPI_GLINK_MAX_NAME          32      // channel, xport and remote_ss strings, terminator included

#define EPI_GLINK_XPORT_SMEM        "SMEM"
#define EPI_GLINK_EDGE_LPASS        "lpass"
#define EPI_GLINK_CHANNEL_APR       "apr_audio_svc"
#define EPI_GLINK_CHANNEL_APR_VOICE "apr_voice_svc"

typedef INT32 GLINK_STATUS;                 // 0 on success, negative on failure
#define GLINK_STATUS_SUCCESS            0
#define GLINK_STATUS_INVALID_PARAM      (-1)
#define GLINK_STATUS_OUT_OF_RESOURCES   (-3)
#define GLINK_STATUS_NO_TRANSPORT       (-4)    // glink_open: link not up
#define GLINK_STATUS_NO_INTENT          (-5)    // glink_tx without GLINK_TX_REQ_INTENT and no peer intent
#define GLINK_STATUS_CHANNEL_NOT_OPEN   (-6)    // not opened on both sides
#define GLINK_STATUS_CHANNEL_CLOSED     (-7)    // glink_close: not opening/opened
#define GLINK_STATUS_INTENT_TIMEOUT     (-12)   // glink_tx: RxIntentReqTimeoutMs elapsed

// Channel state events
#define GLINK_EVENT_CONNECTED           0       // both sides opened
#define GLINK_EVENT_LOCAL_DISCONNECTED  1       // glink_close finished: last callback of the channel
#define GLINK_EVENT_REMOTE_DISCONNECTED 2       // the peer closed or the link went down; glink_close is still due

// Link state
#define GLINK_LINK_UP                   0
#define GLINK_LINK_DOWN                 1

// glink_tx / glink_txv options
#define GLINK_TX_REQ_INTENT             0x1     // no peer intent: ask for one and block until it arrives
#define GLINK_TX_TRACER_PKT             0x4

typedef struct _GLINK_CHANNEL* GLINK_HANDLE;
typedef struct _GLINK_LINK*    GLINK_LINK_HANDLE;

typedef void    (*GLINK_RX_CB)(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void* Ptr, size_t Size, size_t IntentUsed);
typedef void    (*GLINK_RX_TRACER_CB)(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void* Ptr, size_t Size);
typedef void*   (*GLINK_BUFFER_PROVIDER)(void* Iovec, size_t Offset, size_t* Size);
typedef void    (*GLINK_RXV_CB)(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void* Iovec, size_t Size, size_t IntentUsed,
                                GLINK_BUFFER_PROVIDER VProvider, GLINK_BUFFER_PROVIDER PProvider);
typedef void    (*GLINK_TX_DONE_CB)(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void* Ptr, size_t Size);
typedef void    (*GLINK_STATE_CB)(GLINK_HANDLE Handle, void* Priv, UINT32 Event);
typedef BOOLEAN (*GLINK_RX_INTENT_REQ_CB)(GLINK_HANDLE Handle, void* Priv, size_t ReqSize);
typedef void    (*GLINK_RX_INTENT_CB)(GLINK_HANDLE Handle, void* Priv, size_t Size);
typedef void    (*GLINK_RX_SIGS_CB)(GLINK_HANDLE Handle, void* Priv, UINT32 PrevSigs, UINT32 CurrSigs);
typedef void    (*GLINK_ABORT_CB)(GLINK_HANDLE Handle, void* Priv, void* PktPriv);

typedef struct _GLINK_LINK_INFO
{
    const char* Xport;
    const char* RemoteSs;
    UINT32      LinkState;
} GLINK_LINK_INFO;
typedef void (*GLINK_LINK_STATE_CB)(GLINK_LINK_INFO* Info, void* Priv);

typedef struct _GLINK_LINK_ID
{
    UINT32              Version;            // EPI_GLINK_LINK_ID_VERSION
    const char*         Xport;              // NULL matches any
    const char*         RemoteSs;           // NULL matches any
    GLINK_LINK_STATE_CB LinkNotifier;
    GLINK_LINK_HANDLE   Handle;             // out; written before the first notification
} GLINK_LINK_ID;

typedef struct _GLINK_OPEN_CONFIG
{
    const char*            Transport;           // NULL: best transport of the edge
    const char*            RemoteSs;            // required
    const char*            Name;                // required
    UINT32                 Options;             // bit0: stay on the initial transport; bit1: Allocate/Deallocate are valid
    UINT32                 Reserved1C;
    void*                  Priv;
    GLINK_RX_CB            NotifyRx;
    GLINK_RX_TRACER_CB     NotifyRxTracer;
    GLINK_RXV_CB           NotifyRxv;           // non-NULL replaces NotifyRx
    GLINK_TX_DONE_CB       NotifyTxDone;
    GLINK_STATE_CB         NotifyState;         // required
    GLINK_RX_INTENT_REQ_CB NotifyRxIntentReq;
    GLINK_RX_INTENT_CB     NotifyRxIntent;
    GLINK_RX_SIGS_CB       NotifyRxSigs;
    GLINK_ABORT_CB         NotifyRxAbort;
    GLINK_ABORT_CB         NotifyTxAbort;
    UINT32                 RxIntentReqTimeoutMs; // how long glink_tx blocks for a peer intent; 0: for ever
    UINT32                 Reserved7C;
    void*                  Allocate;            // Options bit1 only
    void*                  Deallocate;          // Options bit1 only
} GLINK_OPEN_CONFIG;

// GLINK_INTERFACE. The provider leaves Context, InterfaceReference and InterfaceDereference NULL.
typedef struct _GLINK_INTERFACE
{
    UINT16 Size;                                                                                            // 0x00
    UINT16 Version;                                                                                         // 0x02
    UINT32 Reserved04;
    void*  Context;                                                                                         // 0x08
    void (*InterfaceReference)(void* Context);                                                              // 0x10
    void (*InterfaceDereference)(void* Context);                                                            // 0x18
    GLINK_STATUS (*RegisterLinkStateCb)(GLINK_LINK_ID* LinkId, void* Priv);                                 // 0x20
    GLINK_STATUS (*DeregisterLinkStateCb)(GLINK_LINK_HANDLE Handle);                                        // 0x28
    GLINK_STATUS (*Open)(GLINK_OPEN_CONFIG* Cfg, GLINK_HANDLE* Handle);                                     // 0x30
    GLINK_STATUS (*Close)(GLINK_HANDLE Handle);                                                             // 0x38
    GLINK_STATUS (*Tx)(GLINK_HANDLE Handle, const void* PktPriv, const void* Data, size_t Size, UINT32 Options); // 0x40
    GLINK_STATUS (*Txv)(GLINK_HANDLE Handle, const void* PktPriv, void* Iovec, size_t Size,
                        GLINK_BUFFER_PROVIDER VProvider, GLINK_BUFFER_PROVIDER PProvider, UINT32 Options);  // 0x48
    GLINK_STATUS (*QueueRxIntent)(GLINK_HANDLE Handle, const void* PktPriv, size_t Size);                   // 0x50
    GLINK_STATUS (*RxDone)(GLINK_HANDLE Handle, const void* Ptr, BOOLEAN Reuse);                            // 0x58
    GLINK_STATUS (*SigsSet)(GLINK_HANDLE Handle, UINT32 Sigs);                                              // 0x60
    GLINK_STATUS (*SigsLocalGet)(GLINK_HANDLE Handle, UINT32* Sigs);                                        // 0x68
    GLINK_STATUS (*SigsRemoteGet)(GLINK_HANDLE Handle, UINT32* Sigs);                                       // 0x70
    GLINK_STATUS (*QosLatency)(GLINK_HANDLE Handle, UINT32 LatencyUs, size_t PktSize);                      // 0x78
    GLINK_STATUS (*QosCancel)(GLINK_HANDLE Handle);                                                         // 0x80
    GLINK_STATUS (*QosStart)(GLINK_HANDLE Handle);                                                          // 0x88
    UINT32       (*QosGetRampTime)(GLINK_HANDLE Handle, size_t PktSize);                                    // 0x90
    UINT32       (*TracerPktInit)(void* Data, size_t Size, const void* Params);                             // 0x98
    UINT32       (*TracerPktSetEventCfg)(void* Data, UINT16 GlinkCfg, UINT32 ClientCfg);                    // 0xA0
    UINT32       (*TracerPktLogEvent)(void* Data, UINT16 EventId);                                          // 0xA8
    UINT32       (*TracerPktGetSize)(void* Data);                                                           // 0xB0
    UINT32       (*TracerPktCopy)(void* Dst, UINT32 DstSize, const void* Src, UINT32 SrcSize);              // 0xB8
} GLINK_INTERFACE;

static_assert(sizeof(void*) == 8, "64-bit only");
static_assert(sizeof(GLINK_INTERFACE) == 0xC0, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, Context) == 0x08, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, InterfaceReference) == 0x10, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, InterfaceDereference) == 0x18, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, RegisterLinkStateCb) == 0x20, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, DeregisterLinkStateCb) == 0x28, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, Open) == 0x30, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, Close) == 0x38, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, Tx) == 0x40, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, Txv) == 0x48, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, QueueRxIntent) == 0x50, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, RxDone) == 0x58, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, SigsSet) == 0x60, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, SigsLocalGet) == 0x68, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, SigsRemoteGet) == 0x70, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, QosLatency) == 0x78, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, QosGetRampTime) == 0x90, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, TracerPktInit) == 0x98, "GLINK_INTERFACE");
static_assert(offsetof(GLINK_INTERFACE, TracerPktCopy) == 0xB8, "GLINK_INTERFACE");

static_assert(sizeof(GLINK_OPEN_CONFIG) == 0x90, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, RemoteSs) == 0x08, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, Name) == 0x10, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, Options) == 0x18, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, Priv) == 0x20, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRx) == 0x28, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRxTracer) == 0x30, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRxv) == 0x38, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyTxDone) == 0x40, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyState) == 0x48, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRxIntentReq) == 0x50, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRxIntent) == 0x58, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRxSigs) == 0x60, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyRxAbort) == 0x68, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, NotifyTxAbort) == 0x70, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, RxIntentReqTimeoutMs) == 0x78, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, Allocate) == 0x80, "GLINK_OPEN_CONFIG");
static_assert(offsetof(GLINK_OPEN_CONFIG, Deallocate) == 0x88, "GLINK_OPEN_CONFIG");

static_assert(sizeof(GLINK_LINK_ID) == 0x28, "GLINK_LINK_ID");
static_assert(offsetof(GLINK_LINK_ID, Xport) == 0x08, "GLINK_LINK_ID");
static_assert(offsetof(GLINK_LINK_ID, RemoteSs) == 0x10, "GLINK_LINK_ID");
static_assert(offsetof(GLINK_LINK_ID, LinkNotifier) == 0x18, "GLINK_LINK_ID");
static_assert(offsetof(GLINK_LINK_ID, Handle) == 0x20, "GLINK_LINK_ID");
static_assert(sizeof(GLINK_LINK_INFO) == 0x18, "GLINK_LINK_INFO");
static_assert(offsetof(GLINK_LINK_INFO, LinkState) == 0x10, "GLINK_LINK_INFO");

// ---------------------------------------------------------------------------------------------------------------
// Client
// ---------------------------------------------------------------------------------------------------------------
#if defined(_KERNEL_MODE) || defined(EPI_GLINK_HOST_SHIM)

typedef struct _EPI_GLINK_CLIENT_CONFIG
{
    const char* Edge;                       // EPI_GLINK_EDGE_LPASS
    const char* Channel;                    // EPI_GLINK_CHANNEL_APR
    UINT32      IntentCount;                // rx intents queued on every connection, e.g. 16
    UINT32      IntentSize;                 // e.g. 4096
    void*       Ctx;
    // IRQL <= DISPATCH_LEVEL. Data is only valid during the call. Must not block or call Send.
    void (*OnReceive)(void* Ctx, const void* Data, size_t Size);
    // PASSIVE_LEVEL, client thread. Must not call Start or Stop, or wait for a DSP answer.
    void (*OnState)(void* Ctx, BOOLEAN Connected);
    // May be null. IRQL <= DISPATCH_LEVEL, maybe with a GLINK spin lock held: the link is down or the peer has closed the
    // channel. Comes before OnState(FALSE), which has to wait for the client thread and for senders. May come more than once.
    void (*OnLost)(void* Ctx);
} EPI_GLINK_CLIENT_CONFIG;

// One GLINK channel, kept open across ADSP restarts by a system thread that makes every open and close call.
// The object must live in non-paged memory and be zero-initialized before the first Start.
class EpiGlinkClient
{
public:
    // PASSIVE_LEVEL. Fails when the GLINK device is not there yet: retry on arrival of EPI_GLINK_DEVICE_CLASS_GUID.
    // Success does not mean connected; use OnState or WaitConnected.
    NTSTATUS Start(const EPI_GLINK_CLIENT_CONFIG* Cfg);

    // PASSIVE_LEVEL. STATUS_SUCCESS: no callback can run any more. STATUS_DEVICE_BUSY: GLINK did not confirm the close
    // and still holds pointers into this object, so do not free it or unload the driver; call Stop again later.
    NTSTATUS Stop();

    NTSTATUS WaitConnected(UINT32 TimeoutMs);

    // Copies Data and queues it. IRQL <= APC_LEVEL (glink_tx takes a mutex). May block for up to one second when the
    // peer has no rx intent queued.
    NTSTATUS Send(const void* Data, UINT32 Size);
    static BOOLEAN SendThunk(void* Client, const void* Data, UINT32 Size);  // an EPI_APR_SEND

private:
    struct CbGuard;
    struct TX_BUFFER;

    static void    OnLinkState(GLINK_LINK_INFO* Info, void* Priv);
    static void    OnRx(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void* Ptr, size_t Size, size_t IntentUsed);
    static void    OnTxDone(GLINK_HANDLE Handle, void* Priv, void* PktPriv, void* Ptr, size_t Size);
    static void    OnTxAbort(GLINK_HANDLE Handle, void* Priv, void* PktPriv);
    static void    OnChannelState(GLINK_HANDLE Handle, void* Priv, UINT32 Event);
    static BOOLEAN OnRxIntentReq(GLINK_HANDLE Handle, void* Priv, size_t ReqSize);
    static void    OnRxIntent(GLINK_HANDLE Handle, void* Priv, size_t Size);
    static void    OnRxSigs(GLINK_HANDLE Handle, void* Priv, UINT32 PrevSigs, UINT32 CurrSigs);
    static void    OnRxAbort(GLINK_HANDLE Handle, void* Priv, void* PktPriv);
    static void    ThreadEntry(void* Ctx);

    void     ThreadMain();
    BOOLEAN  OpenChannel();
    void     GoOnline();
    void     GoOffline();
    BOOLEAN  CloseChannel();
    BOOLEAN  Drained(UINT32 TimeoutMs);
    void     ReleaseInterface();

    enum STATE { StateIdle = 0, StateRunning, StateStopping };

    EPI_GLINK_CLIENT_CONFIG m_Cfg;
    char                    m_Edge[EPI_GLINK_MAX_NAME];
    char                    m_Channel[EPI_GLINK_MAX_NAME];
    GLINK_INTERFACE         m_If;
    void*                   m_Target;           // referenced file object of the GLINK device
    STATE                   m_State;            // Start/Stop only
    void*                   m_Thread;
    GLINK_LINK_HANDLE       m_Link;
    GLINK_HANDLE            m_Handle;           // written by the client thread; senders read it under m_TxRundown

    volatile LONG           m_LinkUp;
    volatile LONG           m_RemoteOpened;     // CONNECTED seen for the current channel
    volatile LONG           m_NeedClose;        // REMOTE_DISCONNECTED seen for the current channel
    volatile LONG           m_ActiveCallbacks;
    volatile LONG           m_PendingTx;
    volatile LONG           m_ExtraIntents;     // intents queued on request of the peer
    BOOLEAN                 m_ChannelOpen;      // client thread only: glink_open succeeded, close not confirmed
    BOOLEAN                 m_Online;           // client thread only

    EX_RUNDOWN_REF          m_TxRundown;        // held by senders, run down while offline
    KEVENT                  m_WakeEvent;        // auto reset
    KEVENT                  m_StopEvent;
    KEVENT                  m_OnlineEvent;
    KEVENT                  m_ClosedEvent;      // LOCAL_DISCONNECTED
};

// Opens the GLINK device and queries GLINK_INTERFACE. PASSIVE_LEVEL. (A host test supplies its own version.)
NTSTATUS EpiGlinkAcquireInterface(GLINK_INTERFACE* If, void** Target);
void     EpiGlinkReleaseTarget(void* Target);

#endif
