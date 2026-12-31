// SPDX-License-Identifier: MIT
#ifdef _KERNEL_MODE
#include <ntddk.h>
#endif
#include "epi_apr_hub.hxx"

namespace epi {
namespace audio {
namespace {

constexpr UINT32 kHubConnectMs = 3000;
constexpr UINT32 kHubSliceMs = 20;
constexpr UINT32 kHubTeardownMs = 1000;
constexpr UINT32 kHubTeardownSlowMs = 200;
constexpr UINT32 kHubIntents = 16;
constexpr UINT32 kHubIntentBytes = 4096;

LONG HubLoad(const volatile LONG* value) { return value ? InterlockedCompareExchange(const_cast<volatile LONG*>(value), 0, 0) : 0; }

LARGE_INTEGER HubMs(UINT32 ms)
{
    LARGE_INTEGER due;
    due.QuadPart = -static_cast<LONGLONG>(ms) * 10000;
    return due;
}

class HubLock {
public:
    explicit HubLock(KSPIN_LOCK* lock) : lock_(lock) { KeAcquireSpinLock(lock_, &irql_); }
    ~HubLock() { KeReleaseSpinLock(lock_, irql_); }
    HubLock(const HubLock&) = delete;
    HubLock& operator=(const HubLock&) = delete;

private:
    KSPIN_LOCK* lock_;
    KIRQL irql_;
};

} // namespace

void AprHub::Init()
{
    KeInitializeSpinLock(&lock_);
    KeInitializeEvent(&gate_, SynchronizationEvent, TRUE);
}

// ---------------------------------------------------------------------------------------
// GLINK and APR callbacks
// ---------------------------------------------------------------------------------------
void AprHub::OnReceive(void* context, const void* data, size_t size) { static_cast<AprHub*>(context)->apr_.OnReceive(data, size); }

// Client thread, PASSIVE_LEVEL.
void AprHub::OnState(void* context, BOOLEAN connected)
{
    auto* self = static_cast<AprHub*>(context);
    if (!connected) {
        self->Lose();
        return;
    }
    self->apr_.SetOnline(TRUE);
    HubLock guard(&self->lock_);
    InterlockedExchange(&self->online_, 1);
}

void AprHub::OnLost(void* context) { static_cast<AprHub*>(context)->Lose(); }

// Counts each connection once, however many signs of its end there are.
void AprHub::Lose()
{
    {
        HubLock guard(&lock_);
        if (HubLoad(&online_)) {
            InterlockedExchange(&online_, 0);
            InterlockedIncrement(&generation_);         // makes every Lost() true
            stats_.Losses++;
            for (AprUser* user : users_)
                if (user && user->aprGeneration_) user->OnAprLost();
        }
    }
    apr_.SetOnline(FALSE);                              // ends every waiting command
}

void AprHub::OnWriteDone(void* context, UINT8 session, UINT32 token, UINT64 address, UINT32 status)
{
    auto* self = static_cast<AprHub*>(context);
    HubLock guard(&self->lock_);
    AprUser* user = session >= 1 && session <= kSessions ? self->users_[session - 1] : nullptr;
    if (user && !self->Lost(user)) user->OnWriteDone(token, address, status);
    else self->stats_.Strays++;
}

void AprHub::OnReadDone(void* context, UINT8 session, UINT32 token, const EPI_ASM_EVENT_READ_DONE_V2* event)
{
    auto* self = static_cast<AprHub*>(context);
    HubLock guard(&self->lock_);
    AprUser* user = session >= 1 && session <= kSessions ? self->users_[session - 1] : nullptr;
    if (user && !self->Lost(user)) user->OnReadDone(token, *event);
    else self->stats_.Strays++;
}

bool AprHub::Lost(const AprUser* user) const { return HubLoad(&user->aprGeneration_) != HubLoad(&generation_); }

// ---------------------------------------------------------------------------------------
// Opening and closing. Gate held.
// ---------------------------------------------------------------------------------------
bool AprHub::EnterGate(const volatile LONG* abort)
{
    for (;;) {
        LARGE_INTEGER due = HubMs(kHubSliceMs);
        if (KeWaitForSingleObject(&gate_, Executive, KernelMode, FALSE, abort ? &due : nullptr) == STATUS_SUCCESS) return true;
        if (abort && HubLoad(abort)) return false;
    }
}

void AprHub::LeaveGate() { KeSetEvent(&gate_, IO_NO_INCREMENT, FALSE); }

NTSTATUS AprHub::Open()
{
    const NTSTATUS closed = Close();                    // left over from an earlier stream
    if (!NT_SUCCESS(closed)) return closed;
    if (!apr_.Init(EpiGlinkClient::SendThunk, &client_)) return STATUS_INSUFFICIENT_RESOURCES;
    aprReady_ = true;
    apr_.SetSerialized(TRUE);
    apr_.SetWriteDone(OnWriteDone, this);
    apr_.SetReadDone(OnReadDone, this);

    EPI_GLINK_CLIENT_CONFIG config = {};
    config.Edge = kActiveAudioSocProfile.glinkEdge;
    config.Channel = kActiveAudioSocProfile.glinkAprChannel;
    config.IntentCount = kHubIntents;
    config.IntentSize = kHubIntentBytes;
    config.Ctx = this;
    config.OnReceive = OnReceive;
    config.OnState = OnState;
    config.OnLost = OnLost;
    started_ = true;
    stats_.Opens++;
    return client_.Start(&config);
}

NTSTATUS AprHub::Close()
{
    if (started_) {
        const NTSTATUS status = client_.Stop();
        if (!NT_SUCCESS(status)) return status;
        started_ = false;
    }
    Lose();                                             // normally OnState() did this already
    if (aprReady_) apr_.Uninit();
    aprReady_ = false;
    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------------------
// Users
// ---------------------------------------------------------------------------------------
bool AprHub::Join(AprUser* user)
{
    HubLock guard(&lock_);
    if (!HubLoad(&online_)) return false;
    InterlockedExchange(&user->aprGeneration_, HubLoad(&generation_));
    return true;
}

NTSTATUS AprHub::Acquire(AprUser* user, UINT8 session, const volatile LONG* abort, AprAcquire* result)
{
    *result = {AprStep::Glink, STATUS_SUCCESS};
    if (session < 1 || session > kSessions) return result->Code = STATUS_INVALID_PARAMETER;
    if (!EnterGate(abort)) return result->Code = STATUS_CANCELLED;
    if (users_[session - 1]) result->Code = STATUS_DEVICE_BUSY;
    else {
        if (!references_) result->Code = Open();
        if (NT_SUCCESS(result->Code)) {
            references_++;
            HubLock guard(&lock_);
            users_[session - 1] = user;
        } else {
            (void)Close();
        }
    }
    LeaveGate();
    if (!NT_SUCCESS(result->Code)) return result->Code;

    // The reference keeps the client running. Without the gate, so that others can leave.
    result->Step = AprStep::Connect;
    for (UINT32 waited = 0;; waited += kHubSliceMs) {
        if (abort && HubLoad(abort)) return result->Code = STATUS_CANCELLED;
        const NTSTATUS status = client_.WaitConnected(kHubSliceMs);
        if (NT_SUCCESS(status) && Join(user)) break;
        if (waited >= kHubConnectMs) return result->Code = NT_SUCCESS(status) ? STATUS_IO_TIMEOUT : status;
        if (NT_SUCCESS(status)) {                       // lost, but the client has not closed the channel yet
            LARGE_INTEGER due = HubMs(kHubSliceMs);
            (void)KeDelayExecutionThread(KernelMode, FALSE, &due);
        }
    }
    result->Code = STATUS_SUCCESS;

    // The address format and the packets were read from this firmware only.
    result->Step = AprStep::Version;
    EPI_Q6CORE_VERSION version = {};
    result->Code = EpiCoreQueryVersion(&apr_, &version);
    if (result->Code != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
    return EpiCoreServiceVersion(&version, EPI_APR_SVC_ASM) == kActiveAudioSocProfile.cvdExpectedAsmVersion &&
           EpiCoreServiceVersion(&version, EPI_APR_SVC_ADM) == kActiveAudioSocProfile.cvdExpectedAdmVersion
        ? STATUS_SUCCESS : STATUS_REVISION_MISMATCH;
}

NTSTATUS AprHub::Release(AprUser* user)
{
    (void)EnterGate(nullptr);
    bool found = false;
    {
        HubLock guard(&lock_);
        for (AprUser*& slot : users_) {
            if (slot != user) continue;
            slot = nullptr;
            found = true;
        }
        InterlockedExchange(&user->aprGeneration_, 0);
    }
    NTSTATUS status = STATUS_SUCCESS;
    if (found && --references_ == 0) status = Close();
    LeaveGate();
    return status;
}

NTSTATUS AprHub::Shutdown()
{
    (void)EnterGate(nullptr);
    const NTSTATUS status = references_ ? STATUS_DEVICE_BUSY : Close();
    LeaveGate();
    return status;
}

bool AprHub::Command(const AprUser* user, void* packet, UINT32 size, bool* slow)
{
    if (!size || Lost(user)) return false;
    const EPI_APR_STATUS status = apr_.Transact(packet, size, 0, nullptr, 0, nullptr, *slow ? kHubTeardownSlowMs : kHubTeardownMs);
    if (status == EPI_APR_TIMEOUT) *slow = true;
    return status == EPI_APR_OK;
}

} // namespace audio
} // namespace epi
