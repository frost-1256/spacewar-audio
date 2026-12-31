// SPDX-License-Identifier: MIT
//
// One GLINK channel "apr_audio_svc" and one APR engine for several streams. GLINK does
// not open the same channel twice, so the speaker and the microphones share this object.
//
// The first Acquire() opens the channel, the last Release() closes it. Commands of
// different threads run one after the other; buffer events go to the stream whose ASM
// session they carry. When the connection is lost, every stream of that connection is
// told at once and stays lost: a restarted ADSP knows nothing of it. A stream that is
// acquired later uses the new connection, also while an old one is still cleaning up.
//
// The object must live in non-paged memory.
#pragma once
#include "epi_glink.hxx"
#include "epi_q6apr.hxx"

namespace epi {
namespace audio {

// What a stream implements. The calls come at IRQL <= DISPATCH_LEVEL with a spin lock of
// the hub held: set flags and events, nothing else.
class AprUser {
public:
    virtual void OnAprLost() = 0;
    virtual void OnWriteDone(UINT32 /*token*/, UINT64 /*address*/, UINT32 /*status*/) {}
    virtual void OnReadDone(UINT32 /*token*/, const EPI_ASM_EVENT_READ_DONE_V2& /*event*/) {}

protected:
    AprUser() = default;
    ~AprUser() = default;

private:
    friend class AprHub;
    volatile LONG aprGeneration_ = 0;       // the connection it uses; 0: none
};

enum class AprStep : UINT32 { Glink, Connect, Version };
struct AprAcquire {
    AprStep Step;           // the last one that was begun
    INT32 Code;             // NTSTATUS, or EPI_APR_STATUS for Version
};

struct AprHubStats {
    UINT32 Opens;
    UINT32 Losses;
    UINT32 Strays;          // buffer events for a session that nobody uses, or of the wrong kind
};

class AprHub {
public:
    // Session 1 = Speakers (0x1000), Session 2 = Mic (0xB037/0xB039), Session 3 = Headphones (0xB030),
    // Session 4 = Voice AFE (PRIMARY_MI2S_RX 0x1000 + TX_CDC_DMA_TX_3 0xB037, no ASM stream).
    static constexpr UINT32 kSessions = 4;

    void Init();

    // PASSIVE_LEVEL. `session` is the ASM session of the stream, 1..kSessions. Gives up soon
    // after *abort becomes nonzero (STATUS_CANCELLED). STATUS_REVISION_MISMATCH: another ADSP
    // firmware. After a failure the caller still has to call Release().
    NTSTATUS Acquire(AprUser* user, UINT8 session, const volatile LONG* abort, AprAcquire* result);
    // PASSIVE_LEVEL. No call into `user` runs or follows after this returns. The result is
    // the one of Shutdown() when this was the last user.
    NTSTATUS Release(AprUser* user);
    // STATUS_SUCCESS: GLINK holds no pointer into this object or the driver image any more.
    // STATUS_DEVICE_BUSY: it still does, or there are users; call again later.
    NTSTATUS Shutdown();

    EpiQ6Apr& Apr() { return apr_; }
    // The connection of this user is gone, or it has none. IRQL <= DISPATCH_LEVEL.
    bool Lost(const AprUser* user) const;
    const AprHubStats& Stats() const { return stats_; }

    // One command of a teardown: short timeouts, and shorter ones once the ADSP has not
    // answered. Not sent at all for a lost user, because its numbers may belong to somebody
    // else after an ADSP restart.
    bool Command(const AprUser* user, void* packet, UINT32 size, bool* slow);

private:
    NTSTATUS Open();
    NTSTATUS Close();
    bool EnterGate(const volatile LONG* abort);
    void LeaveGate();
    bool Join(AprUser* user);
    void Lose();

    static void OnReceive(void* context, const void* data, size_t size);
    static void OnState(void* context, BOOLEAN connected);
    static void OnLost(void* context);
    static void OnWriteDone(void* context, UINT8 session, UINT32 token, UINT64 address, UINT32 status);
    static void OnReadDone(void* context, UINT8 session, UINT32 token, const EPI_ASM_EVENT_READ_DONE_V2* event);

    EpiGlinkClient client_{};
    EpiQ6Apr apr_{};
    KEVENT gate_ = {};                      // auto reset: guards the next three
    UINT32 references_ = 0;
    bool started_ = false;                  // GLINK may hold pointers
    bool aprReady_ = false;

    KSPIN_LOCK lock_ = {};                  // guards the rest
    AprUser* users_[kSessions] = {};        // index: session - 1
    volatile LONG generation_ = 1;          // of the connection
    volatile LONG online_ = 0;
    AprHubStats stats_ = {};
};

} // namespace audio
} // namespace epi
