// SPDX-License-Identifier: MIT
//
// The microphones of the Nothing Phone (1) as an IMicHw: LPASS votes and clocks through the
// ADSP, SoundWire TX, WCD9385, Bolero TX macro and the capture stream. The order of the
// steps is the one that EpiAudioProbe.sys ("rec") has run on the phone; see
// WCD938X_MIC_SPEC.md, section 6.
//
// Between Stop() and the next Start() everything is off: votes and clocks released, LPASS
// registers and the codec reset pin (low, codec in reset) as they were found, no register
// mapped. The exception is a buffer that the ADSP did not give back (never freed).
//
// An LPASS register without votes, clocks or a running ADSP is a bus error that ends in a
// bugcheck. MayTouch() is asked before every single access, and a lost ADSP connection
// closes it for good until the next Start().
//
// Kernel primitives only, so the host tests can run it on their shim. The object must
// live in non-paged memory.
#pragma once
#include "epi_apr_hub.hxx"
#include "epi_capture_engine.hxx"
#include "epi_lpass_tx.hxx"
#include "epi_smmu.hxx"
#include "epi_tlmm_i2c.hxx"                 // KernelDelay
#include "epi_wcd938x.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kMicSlotBytes = 0x1000;
constexpr UINT32 kMicSlots = 16;
constexpr UINT32 kMicRingBytes = kMicSlotBytes * kMicSlots;     // 64 KiB, what the ADSP gets
constexpr UINT32 kMicGuardBytes = 0x1000;                       // on either side, never mapped for the ADSP
constexpr UINT32 kMicAllocBytes = kMicRingBytes + 2 * kMicGuardBytes;
constexpr LONG kMicMaxKeptBuffers = 4;
constexpr UINT32 kMicOpenMs = 400;          // after the decimators: high-pass at 4 Hz since kMicSettleMs, settled
static_assert(kPeriodFramesMax * 2 * sizeof(INT16) < kMicSlotBytes && kMicDepth < kMicSlots && kMicOpenMs > kMicSettleMs, "slots");

// Where Start() was when it failed, for the log.
enum class MicStep : UINT32 {
    None, SmmuBefore, Alloc, Glink, Connect, Version, VoteMacro, VoteDcodec, ClockMclk, ClockNpl,
    MapRegs, Bolero, LpiPins, MacroClocks, SwrIdentify, MapReset, ResetLow, SwrGate, SwrStart, ResetHigh,
    Enumerate, CodecId, CodecInit, Bias, Converters, AfeConfig, AfeStart, Decimators, SwrPorts,
    AsmOpen, AsmEncoder, SmmuAtMap, AsmMap, SmmuMapped, AdmOpen, AdmMatrix, Queue, AsmRun, FirstWrite, SmmuFirstWrite,
    Running, Unmute, HighPass,
};

struct MicDiag {
    MicStep Step;           // the last step that was begun
    INT32 Code;             // its raw result: NTSTATUS, EPI_APR_STATUS or LpassStatus
    UINT32 StartMs;         // of the last successful Start()
    UINT32 StopMs;
    SmmuState Smmu;         // the last one read
    UINT32 CodecId;         // 0x010D
    UINT32 Variant;         // 0: WCD9380, 5: WCD9385
    UINT32 SwrDevice;
    UINT32 SwrReadRetries;
    UINT32 VotesLeft;       // bit 0: block 3, bit 1: block 4: the release did not succeed
    UINT32 LastReadStatus;
    UINT32 TimeJumps;       // the ADSP time stamps do not advance by one period: samples were lost
    UINT32 StrayWrites;     // the ADSP wrote outside a period
    UINT32 UndoFailures;    // Stop() could not confirm a step of the way back
    UINT64 BufferPa;
    LONG KeptBuffers;
    NTSTATUS Release;       // of the hub
};

class MicHw final : public IMicHw, private AprUser {
public:
    MicHw()
        : lpass_(MayTouch, this), reset_(resetMmio_), tx_(lpass_, delay_),
          swr_(lpass_, delay_, kLpassSwrTxBase, kSwrFifoCpu1), codec_(swr_, delay_) {}
    MicHw(const MicHw&) = delete;
    MicHw& operator=(const MicHw&) = delete;

    // `wake` is set whenever Completed() or Poll() may have changed.
    void Init(KEVENT* wake, AprHub* hub) { wake_ = wake; hub_ = hub; }

    HwStatus Start(const MicStart& start, const volatile LONG* abort) override;
    HwStatus Poll(bool* settled) override;
    UINT32 Completed() override;
    HwStatus Read(UINT32 sequence, INT16* samples) override;
    bool Submit(UINT32 sequence) override;
    void Stop() override;

    const MicDiag& Diag() const { return diag_; }

private:
    using Swr = SwrMaster<LpassKernelMmio, KernelDelay>;

    HwStatus DoStart(const MicStart& start, const volatile LONG* abort);
    HwStatus JoinHub(const volatile LONG* abort);
    HwStatus PowerOn();
    HwStatus StartBus(const volatile LONG* abort);
    HwStatus StartCodec(const MicStart& start);
    HwStatus StartPort(const MicStart& start);
    HwStatus OpenStream(const MicStart& start, const volatile LONG* abort);
    HwStatus AwaitFirst(const volatile LONG* abort);
    bool AllocateRing();
    void CloseStream();
    void StopPort();
    void StopBus();
    void PowerOff();
    void FreeRing();
    HwStatus Health();
    bool Apr(MicStep step, EPI_APR_STATUS status);
    HwStatus Lpass(MicStep step, LpassStatus status);
    bool SmmuStill(MicStep step);
    LpassStatus ResetPin(bool running);
    bool Command(void* packet, UINT32 size) { return hub_->Command(this, packet, size, &slowDsp_); }   // teardown only

    static bool MayTouch(void* context);
    void OnAprLost() override;
    void OnReadDone(UINT32 token, const EPI_ASM_EVENT_READ_DONE_V2& event) override;

    KEVENT* wake_ = nullptr;
    AprHub* hub_ = nullptr;
    KernelDelay delay_;
    LpassKernelMmio lpass_;
    WcdResetMmio resetMmio_;
    WcdResetPin<WcdResetMmio> reset_;
    LpassTx<LpassKernelMmio, KernelDelay> tx_;
    Swr swr_;
    Wcd938x<Swr, KernelDelay> codec_;

    // What has to be undone. A command that timed out may have been executed.
    bool joined_ = false;
    bool macroVoted_ = false;
    bool dcodecVoted_ = false;
    UINT32 macroHandle_ = 0;
    UINT32 dcodecHandle_ = 0;
    bool mclkOn_ = false;
    bool nplOn_ = false;
    bool registersOpen_ = false;
    bool resetTouched_ = false;
    bool swrStarted_ = false;
    bool codecTouched_ = false;
    bool portsOn_ = false;
    bool portStarted_ = false;
    bool asmOpened_ = false;
    bool mapSent_ = false;          // the ADSP may still write into the buffer
    bool everMapped_ = false;
    UINT32 mapHandle_ = 0;
    UINT16 copp_ = EPI_ADM_INVALID_COPP_ID;
    bool slowDsp_ = false;          // a teardown command timed out: do not wait long for the rest

    UINT64 inputAt_ = 0;            // ms, start of the decimators
    bool unmuted_ = false;
    bool highPassDone_ = false;

    UINT8* memory_ = nullptr;       // guard, ring, guard
    UINT8* ring_ = nullptr;
    UINT64 dspAddress_ = 0;
    UINT32 periodBytes_ = 0;
    UINT32 frameBytes_ = 2;
    UINT32 mics_ = 0;               // kMicAmic1...
    SmmuState smmuBefore_ = {};
    UINT64 lastTime_ = 0;
    UINT32 lastFrames_ = 0;

    // Written at IRQL <= DISPATCH_LEVEL.
    volatile LONG powered_ = 0;     // votes and clocks are on; cleared at once when the ADSP is lost
    volatile LONG active_ = 0;      // READ_DONE counts
    volatile LONG done_ = 0;
    volatile LONG errors_ = 0;
    volatile LONG lastReadStatus_ = 0;
    struct { UINT32 Offset, Bytes, TimeValid; UINT64 Time; } period_[kMicSlots] = {};

    MicDiag diag_ = {};
};

} // namespace audio
} // namespace epi
