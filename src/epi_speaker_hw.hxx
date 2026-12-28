// SPDX-License-Identifier: MIT
//
// The speaker path of the Nothing Phone (1) as an ISpeakerHw: APR to the ADSP (AprHub),
// PRIMARY_MI2S_RX, two TFA9873 and the shared sample buffer. The order of the steps is
// the one that EpiAudioProbe.sys ("tone") has run on the phone.
//
// Between Stop() and the next Start() it does not use the hub, no register is mapped and
// all locally claimed pins are back in the state they were found in. The exception is a sample buffer
// that the ADSP did not give back (never freed).
//
// Kernel primitives only, so the host tests can run it on their shim. The object must
// live in non-paged memory.
#pragma once
#include "epi_apr_hub.hxx"
#include "epi_audio_engine.hxx"
#include "epi_smmu.hxx"
#include "epi_tfa9873.hxx"
#include "epi_tlmm_audio.hxx"
#include "epi_i2c_tfa.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kHwSlotBytes = 0x1000;
constexpr UINT32 kHwSlots = 16;
constexpr UINT32 kHwRingBytes = kHwSlotBytes * kHwSlots;        // 64 KiB
constexpr LONG kHwMaxKeptBuffers = 4;
static_assert(kPeriodFramesMax * kOutFrameBytes <= kHwSlotBytes && kDepthMax < kHwSlots, "slots");

// Where Start() was when it failed, for the log.
enum class HwStep : UINT32 {
    None, SmmuBefore, Alloc, Glink, Connect, Version, Pins, AfeConfig, AfeStart, I2c, AmpProbe, AmpConfigure,
    AmpClocks, AmpEnable, AsmOpen, SmmuAtMap, AsmMap, SmmuMapped, AsmFormat, AdmOpen, AdmMatrix, AsmRun, Prime,
    FirstRead, SmmuFirstRead, Running,
};

struct HwDiag {
    HwStep Step;            // the last step that was begun
    INT32 Code;             // its raw result: NTSTATUS, EPI_APR_STATUS, TfaStatus or I2cStatus
    UINT32 StartMs;         // of the last successful Start()
    UINT32 StopMs;
    SmmuState Smmu;         // the last one read
    UINT32 AmpStatus0[2];   // register 0x10 right before the last power-down
    UINT32 AmpStatus1[2];   // register 0x11
    UINT32 SafetyResets;    // an amplifier did not power down by command
    UINT32 LastWriteStatus;
    UINT64 BufferPa;
    LONG KeptBuffers;
    NTSTATUS Release;       // of the hub: STATUS_DEVICE_BUSY when GLINK did not confirm a close
};

class SpeakerHw final : public ISpeakerHw, private AprUser {
public:
    SpeakerHw() : pins_(mmio_), i2c_(mmio_, delay_), legacy_(i2c_, pins_, delay_), bus_(legacy_, i2c_) {}
    SpeakerHw(const SpeakerHw&) = delete;
    SpeakerHw& operator=(const SpeakerHw&) = delete;

    // `wake` is set whenever Completed() or Health() may have changed.
    void Init(KEVENT* wake, AprHub* hub);

    HwStatus Start(const HwStart& start, const volatile LONG* abort) override;
    INT32* Slot(UINT32 sequence) override;
    bool Submit(UINT32 sequence) override;
    UINT32 Completed() override;
    HwStatus Health() override;
    void Stop() override;

    const HwDiag& Diag() const { return diag_; }

private:
    using Mmio = TlmmProbeMmio;

    HwStatus DoStart(const HwStart& start, const volatile LONG* abort);
    HwStatus JoinHub(const volatile LONG* abort);
    HwStatus StartPort();
    HwStatus StartAmps(bool receiver, const volatile LONG* abort);
    HwStatus OpenStream(const volatile LONG* abort);
    HwStatus Prime(UINT32 depth, const volatile LONG* abort);
    bool AllocateRing();
    void StopAmps();
    void CloseStream();
    void StopPort();
    void FreeRing();
    bool Apr(HwStep step, EPI_APR_STATUS status);
    bool Command(void* packet, UINT32 size) { return hub_->Command(this, packet, size, &slowDsp_); }   // teardown only
    bool SmmuStill(HwStep step);
    void ResetAmps();

    void OnAprLost() override;
    void OnWriteDone(UINT32 token, UINT64 address, UINT32 status) override;

    KEVENT* wake_ = nullptr;
    AprHub* hub_ = nullptr;
    KernelDelay delay_;
    Mmio mmio_;
    TlmmAudioPins<Mmio> pins_;
    TlmmI2cBus<Mmio, KernelDelay> i2c_;
    TlmmTfaBus<Mmio, KernelDelay> legacy_;
    EpiI2cTfaBus<TfaTarget, decltype(legacy_), decltype(i2c_)> bus_;
    TfaPair amps_;

    // What has to be undone. A command that timed out may have been executed.
    bool joined_ = false;
    bool pinsMapped_ = false;
    bool afeConfigured_ = false;
    bool portStarted_ = false;
    bool busBegun_ = false;
    bool ampTouched_[2] = {};
    bool asmOpened_ = false;
    bool mapSent_ = false;          // the ADSP may still use the buffer
    bool everMapped_ = false;    // the buffer was mapped at some time
    UINT32 mapHandle_ = 0;
    UINT16 copp_ = EPI_ADM_INVALID_COPP_ID;
    bool slowDsp_ = false;          // a teardown command timed out: do not wait long for the rest

    UINT8* ring_ = nullptr;
    UINT64 dspAddress_ = 0;
    UINT32 periodBytes_ = 0;
    SmmuState smmuBefore_ = {};

    // Written at IRQL <= DISPATCH_LEVEL.
    volatile LONG done_ = 0;
    volatile LONG errors_ = 0;
    volatile LONG lastWriteStatus_ = 0;

    HwDiag diag_ = {};
};

} // namespace audio
} // namespace epi
