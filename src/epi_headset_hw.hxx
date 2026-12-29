// SPDX-License-Identifier: MIT
//
// USB-C analog headset hardware backends for EpiAudio.sys:
//   - HeadphonesHw (ISpeakerHw): APR Session 3, AFE RX_CDC_DMA_RX_0 (0xB030),
//     Bolero RX Macro (0x03200000), SWR RX Master (0x03210000, wcd938x-rx-slave 0x0D_01170224,
//     ignoring pm8350b-swr-haptics port 6), WCD9385 HPHL/HPHR (over SWR TX), FSA4480 (I2C 0x42).
//   - HeadsetMicHw (IMicHw): APR Session 2, AMIC2 -> ADC2 (INP2), BIAS2 2.70 V (0x3023 = 0x22),
//     TX_CDC_DMA_TX_3 (0xB037, DEC1) or TX_CDC_DMA_TX_4 (0xB039, DEC0).
//
// SAFETY GATE: Both backends check `enabled_` (driven by registry `HeadsetEnable`, default 0).
// When `HeadsetEnable == 0`, Start() returns HwStatus::WrongHardware immediately without touching
// LPASS RX, SWR RX, FSA4480, or APR — keeping Speakers and Internal Mics 100% identical to v1.1.0.2.
//
// PREREQUISITE FOR LIVE AUDIO: PM7325 L17 (cdc-vdd-buck, 1.8 V, SID 1 page 0xD100) must be ON.
#pragma once
#include "epi_apr_hub.hxx"
#include "epi_audio_engine.hxx"
#include "epi_capture_engine.hxx"
#include "epi_fsa4480.hxx"
#include "epi_i2c_tfa.hxx"              // TfaTarget
#include "epi_lpass_rx.hxx"
#include "epi_lpass_tx.hxx"
#include "epi_smmu.hxx"
#include "epi_tlmm_i2c.hxx"             // KernelDelay
#include "epi_wcd938x.hxx"

namespace epi {
namespace audio {

constexpr UINT8  kHeadphonesSession = 3;            // 1 = Speaker, 2 = Mic, 3 = Headphones
constexpr UINT32 kHphSlotBytes = 0x1000;
constexpr UINT32 kHphSlots = 16;
constexpr UINT32 kHphRingBytes = kHphSlotBytes * kHphSlots;    // 64 KiB
constexpr LONG   kHphMaxKeptBuffers = 4;

enum class HeadsetStep : UINT32 {
    None, Disabled, SmmuBefore, Alloc, Glink, Connect, Version,
    VoteMacro, VoteDcodec, ClockTxMclk, ClockTxNpl, ClockRxMclk, ClockRxNpl,
    FsaProbe, FsaAudio, MapRegs, Bolero, TxPins, TxClocks, RxPins, RxClocks,
    MapReset, ResetLow, TxGate, TxSwrStart, RxGate, RxSwrStart, ResetHigh,
    TxEnumerate, RxEnumerate, CodecId, CodecInit, HphEnable,
    AfeConfig, AfeStart, RxInterp, RxSwrPorts,
    AsmOpen, SmmuAtMap, AsmMap, SmmuMapped, AsmFormat, AdmOpen, AdmMatrix, AsmRun, Prime,
    FirstRead, SmmuFirstRead, RxUnmute, Running,
};

struct HeadsetDiag {
    HeadsetStep Step;
    INT32 Code;
    UINT32 StartMs;
    UINT32 StopMs;
    SmmuState Smmu;
    UINT32 FsaDeviceId;
    UINT32 FsaModeApplied;
    UINT32 CodecId;
    UINT32 Variant;
    UINT32 TxSwrDevice;
    UINT32 RxSwrDevice;
    UINT32 VotesLeft;
    UINT32 LastWriteStatus;
    UINT64 BufferPa;
    LONG KeptBuffers;
    NTSTATUS Release;
};

class HeadphonesHw final : public ISpeakerHw, private AprUser {
public:
    HeadphonesHw()
        : lpass_(MayTouch, this), reset_(resetMmio_), tx_(lpass_, delay_), rx_(lpass_, delay_),
          txSwr_(lpass_, delay_, kLpassSwrTxBase, kSwrFifoCpu1),
          rxSwr_(lpass_, delay_, kLpassSwrRxBase, kSwrFifoCpu1),
          codec_(txSwr_, delay_), rxSlave_(rxSwr_), fsa_(fsaBus_, delay_) {}
    HeadphonesHw(const HeadphonesHw&) = delete;
    HeadphonesHw& operator=(const HeadphonesHw&) = delete;

    void Init(KEVENT* wake, AprHub* hub) { wake_ = wake; hub_ = hub; }
    void SetEnabled(bool enabled) { InterlockedExchange(&enabled_, enabled ? 1 : 0); }
    bool Enabled() const { return InterlockedCompareExchange(const_cast<volatile LONG*>(&enabled_), 0, 0) != 0; }
    void SetPolarity(FsaMode mode) { InterlockedExchange(&fsaMode_, static_cast<LONG>(mode)); }

    HwStatus Start(const HwStart& start, const volatile LONG* abort) override;
    INT32* Slot(UINT32 sequence) override;
    bool Submit(UINT32 sequence) override;
    UINT32 Completed() override;
    HwStatus Health() override;
    void Stop() override;

    const HeadsetDiag& Diag() const { return diag_; }

private:
    using Swr = SwrMaster<LpassKernelMmio, KernelDelay>;

    HwStatus DoStart(const HwStart& start, const volatile LONG* abort);
    HwStatus JoinHub(const volatile LONG* abort);
    HwStatus PowerOn();
    HwStatus StartFsa();
    HwStatus StartBus(const volatile LONG* abort);
    HwStatus StartCodecAndPort();
    HwStatus OpenStream(const volatile LONG* abort);
    HwStatus Prime(UINT32 depth, const volatile LONG* abort);
    bool AllocateRing();
    void CloseStream();
    void StopPort();
    void StopBus();
    void PowerOff();
    void FreeRing();
    bool Apr(HeadsetStep step, EPI_APR_STATUS status);
    HwStatus Lpass(HeadsetStep step, LpassStatus status);
    bool SmmuStill(HeadsetStep step);
    LpassStatus ResetPin(bool running);
    bool Command(void* packet, UINT32 size) { return hub_->Command(this, packet, size, &slowDsp_); }

    static bool MayTouch(void* context);
    void OnAprLost() override;
    void OnWriteDone(UINT32 token, UINT64 address, UINT32 status) override;

    KEVENT* wake_ = nullptr;
    AprHub* hub_ = nullptr;
    KernelDelay delay_;
    LpassKernelMmio lpass_;
    WcdResetMmio resetMmio_;
    WcdResetPin<WcdResetMmio> reset_;
    LpassTx<LpassKernelMmio, KernelDelay> tx_;
    LpassRx<LpassKernelMmio, KernelDelay> rx_;
    Swr txSwr_;
    Swr rxSwr_;
    Wcd938x<Swr, KernelDelay> codec_;
    Wcd938xRxSlave<Swr> rxSlave_;
    EpiI2cFsaBus<TfaTarget> fsaBus_;
    Fsa4480<EpiI2cFsaBus<TfaTarget>, KernelDelay> fsa_;

    volatile LONG enabled_ = 0;         // registry HeadsetEnable gate (default 0)
    volatile LONG fsaMode_ = static_cast<LONG>(FsaMode::AudioCtia);

    bool joined_ = false;
    bool macroVoted_ = false;
    bool dcodecVoted_ = false;
    UINT32 macroHandle_ = 0;
    UINT32 dcodecHandle_ = 0;
    bool txMclkOn_ = false;
    bool txNplOn_ = false;
    bool rxMclkOn_ = false;
    bool rxNplOn_ = false;
    bool fsaSwitched_ = false;
    bool registersOpen_ = false;
    bool resetTouched_ = false;
    bool txSwrStarted_ = false;
    bool rxSwrStarted_ = false;
    bool codecHphOn_ = false;
    bool rxPortsOn_ = false;
    bool portStarted_ = false;
    bool asmOpened_ = false;
    bool mapSent_ = false;
    bool everMapped_ = false;
    UINT32 mapHandle_ = 0;
    UINT16 copp_ = EPI_ADM_INVALID_COPP_ID;
    bool slowDsp_ = false;

    UINT8* ring_ = nullptr;
    UINT64 dspAddress_ = 0;
    UINT32 periodFrames_ = 0;
    UINT32 periodBytes_ = 0;            // S16_LE stereo bytes per period sent to 0xB030
    SmmuState smmuBefore_ = {};
    // Shadow staging buffer for AudioEngine S32_LE stereo -> S16_LE stereo conversion in Submit().
    INT32 stage_[kChannels * kPeriodFramesMax] = {};

    volatile LONG powered_ = 0;
    volatile LONG done_ = 0;
    volatile LONG errors_ = 0;
    volatile LONG lastWriteStatus_ = 0;

    HeadsetDiag diag_ = {};
};

// USB-C Headset Microphone (AMIC2 -> ADC2 INP2, BIAS2 2.70 V, APR Session 2).
// Gated by HeadsetEnable (default 0).
class HeadsetMicHw final : public IMicHw, private AprUser {
public:
    HeadsetMicHw()
        : lpass_(MayTouch, this), reset_(resetMmio_), tx_(lpass_, delay_),
          swr_(lpass_, delay_, kLpassSwrTxBase, kSwrFifoCpu1), codec_(swr_, delay_) {}
    HeadsetMicHw(const HeadsetMicHw&) = delete;
    HeadsetMicHw& operator=(const HeadsetMicHw&) = delete;

    void Init(KEVENT* wake, AprHub* hub) { wake_ = wake; hub_ = hub; }
    void SetEnabled(bool enabled) { InterlockedExchange(&enabled_, enabled ? 1 : 0); }
    bool Enabled() const { return InterlockedCompareExchange(const_cast<volatile LONG*>(&enabled_), 0, 0) != 0; }

    HwStatus Start(const MicStart& start, const volatile LONG* abort) override;
    HwStatus Poll(bool* settled) override;
    UINT32 Completed() override;
    HwStatus Read(UINT32 sequence, INT16* samples) override;
    bool Submit(UINT32 sequence) override;
    void Stop() override;

private:
    using Swr = SwrMaster<LpassKernelMmio, KernelDelay>;

    HwStatus DoStart(const MicStart& start, const volatile LONG* abort);
    bool AllocateRing();
    void CloseStream();
    void StopPort();
    void StopBus();
    void PowerOff();
    void FreeRing();
    bool Command(void* packet, UINT32 size) { return hub_->Command(this, packet, size, &slowDsp_); }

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

    volatile LONG enabled_ = 0;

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
    bool mapSent_ = false;
    bool everMapped_ = false;
    UINT32 mapHandle_ = 0;
    UINT16 copp_ = EPI_ADM_INVALID_COPP_ID;
    bool slowDsp_ = false;

    UINT64 inputAt_ = 0;
    bool unmuted_ = false;
    bool highPassDone_ = false;

    UINT8* memory_ = nullptr;
    UINT8* ring_ = nullptr;
    UINT64 dspAddress_ = 0;
    UINT32 periodBytes_ = 0;
    SmmuState smmuBefore_ = {};

    volatile LONG powered_ = 0;
    volatile LONG active_ = 0;
    volatile LONG done_ = 0;
    volatile LONG errors_ = 0;
    struct { UINT32 Offset, Bytes; } period_[16] = {};
};

} // namespace audio
} // namespace epi
