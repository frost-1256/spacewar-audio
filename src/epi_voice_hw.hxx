// SPDX-License-Identifier: MIT
//
// Q6Voice (CVD V2/V2.4 over AprHub's shared "lpass/apr_audio_svc" GLINK channel)
// hardware controller for EpiAudio.sys (Stage 3C groundwork).
//
// Design invariants:
//   - Stock SM7325 ADSP exposes MVM(9)/CVS(10)/CVP(11) over "lpass/apr_audio_svc"
//     (matching apr_dlkm.ko; confirmed on silicon that "lpass/apr_voice_svc" times out
//     on GLINK connect). VoiceController shares AprHub session 4 using its serialized
//     EpiQ6Apr instance with zero second GLINK channel.
//   - When no voice session is active, VoiceController holds no AprHub reference and
//     normal PortCls WASAPI playback/recording runs 100% untouched.
//   - When VoiceStart runs, VoiceInterlock (0 -> 1) cleanly pauses/powers down any
//     active WASAPI StreamDevices so PRIMARY_MI2S_RX (0x1000), TX_CDC_DMA_TX_3 (0xB037),
//     LPASS clocks, TFA9873, and WCD9385 (AMIC3+AMIC5) are exclusively owned by voice
//     WITHOUT running any PortCls WASAPI ASM streams.
//   - Handset route powers ONLY TFA9873 top earpiece (0x34, slot 0) with bottom (0x35)
//     in Powerdown via TfaPair; Speaker route powers BOTH 0x34 + 0x35.
//   - On VoiceStop (or any Start failure), teardown runs in reverse order, releases
//     AprHub session 4, and releases VoiceInterlock (1 -> 0) so WASAPI resumes seamlessly.
//   - Integer code only (0 floating-point instructions).
#pragma once

#include "driver/epi_audio_voice_ioctl.h"
#include "epi_apr_hub.hxx"
#include "epi_i2c_tfa.hxx"
#include "epi_lpass_tx.hxx"
#include "epi_mic_pcm.hxx"
#include "epi_q6voice.hxx"
#include "epi_tfa9873.hxx"
#include "epi_tlmm_audio.hxx"
#include "epi_tlmm_i2c.hxx"
#include "epi_voice_interlock.hxx"
#include "epi_wcd938x.hxx"

namespace epi {
namespace audio {

constexpr UINT8 kVoiceAfeSession = 4;       // AprHub session 4: AFE votes/clocks/ports only (no ASM stream)

struct VoiceHostCallbacks {
    void* Context;
    void (*OnEnterVoice)(void* context);    // called on VoiceInterlock 0 -> 1 (stops WASAPI streams)
    void (*OnExitVoice)(void* context);     // called on VoiceInterlock 1 -> 0 (resumes WASAPI if D0)
};

class VoiceController final : private AprUser {
public:
    VoiceController()
        : pins_(mmio_), i2c_(mmio_, delay_), legacy_(i2c_, pins_, delay_), bus_(legacy_, i2c_),
          lpass_(MayTouch, this), reset_(resetMmio_), tx_(lpass_, delay_),
          swr_(lpass_, delay_, kLpassSwrTxBase, kSwrFifoCpu1), codec_(swr_, delay_) {}
    VoiceController(const VoiceController&) = delete;
    VoiceController& operator=(const VoiceController&) = delete;

    void Init(AprHub* hub, VoiceInterlock* interlock, const VoiceHostCallbacks& callbacks);

    // Non-destructive probe: acquires/releases AprHub session 4 on "lpass/apr_audio_svc"
    // and verifies CVD V2 MVM/CVS/CVP session create & destroy. Touches no pins, amps,
    // codec, LPASS registers, or WASAPI streams.
    NTSTATUS Probe(UINT32 sessionId, EPIAUDIO_VOICE_PROBE_RESULT* out);

    // Non-destructive CVP create + pre-enable + enable probe directly on ADSP (no HW touched).
    NTSTATUS CvpProbe(const EPIAUDIO_VOICE_START_INPUT& input, EPIAUDIO_VOICE_CVP_PROBE_RESULT* out);

    // Starts exclusive voice path (acquires VoiceInterlock, acquires AprHub session 4,
    // brings up AFE + TFA + WCD9385, executes CVD V2 MVM/CVS/CVP attach/enable/start).
    NTSTATUS Start(const EPIAUDIO_VOICE_START_INPUT& input, EPIAUDIO_VOICE_STATUS* outStatus);

    // Live route (handset <-> speaker), tx_mute, and/or rx_volume_step update without
    // dropping the voice session.
    NTSTATUS Update(const EPIAUDIO_VOICE_UPDATE_INPUT& input, EPIAUDIO_VOICE_STATUS* outStatus);

    // Stops voice session, powers down HW, releases AprHub session 4 & VoiceInterlock.
    NTSTATUS Stop(EPIAUDIO_VOICE_STATUS* outStatus);

    // Snapshot of live state.
    NTSTATUS GetStatus(EPIAUDIO_VOICE_STATUS* outStatus);

    // Called from AudioCore::Release() / DriverUnload(). Returns STATUS_DEVICE_BUSY if
    // AprHub GLINK close has not yet been confirmed.
    NTSTATUS Release();

private:
    using Mmio = TlmmProbeMmio;
    using Swr = SwrMaster<LpassKernelMmio, KernelDelay>;

    NTSTATUS StartHardware(VoiceRoute route);
    NTSTATUS StartRxPort();
    NTSTATUS StartAmps(VoiceRoute route);
    NTSTATUS StartTxCodecAndPort();
    NTSTATUS StartCvd(const EPIAUDIO_VOICE_START_INPUT& input);
    void StopLocked();
    void StopCvd();
    void StopAmps();
    void StopTxCodecAndPort();
    void StopRxPortAndPower();
    void ResetAmps();
    void ReadAmpRegs();
    void FillStatus(EPIAUDIO_VOICE_STATUS* out, NTSTATUS overall);
    bool VoiceCmd(void* packet, UINT32 size);
    void RecordStep(UINT32 step, UINT32 opcode, INT32 code, UINT32 dspStatus = 0);
    void RecordApr(UINT32 step, UINT32 opcode, EPI_APR_STATUS status, UINT32 dspStatus = 0);
    void OnAprLost() override;

    static bool MayTouch(void* context);

    AprHub* hub_ = nullptr;
    VoiceInterlock* interlock_ = nullptr;
    VoiceHostCallbacks callbacks_ = {};

    KMUTEX mutex_ = {};
    bool slowAfeDsp_ = false;

    // Hardware peripherals (used strictly while VoiceInterlock is held).
    KernelDelay delay_;
    Mmio mmio_;
    TlmmAudioPins<Mmio> pins_;
    TlmmI2cBus<Mmio, KernelDelay> i2c_;
    TlmmTfaBus<Mmio, KernelDelay> legacy_;
    EpiI2cTfaBus<TfaTarget, decltype(legacy_), decltype(i2c_)> bus_;
    TfaPair amps_;

    LpassKernelMmio lpass_;
    WcdResetMmio resetMmio_;
    WcdResetPin<WcdResetMmio> reset_;
    LpassTx<LpassKernelMmio, KernelDelay> tx_;
    Swr swr_;
    Wcd938x<Swr, KernelDelay> codec_;

    // Tracked ownership for safe rollback / teardown.
    bool interlockHeld_ = false;
    bool afeJoined_ = false;
    bool pinsMapped_ = false;
    bool rxConfigured_ = false;
    bool rxPortStarted_ = false;
    bool busBegun_ = false;
    bool ampTouched_[2] = {};
    bool macroVoted_ = false;
    bool dcodecVoted_ = false;
    UINT32 macroHandle_ = 0;
    UINT32 dcodecHandle_ = 0;
    bool txMclkOn_ = false;
    bool txNplOn_ = false;
    bool registersOpen_ = false;
    bool resetTouched_ = false;
    bool swrStarted_ = false;
    bool codecTouched_ = false;
    bool txPortStarted_ = false;
    bool txPortsOn_ = false;
    bool hwReady_ = false;
    volatile LONG powered_ = 0;

    // Live CVD V2 session state.
    bool active_ = false;
    UINT32 sessionId_ = EPI_VOICE_SESSION_MMODE1;
    VoiceRoute route_ = VoiceRoute::Handset;
    UINT32 txMute_ = 0;
    UINT32 rxVolumeStep_ = 50;
    bool usedCvpV3_ = false;
    UINT32 cvdIntVersion_ = 0;
    UINT32 cvpApiVersion_ = 0;
    char cvdVersion_[EPI_VSS_CVD_VERSION_MAX] = {};
    UINT16 mvmHandle_ = 0;
    UINT16 cvsHandle_ = 0;
    UINT16 cvpHandle_ = 0;
    bool streamAttached_ = false;
    bool vocprocAttached_ = false;
    bool vocprocEnabled_ = false;
    bool voiceStarted_ = false;

    // Diagnostics.
    UINT32 lastStep_ = EPIAV_STEP_NONE;
    UINT32 lastOpcode_ = 0;
    INT32 lastAprStatus_ = 0;
    UINT32 lastDspStatus_ = 0;
    UINT32 starts_ = 0;
    UINT32 updates_ = 0;
    UINT32 stops_ = 0;
    UINT32 errors_ = 0;
    UINT32 startMs_ = 0;
    UINT32 stopMs_ = 0;
    UINT32 ampStatus0_[2] = {};
    UINT32 ampStatus1_[2] = {};
    UINT32 ampPwr_[2] = {};
    UINT32 ampManState_[2] = {};
    UINT32 dualControlDsp_ = 0xFFFFFFFFu;
    UINT32 devChDsp_ = 0xFFFFFFFFu;
    UINT32 mediaFmtRxDsp_ = 0xFFFFFFFFu;
    UINT32 mediaFmtTxDsp_ = 0xFFFFFFFFu;
    UINT32 topoCommitDsp_ = 0xFFFFFFFFu;
    UINT32 mfcMixerDsp_ = 0xFFFFFFFFu;
    UINT32 mfcCfgDsp_ = 0xFFFFFFFFu;
    UINT32 cvpMuteRxDsp_ = 0xFFFFFFFFu;
    UINT32 cvpMuteTxDsp_ = 0xFFFFFFFFu;
    UINT32 cvsMuteDsp_ = 0xFFFFFFFFu;
    UINT32 volStepDsp_ = 0xFFFFFFFFu;
    UINT32 safetyResets_ = 0;
    UINT32 votesLeft_ = 0;
    UINT32 codecId_ = 0;
    UINT32 variant_ = 0;
};

} // namespace audio
} // namespace epi
