// SPDX-License-Identifier: MIT
// Epinephrine Audio (Akatsuki Project) - Declarative SoC / board hardware profile table.
// Pure freestanding C++17 header: no kernel or WDK headers, zero floating-point, host-test-safe.
// Matches the declarative SocProfile pattern of epi_soc_profile.hxx and spacewar-venus venus_regs.hxx.
#pragma once

#if defined(_KERNEL_MODE)
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef int int32_t;
typedef unsigned int uint32_t;
typedef unsigned long long uint64_t;
#else
#include <stdint.h>
#endif

namespace epi {
namespace audio {

enum AudioSocId : uint32_t {
    kAudioSocUnknown = 0u,
    kAudioSocSm7325  = 1u,   // Qualcomm SM7325 (Kodiak) - Nothing Phone (1) "spacewar" [LIVE-VERIFIED]
};

struct AudioAmicMapEntry {
    uint8_t  amic;
    uint8_t  port;
    uint8_t  channelMask;
    uint8_t  swrMic;
    uint16_t biasReg;
};

constexpr uint32_t kAudioAmicMapMax = 3u;

struct AudioSocProfile {
    // Identity
    uint32_t    socId;
    const char* socName;
    uint8_t     referenceOnly;          // 0 = verified on live HW, 1 = reference only

    // GLINK IPC
    const char* glinkEdge;
    const char* glinkAprChannel;
    const char* glinkAprVoiceChannel;

    // APPS SMMU (CB22 / SID 0x1801)
    uint32_t    smmuBase;
    uint32_t    smmuCb22Base;
    uint32_t    smmuAudioSid;
    uint32_t    smmuAudioSmr;
    uint32_t    smmuAudioBank;
    uint64_t    smmuDspPaHighBit;

    // Main TLMM & MI2S speaker path (PRIMARY_MI2S_RX / TFA9873)
    uint32_t    tlmmPhysBase;
    uint32_t    tlmmPinStride;
    uint16_t    spkMi2sPortId;
    uint16_t    spkMi2sSdLine;
    uint16_t    spkMi2sWsSrc;
    uint32_t    spkMi2sClkId;
    uint32_t    spkMi2sBclkHz;
    uint32_t    spkSampleRate;
    uint16_t    spkChannels;
    uint16_t    spkBitsPerSample;
    uint32_t    mi2sPinSck;
    uint32_t    mi2sPinSd0;
    uint32_t    mi2sPinSd1;
    uint32_t    mi2sPinWs;
    uint32_t    mi2sFunc;

    // LPASS / Bolero TX & RX / SoundWire / WCD9385 codec
    uint32_t    lpassVaBase;
    uint32_t    lpassRxBase;
    uint32_t    lpassSwrRxBase;
    uint32_t    lpassTxBase;
    uint32_t    lpassSwrTxBase;
    uint32_t    lpassPinBase;
    uint32_t    lpassSlewAddr;
    uint32_t    lpassSwrRxGateAddr;
    uint32_t    lpassSwrTxGateAddr;
    uint32_t    lpassRxMclkMuxAddr;
    uint32_t    wcdResetGpio;
    uint32_t    wcdTxSwrIdLow;
    uint32_t    wcdTxSwrIdHigh;
    uint32_t    wcdRxSwrIdLow;
    uint32_t    wcdRxSwrIdHigh;
    uint32_t    hapticsSwrIdLow;
    uint32_t    hapticsSwrIdHigh;
    uint8_t     hapticsSwrPort;
    uint16_t    boleroTxDmaPortId;
    uint32_t    micClkHz;
    uint16_t    micMaskMono;
    uint16_t    micMaskStereo;
    uint16_t    hphRxDmaPortId;
    uint32_t    hphClkHz;
    uint16_t    hphMaskStereo;
    uint16_t    hsMicTxDmaPortId;
    uint16_t    hsMicMaskMono;

    // Dual TFA9873 speaker amplifiers & I2C GPIOs
    uint8_t     tfaAddrTop;
    uint8_t     tfaAddrBottom;
    uint16_t    tfaExpectedRevision;
    uint32_t    tfaResetGpio;
    uint32_t    tfaI2cSdaGpio;
    uint32_t    tfaI2cSclGpio;
    uint32_t    tfaI2cFunc;
    uint32_t    tfaEpiI2cBusId;

    // FSA4480 USB-C analog audio switch
    uint32_t    fsa4480BusId;
    uint8_t     fsa4480Addr;
    uint32_t    fsa4480SpeedKhz;
    uint8_t     fsa4480ExpectedId;

    // Internal microphone AMIC channel map
    uint32_t          amicMapCount;
    AudioAmicMapEntry amicMap[kAudioAmicMapMax];
    uint32_t          voiceAmicLeft;
    uint32_t          voiceAmicRight;

    // Q6Voice / CVD version & port/session IDs
    uint32_t    cvdExpectedAsmVersion;
    uint32_t    cvdExpectedAdmVersion;
    uint32_t    cvdDefaultIntVersion;
    const char* cvdDefaultVersionStr;
    uint16_t    voiceMmode1Port;
    uint16_t    voiceMmode2Port;
    const char* voiceMmode1Name;
    const char* voiceMmode2Name;
    uint16_t    voiceTxPortId;
    uint16_t    voiceRxPortId;
    uint32_t    voiceNetworkIdDefault;
    uint32_t    voiceVocprocTopoNone;
    uint32_t    voiceVocprocTopoTxDefault;
    uint32_t    voiceVocprocModeEcIntMixing;
    uint32_t    voiceVocprocModeEcExtMixing;
    uint16_t    voiceEcRefPortNone;
};

// ---- SM7325 (Kodiak) / Nothing Phone (1) "spacewar" - LIVE-VERIFIED ----
constexpr AudioSocProfile kSocProfileSm7325 = {
    kAudioSocSm7325,
    "SM7325",
    0u,

    "lpass",
    "apr_audio_svc",
    "apr_voice_svc",

    0x15000000u,
    0x15096000u,
    0x1801u,
    23u,
    22u,
    1ull << 32,

    0x0F100000u,
    0x1000u,
    0x1000u,        // PRIMARY_MI2S_RX
    2u,             // EPI_AFE_I2S_SD1
    1u,             // EPI_AFE_I2S_WS_SRC_INTERNAL
    0x100u,         // EPI_AFE_CLK_PRI_MI2S_IBIT
    3072000u,
    48000u,
    2u,
    32u,
    97u,
    98u,
    99u,
    100u,
    1u,             // pri_mi2s

    0x03370000u,    // VA macro
    0x03200000u,    // Bolero RX macro
    0x03210000u,    // SoundWire RX master
    0x03220000u,    // Bolero TX macro
    0x03230000u,    // SoundWire TX master
    0x033C0000u,    // LPI TLMM
    0x0355A000u,    // LPI slew rate
    0x032A90A0u,    // SWR RX gate
    0x032A90A8u,    // SWR TX gate
    0x033240D8u,    // RX MCLK mux
    83u,            // WCD9385 reset GPIO
    0x01170223u,    // wcd938x-tx-slave
    0x000Du,
    0x01170224u,    // wcd938x-rx-slave
    0x000Du,
    0xF0170220u,    // pm8350b-swr-haptics (ignored)
    0x0001u,
    6u,             // haptics SWR port
    0xB037u,        // TX_CODEC_DMA_TX_3
    19200000u,
    0x0002u,
    0x0006u,
    0xB030u,        // RX_CODEC_DMA_RX_0
    22579200u,
    0x0003u,
    0xB039u,        // TX_CODEC_DMA_TX_4
    0x0001u,

    0x34u,          // TFA9873 top (slot 0, earpiece)
    0x35u,          // TFA9873 bottom (slot 1, speaker)
    0x0B73u,        // TFA9873 N1B0 revision
    101u,           // TFA9873 reset GPIO
    8u,             // QUP0 SE2 / TLMM I2C SDA
    9u,             // QUP0 SE2 / TLMM I2C SCL
    1u,             // QUP0 SE2 pinmux func
    1u,             // EpiI2c bus_id for TFA9873

    0u,             // QUP0 SE1 / EpiI2c bus_id for FSA4480
    0x42u,
    400u,
    0xF1u,

    3u,
    {
        { 1u, 0u, 0x1u, 0u, 0x3022u },  // AMIC1 -> ADC1 -> SWR_MIC0
        { 3u, 0u, 0x2u, 1u, 0x3025u },  // AMIC3 -> ADC2 -> SWR_MIC1
        { 5u, 1u, 0x2u, 5u, 0x3026u },  // AMIC5 -> ADC4 -> SWR_MIC5
    },
    3u,             // voice left: AMIC3
    5u,             // voice right: AMIC5

    2u,             // ADSP ASM API v2
    4u,             // ADSP ADM API v4
    5u,             // CVD 2.4 -> int version 5
    "2.4",
    6u,             // VoiceMMode1 APR SrcPort
    7u,             // VoiceMMode2 APR SrcPort
    "11C05000",     // VoiceMMode1 session name
    "11DC5000",     // VoiceMMode2 session name
    0xB037u,        // voice TX port (TX_CODEC_DMA_TX_3)
    0x1000u,        // voice RX port (PRIMARY_MI2S_RX)
    0x0001135Eu,    // default calibration network ID
    0x00010F70u,    // vocproc topology NONE
    0x00010F77u,    // vocproc topology TX default
    0x00010F7Cu,    // EC int mixing
    0x00010F7Du,    // EC ext mixing
    0xFFFFu,        // EC ref port NONE
};

constexpr const AudioSocProfile* kSocProfiles[] = {
    &kSocProfileSm7325,
};

constexpr uint32_t kSocProfileCount = static_cast<uint32_t>(sizeof(kSocProfiles) / sizeof(kSocProfiles[0]));

constexpr const AudioSocProfile* FindSocProfile(uint32_t socId) noexcept
{
    if (socId == kAudioSocUnknown) return nullptr;
    for (uint32_t i = 0; i < kSocProfileCount; ++i) {
        if (kSocProfiles[i]->socId == socId) return kSocProfiles[i];
    }
    return nullptr;
}

constexpr const AudioSocProfile& kActiveAudioSocProfile = kSocProfileSm7325;

} // namespace audio
} // namespace epi
