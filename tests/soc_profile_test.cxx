// SPDX-License-Identifier: MIT
//
// Host unit tests for AudioSocProfile table, lookup, and SM7325 hardware constants.
#include "../src/audio_soc_profile.hxx"
#include "../src/epi_fsa4480.hxx"
#include "../src/epi_glink.hxx"
#include "../src/epi_lpass_mmio.hxx"
#include "../src/epi_lpass_rx.hxx"
#include "../src/epi_q6apr.hxx"
#include "../src/epi_q6voice.hxx"
#include "../src/epi_tfa9873.hxx"
#include "../src/epi_tlmm_audio.hxx"
#include "../src/epi_tlmm_i2c.hxx"
#include "../src/epi_wcd938x.hxx"

// Minimal kernel-primitive declarations required to parse epi_smmu.hxx on host.
#ifndef _KERNEL_MODE
using PHYSICAL_ADDRESS = LARGE_INTEGER;
#ifndef PAGE_NOCACHE
#define PAGE_NOCACHE 0x200
#endif
inline void* MmMapIoSpaceEx(PHYSICAL_ADDRESS, size_t, ULONG) { return nullptr; }
inline void MmUnmapIoSpace(void*, size_t) {}
inline ULONG READ_REGISTER_ULONG(volatile ULONG*) { return 0; }
#endif
#include "../src/epi_smmu.hxx"

#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace epi::audio;

static int g_checks = 0;
#define CHECK(expr)                                                     \
    do {                                                                \
        ++g_checks;                                                     \
        if (!(expr)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            std::exit(1);                                               \
        }                                                               \
    } while (0)

// Compile-time verification of active profile and lookup.
static_assert(kSocProfileCount >= 1u, "at least one profile");
static_assert(kActiveAudioSocProfile.socId == kAudioSocSm7325, "SM7325 active");
static_assert(FindSocProfile(kAudioSocUnknown) == nullptr, "unknown -> null");
static_assert(FindSocProfile(0xDEADu) == nullptr, "invalid -> null");
static_assert(FindSocProfile(kAudioSocSm7325) == &kSocProfileSm7325, "SM7325 lookup");
static_assert(&kActiveAudioSocProfile == &kSocProfileSm7325, "active points to SM7325");

static void TestLookup()
{
    CHECK(FindSocProfile(kAudioSocUnknown) == nullptr);
    CHECK(FindSocProfile(9999u) == nullptr);
    const AudioSocProfile* p = FindSocProfile(kAudioSocSm7325);
    CHECK(p != nullptr);
    CHECK(p == &kSocProfileSm7325);
    CHECK(p == &kActiveAudioSocProfile);
    CHECK(p->socId == kAudioSocSm7325);
    CHECK(std::strcmp(p->socName, "SM7325") == 0);
    CHECK(p->referenceOnly == 0u);
    CHECK(kSocProfileCount == 1u);
    CHECK(kSocProfiles[0] == &kSocProfileSm7325);
}

static void TestSm7325Constants()
{
    const auto& p = kActiveAudioSocProfile;

    // GLINK channels
    CHECK(std::strcmp(p.glinkEdge, EPI_GLINK_EDGE_LPASS) == 0);
    CHECK(std::strcmp(p.glinkAprChannel, "apr_audio_svc") == 0);
    CHECK(std::strcmp(p.glinkAprChannel, EPI_GLINK_CHANNEL_APR) == 0);
    CHECK(std::strcmp(p.glinkAprVoiceChannel, "apr_voice_svc") == 0);
    CHECK(std::strcmp(p.glinkAprVoiceChannel, EPI_GLINK_CHANNEL_APR_VOICE) == 0);

    // SMMU CB22 / PA high-bit
    CHECK(p.smmuBase == 0x15000000u && kSmmuBase == p.smmuBase);
    CHECK(p.smmuCb22Base == 0x15096000u && kSmmuCb22 == p.smmuCb22Base);
    CHECK(p.smmuAudioSid == 0x1801u && kAudioSid == p.smmuAudioSid);
    CHECK(p.smmuAudioSmr == 23u && kAudioSmr == p.smmuAudioSmr);
    CHECK(p.smmuAudioBank == 22u && kAudioBank == p.smmuAudioBank);
    CHECK(p.smmuDspPaHighBit == (1ull << 32) && kDspSidBit == p.smmuDspPaHighBit);

    // TLMM & MI2S speaker path
    CHECK(p.tlmmPhysBase == 0x0F100000u && kTlmmPhysBase == p.tlmmPhysBase);
    CHECK(p.tlmmPinStride == 0x1000u && kTlmmPinStride == p.tlmmPinStride);
    CHECK(p.spkMi2sPortId == EPI_AFE_PORT_PRIMARY_MI2S_RX && p.spkMi2sPortId == 0x1000u);
    CHECK(p.spkMi2sSdLine == EPI_SPACEWAR_SPK_SD_LINE && p.spkMi2sSdLine == 2u);
    CHECK(p.spkMi2sWsSrc == EPI_SPACEWAR_SPK_WS_SRC && p.spkMi2sWsSrc == 1u);
    CHECK(p.spkMi2sClkId == EPI_AFE_CLK_PRI_MI2S_IBIT && p.spkMi2sClkId == 0x100u);
    CHECK(p.spkMi2sBclkHz == EPI_SPACEWAR_SPK_BCLK_HZ && p.spkMi2sBclkHz == 3072000u);
    CHECK(p.spkSampleRate == 48000u && p.spkChannels == 2u && p.spkBitsPerSample == 32u);
    CHECK(p.mi2sPinSck == 97u && kPinMi2sSck == 97u);
    CHECK(p.mi2sPinSd0 == 98u && kPinMi2sSd0 == 98u);
    CHECK(p.mi2sPinSd1 == 99u && kPinMi2sSd1 == 99u);
    CHECK(p.mi2sPinWs == 100u && kPinMi2sWs == 100u);
    CHECK(p.mi2sFunc == 1u && kTlmmFuncMi2s == 1u);

    // WCD9385 / LPASS / Bolero TX & RX / SoundWire
    CHECK(p.lpassVaBase == 0x03370000u && kLpassVaBase == p.lpassVaBase);
    CHECK(p.lpassRxBase == 0x03200000u && kLpassRxBase == p.lpassRxBase);
    CHECK(p.lpassSwrRxBase == 0x03210000u && kLpassSwrRxBase == p.lpassSwrRxBase);
    CHECK(p.lpassTxBase == 0x03220000u && kLpassTxBase == p.lpassTxBase);
    CHECK(p.lpassSwrTxBase == 0x03230000u && kLpassSwrTxBase == p.lpassSwrTxBase);
    CHECK(p.lpassPinBase == 0x033C0000u && kLpassPinBase == p.lpassPinBase);
    CHECK(p.lpassSlewAddr == 0x0355A000u && kLpassSlew == p.lpassSlewAddr);
    CHECK(p.lpassSwrRxGateAddr == 0x032A90A0u && kLpassSwrRxGate == p.lpassSwrRxGateAddr);
    CHECK(p.lpassSwrTxGateAddr == 0x032A90A8u && kLpassSwrTxGate == p.lpassSwrTxGateAddr);
    CHECK(p.lpassRxMclkMuxAddr == 0x033240D8u && kLpassRxMclkMux == p.lpassRxMclkMuxAddr);
    CHECK(p.wcdResetGpio == 83u && kPinWcdReset == 83u);
    CHECK(p.wcdTxSwrIdLow == 0x01170223u && kWcdTxIdLow == p.wcdTxSwrIdLow);
    CHECK(p.wcdTxSwrIdHigh == 0x000Du && kWcdTxIdHigh == p.wcdTxSwrIdHigh);
    CHECK(p.wcdRxSwrIdLow == 0x01170224u && kWcdRxIdLow == p.wcdRxSwrIdLow);
    CHECK(p.wcdRxSwrIdHigh == 0x000Du && kWcdRxIdHigh == p.wcdRxSwrIdHigh);
    CHECK(p.hapticsSwrIdLow == 0xF0170220u && kHapticsSwrIdLow == p.hapticsSwrIdLow);
    CHECK(p.hapticsSwrIdHigh == 0x0001u && kHapticsSwrIdHigh == p.hapticsSwrIdHigh);
    CHECK(p.hapticsSwrPort == 6u && kHapticsSwrPort == 6u);
    CHECK(p.boleroTxDmaPortId == EPI_AFE_PORT_TX_CODEC_DMA_TX_3 && p.boleroTxDmaPortId == 0xB037u);
    CHECK(p.micClkHz == EPI_SPACEWAR_MIC_CLK_HZ && p.micClkHz == 19200000u);
    CHECK(p.micMaskMono == EPI_SPACEWAR_MIC_MASK_MONO && p.micMaskMono == 0x0002u);
    CHECK(p.micMaskStereo == EPI_SPACEWAR_MIC_MASK_STEREO && p.micMaskStereo == 0x0006u);
    CHECK(p.hphRxDmaPortId == EPI_AFE_PORT_RX_CODEC_DMA_RX_0 && p.hphRxDmaPortId == 0xB030u);
    CHECK(p.hphClkHz == EPI_SPACEWAR_HPH_CLK_HZ && p.hphClkHz == 22579200u);
    CHECK(p.hphMaskStereo == EPI_SPACEWAR_HPH_MASK_STEREO && p.hphMaskStereo == 0x0003u);
    CHECK(p.hsMicTxDmaPortId == EPI_AFE_PORT_TX_CODEC_DMA_TX_4 && p.hsMicTxDmaPortId == 0xB039u);
    CHECK(p.hsMicMaskMono == EPI_SPACEWAR_HSMIC_MASK_MONO && p.hsMicMaskMono == 0x0001u);

    // Dual TFA9873 & TLMM I2C GPIOs
    CHECK(p.tfaAddrTop == 0x34u && kTfaAddrTop == 0x34u);
    CHECK(p.tfaAddrBottom == 0x35u && kTfaAddrBottom == 0x35u);
    CHECK(p.tfaExpectedRevision == 0x0B73u && kTfaRevision9873B0 == 0x0B73u);
    CHECK(p.tfaResetGpio == 101u && kPinTfaReset == 101u);
    CHECK(p.tfaI2cSdaGpio == 8u && kPinTfaSda == 8u);
    CHECK(p.tfaI2cSclGpio == 9u && kPinTfaScl == 9u);
    CHECK(p.tfaI2cFunc == 1u && kTlmmFuncQup02 == 1u);
    CHECK(p.tfaEpiI2cBusId == 1u);

    // FSA4480
    CHECK(p.fsa4480BusId == 0u && kFsa4480BusId == 0u);
    CHECK(p.fsa4480Addr == 0x42u && kFsa4480Addr == 0x42u);
    CHECK(p.fsa4480SpeedKhz == 400u && kFsa4480SpeedKhz == 400u);
    CHECK(p.fsa4480ExpectedId == 0xF1u && kFsa4480ExpectedId == 0xF1u);

    // AMIC channel map (AMIC1 / AMIC3 / AMIC5)
    CHECK(p.amicMapCount == 3u && kWcdMicCount == 3u);
    CHECK(p.amicMap[0].amic == 1u && p.amicMap[0].port == 0u && p.amicMap[0].channelMask == 0x1u && p.amicMap[0].swrMic == 0u && p.amicMap[0].biasReg == 0x3022u);
    CHECK(p.amicMap[1].amic == 3u && p.amicMap[1].port == 0u && p.amicMap[1].channelMask == 0x2u && p.amicMap[1].swrMic == 1u && p.amicMap[1].biasReg == 0x3025u);
    CHECK(p.amicMap[2].amic == 5u && p.amicMap[2].port == 1u && p.amicMap[2].channelMask == 0x2u && p.amicMap[2].swrMic == 5u && p.amicMap[2].biasReg == 0x3026u);
    CHECK(kWcdMics[0].Amic == 1u && kWcdMics[1].Amic == 3u && kWcdMics[2].Amic == 5u);
    CHECK(p.voiceAmicLeft == 3u && p.voiceAmicRight == 5u);

    // Q6Voice CVD version & port/session IDs
    CHECK(p.cvdExpectedAsmVersion == 2u && p.cvdExpectedAdmVersion == 4u);
    CHECK(p.cvdDefaultIntVersion == 5u && std::strcmp(p.cvdDefaultVersionStr, "2.4") == 0);
    CHECK(p.voiceMmode1Port == EPI_VOICE_PORT_MMODE1 && p.voiceMmode1Port == 6u);
    CHECK(p.voiceMmode2Port == EPI_VOICE_PORT_MMODE2 && p.voiceMmode2Port == 7u);
    CHECK(std::strcmp(p.voiceMmode1Name, EPI_VOICE_NAME_MMODE1) == 0);
    CHECK(std::strcmp(p.voiceMmode2Name, EPI_VOICE_NAME_MMODE2) == 0);
    CHECK(p.voiceTxPortId == 0xB037u && p.voiceRxPortId == 0x1000u);
    CHECK(p.voiceNetworkIdDefault == EPI_VSS_NETWORK_ID_DEFAULT);
    CHECK(p.voiceVocprocTopoNone == EPI_VSS_IVOCPROC_TOPOLOGY_ID_NONE);
    CHECK(p.voiceVocprocTopoTxDefault == EPI_VSS_IVOCPROC_TOPOLOGY_ID_TX_DEFAULT);
    CHECK(p.voiceVocprocModeEcIntMixing == EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING);
    CHECK(p.voiceVocprocModeEcExtMixing == EPI_VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING);
    CHECK(p.voiceEcRefPortNone == EPI_VSS_IVOCPROC_PORT_ID_NONE);
}

int main()
{
    TestLookup();
    TestSm7325Constants();
    std::printf("PASS: soc_profile_test (%d checks)\n", g_checks);
    return 0;
}
