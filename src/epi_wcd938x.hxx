// SPDX-License-Identifier: MIT
//
// WCD938x codec of the Nothing Phone (1): the microphone side.
//   AMIC1 -> ADC1 -> DP1 channel 1 -> master port 1 -> SWR_MIC0    bias 1
//   AMIC3 -> ADC2 -> DP1 channel 2 -> master port 1 -> SWR_MIC1    bias 3
//   AMIC5 -> ADC4 -> DP2 channel 2 -> master port 2 -> SWR_MIC5    bias 4
// Where they are in the case is not in any stock file. On the phone AMIC5 hears, AMIC1 has
// delivered only noise so far.
// Registers, order and values: WCD938X_MIC_SPEC.md, sections 3.4, 5.4 and 5.5. All codec
// registers go over the SoundWire TX bus.
//
// Everything written here lives in the codec, so pulling its reset line (WcdResetPin)
// undoes it whatever state it is in. The Disable functions are the orderly way.
#pragma once
#include "epi_fsa4480.hxx"
#include "epi_swr.hxx"

namespace epi {
namespace audio {

constexpr uint32_t kWcdTxIdLow = kActiveAudioSocProfile.wcdTxSwrIdLow;        // SoundWire enumeration words of the TX slave
constexpr uint32_t kWcdTxIdHigh = kActiveAudioSocProfile.wcdTxSwrIdHigh;
constexpr uint32_t kWcdChipId = 0x010D;             // the family; the variant is in EFUSE_REG_0
constexpr uint32_t kWcdVariant9380 = 0;
constexpr uint32_t kWcdVariant9385 = 5;

constexpr uint32_t kPinWcdReset = kActiveAudioSocProfile.wcdResetGpio;        // low: reset. The TFA9873 reset is the other way round
constexpr uint32_t kWcdResetCtl = TlmmCtl(kTlmmFuncGpio, TlmmPull::None, 16, true);
constexpr uint32_t kWcdEnumerationMs = 10;
static_assert(kWcdResetCtl == 0x3C0, "codec reset pin setup");

constexpr uint32_t kWcdMaxGain = 20;                // 1.5 dB per step
constexpr uint32_t kWcdDefaultGain = 6;             // 9 dB, the stock handset-mic path
constexpr uint32_t kWcdMicBiasCode = (2750 - 1000) / 50;
constexpr uint32_t kWcdHsMicBiasCode = (2700 - 1000) / 50;  // 0x22 = 2.70 V (spacewar.dts:23161)

// Headphone HPHL/HPHR analog stage constants.
// PREREQUISITE: PM7325 L17 (cdc-vdd-buck, 1.8 V, SID 1 SPMI page 0xD100) MUST be enabled
// before enabling HPHL/HPHR (measured OFF under Windows; L18 alone only powers mics/digital).
constexpr uint32_t kWcdHphMaxGain = 20;             // 20 = 0 dB, 1.5 dB steps
constexpr uint32_t kWcdHphDefaultGain = 16;         // -6 dB stock default
constexpr uint32_t kWcdHphRampMs = 20;              // pop-suppression CNP ramp settling time
constexpr uint32_t kWcdMbhcSettleMs = 50;           // MBHC bias + electrical detect settling
constexpr uint8_t  kWcdMbhcMicMinCode = 0x10;       // ~0.5 V lower bound (below = shorted to GND)
constexpr uint8_t  kWcdMbhcMicMaxCode = 0xE0;       // ~2.2 V upper bound (valid 4-pole mic load)

// WCD9385 HPHL/HPHR, headset mic (AMIC2), and MBHC registers (all accessed over TX SWR bus).
namespace wcdreg {
constexpr uint16_t kAnaRxSupplies  = 0x3008;        // Class-H VPOS/VNEG internal buck supplies
constexpr uint16_t kAnaHph         = 0x3009;        // [7] HPHL_EN, [6] HPHR_EN, [5] REF_EN
constexpr uint16_t kMbhcMech       = 0x3014;
constexpr uint16_t kMbhcElect      = 0x3015;        // electrical detection enable
constexpr uint16_t kMbhcZdet       = 0x3016;        // impedance sensing
constexpr uint16_t kMbhcResult1    = 0x3017;
constexpr uint16_t kMbhcResult2    = 0x3018;
constexpr uint16_t kMbhcResult3    = 0x3019;        // mic bias / button ADC readout
constexpr uint16_t kMicBias2       = 0x3023;        // AMIC2 headset mic bias (2.70 V = 0x22)
constexpr uint16_t kHphCnpWgCtl    = 0x30CC;        // pop-suppression ramp generator
constexpr uint16_t kHphLEn         = 0x30D3;        // [7] RDAC/enable, [4:0] analog gain
constexpr uint16_t kHphREn         = 0x30D6;        // [7] RDAC/enable, [4:0] analog gain
} // namespace wcdreg

enum class HeadsetJackType : uint32_t {
    None = 0,
    Headphones3Pole = 1,    // TRS headphones only (mic line shorted to GND on both polarities)
    Headset4PoleCtia = 2,   // TRRS CTIA headset (FSA4480 0x05 = 0x00)
    Headset4PoleOmtp = 3,   // TRRS OMTP / flipped-SBU headset (FSA4480 0x05 = 0x07)
};

// Which microphones. Values of the `mics` arguments; the bit numbers index kWcdMics.
// Internal microphones (kMicAll) stay 1..3 so existing internal mic paths are unchanged.
constexpr uint32_t kMicAmic1 = 1;
constexpr uint32_t kMicAmic3 = 2;
constexpr uint32_t kMicAmic5 = 4;
constexpr uint32_t kMicAmic2 = 8;                   // USB-C headset mic: ADC2 (INP2), BIAS2 2.70 V
constexpr uint32_t kMicAll = kMicAmic1 | kMicAmic3 | kMicAmic5;

struct WcdMic {
    uint8_t Amic;           // number of the codec input
    uint8_t Port;           // index in kWcdMicPorts
    uint8_t ChannelMask;    // on both sides of the port
    uint8_t SwrMic;         // input of the TX macro
    uint16_t BiasReg;
};
constexpr uint32_t kWcdMicCount = kActiveAudioSocProfile.amicMapCount;
constexpr WcdMic kWcdMics[kWcdMicCount] = {
    {kActiveAudioSocProfile.amicMap[0].amic, kActiveAudioSocProfile.amicMap[0].port,
     kActiveAudioSocProfile.amicMap[0].channelMask, kActiveAudioSocProfile.amicMap[0].swrMic,
     kActiveAudioSocProfile.amicMap[0].biasReg},
    {kActiveAudioSocProfile.amicMap[1].amic, kActiveAudioSocProfile.amicMap[1].port,
     kActiveAudioSocProfile.amicMap[1].channelMask, kActiveAudioSocProfile.amicMap[1].swrMic,
     kActiveAudioSocProfile.amicMap[1].biasReg},
    {kActiveAudioSocProfile.amicMap[2].amic, kActiveAudioSocProfile.amicMap[2].port,
     kActiveAudioSocProfile.amicMap[2].channelMask, kActiveAudioSocProfile.amicMap[2].swrMic,
     kActiveAudioSocProfile.amicMap[2].biasReg},
};
// 0 for a number that is not one of the microphones.
constexpr uint32_t WcdMicBit(uint32_t amic)
{
    for (uint32_t i = 0; i < kWcdMicCount; ++i)
        if (kWcdMics[i].Amic == amic) return 1u << i;
    return 0;
}
constexpr uint32_t WcdSwrMic(uint32_t amic)
{
    for (const WcdMic& mic : kWcdMics)
        if (mic.Amic == amic) return mic.SwrMic;
    return 0;
}

constexpr SwrPort kWcdMicPorts[2] = {
    // master port, mask; codec port, mask; interval, offsets, lane. The masks come from kWcdMics.
    {1, 0, 1, 0, 3, 0, 0, 1},
    {2, 0, 2, 0, 7, 5, 0, 0},
};

struct WcdId {
    uint8_t Bytes[4];       // 0x3401..0x3404: 00 00 0D 01
    uint8_t Efuse0;         // 0x34B0
};
constexpr uint32_t WcdChip(const WcdId& id) { return static_cast<uint32_t>(id.Bytes[3]) << 8 | id.Bytes[2]; }
constexpr uint32_t WcdVariant(const WcdId& id) { return (id.Efuse0 >> 1) & 0xF; }
constexpr bool WcdIsKnown(const WcdId& id) { return WcdChip(id) == kWcdChipId && !id.Bytes[0] && !id.Bytes[1]; }

template <class Swr, class Delay>
class Wcd938x {
public:
    Wcd938x(Swr& swr, Delay& delay) : swr_(swr), delay_(delay) {}
    Wcd938x(const Wcd938x&) = delete;
    Wcd938x& operator=(const Wcd938x&) = delete;

    // Release the reset first and wait kWcdEnumerationMs.
    LpassStatus Attach()
    {
        const LpassStatus st = swr_.Enumerate(kWcdTxIdLow, kWcdTxIdHigh, &device_);
        portsOn_ = false;
        return st;
    }
    uint32_t Device() const { return device_; }

    // Reads only.
    LpassStatus ReadId(WcdId* id)
    {
        *id = WcdId{};
        for (uint32_t i = 0; i < 4; ++i) {
            const LpassStatus st = ReadByte(0x3401 + i, &id->Bytes[i]);
            if (!LpassOk(st)) return st;
        }
        return ReadByte(0x34B0, &id->Efuse0);
    }

    LpassStatus ReadByte(uint32_t reg, uint8_t* value)
    {
        uint32_t v = 0;
        const LpassStatus st = device_ ? swr_.ReadReg(device_, reg, &v) : LpassStatus::NotEnumerated;
        *value = static_cast<uint8_t>(v);
        return st;
    }

    // Common analog setup. The headphone-only registers of the stock list are left out.
    LpassStatus Init()
    {
        WcdId id;
        LpassStatus st = ReadId(&id);
        if (!LpassOk(st)) return st;
        if (!WcdIsKnown(id)) return LpassStatus::WrongChip;
        static constexpr Step steps[] = {
            {0x3103, 0x0E, 0x0E, 0}, {0x3103, 0x80, 0x80, 1}, {0x3103, 0x40, 0x40, 1},
            {0x312A, 0x10, 0x00, 0}, {0x3029, 0xF0, 0x80, 0}, {0x3001, 0x80, 0x80, 0}, {0x3001, 0x40, 0x40, 10},
            {0x3001, 0x40, 0x00, 0},
            {0x345A, 0x0F, 0x0F, 0},        // inputs are analog microphones: reset value, stock never changes it here
            {0x345B, 0x02, 0x02, 0}, {0x31E1, 0xFF, 0x14, 0}, {0x31DF, 0x1F, 0x08, 0},
            {0x34D0, 0xFF, 0x55, 0}, {0x34D1, 0xFF, 0x44, 0}, {0x34D2, 0xFF, 0x11, 0}, {0x34D3, 0xFF, 0x00, 0}, {0x34D4, 0xFF, 0x00, 0},
            {0x306B, 0xE0, 0xE0, 0}, {0x306E, 0xE0, 0xE0, 0}, {0x3071, 0xE0, 0xE0, 0}, {0x3074, 0xE0, 0xE0, 0}, {0x308F, 0x01, 0x00, 0},
        };
        st = Run(steps, sizeof(steps) / sizeof(steps[0]));
        if (!LpassOk(st)) return st;
        uint8_t trim = 0;
        st = ReadByte(0x34CE, &trim);
        if (!LpassOk(st)) return st;
        st = Update(0x3103, 0x0E, static_cast<uint8_t>((trim & 7) << 1));
        if (!LpassOk(st)) return st;
        st = Verify(0x3103, 0xCE, static_cast<uint8_t>(0xC0 | (trim & 7) << 1));
        return LpassOk(st) ? Verify(0x3001, 0xC0, 0x80) : st;
    }

    // 2.75 V for each microphone. Reads the result back.
    LpassStatus EnableBias(uint32_t mics)
    {
        for (uint32_t i = 0; i < kWcdMicCount; ++i) {
            if (!(mics & (1u << i))) continue;
            const LpassStatus st = Update(kWcdMics[i].BiasReg, 0x3F, kWcdMicBiasCode);
            if (!LpassOk(st)) return st;
        }
        static constexpr Step steps[] = {
            {0x3409, 0xF0, 0xF0, 0}, {0x3408, 0x10, 0x10, 0}, {0x3417, 0x01, 0x01, 0},
            {0x306C, 0x01, 0x01, 0}, {0x306F, 0x01, 0x01, 0}, {0x3072, 0x01, 0x01, 0}, {0x3075, 0x01, 0x01, 0},
        };
        LpassStatus st = Run(steps, sizeof(steps) / sizeof(steps[0]));
        for (uint32_t i = 0; i < kWcdMicCount && LpassOk(st); ++i)
            if (mics & (1u << i)) st = Update(kWcdMics[i].BiasReg, 0xC0, 0x40);
        if (!LpassOk(st)) return st;
        delay_.SleepMs(1);
        for (uint32_t i = 0; i < kWcdMicCount && LpassOk(st); ++i)
            if (mics & (1u << i)) st = Verify(kWcdMics[i].BiasReg, 0xFF, 0x40 | kWcdMicBiasCode);
        return st;
    }

    // Converters in the low-power mode of the stock paths.
    LpassStatus EnableConverters(uint32_t mics, uint32_t gain)
    {
        if (!mics || (mics & ~kMicAll) || gain > kWcdMaxGain) return LpassStatus::InvalidParameter;
        const uint8_t code = static_cast<uint8_t>(gain);
        if (mics & kMicAmic1) {
            // Stock writes 0x300E from its register cache, which has bit 5 set.
            const Step steps[] = {
                {0x300E, 0x3F, static_cast<uint8_t>(0x20 | code), 0}, {0x3127, 0x10, 0x00, 0}, {0x3408, 0x08, 0x08, 0}, {0x3408, 0x10, 0x10, 0}, {0x3457, 0x02, 0x02, 0}, {0x3457, 0x01, 0x00, 0},
                {0x300F, 0x40, 0x40, 0}, {0x3410, 0x0F, 0x05, 0}, {0x3409, 0x10, 0x10, 0}, {0x300F, 0x40, 0x00, 0},
            };
            LpassStatus st = Run(steps, sizeof(steps) / sizeof(steps[0]));
            if (LpassOk(st)) st = Verify(0x300E, 0x3F, 0x20 | code);
            if (LpassOk(st)) st = Verify(0x3410, 0x0F, 0x05);
            if (!LpassOk(st)) return st;
        }
        if (mics & kMicAmic3) {
            // 0x3127: ADC2 takes AMIC3 instead of AMIC2, no HDR pair with ADC1.
            const Step steps[] = {
                {0x300F, 0x1F, code, 0}, {0x3127, 0x90, 0x80, 0}, {0x3408, 0x08, 0x08, 0}, {0x3408, 0x10, 0x10, 0},
                {0x3457, 0x02, 0x02, 0}, {0x3457, 0x01, 0x00, 0},
                {0x300F, 0x20, 0x20, 0}, {0x3410, 0xF0, 0x50, 0}, {0x3409, 0x20, 0x20, 0}, {0x300F, 0x20, 0x00, 0},
            };
            LpassStatus st = Run(steps, sizeof(steps) / sizeof(steps[0]));
            if (LpassOk(st)) st = Verify(0x300F, 0x1F, code);
            if (LpassOk(st)) st = Verify(0x3127, 0x90, 0x80);
            if (LpassOk(st)) st = Verify(0x3410, 0xF0, 0x50);
            if (!LpassOk(st)) return st;
        }
        if (mics & kMicAmic5) {
            const Step steps[] = {
                {0x3011, 0x1F, code, 0}, {0x3127, 0x20, 0x00, 0}, {0x3408, 0x08, 0x08, 0}, {0x3408, 0x10, 0x10, 0},
                {0x3457, 0x02, 0x02, 0}, {0x3457, 0x01, 0x00, 0},
                {0x3011, 0x20, 0x20, 0}, {0x3411, 0xF0, 0x50, 0}, {0x3409, 0x80, 0x80, 0}, {0x3011, 0x20, 0x00, 0},
            };
            LpassStatus st = Run(steps, sizeof(steps) / sizeof(steps[0]));
            if (LpassOk(st)) st = Verify(0x3011, 0x1F, code);
            if (LpassOk(st)) st = Verify(0x3411, 0xF0, 0x50);
            if (!LpassOk(st)) return st;
        }
        return LpassStatus::Ok;
    }

    // Data ports on both sides. The new setup is written to the inactive bank, made active,
    // and copied to the other bank. Always at 9.6 MHz: the port parameters of AMIC5 are only
    // right for this clock, and one setup for all combinations is the one that gets tested.
    LpassStatus EnablePorts(uint32_t mics)
    {
        if (!mics || (mics & ~kMicAll)) return LpassStatus::InvalidParameter;
        portsOn_ = true;                    // whatever happens from here on has to be undone
        SwrPort ports[2];
        const uint32_t count = Select(mics, ports);
        const uint32_t bank = swr_.ActiveBank() ^ 1;
        swr_.ClearErrors();
        LpassStatus st = SetFullClock(bank);
        if (LpassOk(st)) st = swr_.SetHostClockDiv2(bank);
        if (LpassOk(st)) st = swr_.SetPorts(bank, device_, ports, count, true);
        if (LpassOk(st)) st = swr_.SwitchBank(bank, kSwrFrame9M6);
        if (LpassOk(st)) st = swr_.SetPorts(bank ^ 1, device_, ports, count, true);
        if (LpassOk(st)) st = SetFullClock(bank ^ 1);
        return LpassOk(st) ? swr_.CheckErrors() : st;
    }

    LpassStatus DisablePorts()
    {
        if (!portsOn_) return LpassStatus::Ok;
        portsOn_ = false;
        const uint32_t bank = swr_.ActiveBank() ^ 1;
        LpassStatus st = SetFullClock(bank);
        if (LpassOk(st)) st = swr_.SetPorts(bank, device_, kWcdMicPorts, 2, false);
        if (LpassOk(st)) st = swr_.SwitchBank(bank, kSwrFrameIdle);
        if (LpassOk(st)) st = swr_.SetPorts(bank ^ 1, device_, kWcdMicPorts, 2, false);
        return LpassOk(st) ? SetFullClock(bank ^ 1) : st;
    }

    // Converters and bias off, for all microphones.
    LpassStatus DisableAnalog()
    {
        static constexpr Step steps[] = {
            {0x3410, 0xFF, 0x00, 0}, {0x3411, 0xF0, 0x00, 0}, {0x3409, 0xB0, 0x00, 0}, {0x3408, 0x10, 0x00, 0}, {0x3408, 0x08, 0x00, 0},
            {0x3022, 0xC0, 0x00, 0}, {0x3025, 0xC0, 0x00, 0}, {0x3026, 0xC0, 0x00, 0},
        };
        return Run(steps, sizeof(steps) / sizeof(steps[0]));
    }

    // -----------------------------------------------------------------------------------------
    // Headphone output (HPHL/HPHR) — written over the TX SoundWire master.
    // Prerequisite: PM7325 L17 (cdc-vdd-buck, 1.8 V, SID 1 page 0xD100) MUST be enabled!
    // -----------------------------------------------------------------------------------------

    // The 5 headphone-only init registers verified from stock wcd938x_dlkm.ko (wcd938x_init_reg).
    LpassStatus InitHeadphones()
    {
        static constexpr Step steps[] = {
            {0x3132, 0xF0, 0x00, 0},
            {0x3140, 0x1F, 0x15, 0},
            {0x3141, 0x1F, 0x15, 0},
            {0x30DD, 0xC0, 0x80, 0},
            {0x30E2, 0xC0, 0xC0, 0},
        };
        return Run(steps, sizeof(steps) / sizeof(steps[0]));
    }

    // Bring up HPHL/HPHR: HPH init -> Class-H RX supplies (0x3008) -> pop-suppression ramp
    // (0x30CC) -> RDACs + analog gain (0x30D3/0x30D6, default 16) -> PA enable (0x3009) + 20 ms.
    LpassStatus EnableHeadphones(uint32_t gain = kWcdHphDefaultGain)
    {
        if (gain > kWcdHphMaxGain) return LpassStatus::InvalidParameter;
        LpassStatus st = InitHeadphones();
        if (!LpassOk(st)) return st;
        const uint8_t code = static_cast<uint8_t>(gain);
        const Step steps[] = {
            {wcdreg::kAnaRxSupplies, 0xFF, 0xCB, 0},                        // Class-H VPOS/VNEG buck supplies
            {wcdreg::kHphCnpWgCtl,   0xFF, 0x5A, 0},                        // pop-suppression CNP ramp generator
            {wcdreg::kHphLEn,        0x9F, static_cast<uint8_t>(0x80 | code), 0},  // HPHL RDAC + gain
            {wcdreg::kHphREn,        0x9F, static_cast<uint8_t>(0x80 | code), 0},  // HPHR RDAC + gain
            {wcdreg::kAnaHph,        0xE0, 0xE0, kWcdHphRampMs},            // HPHL_EN | HPHR_EN | REF_EN + 20 ms ramp
        };
        st = Run(steps, sizeof(steps) / sizeof(steps[0]));
        if (LpassOk(st)) st = Verify(wcdreg::kHphLEn, 0x9F, 0x80 | code);
        if (LpassOk(st)) st = Verify(wcdreg::kHphREn, 0x9F, 0x80 | code);
        if (LpassOk(st)) st = Verify(wcdreg::kAnaHph, 0xE0, 0xE0);
        if (LpassOk(st)) hphOn_ = true;
        return st;
    }

    // Strict reverse-order teardown: PAs off + 20 ms -> RDACs off -> Class-H supplies off.
    LpassStatus DisableHeadphones()
    {
        hphOn_ = false;
        static constexpr Step steps[] = {
            {wcdreg::kAnaHph,        0xE0, 0x00, kWcdHphRampMs},            // HPHL/HPHR PA + REF off + 20 ms ramp
            {wcdreg::kHphLEn,        0x80, 0x00, 0},                        // HPHL RDAC off
            {wcdreg::kHphREn,        0x80, 0x00, 0},                        // HPHR RDAC off
            {wcdreg::kAnaRxSupplies, 0xFF, 0x00, 0},                        // Class-H RX supplies off
        };
        return Run(steps, sizeof(steps) / sizeof(steps[0]));
    }

    bool HeadphonesEnabled() const { return hphOn_; }

    // -----------------------------------------------------------------------------------------
    // USB-C Headset Microphone (AMIC2 -> ADC2 MUX=INP2, BIAS2 0x3023 = 0x22 -> 2.70 V)
    // Routed on DP1 ch2 (SWRM_TX1_CH2 -> SWR_MIC1 -> DEC0 on 0xB039 or DEC1 on 0xB037).
    // -----------------------------------------------------------------------------------------

    LpassStatus EnableHeadsetMicBias()
    {
        LpassStatus st = Update(wcdreg::kMicBias2, 0x3F, static_cast<uint8_t>(kWcdHsMicBiasCode));
        if (!LpassOk(st)) return st;
        static constexpr Step steps[] = {
            {0x3409, 0xF0, 0xF0, 0}, {0x3408, 0x10, 0x10, 0}, {0x3417, 0x01, 0x01, 0},
            {0x306C, 0x01, 0x01, 0}, {0x306F, 0x01, 0x01, 0}, {0x3072, 0x01, 0x01, 0}, {0x3075, 0x01, 0x01, 0},
            {wcdreg::kMicBias2, 0xC0, 0x40, 1},
        };
        st = Run(steps, sizeof(steps) / sizeof(steps[0]));
        return LpassOk(st) ? Verify(wcdreg::kMicBias2, 0xFF, 0x40 | kWcdHsMicBiasCode) : st;
    }

    LpassStatus DisableHeadsetMicBias()
    {
        return Update(wcdreg::kMicBias2, 0xC0, 0x00);
    }

    LpassStatus EnableHeadsetMicConverter(uint32_t gain)
    {
        if (gain > kWcdMaxGain) return LpassStatus::InvalidParameter;
        const uint8_t code = static_cast<uint8_t>(gain);
        // 0x3127 bit 7 = 0 selects INP2 (AMIC2) instead of INP3 (AMIC3), bit 4 = 0 (NO_HDR12).
        const Step steps[] = {
            {0x300F, 0x1F, code, 0}, {0x3127, 0x90, 0x00, 0}, {0x3408, 0x08, 0x08, 0}, {0x3408, 0x10, 0x10, 0},
            {0x3457, 0x02, 0x02, 0}, {0x3457, 0x01, 0x00, 0},
            {0x300F, 0x20, 0x20, 0}, {0x3410, 0xF0, 0x50, 0}, {0x3409, 0x20, 0x20, 0}, {0x300F, 0x20, 0x00, 0},
        };
        LpassStatus st = Run(steps, sizeof(steps) / sizeof(steps[0]));
        if (LpassOk(st)) st = Verify(0x300F, 0x1F, code);
        if (LpassOk(st)) st = Verify(0x3127, 0x90, 0x00);
        if (LpassOk(st)) st = Verify(0x3410, 0xF0, 0x50);
        return st;
    }

    // Enables TX DP1 ch2 (SWRM_TX1_CH2 -> SWR_MIC1) for AMIC2 headset mic.
    LpassStatus EnableHeadsetMicPort() { return EnablePorts(kMicAmic3); }

    LpassStatus DisableHeadsetMicAnalog()
    {
        static constexpr Step steps[] = {
            {0x3410, 0xF0, 0x00, 0}, {0x3409, 0x20, 0x00, 0}, {wcdreg::kMicBias2, 0xC0, 0x00, 0},
        };
        return Run(steps, sizeof(steps) / sizeof(steps[0]));
    }

    // -----------------------------------------------------------------------------------------
    // MBHC (0x3014..0x3019) 3-pole vs 4-pole CTIA vs 4-pole OMTP classifier.
    // Drives FSA4480 MIC/GND swap automatically when OMTP / flipped-SBU polarity is detected.
    // -----------------------------------------------------------------------------------------
    template <class Fsa>
    LpassStatus ClassifyHeadset(Fsa& fsa, HeadsetJackType* outType, uint8_t* outResult3 = nullptr)
    {
        if (!outType) return LpassStatus::InvalidParameter;
        *outType = HeadsetJackType::None;
        if (outResult3) *outResult3 = 0;

        // 1. Switch FSA4480 to CTIA / normal audio polarity first.
        if (!FsaOk(fsa.SetMode(FsaMode::AudioCtia))) return LpassStatus::BusError;

        // 2. Enable MIC BIAS2 (2.70 V) and MBHC electrical detection.
        LpassStatus st = EnableHeadsetMicBias();
        if (!LpassOk(st)) return st;
        st = Update(wcdreg::kMbhcElect, 0x03, 0x03);
        if (!LpassOk(st)) {
            (void)DisableHeadsetMicBias();
            return st;
        }
        delay_.SleepMs(kWcdMbhcSettleMs);

        uint8_t r1 = 0, r2 = 0, r3 = 0;
        st = ReadMbhcResults(&r1, &r2, &r3);
        if (!LpassOk(st)) {
            (void)Update(wcdreg::kMbhcElect, 0x03, 0x00);
            (void)DisableHeadsetMicBias();
            return st;
        }
        if (outResult3) *outResult3 = r3;

        // Case 1: Valid mic bias voltage on CTIA polarity -> 4-pole CTIA headset.
        if (IsMbhcMicValid(r3)) {
            (void)Update(wcdreg::kMbhcElect, 0x03, 0x00);
            *outType = HeadsetJackType::Headset4PoleCtia;
            return LpassStatus::Ok;
        }

        // Case 2: Shorted to GND -> swap MIC/GND on FSA4480 (OMTP) and re-sample.
        if (!FsaOk(fsa.SwapMicGnd())) {
            (void)Update(wcdreg::kMbhcElect, 0x03, 0x00);
            (void)DisableHeadsetMicBias();
            return LpassStatus::BusError;
        }
        delay_.SleepMs(kWcdMbhcSettleMs);
        st = ReadMbhcResults(&r1, &r2, &r3);
        (void)Update(wcdreg::kMbhcElect, 0x03, 0x00);
        if (!LpassOk(st)) {
            (void)DisableHeadsetMicBias();
            return st;
        }
        if (outResult3) *outResult3 = r3;

        if (IsMbhcMicValid(r3)) {
            *outType = HeadsetJackType::Headset4PoleOmtp;
            return LpassStatus::Ok;
        }

        // Case 3: Shorted on both polarities -> 3-pole TRS headphones (no mic).
        (void)DisableHeadsetMicBias();
        if (!FsaOk(fsa.SetMode(FsaMode::AudioCtia))) return LpassStatus::BusError;
        *outType = HeadsetJackType::Headphones3Pole;
        return LpassStatus::Ok;
    }

    LpassStatus ReadMbhcResults(uint8_t* r1, uint8_t* r2, uint8_t* r3)
    {
        LpassStatus st = ReadByte(wcdreg::kMbhcResult1, r1);
        if (LpassOk(st)) st = ReadByte(wcdreg::kMbhcResult2, r2);
        if (LpassOk(st)) st = ReadByte(wcdreg::kMbhcResult3, r3);
        return st;
    }

    static constexpr bool IsMbhcMicValid(uint8_t result3)
    {
        return result3 >= kWcdMbhcMicMinCode && result3 <= kWcdMbhcMicMaxCode;
    }

private:
    struct Step { uint16_t Reg; uint8_t Mask, Value, DelayMs; };

    static uint32_t Select(uint32_t mics, SwrPort (&ports)[2])
    {
        uint32_t count = 0;
        for (uint32_t p = 0; p < 2; ++p) {
            uint8_t channels = 0;
            for (uint32_t i = 0; i < kWcdMicCount; ++i)
                if ((mics & (1u << i)) && kWcdMics[i].Port == p) channels |= kWcdMics[i].ChannelMask;
            if (!channels) continue;
            ports[count] = kWcdMicPorts[p];
            ports[count].MasterMask = channels;
            ports[count++].SlaveMask = channels;
        }
        return count;
    }
    // One nibble per bank: 0 = 9.6 MHz, 1 = 4.8 MHz.
    LpassStatus SetFullClock(uint32_t bank) { return Update(0x3405, static_cast<uint8_t>(0x0F << (4 * bank)), 0); }
    LpassStatus Update(uint32_t reg, uint8_t mask, uint8_t value)
    {
        if (!device_) return LpassStatus::NotEnumerated;
        uint32_t old = 0;
        if (mask != 0xFF) {
            const LpassStatus st = swr_.ReadReg(device_, reg, &old);
            if (!LpassOk(st)) return st;
        }
        return swr_.WriteReg(device_, reg, (old & ~static_cast<uint32_t>(mask)) | (value & mask));
    }
    LpassStatus Verify(uint32_t reg, uint8_t mask, uint32_t value)
    {
        uint8_t got = 0;
        const LpassStatus st = ReadByte(reg, &got);
        if (!LpassOk(st)) return st;
        return ((got ^ value) & mask) == 0 ? LpassStatus::Ok : LpassStatus::VerifyFailed;
    }
    LpassStatus Run(const Step* steps, uint32_t count)
    {
        for (uint32_t i = 0; i < count; ++i) {
            const LpassStatus st = Update(steps[i].Reg, steps[i].Mask, steps[i].Value);
            if (!LpassOk(st)) return st;
            if (steps[i].DelayMs) delay_.SleepMs(steps[i].DelayMs);
        }
        return LpassStatus::Ok;
    }

    Swr& swr_;
    Delay& delay_;
    uint32_t device_ = 0;
    bool portsOn_ = false;
    bool hphOn_ = false;
};

// The reset line on GPIO83 of the main TLMM. Mmio as for TlmmAudioPins: offsets from
// kTlmmPhysBase, no LPASS, so it works without votes.
template <class Mmio>
class WcdResetPin {
public:
    explicit WcdResetPin(Mmio& mmio) : mmio_(mmio) {}

    bool Save()
    {
        if (saved_) return true;
        ctl_ = mmio_.Read32(TlmmCtlOffset(kPinWcdReset));
        io_ = mmio_.Read32(TlmmIoOffset(kPinWcdReset));
        saved_ = ctl_ != 0xFFFFFFFFu;               // unmapped or blocked window
        return saved_;
    }
    // Low is reset. Keep it for at least kResetHoldUs. False: the pin did not take the setup.
    bool SetRunning(bool running)
    {
        if (!Save()) return false;
        // Latch the level first, so that enabling the output cannot glitch.
        const uint32_t io = mmio_.Read32(TlmmIoOffset(kPinWcdReset));
        mmio_.Write32(TlmmIoOffset(kPinWcdReset), running ? (io | kTlmmIoOut) : (io & ~kTlmmIoOut));
        const uint32_t ctl = mmio_.Read32(TlmmCtlOffset(kPinWcdReset));
        mmio_.Write32(TlmmCtlOffset(kPinWcdReset), (ctl & ~kTlmmCtlManaged) | kWcdResetCtl);
        return (mmio_.Read32(TlmmCtlOffset(kPinWcdReset)) & kTlmmCtlManaged) == kWcdResetCtl &&
               ((mmio_.Read32(TlmmIoOffset(kPinWcdReset)) & kTlmmIoOut) != 0) == running;
    }
    void Restore()
    {
        if (!saved_) return;
        saved_ = false;
        const bool output = (ctl_ & (1u << 9)) != 0;
        if (output) mmio_.Write32(TlmmIoOffset(kPinWcdReset), io_);
        mmio_.Write32(TlmmCtlOffset(kPinWcdReset), ctl_);
        if (!output) mmio_.Write32(TlmmIoOffset(kPinWcdReset), io_);
        (void)mmio_.Read32(TlmmCtlOffset(kPinWcdReset));
    }

    static constexpr uint32_t kResetHoldUs = 50;    // at least 20

private:
    Mmio& mmio_;
    uint32_t ctl_ = 0;
    uint32_t io_ = 0;
    bool saved_ = false;
};

#if defined(_WDMDDK_)
// Maps the page of GPIO83 only.
class WcdResetMmio {
public:
    WcdResetMmio() = default;
    ~WcdResetMmio() { Unmap(); }
    WcdResetMmio(const WcdResetMmio&) = delete;
    WcdResetMmio& operator=(const WcdResetMmio&) = delete;

    NTSTATUS Map(bool writable)
    {
        Unmap();
        PHYSICAL_ADDRESS address;
        address.QuadPart = static_cast<LONGLONG>(kTlmmPhysBase) + TlmmCtlOffset(kPinWcdReset);
        base_ = static_cast<uint8_t*>(MmMapIoSpaceEx(address, kTlmmPinStride, (writable ? PAGE_READWRITE : PAGE_READONLY) | PAGE_NOCACHE));
        writable_ = writable;
        return base_ ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
    }
    void Unmap()
    {
        if (base_) MmUnmapIoSpace(base_, kTlmmPinStride);
        base_ = nullptr;
    }
    uint32_t Read32(uint32_t offset)
    {
        volatile ULONG* reg = Reg(offset);
        return reg ? READ_REGISTER_ULONG(reg) : 0xFFFFFFFFu;
    }
    void Write32(uint32_t offset, uint32_t value)
    {
        volatile ULONG* reg = Reg(offset);
        if (reg && writable_) WRITE_REGISTER_ULONG(reg, value);
    }

private:
    volatile ULONG* Reg(uint32_t offset)
    {
        const uint32_t inPage = offset - TlmmCtlOffset(kPinWcdReset);
        return base_ && inPage < kTlmmPinStride ? reinterpret_cast<volatile ULONG*>(base_ + inPage) : nullptr;
    }
    uint8_t* base_ = nullptr;
    bool writable_ = false;
};
#endif

} // namespace audio
} // namespace epi
