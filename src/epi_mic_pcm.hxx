// SPDX-License-Identifier: MIT
//
// Sample path of the microphones: S16_LE from the ADSP to S16_LE for the client, with
// the volume and mute of Windows, an optional software boost, and level figures.
// Integer code only at run time.
#pragma once
#include "epi_pcm.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kMicGainMax = 20;                  // WCD938x converter, 1.5 dB per step
constexpr UINT32 kMicGainDefault = 18;              // 27 dB
constexpr UINT32 kMicBoostMaxDb = 30;
constexpr UINT32 kMicBoostDefaultDb = 6;

// The microphones of the phone, by the number of their codec input. AMIC5 is the only one
// that has recorded sound on the phone so far.
constexpr UINT32 kMicInputDefault = 5;
constexpr bool IsMicInput(UINT32 amic) { return amic == 1 || amic == 3 || amic == 5; }

namespace pcmdetail {
struct BoostTable { INT32 Q12[kMicBoostMaxDb + 1]; };
constexpr BoostTable MakeBoostTable()
{
    BoostTable t{};
    double level = 4096.0;
    for (UINT32 i = 0; i <= kMicBoostMaxDb; ++i) {
        t.Q12[i] = static_cast<INT32>(level + 0.5);
        level *= 1.1220184543019633;                // 10^(1/20)
    }
    return t;
}
inline constexpr BoostTable kBoost = MakeBoostTable();
static_assert(kBoost.Q12[0] == 4096 && kBoost.Q12[20] == 40960, "boost table");
} // namespace pcmdetail

// gain: Q31, at most 1. boost: Q12. A sample at full gain without boost does not change.
constexpr INT16 ScaleMicSample(INT16 sample, INT32 gain, INT32 boost)
{
    INT64 value = (static_cast<INT64>(sample) * gain) >> 15;                // Q16
    value = ((value * boost >> 12) + 0x8000) >> 16;
    return static_cast<INT16>(value > 32767 ? 32767 : value < -32768 ? -32768 : value);
}

// One channel to two, in place.
inline void DuplicateMono(INT16* samples, UINT32 frames)
{
    for (UINT32 i = frames; i--;) samples[2 * i] = samples[2 * i + 1] = samples[i];
}

// Peak and RMS of one channel, before volume and boost.
class MicMeter {
public:
    void Reset() { *this = MicMeter{}; }
    void Add(const INT16* samples, UINT32 count, UINT32 stride = 1)
    {
        for (UINT32 i = 0; i < count; ++i) {
            const INT32 s = samples[i * stride];
            const UINT32 magnitude = static_cast<UINT32>(s < 0 ? -s : s);
            if (magnitude > peak_) peak_ = magnitude;
            squares_ += static_cast<UINT64>(magnitude) * magnitude;
        }
        count_ += count;
        if (count_ >> 32) {                         // half a day: keep the ratio
            count_ >>= 1;
            squares_ >>= 1;
        }
    }
    UINT32 Peak() const { return peak_; }
    UINT32 Rms() const
    {
        const UINT64 mean = count_ ? squares_ / count_ : 0;
        UINT32 root = 0;
        for (UINT32 bit = 0x8000; bit; bit >>= 1)
            if (static_cast<UINT64>(root + bit) * (root + bit) <= mean) root += bit;
        return root;
    }

private:
    UINT32 peak_ = 0;
    UINT64 squares_ = 0;
    UINT64 count_ = 0;
};

// Volume, mute and boost for one period, in place. Mute is hard: from the first sample of
// the period that sees it on, everything is exactly 0. Volume changes and the way out of
// mute are ramps. `muted[c]` also covers the time in which the filters settle.
inline void ProcessMicPeriod(INT16* samples, UINT32 frames, UINT32 channels, GainRamp (&ramp)[kChannels],
                             const INT32 (&gain)[kChannels], const bool (&muted)[kChannels], INT32 boost)
{
    for (UINT32 c = 0; c < channels; ++c) {
        if (muted[c]) {
            ramp[c].Reset();
            for (UINT32 i = 0; i < frames; ++i) samples[channels * i + c] = 0;
            continue;
        }
        ramp[c].SetTarget(gain[c]);
        for (UINT32 i = 0; i < frames; ++i) {
            INT16& sample = samples[channels * i + c];
            sample = ScaleMicSample(sample, ramp[c].Next(), boost);
        }
    }
}

} // namespace audio
} // namespace epi
