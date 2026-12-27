// SPDX-License-Identifier: MIT
//
// Sample path of the speaker stream: S16_LE or S32_LE stereo in a cyclic buffer to
// S32_LE stereo in an ADSP period, with volume, ramps and the speaker ceiling.
//
// Integer code only at run time; the gain table is computed by the compiler.
//
// The ceiling is a part of the gain, not a limiter: a full-scale sample at 0 dB
// volume leaves at exactly the ceiling. The clamp behind it only guards against bugs.
#pragma once

namespace epi {
namespace audio {

constexpr UINT32 kSampleRate = 48000;
constexpr UINT32 kChannels = 2;
constexpr UINT32 kOutFrameBytes = kChannels * sizeof(INT32);
constexpr UINT32 kRampFrames = kSampleRate / 200;       // 5 ms, linear

// Windows volume: 1/65536 dB, here in steps of 0.5 dB. The lowest step is silence.
constexpr LONG kVolumeOneDb = 0x10000;
constexpr LONG kVolumeStep = kVolumeOneDb / 2;
constexpr LONG kVolumeMax = 0;
constexpr LONG kVolumeMin = -96 * kVolumeOneDb;
constexpr UINT32 kVolumeSteps = 192;

// Speaker ceiling in dB below full scale (0..48; default 12 dB conservative headroom
// since ADSP speaker protection is not active).
constexpr UINT32 kCeilingMinNegDb = 0;
constexpr UINT32 kCeilingMaxNegDb = 48;
constexpr UINT32 kCeilingDefaultNegDb = 12;
constexpr UINT32 ClampCeiling(UINT32 negDb)
{
    return negDb < kCeilingMinNegDb ? kCeilingMinNegDb : negDb > kCeilingMaxNegDb ? kCeilingMaxNegDb : negDb;
}

namespace pcmdetail {

constexpr UINT32 kGainSteps = kVolumeSteps + 2 * kCeilingMaxNegDb;
struct GainTable { INT32 Q31[kGainSteps + 1]; };        // index: attenuation in 0.5 dB

constexpr GainTable MakeGainTable()
{
    GainTable t{};
    double level = 2147483647.0;
    for (UINT32 i = 0; i <= kGainSteps; ++i) {
        t.Q31[i] = static_cast<INT32>(level);
        level *= 0.94406087628592338;                   // 10^(-1/40)
    }
    return t;
}
inline constexpr GainTable kGain = MakeGainTable();
static_assert(kGain.Q31[24] > 539400000 && kGain.Q31[24] < 539500000, "-12 dB");
static_assert(kGain.Q31[kGainSteps] > 0, "gain table");

} // namespace pcmdetail

// Nearest step of any 32-bit value, inside the range.
constexpr LONG QuantizeVolume(LONG level)
{
    if (level >= kVolumeMax) return kVolumeMax;
    if (level <= kVolumeMin) return kVolumeMin;
    return -(((-level + kVolumeStep / 2) / kVolumeStep) * kVolumeStep);
}

constexpr INT32 CeilingGain(UINT32 ceilingNegDb) { return pcmdetail::kGain.Q31[2 * ClampCeiling(ceilingNegDb)]; }

// Q31. Never above CeilingGain().
constexpr INT32 VolumeGain(LONG level, bool mute, UINT32 ceilingNegDb)
{
    const UINT32 step = static_cast<UINT32>(-QuantizeVolume(level) / kVolumeStep);
    if (mute || step >= kVolumeSteps) return 0;
    return pcmdetail::kGain.Q31[2 * ClampCeiling(ceilingNegDb) + step];
}

// The settings of the topology filter. Written by property handlers and read by the
// pump without a lock: each value stands alone.
struct VolumeState {
    volatile LONG Level[kChannels];
    volatile LONG Mute[kChannels];
};

// Linear gain ramp that ends exactly on its target.
class GainRamp {
public:
    void Reset() { *this = GainRamp{}; }
    void SetTarget(INT32 target)
    {
        if (target == target_) return;
        target_ = target;
        step_ = ((static_cast<INT64>(target) << kFraction) - now_) / static_cast<INT64>(kRampFrames);
        left_ = kRampFrames;
    }
    INT32 Next()
    {
        if (left_) {
            now_ += step_;
            if (--left_ == 0) now_ = static_cast<INT64>(target_) << kFraction;
        }
        return static_cast<INT32>(now_ >> kFraction);
    }
    INT32 Target() const { return target_; }

private:
    static constexpr UINT32 kFraction = 24;
    INT64 now_ = 0;
    INT64 step_ = 0;
    INT32 target_ = 0;
    UINT32 left_ = 0;
};

constexpr INT32 ScaleSample(INT32 sample, INT32 gain, INT32 ceiling)
{
    const INT64 value = (static_cast<INT64>(sample) * gain) >> 31;
    return static_cast<INT32>(value > ceiling ? ceiling : value < -static_cast<INT64>(ceiling) ? -static_cast<INT64>(ceiling) : value);
}

struct PcmRing {
    const UINT8* Base;
    UINT32 Bytes;                   // a multiple of the frame size
    UINT32 BitsPerSample;           // 16 or 32
};
constexpr UINT32 PcmFrameBytes(UINT32 bitsPerSample) { return kChannels * bitsPerSample / 8; }

// Reads `frames` frames from byte `offset` (frame aligned, inside the ring) and wraps
// at the end. `last` receives the last frame written.
inline void PcmConvert(const PcmRing& ring, UINT32 offset, UINT32 frames, GainRamp (&ramp)[kChannels], INT32 ceiling,
                       INT32* out, INT32 (&last)[kChannels])
{
    const UINT32 step = PcmFrameBytes(ring.BitsPerSample);
    for (UINT32 i = 0; i < frames; ++i) {
        for (UINT32 c = 0; c < kChannels; ++c) {
            const INT32 sample = ring.BitsPerSample == 16
                ? static_cast<INT32>(reinterpret_cast<const INT16*>(ring.Base + offset)[c]) * 65536
                : reinterpret_cast<const INT32*>(ring.Base + offset)[c];
            last[c] = ScaleSample(sample, ramp[c].Next(), ceiling);
            out[2 * i + c] = last[c];
        }
        offset += step;
        if (offset >= ring.Bytes) offset = 0;
    }
}

// The stream stopped, and what follows in the ring may be old data: lead the last
// frame to zero instead, then stay silent.
inline void PcmFadeOut(INT32* out, UINT32 frames, INT32 (&last)[kChannels])
{
    for (UINT32 i = 0; i < frames; ++i)
        for (UINT32 c = 0; c < kChannels; ++c)
            out[2 * i + c] = i < kRampFrames
                ? static_cast<INT32>(static_cast<INT64>(last[c]) * static_cast<INT64>(kRampFrames - 1 - i) / static_cast<INT64>(kRampFrames))
                : 0;
    for (UINT32 c = 0; c < kChannels; ++c) last[c] = 0;
}

inline void PcmSilence(INT32* out, UINT32 frames)
{
    for (UINT32 i = 0; i < kChannels * frames; ++i) out[i] = 0;
}

} // namespace audio
} // namespace epi
