// SPDX-License-Identifier: MIT
//
// Speaker protection for the two micro speakers. The one of the ADSP is not active, so
// the driver has its own, behind the volume and in front of the amplifiers:
//
//   1. High-pass, 2nd-order Butterworth, 180 Hz. Below the resonance a small speaker
//      moves far without making sound; this keeps the cone inside its travel.
//   2. Thermal governor. A leaky integrator of the signal energy stands for the
//      temperature of the voice coils. Load 1.0 is what kRatedDbfs of RMS level reaches
//      in the long run. Above it both channels are turned down, kCutPerLoad per unit.
//   3. Peak limiter. Follows a peak at once, holds, and lets go exponentially.
//
// The governor and the limiter use one gain for both channels, so the balance never moves.
//
// The model and its numbers are chosen, not measured: no data sheet of the speakers is
// at hand, and nothing reads the real temperature or excursion.
//
// Integer code only at run time; every coefficient and table is computed by the compiler.
// No waits, no locks, no paged data: any IRQL. One caller at a time.
#pragma once
#include "epi_pcm.hxx"

extern "C" __int64 __mulh(__int64, __int64);
#pragma intrinsic(__mulh)

namespace epi {
namespace audio {

constexpr double kHighPassHz = 180.0;
constexpr double kRatedDbfs = -9.0;             // RMS level that a coil may take for ever
constexpr double kHeatSeconds = 3.0;
constexpr double kCoolSeconds = 5.5;
constexpr UINT32 kCutPerLoad = 3000;            // milli-dB for each unit of load above 1.0
constexpr UINT32 kCutMax = 9000;
constexpr UINT32 kThermalFrames = kSampleRate / 100;        // one update every 10 ms
constexpr double kLimiterDbfs = -1.0;
constexpr double kReleaseSeconds = 0.1;
constexpr UINT32 kHoldFrames = kSampleRate / 200;           // 5 ms: no ripple between the peaks of a tone

namespace protectdetail {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLn10 = 2.30258509299404568402;

constexpr double Exp(double x)                  // small |x| only, see ExpAny
{
    double term = 1.0, sum = 1.0;
    for (int n = 1; n < 24; ++n) {
        term *= x / n;
        sum += term;
    }
    return sum;
}
constexpr double ExpAny(double x)
{
    const double part = Exp(x / 16);
    double result = 1.0;
    for (int i = 0; i < 16; ++i) result *= part;
    return result;
}
constexpr double Db(double db) { return ExpAny(db * kLn10 / 20.0); }        // amplitude
constexpr double Tan(double x)
{
    double sine = 0, cosine = 0, term = 1.0;
    for (int n = 0; n < 20; ++n) {
        const double sign = (n / 2) % 2 ? -1.0 : 1.0;
        if (n % 2) sine += sign * term;
        else cosine += sign * term;
        term *= x / (n + 1);
    }
    return sine / cosine;
}

// Gains are Q30, so that a filtered sample of up to four times full scale times a gain
// fits into 64 bits.
constexpr UINT32 kGainBits = 30;
constexpr INT64 kUnity = 1ll << kGainBits;

// High-pass
//   y0 = b0 * (x0 - 2 x1 + x2) + 2 y1 - y2 - d1 * y1 + d2 * y2
// d1 and d2 are the small distances of the usual coefficients from -2 and 1. Computing
// with them keeps the precision that a pole this close to 1 needs. The outputs in the
// recursion carry kStateBits more bits than a sample.
constexpr UINT32 kStateBits = 16;
constexpr UINT32 kInputBits = 29;
constexpr double kK = Tan(kPi * kHighPassHz / kSampleRate);
constexpr double kSqrt2 = 1.41421356237309504880;
constexpr double kNorm = 1.0 / (1.0 + kSqrt2 * kK + kK * kK);
constexpr double kTwo64 = 18446744073709551616.0;
constexpr INT64 kB0 = static_cast<INT64>(kNorm * (1ll << kInputBits) + 0.5);
constexpr INT64 kD1 = static_cast<INT64>(kNorm * (2.0 * kSqrt2 * kK + 4.0 * kK * kK) * kTwo64);
constexpr INT64 kD2 = static_cast<INT64>(kNorm * (2.0 * kSqrt2 * kK) * kTwo64);

// The largest possible output for inputs within full scale: the sum of the magnitudes of
// the impulse response.
constexpr double WorstGain()
{
    const double d1 = kNorm * (2.0 * kSqrt2 * kK + 4.0 * kK * kK), d2 = kNorm * 2.0 * kSqrt2 * kK;
    double y1 = 0, y2 = 0, sum = 0;
    for (int n = 0; n < 6000; ++n) {
        const double x = n == 0 ? 1.0 : n == 1 ? -2.0 : n == 2 ? 1.0 : 0.0;
        const double y = kNorm * x + (2.0 - d1) * y1 - (1.0 - d2) * y2;
        sum += y < 0 ? -y : y;
        y2 = y1;
        y1 = y;
    }
    return sum;
}
static_assert(WorstGain() < 3.9, "a filtered sample must stay below 2^33");

struct HighPass {
    INT64 X1, X2;
    INT64 Y1, Y2;                               // sample << kStateBits

    INT64 Next(INT64 x)
    {
        const INT64 y = (((x - 2 * X1 + X2) * kB0) >> (kInputBits - kStateBits)) + 2 * Y1 - Y2 - __mulh(Y1, kD1) + __mulh(Y2, kD2);
        X2 = X1;
        X1 = x;
        Y2 = Y1;
        Y1 = y;
        return (y + (1ll << (kStateBits - 1))) >> kStateBits;
    }
};

// Thermal model. Loads are Q24, 1.0 = rated.
constexpr UINT32 kLoadBits = 24;
constexpr INT64 kLoadOne = 1ll << kLoadBits;
constexpr INT64 kHeatRate = static_cast<INT64>((1.0 - ExpAny(-(static_cast<double>(kThermalFrames) / kSampleRate) / kHeatSeconds)) * 2147483648.0);
constexpr INT64 kCoolRate = static_cast<INT64>((1.0 - ExpAny(-(static_cast<double>(kThermalFrames) / kSampleRate) / kCoolSeconds)) * 2147483648.0);
// Samples are squared after a shift by 8: full scale is 2^46. The mean loses 20 bits
// before the multiplication and 26 after it.
constexpr INT64 kLoadScale = static_cast<INT64>(1.0 / (Db(kRatedDbfs) * Db(kRatedDbfs)) * static_cast<double>(kLoadOne));

// 0.25 dB steps, interpolated in between: exact to about 0.001 dB.
constexpr UINT32 kCutStep = 250;                // milli-dB
constexpr UINT32 kCutSteps = 160;               // 40 dB
struct CutTable { INT64 Q30[kCutSteps + 1]; };
constexpr CutTable MakeCutTable()
{
    CutTable t{};
    const double step = Db(-0.25);
    double level = static_cast<double>(kUnity);
    for (UINT32 i = 0; i <= kCutSteps; ++i) {
        t.Q30[i] = static_cast<INT64>(level + 0.5);
        level *= step;
    }
    return t;
}
inline constexpr CutTable kCut = MakeCutTable();

constexpr INT64 CutToGain(UINT32 milliDb)
{
    if (milliDb >= kCutStep * kCutSteps) return kCut.Q30[kCutSteps];
    const INT64 high = kCut.Q30[milliDb / kCutStep];
    const INT64 low = kCut.Q30[milliDb / kCutStep + 1];
    return high - (high - low) * (milliDb % kCutStep) / kCutStep;
}
constexpr UINT32 GainToCut(INT64 gain)
{
    if (gain >= kUnity) return 0;
    UINT32 i = 0;
    while (i < kCutSteps && gain < kCut.Q30[i + 1]) ++i;
    if (i == kCutSteps) return kCutStep * kCutSteps;
    return i * kCutStep + static_cast<UINT32>((kCut.Q30[i] - gain) * kCutStep / (kCut.Q30[i] - kCut.Q30[i + 1]));
}

constexpr INT64 kLimiterPeak = static_cast<INT64>(Db(kLimiterDbfs) * 2147483647.0);
constexpr INT64 kReleaseRate = static_cast<INT64>((1.0 - ExpAny(-1.0 / (kReleaseSeconds * kSampleRate))) * 1099511627776.0);    // Q40

static_assert(kLoadScale > 7 * kLoadOne && kLoadScale < 8 * kLoadOne, "-9 dBFS");
static_assert(kLimiterPeak > 1913900000 && kLimiterPeak < 1914000000, "-1 dBFS");
static_assert(kHeatRate > kCoolRate && kCoolRate > 0 && kReleaseRate > 0, "rates");

} // namespace protectdetail

struct ProtectStats {
    bool Enabled;
    UINT32 LimiterHits;             // frames whose peak was above the limiter threshold
    UINT32 ThermalPeakPermille;     // 1000: rated load
    UINT32 MaxCutMilliDb;           // governor and limiter together, without volume and high-pass
};

class SpeakerProtector {
public:
    // Start of a session: cold coils, empty filters, new statistics. `ceiling` is the
    // Q31 gain limit of the stream (CeilingGain); no output sample passes it.
    void Reset(bool enable, INT32 ceiling)
    {
        *this = SpeakerProtector{};
        enabled_ = enable;
        peak_ = ceiling < protectdetail::kLimiterPeak ? ceiling : protectdetail::kLimiterPeak;
    }

    // Stereo frames in place. Does nothing when disabled.
    void Process(INT32* samples, UINT32 frames)
    {
        if (!enabled_) return;
        for (UINT32 i = 0; i < frames; ++i, samples += kChannels) {
            const INT64 left = filter_[0].Next(samples[0]);
            const INT64 right = filter_[1].Next(samples[1]);
            AddEnergy(left, right);
            const INT64 gain = NextGain(Magnitude(left) > Magnitude(right) ? Magnitude(left) : Magnitude(right));
            samples[0] = Scale(left, gain);
            samples[1] = Scale(right, gain);
        }
    }

    // The stream was interrupted and silence is played instead: forget the signal, but
    // let the coils cool only as fast as they do.
    void Rest(UINT32 frames)
    {
        if (!enabled_) return;
        filter_[0] = {};
        filter_[1] = {};
        limiter_ = protectdetail::kUnity;
        hold_ = 0;
        while (frames--) {
            AddEnergy(0, 0);
            thermal_ += thermalStep_;
        }
    }

    ProtectStats Stats() const
    {
        ProtectStats stats = {};
        stats.Enabled = enabled_;
        stats.LimiterHits = hits_;
        stats.ThermalPeakPermille = static_cast<UINT32>((loadPeak_ * 1000) >> protectdetail::kLoadBits);
        stats.MaxCutMilliDb = protectdetail::GainToCut(lowest_);
        return stats;
    }

private:
    static constexpr INT64 Magnitude(INT64 v) { return v < 0 ? -v : v; }

    INT32 Scale(INT64 sample, INT64 gain) const
    {
        const INT64 value = (sample * gain) >> protectdetail::kGainBits;
        return static_cast<INT32>(value > peak_ ? peak_ : value < -peak_ ? -peak_ : value);     // rounding only
    }

    void AddEnergy(INT64 left, INT64 right)
    {
        left = Magnitude(left) >> 8;
        right = Magnitude(right) >> 8;
        if (left > kEnergyLimit) left = kEnergyLimit;       // the amplifier cannot give more
        if (right > kEnergyLimit) right = kEnergyLimit;
        energy_[0] += left * left;
        energy_[1] += right * right;
        if (++blockFrames_ == kThermalFrames) EndBlock();
    }

    // Each speaker has its own coil; the hotter one decides.
    void EndBlock()
    {
        using namespace protectdetail;
        INT64 hottest = 0;
        for (UINT32 c = 0; c < kChannels; ++c) {
            const INT64 target = ((energy_[c] / kThermalFrames >> 20) * kLoadScale) >> 26;
            const INT64 distance = target - load_[c];
            load_[c] += (distance * (distance > 0 ? kHeatRate : kCoolRate)) >> 31;
            energy_[c] = 0;
            if (load_[c] > hottest) hottest = load_[c];
        }
        blockFrames_ = 0;
        if (hottest > loadPeak_) loadPeak_ = hottest;
        INT64 cut = hottest > kLoadOne ? ((hottest - kLoadOne) * kCutPerLoad) >> kLoadBits : 0;
        if (cut > kCutMax) cut = kCutMax;
        // Reached over the next block. thermalGoal_ removes the rounding of the last one.
        thermal_ = thermalGoal_;
        thermalGoal_ = CutToGain(static_cast<UINT32>(cut));
        thermalStep_ = (thermalGoal_ - thermal_) / static_cast<INT64>(kThermalFrames);
    }

    // `peak` is below 2^33.
    INT64 NextGain(INT64 peak)
    {
        using namespace protectdetail;
        thermal_ += thermalStep_;
        const INT64 level = (peak * thermal_) >> kGainBits;
        INT64 allowed = kUnity;
        if (level > peak_) {
            allowed = (peak_ << kGainBits) / level;
            if (hits_ != 0xFFFFFFFF) ++hits_;
        }
        if (allowed < kUnity && allowed <= limiter_) {
            limiter_ = allowed;
            hold_ = kHoldFrames;
        } else if (hold_) {
            --hold_;
        } else if (limiter_ < kUnity) {
            limiter_ += (((kUnity - limiter_) * kReleaseRate) >> 40) + 1;       // + 1: arrives at unity
            if (limiter_ > allowed) limiter_ = allowed;
        }
        const INT64 gain = (thermal_ * limiter_) >> kGainBits;
        if (gain < lowest_) lowest_ = gain;
        return gain;
    }

    static constexpr INT64 kEnergyLimit = 1 << 23;

    bool enabled_ = false;
    INT64 peak_ = protectdetail::kLimiterPeak;
    protectdetail::HighPass filter_[kChannels] = {};
    INT64 energy_[kChannels] = {};
    INT64 load_[kChannels] = {};
    UINT32 blockFrames_ = 0;
    INT64 thermal_ = protectdetail::kUnity;
    INT64 thermalGoal_ = protectdetail::kUnity;
    INT64 thermalStep_ = 0;
    INT64 limiter_ = protectdetail::kUnity;
    UINT32 hold_ = 0;
    UINT32 hits_ = 0;
    INT64 loadPeak_ = 0;
    INT64 lowest_ = protectdetail::kUnity;
};

} // namespace audio
} // namespace epi
