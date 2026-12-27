// SPDX-License-Identifier: MIT
//
// Stereo test tone for the first playback: 48 kHz, two channels, S32_LE (Q31).
//   left  = slot 0 = 0x34, top speaker:    440.00 Hz (A4)
//   right = slot 1 = 0x35, bottom speaker: 554.37 Hz (C#5)
//
// Integer code only at run time; the tables are computed by the compiler. A sample
// depends only on its frame number, so the tone can be produced in any order.
#pragma once
#include "epi_tfa9873.hxx"                  // uint32_t etc. in kernel and host builds

namespace epi {
namespace audio {

constexpr uint32_t kToneRate = 48000;
constexpr uint32_t kToneLeftCentiHz = 44000;
constexpr uint32_t kToneRightCentiHz = 55437;
constexpr uint32_t kToneFadeFrames = kToneRate / 50;    // 20 ms, linear

constexpr uint32_t kToneMinMs = 100;
constexpr uint32_t kToneMaxMs = 5000;
constexpr uint32_t kToneDefaultMs = 1500;

// Peak level. The amplifiers run without the ADSP speaker protection, so the upper
// limit is not negotiable: ToneClampDb() is applied again inside StereoTone.
constexpr int32_t kToneMaxDb = -12;
constexpr int32_t kToneMinDb = -60;
constexpr int32_t kToneDefaultDb = -24;

constexpr int32_t ToneClampDb(int32_t db) { return db > kToneMaxDb ? kToneMaxDb : db < kToneMinDb ? kToneMinDb : db; }
constexpr uint32_t ToneClampMs(uint32_t ms) { return ms < kToneMinMs ? kToneMinMs : ms > kToneMaxMs ? kToneMaxMs : ms; }

namespace tonedetail {

constexpr uint32_t kSteps = 256;            // per quarter wave; linear interpolation: error below -100 dBFS

struct Tables {
    int32_t Sine[kSteps + 2];               // one extra entry, so that the peak can be interpolated too
    int32_t Peak[kToneMaxDb - kToneMinDb + 1];  // Q31, index: kToneMaxDb - dB
};

constexpr double SineOf(double x)           // 0 <= x <= pi/2
{
    double term = x;
    double sum = x;
    for (int n = 1; n < 12; ++n) {
        term *= -x * x / ((2.0 * n) * (2.0 * n + 1.0));
        sum += term;
    }
    return sum;
}

constexpr Tables MakeTables()
{
    Tables t{};
    for (uint32_t i = 0; i <= kSteps; ++i)
        t.Sine[i] = static_cast<int32_t>(SineOf(1.5707963267948966 * i / kSteps) * 2147483647.0);
    t.Sine[kSteps + 1] = t.Sine[kSteps];
    double level = 2147483647.0;
    for (int32_t db = 0; db >= kToneMinDb; --db) {
        if (db <= kToneMaxDb) t.Peak[kToneMaxDb - db] = static_cast<int32_t>(level);
        level *= 0.89125093813374552;       // 10^(-1/20)
    }
    return t;
}

inline constexpr Tables kTables = MakeTables();
static_assert(kTables.Sine[0] == 0 && kTables.Sine[kSteps] > 2147483000, "sine table");
static_assert(kTables.Peak[0] > 539400000 && kTables.Peak[0] < 539500000, "-12 dBFS");

constexpr uint32_t PhaseStep(uint32_t centiHz)
{
    return static_cast<uint32_t>(((static_cast<unsigned long long>(centiHz) << 32) + kToneRate * 50ull) / (kToneRate * 100ull));
}

// A full turn is 2^32.
constexpr int32_t Sine(uint32_t phase)
{
    uint32_t position = phase & 0x3FFFFFFFu;
    if (phase & 0x40000000u) position = 0x40000000u - position;
    const uint32_t index = position >> 22;
    const long long low = kTables.Sine[index];
    const long long high = kTables.Sine[index + 1];
    const int32_t value = static_cast<int32_t>(low + (((high - low) * static_cast<long long>(position & 0x3FFFFFu)) >> 22));
    return (phase & 0x80000000u) ? -value : value;
}

} // namespace tonedetail

class StereoTone {
public:
    StereoTone(uint32_t durationMs, int32_t db)
        : frames_(ToneClampMs(durationMs) * (kToneRate / 1000)),
          peak_(tonedetail::kTables.Peak[kToneMaxDb - ToneClampDb(db)]) {}

    uint32_t Frames() const { return frames_; }
    int32_t Peak() const { return peak_; }

    // Interleaved L/R. Frames at and after Frames() are silent.
    void Fill(int32_t* out, uint32_t firstFrame, uint32_t count) const
    {
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t frame = firstFrame + i;
            const int32_t level = Level(frame);
            out[2 * i] = Sample(frame * tonedetail::PhaseStep(kToneLeftCentiHz), level);
            out[2 * i + 1] = Sample(frame * tonedetail::PhaseStep(kToneRightCentiHz), level);
        }
    }

private:
    // Peak level at this frame: 0 at the first and the last frame.
    int32_t Level(uint32_t frame) const
    {
        if (frame >= frames_) return 0;
        const uint32_t left = frames_ - 1 - frame;
        const uint32_t ramp = frame < left ? frame : left;
        if (ramp >= kToneFadeFrames) return peak_;
        return static_cast<int32_t>(static_cast<long long>(peak_) * ramp / kToneFadeFrames);
    }
    static int32_t Sample(uint32_t phase, int32_t level)
    {
        return static_cast<int32_t>((static_cast<long long>(tonedetail::Sine(phase)) * level) / 2147483648ll);
    }

    uint32_t frames_;
    int32_t peak_;
};

} // namespace audio
} // namespace epi
