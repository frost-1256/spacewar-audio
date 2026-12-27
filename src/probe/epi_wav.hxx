// SPDX-License-Identifier: MIT
//
// User mode: WAV header and level figures of a 16-bit recording. No I/O, so that the host
// tests can check it.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

namespace epi {
namespace audio {

constexpr uint32_t kWavHeaderBytes = 44;

// RIFF/WAVE, PCM, 16 bit, for a little-endian host.
inline void WavHeader(uint8_t (&out)[kWavHeaderBytes], uint32_t rate, uint16_t channels, uint32_t dataBytes)
{
    const auto put16 = [&out](uint32_t at, uint32_t v) { out[at] = uint8_t(v); out[at + 1] = uint8_t(v >> 8); };
    const auto put32 = [&put16](uint32_t at, uint32_t v) { put16(at, v & 0xFFFF); put16(at + 2, v >> 16); };
    const uint32_t frame = 2u * channels;
    std::memcpy(out, "RIFF", 4);
    put32(4, kWavHeaderBytes - 8 + dataBytes);
    std::memcpy(out + 8, "WAVEfmt ", 8);
    put32(16, 16);
    put16(20, 1);                           // PCM
    put16(22, channels);
    put32(24, rate);
    put32(28, rate * frame);
    put16(32, frame);
    put16(34, 16);
    std::memcpy(out + 36, "data", 4);
    put32(40, dataBytes);
}

struct PcmLevels {
    uint32_t Frames;
    int32_t Peak;           // largest magnitude, 0..32768
    double Rms;             // without the DC offset
    double Dc;
    uint32_t Zeros;         // samples that are exactly 0
    uint32_t Clipped;       // samples at full scale
};

// channel counts from 0.
inline PcmLevels MeasurePcm(const int16_t* pcm, uint32_t frames, uint32_t channels, uint32_t channel)
{
    PcmLevels r = {};
    r.Frames = frames;
    int64_t sum = 0;
    double squares = 0;
    for (uint32_t i = 0; i < frames; ++i) {
        const int32_t s = pcm[static_cast<size_t>(i) * channels + channel];
        const int32_t magnitude = s < 0 ? -s : s;
        if (magnitude > r.Peak) r.Peak = magnitude;
        r.Zeros += s == 0;
        r.Clipped += s == 32767 || s == -32768;
        sum += s;
        squares += static_cast<double>(s) * s;
    }
    if (!frames) return r;
    r.Dc = static_cast<double>(sum) / frames;
    const double variance = squares / frames - r.Dc * r.Dc;
    r.Rms = variance > 0 ? std::sqrt(variance) : 0;
    return r;
}

// Relative to full scale. Silence: -200.
inline double PcmDb(double magnitude) { return magnitude > 0 ? 20.0 * std::log10(magnitude / 32768.0) : -200.0; }

} // namespace audio
} // namespace epi
