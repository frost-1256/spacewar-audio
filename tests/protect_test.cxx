// SPDX-License-Identifier: MIT
//
// Host tests of the speaker protection (src/epi_protect.hxx). The integer code is
// compared with floating-point models that share no code with it.
// Build and run with src/probe/build_host_tests.cmd protect_test.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include "../src/epi_protect.hxx"

#include <algorithm>
#include <climits>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

using namespace epi::audio;
namespace pd = epi::audio::protectdetail;

static unsigned long long g_checks = 0;
static int g_failures = 0;
#define CHECK(c) do { g_checks++; if (!(c)) { printf("  FAILED line %d: %s\n", __LINE__, #c); if (++g_failures >= 20) exit(1); } } while (0)

static const double kFull = 2147483648.0, kPiD = 3.14159265358979323846;
static const INT32 kCeil0 = CeilingGain(0);
static double ToDb(double ratio) { return 20 * std::log10(std::max(ratio, 1e-15)); }
static INT32 Quantize(double v) { return (INT32)std::max(-kFull, std::min(kFull - 1, std::floor(v + 0.5))); }

struct Signal                               // interleaved stereo
{
    std::vector<INT32> S;
    size_t Frames() const { return S.size() / 2; }
    template <class F> Signal& Add(double seconds, F f)     // f(frame, channel) in units of full scale
    {
        const size_t from = Frames(), n = (size_t)(seconds * 48000 + 0.5);
        S.resize(2 * (from + n));
        for (size_t i = 0; i < n; i++) for (int c = 0; c < 2; c++) S[2 * (from + i) + c] = Quantize(f(i, c) * kFull);
        return *this;
    }
};
static double Sine(size_t i, double hz) { return std::sin(2 * kPiD * hz * (double)i / 48000); }

static std::vector<INT32> Run(SpeakerProtector& p, const std::vector<INT32>& in, UINT32 period = 480)
{
    std::vector<INT32> out = in;
    for (size_t at = 0; at < out.size() / 2; at += period) p.Process(&out[2 * at], (UINT32)std::min<size_t>(period, out.size() / 2 - at));
    return out;
}
static std::vector<double> Filtered(const std::vector<INT32>& in, int channel)      // high-pass alone, integer code
{
    pd::HighPass h = {};
    std::vector<double> out;
    for (size_t i = 0; i < in.size() / 2; i++) out.push_back((double)h.Next(in[2 * i + channel]));
    return out;
}

// ---------------------------------------------------------------------------------------
// High-pass
// ---------------------------------------------------------------------------------------
struct RefHighPass                          // the textbook form, in double
{
    double b0, a1, a2, x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    explicit RefHighPass(double hz)
    {
        const double w = 2 * kPiD * hz / 48000, alpha = std::sin(w) / std::sqrt(2.0), a0 = 1 + alpha;
        b0 = (1 + std::cos(w)) / 2 / a0;
        a1 = -2 * std::cos(w) / a0;
        a2 = (1 - alpha) / a0;
    }
    double Next(double x)
    {
        const double y = b0 * (x - 2 * x1 + x2) - a1 * y1 - a2 * y2;
        x2 = x1, x1 = x, y2 = y1, y1 = y;
        return y;
    }
};

static double Response(double hz, double level)     // dB, measured on the integer filter
{
    pd::HighPass h = {};
    std::complex<double> sum = 0;
    const int skip = 9600, n = 48000;
    for (int i = 0; i < skip + n; i++)
    {
        const double y = (double)h.Next(Quantize(level * kFull * Sine(i, hz)));
        if (i >= skip) sum += y * std::polar(1.0, -2 * kPiD * hz * i / 48000);
    }
    return ToDb(std::abs(sum) * 2 / n / (level * kFull));
}

static void TestHighPassResponse()
{
    for (double level : {0.999, 0.1, 1e-4})
    {
        for (double hz : {20.0, 50.0, 90.0, 120.0, 180.0, 250.0, 400.0, 1000.0, 4000.0, 10000.0, 20000.0})
        {
            // Butterworth with the frequency warping of the bilinear transform
            const double r = std::tan(kPiD * 180 / 48000) / std::tan(kPiD * hz / 48000);
            const double want = -10 * std::log10(1 + r * r * r * r), got = Response(hz, level);
            CHECK(std::fabs(got - want) < (level < 0.01 ? 0.05 : 0.002));
            if (level == 0.1) printf("  %7.0f Hz  %7.2f dB\n", hz, got);
        }
        CHECK(Response(50, level) <= -18 && std::fabs(Response(180, level) + 3.01) < 0.05);
        CHECK(std::fabs(Response(400, level)) < 0.2 && std::fabs(Response(1000, level)) < 0.3 && std::fabs(Response(4000, level)) < 0.3);
        CHECK(std::fabs(Response(90, level) - Response(45, level) - 12) < 0.5);     // 12 dB per octave
    }
    // Sample by sample against the double model, with noise at full scale.
    std::mt19937 random(1);
    pd::HighPass h = {};
    RefHighPass ref(180);
    double worst = 0;
    for (int i = 0; i < 480000; i++)
    {
        const INT32 x = (INT32)random();
        worst = std::max(worst, std::fabs((double)h.Next(x) - ref.Next(x)));
    }
    printf("  largest difference to the double model: %.1f of 2^31\n", worst);
    CHECK(worst < 300);                     // -137 dBFS
}

static void TestHighPassExtremes()
{
    // The worst input there is: full scale with the signs of the reversed impulse response.
    std::vector<INT64> impulse;
    pd::HighPass h = {};
    for (int i = 0; i < 6000; i++) impulse.push_back(h.Next(i ? 0 : 1 << 30));
    h = {};
    INT64 top = 0;
    for (int i = 5999; i >= 0; i--) top = std::max(top, std::abs(h.Next(impulse[i] >= 0 ? INT_MAX : INT_MIN)));
    printf("  worst case gain: %.3f, computed %.3f\n", (double)top / kFull, pd::WorstGain());
    CHECK(std::fabs((double)top / kFull - pd::WorstGain()) < 0.001 && top < (1ll << 33));

    // After any signal, and after any direct voltage, the output becomes exactly zero and stays zero.
    std::mt19937 random(2);
    for (int round = 0; round < 300; round++)
    {
        h = {};
        const INT32 rest = round % 3 == 0 ? 0 : round % 3 == 1 ? (INT32)random() : round & 1 ? INT_MIN : INT_MAX;
        for (int i = 0; i < 500; i++) (void)h.Next((INT32)random());
        int last = 0;
        for (int i = 0; i < 48000; i++) if (h.Next(rest)) last = i;
        CHECK(last < 4800);                 // 100 ms
    }
}

// ---------------------------------------------------------------------------------------
// Tables
// ---------------------------------------------------------------------------------------
static void TestTables()
{
    for (UINT32 cut = 0; cut <= 40000; cut += 7)
    {
        const double got = -ToDb((double)pd::CutToGain(cut) / (1 << 30)) * 1000;
        CHECK(std::fabs(got - cut) < 1.0);
        CHECK(std::abs((int)pd::GainToCut(pd::CutToGain(cut)) - (int)cut) <= 1);
        if (cut) CHECK(pd::CutToGain(cut) < pd::CutToGain(cut - 7));
    }
    CHECK(pd::CutToGain(0) == pd::kUnity && pd::GainToCut(pd::kUnity) == 0 && pd::GainToCut(0) == 40000 && pd::CutToGain(0xFFFFFFFF) == pd::CutToGain(40000));
    CHECK(std::fabs((double)pd::kHeatRate / kFull - (1 - std::exp(-0.01 / 3.0))) < 1e-8 && std::fabs((double)pd::kCoolRate / kFull - (1 - std::exp(-0.01 / 5.5))) < 1e-8);
    CHECK(std::fabs((double)pd::kReleaseRate / 1099511627776.0 - (1 - std::exp(-1 / 4800.0))) < 1e-9);
    CHECK(std::fabs((double)pd::kLoadScale / (1 << 24) - std::pow(10, 0.9)) < 1e-6);
    CHECK(std::fabs(ToDb((double)pd::kLimiterPeak / 2147483647.0) + 1) < 1e-6);
}

// ---------------------------------------------------------------------------------------
// Peak limiter
// ---------------------------------------------------------------------------------------
static void TestLimiter()
{
    // 100 ms of silence, a sudden full-scale tone for 600 ms, then a quiet tone.
    const size_t on = 4800, off = on + 28800;
    Signal s;
    s.Add(0.1, [](size_t, int) { return 0.0; }).Add(0.6, [](size_t i, int) { return Sine(i, 1000); }).Add(1.5, [](size_t i, int) { return 0.05 * Sine(i, 3000); });
    SpeakerProtector p;
    p.Reset(true, kCeil0);
    const auto out = Run(p, s.S);
    const auto ref = Filtered(s.S, 0);
    const double threshold = std::pow(10, -1 / 20.0);
    for (INT32 v : out) CHECK(std::abs((INT64)v) <= pd::kLimiterPeak);      // from the first sample on

    // The first wave of the tone is up to 12 % higher because of the high-pass. Caught within 1 ms:
    // from then on the gain changes only as fast as it releases, so the waveform stays a sine.
    auto gainAt = [&](size_t i) { return out[2 * i] / ref[i]; };
    double previous = 0, fastest = 0;
    size_t last = 0;
    for (size_t i = on + 48; i < off; i++)
    {
        if (std::fabs(ref[i]) < 0.1 * kFull) continue;
        if (previous) fastest = std::max(fastest, std::fabs(gainAt(i) - previous) / (double)(i - last));
        previous = gainAt(i), last = i;
        CHECK(previous > 0.79 && previous < 0.90);
    }
    printf("  full-scale tone: %.2f dB after 1 ms, %.2f dB after 0.6 s, fastest change %.4f dB per ms\n", ToDb(gainAt(on + 60)), ToDb(previous), ToDb(1 + fastest * 48 / 0.85));
    CHECK(fastest < 1e-4 && std::fabs(previous / threshold - 1) < 0.005);

    // No step in the output that the input does not have: slope of a full-scale 1 kHz tone.
    double jump = 0;
    for (size_t i = 1; i < off; i++) jump = std::max(jump, std::fabs((double)out[2 * i] - out[2 * i - 2]));
    CHECK(jump <= 2 * kPiD * 1000 / 48000 * kFull * 1.01);

    // Release: hold, then an exponential with 100 ms. Monotonic, and complete in the end.
    double start = 0;
    size_t from = 0;
    previous = 0;
    for (size_t i = off + 480; i < out.size() / 2; i++)
    {
        if (std::fabs(ref[i]) < 0.04 * kFull) continue;
        const double g = gainAt(i);
        if (!start) start = 1 - g, from = i;
        CHECK(g >= previous - 1e-7 && g <= 1.0 + 1e-7);
        CHECK(std::fabs(g - (1 - start * std::exp(-(double)(i - from) / 4800))) < 1e-4);
        previous = g;
    }
    CHECK(start > 0.05 && previous > 0.99999);
    CHECK(p.Stats().LimiterHits > 500 && p.Stats().LimiterHits < 28800);
    CHECK(p.Stats().MaxCutMilliDb >= 1000 && p.Stats().MaxCutMilliDb < 2100 && p.Stats().ThermalPeakPermille < 1000);

    // Below the threshold nothing happens at all: the output is the filter alone.
    Signal quiet;
    quiet.Add(0.5, [](size_t i, int c) { return 0.75 * Sine(i, c ? 700 : 2000) * (i < 4800 ? 1 : 0.2); });
    p.Reset(true, kCeil0);
    const auto same = Run(p, quiet.S);
    const auto left = Filtered(quiet.S, 0), right = Filtered(quiet.S, 1);
    for (size_t i = 0; i < left.size(); i++) CHECK(same[2 * i] == (INT32)left[i] && same[2 * i + 1] == (INT32)right[i]);
    CHECK(p.Stats().LimiterHits == 0 && p.Stats().MaxCutMilliDb == 0);
}

static void TestExtremes()
{
    std::mt19937 random(3);
    for (UINT32 ceiling : {0u, 1u, 6u, 12u, 48u})
    {
        const INT64 limit = std::min<INT64>(CeilingGain(ceiling), pd::kLimiterPeak);
        for (int half : {1, 2, 7, 24, 100, 480, 1333, 5000, 100000})        // half period of a square wave
        {
            SpeakerProtector p;
            p.Reset(true, CeilingGain(ceiling));
            INT64 top = 0;
            std::vector<INT32> buffer(960);
            for (int block = 0; block < 100; block++)
            {
                for (int i = 0; i < 480; i++)
                {
                    const bool high = ((block * 480 + i) / half) & 1;
                    buffer[2 * i] = high ? INT_MAX : INT_MIN;
                    buffer[2 * i + 1] = half == 7 ? (INT32)random() : high ? INT_MIN : INT_MAX;
                }
                p.Process(buffer.data(), 480);
                for (INT32 v : buffer) top = std::max(top, std::abs((INT64)v));
            }
            CHECK(top <= limit && top > limit / 2);
            // Then silence: exactly zero after the filter has settled.
            std::fill(buffer.begin(), buffer.end(), 0);
            for (int block = 0; block < 100; block++)
            {
                std::fill(buffer.begin(), buffer.end(), 0);
                p.Process(buffer.data(), 480);
                if (block >= 10) for (INT32 v : buffer) CHECK(v == 0);
            }
        }
        for (INT32 dc : {INT_MAX, INT_MIN, 1, -1, 1 << 20})     // a step of direct voltage dies away
        {
            SpeakerProtector p;
            p.Reset(true, CeilingGain(ceiling));
            const auto out = Run(p, std::vector<INT32>(2 * 48000, dc));
            for (size_t i = 0; i < out.size(); i++) CHECK(std::abs((INT64)out[i]) <= limit && (i < 9600 || out[i] == 0));
        }
    }
}

// ---------------------------------------------------------------------------------------
// Thermal governor
// ---------------------------------------------------------------------------------------
struct RefThermal                           // floating-point model of one coil, per 10 ms
{
    double Load = 0, Goal = 0, Cut = 0;     // dB
    void Block(double meanSquare)
    {
        const double target = meanSquare * std::pow(10, 0.9);
        Load += (target - Load) * (1 - std::exp(-0.01 / (target > Load ? 3.0 : 5.5)));
        Cut = Goal;
        Goal = std::min(9.0, std::max(0.0, 3.0 * (Load - 1)));
    }
};

static double LevelDb(const std::vector<INT32>& v, double from, double seconds, int channel = 0)
{
    double sum = 0;
    const size_t a = (size_t)(from * 48000), n = (size_t)(seconds * 48000);
    for (size_t i = a; i < a + n; i++) sum += std::pow(v[2 * i + channel] / kFull, 2);
    return 10 * std::log10(std::max(sum / n * 2, 1e-30));      // 0 dB: a full-scale sine
}

static void TestThermal()
{
    // 8 s of a full-scale tone, 10 s of near silence (a pilot at -40 dBFS), and the tone again.
    Signal s;
    s.Add(8, [](size_t i, int) { return Sine(i, 1000); }).Add(10, [](size_t i, int) { return 0.01 * Sine(i, 1000); }).Add(0.2, [](size_t i, int) { return Sine(i, 1000); });
    SpeakerProtector p;
    p.Reset(true, kCeil0);
    const auto out = Run(p, s.S);
    RefThermal model;
    for (int block = 0; block < 1820; block++)
    {
        const double got = LevelDb(out, block * 0.01, 0.01) - LevelDb(s.S, block * 0.01, 0.01);
        model.Block(block < 800 || block >= 1800 ? 0.5 : 0.5e-4);
        // While the tone is loud, the limiter threshold of -1 dBFS is reached as long as the governor gives less.
        if (block > 5 && block < 800) CHECK(std::fabs(got + std::max(1.0, (model.Cut + model.Goal) / 2)) < 0.12);
        if (block > 860 && block < 1800) CHECK(std::fabs(got + (model.Cut + model.Goal) / 2) < 0.06);
        if (block % 200 == 199 || block == 899) printf("  %5.2f s: %6.2f dB, load %.2f\n", (block + 1) * 0.01, got, model.Load);
    }
    const double held = LevelDb(out, 7.9, 0.1) - LevelDb(s.S, 7.9, 0.1);
    CHECK(held <= -6 && held >= -9);
    CHECK(LevelDb(out, 0.01, 0.19) - LevelDb(s.S, 0.01, 0.19) > -1.3);        // the limiter only: -1 dB, a little more in the first waves
    CHECK(std::fabs(LevelDb(out, 17.9, 0.1) - LevelDb(s.S, 17.9, 0.1)) < 0.05);   // recovered
    CHECK(LevelDb(out, 18.01, 0.18) - LevelDb(s.S, 18.01, 0.18) > -1.2);
    CHECK(p.Stats().ThermalPeakPermille > 3500 && p.Stats().ThermalPeakPermille < 3900);
    CHECK(p.Stats().MaxCutMilliDb >= 6000 && p.Stats().MaxCutMilliDb <= 9100);

    // A short burst passes without the governor: with 0.75 of full scale the limiter is out of it too.
    Signal burst;
    burst.Add(0.2, [](size_t i, int) { return 0.75 * Sine(i, 1000); });
    p.Reset(true, kCeil0);
    const auto passed = Run(p, burst.S);
    CHECK(std::fabs(LevelDb(passed, 0.05, 0.15) - LevelDb(burst.S, 0.05, 0.15)) < 0.02 && p.Stats().MaxCutMilliDb == 0);

    // Music at the rated level plays for ever without a cut, 3 dB more is brought back to about the rated level.
    for (double rms : {-9.2, -6.0, -3.0})
    {
        const double amplitude = std::pow(10, rms / 20) * std::sqrt(2.0);
        p.Reset(true, kCeil0);
        std::vector<INT32> block(960);
        for (int b = 0; b < 3000; b++)
        {
            for (int i = 0; i < 960; i++) block[i] = Quantize(std::min(0.99999, amplitude) * kFull * Sine(b * 480 + i / 2, 1000));
            p.Process(block.data(), 480);
        }
        double sum = 0;
        for (INT32 v : block) sum += std::pow(v / kFull, 2);
        const double after = 10 * std::log10(sum / 960);
        printf("  %5.1f dBFS RMS for 30 s: %6.2f dBFS RMS\n", rms, after);
        CHECK(after < -8.9);
        if (rms < -9) CHECK(p.Stats().MaxCutMilliDb == 0 && std::fabs(after - rms) < 0.02);
    }

    // Smooth: the pilot in the right channel shows the gain, sample by sample.
    Signal smooth;
    smooth.Add(6, [](size_t i, int c) { return c ? 0.2 * Sine(i, 6000) : 0.85 * Sine(i, 1000); }).Add(8, [](size_t i, int c) { return c ? 0.2 * Sine(i, 6000) : 0; });
    p.Reset(true, kCeil0);
    const auto curve = Run(p, smooth.S);
    const auto pilot = Filtered(smooth.S, 1);
    double previous = 0, steepest = 0;
    for (size_t i = 480; i < pilot.size(); i++)
    {
        if (std::fabs(pilot[i]) < 0.1 * kFull) continue;
        const double g = curve[2 * i + 1] / pilot[i];
        if (previous) steepest = std::max(steepest, std::fabs(g - previous));
        previous = g;
    }
    CHECK(steepest < 3e-5 && std::fabs(previous - 1) < 1e-6);
}

static void TestRest()
{
    std::vector<INT32> loud(960);
    SpeakerProtector p, q;
    p.Reset(true, kCeil0);
    for (int b = 0; b < 600; b++)
    {
        for (int i = 0; i < 960; i++) loud[i] = Quantize(kFull * Sine(b * 480 + i / 2, 1000));
        p.Process(loud.data(), 480);
    }
    q = p;
    // A pause of 50 ms does not cool the coils, and leaves nothing of the old signal.
    q.Rest(2400);
    std::vector<INT32> zero(960, 0);
    q.Process(zero.data(), 480);
    for (INT32 v : zero) CHECK(v == 0);
    double before = 0, after = 0;
    auto gainOf = [&](SpeakerProtector& x) {
        Signal tone;
        tone.Add(0.05, [](size_t i, int) { return 0.1 * Sine(i, 3000); });
        const auto out = Run(x, tone.S);
        return LevelDb(out, 0.03, 0.02) - LevelDb(tone.S, 0.03, 0.02);
    };
    SpeakerProtector fresh = q;
    before = gainOf(fresh);
    CHECK(before < -6);
    q.Rest(480000);                         // ten seconds do
    after = gainOf(q);
    CHECK(std::fabs(after) < 0.05);
    const ProtectStats kept = q.Stats();
    CHECK(kept.MaxCutMilliDb > 6000 && kept.ThermalPeakPermille > 3000);
    q.Reset(true, kCeil0);                  // a new session starts cold and with new statistics
    CHECK(q.Stats().Enabled && !q.Stats().LimiterHits && !q.Stats().MaxCutMilliDb && !q.Stats().ThermalPeakPermille);
    p.Reset(true, kCeil0);
    CHECK(!memcmp(&p, &q, sizeof(p)));
}

// ---------------------------------------------------------------------------------------
// Stereo, bypass, blocks, speed
// ---------------------------------------------------------------------------------------
static void TestStereo()
{
    for (int loud : {0, 1})                 // one side loud, the other a quiet pilot
    {
        Signal s;
        s.Add(8, [&](size_t i, int c) { return c == loud ? Sine(i, 1000) : 0.1 * Sine(i, 3100); });
        SpeakerProtector p;
        p.Reset(true, kCeil0);
        const auto out = Run(p, s.S);
        const auto a = Filtered(s.S, loud), b = Filtered(s.S, 1 - loud);
        size_t compared = 0;
        for (size_t i = 480; i < a.size(); i++)
        {
            if (std::fabs(a[i]) < 0.3 * kFull || std::fabs(b[i]) < 0.05 * kFull) continue;
            CHECK(std::fabs(out[2 * i + loud] / a[i] - out[2 * i + 1 - loud] / b[i]) < 1e-7);
            compared++;
        }
        CHECK(compared > 50000);
        CHECK(LevelDb(out, 7.9, 0.1, 1 - loud) - LevelDb(s.S, 7.9, 0.1, 1 - loud) < -6);
    }
    // Mirrored channels give mirrored results.
    std::mt19937 random(5);
    std::vector<INT32> x(2 * 48000), y(x.size());
    for (size_t i = 0; i < x.size() / 2; i++) y[2 * i + 1] = x[2 * i] = (INT32)random(), y[2 * i] = x[2 * i + 1] = (INT32)random() >> 2;
    SpeakerProtector p, q;
    p.Reset(true, kCeil0), q.Reset(true, kCeil0);
    const auto a = Run(p, x), b = Run(q, y);
    for (size_t i = 0; i < a.size() / 2; i++) CHECK(a[2 * i] == b[2 * i + 1] && a[2 * i + 1] == b[2 * i]);
}

static void TestBypassAndBlocks()
{
    std::mt19937 random(6);
    std::vector<INT32> noise(2 * 96000);
    for (INT32& v : noise) v = (INT32)random();
    noise[0] = INT_MIN, noise[1] = INT_MAX;
    SpeakerProtector p;
    p.Reset(false, CeilingGain(12));
    CHECK(Run(p, noise) == noise);
    p.Rest(1000);
    CHECK(!p.Stats().Enabled && !p.Stats().LimiterHits && !p.Stats().MaxCutMilliDb && !p.Stats().ThermalPeakPermille);

    // The size of the periods must not matter.
    p.Reset(true, kCeil0);
    const auto whole = Run(p, noise, 96000);
    const ProtectStats stats = p.Stats();
    for (UINT32 period : {1u, 240u, 352u, 480u, 512u})
    {
        p.Reset(true, kCeil0);
        CHECK(Run(p, noise, period) == whole && p.Stats().LimiterHits == stats.LimiterHits && p.Stats().MaxCutMilliDb == stats.MaxCutMilliDb);
    }
}

static void TestSpeed()
{
    std::mt19937 random(7);
    std::vector<INT32> noise(960), work;
    for (INT32& v : noise) v = (INT32)random();
    LARGE_INTEGER frequency, a, b;
    QueryPerformanceFrequency(&frequency);
    SpeakerProtector p;
    p.Reset(true, kCeil0);
    double best = 1e9;
    for (int i = 0; i < 3000; i++)
    {
        work = noise;
        QueryPerformanceCounter(&a);
        p.Process(work.data(), 480);
        QueryPerformanceCounter(&b);
        best = std::min(best, (double)(b.QuadPart - a.QuadPart) * 1e6 / frequency.QuadPart);
    }
    printf("  480 frames, limiter always active: %.1f us on this PC\n", best);
    CHECK(best < 25);
}

int main(int argc, char** argv)
{
    struct { const char* name; void (*run)(); } tests[] = {
        {"high-pass response", TestHighPassResponse}, {"high-pass extremes, silence, DC", TestHighPassExtremes}, {"tables", TestTables},
        {"limiter", TestLimiter}, {"extreme signals through all stages", TestExtremes}, {"thermal governor", TestThermal},
        {"pause and reset", TestRest}, {"stereo link", TestStereo}, {"bypass, block sizes", TestBypassAndBlocks}, {"speed", TestSpeed},
    };
    for (auto& t : tests)
    {
        if (argc > 1 && !strstr(t.name, argv[1])) continue;
        printf("%s\n", t.name);
        fflush(stdout);
        t.run();
    }
    printf("%s: %llu checks, %d failures\n", g_failures ? "FAIL" : "PASS", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
