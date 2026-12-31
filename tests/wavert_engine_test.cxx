// SPDX-License-Identifier: MIT
//
// Host tests of the streaming driver below PortCls. No device access.
// Build and run with src/probe/build_host_tests.cmd wavert_engine_test. An argument
// runs only the tests whose name contains it.
//
// Two levels:
//   "pcm", "plan", "sim": the sample path and the engine on a virtual clock, against a
//       simulated ADSP queue and a simulated event-driven client. Exact and fast.
//   "stack": AudioDevice as the driver uses it (thread, GLINK client, APR, TLMM I2C,
//       TFA9873), on the mocks of the other tests, in real time.
#define EPIAP_FLOW_MAIN probe_flow_main
#include "../src/probe/probe_flow_test.cxx"

#include <algorithm>
#include <climits>
#include <random>
#include <set>
#pragma comment(lib, "winmm.lib")
#include <timeapi.h>

// As in the other tests, but a broken build does not print a line per sample.
#undef CHECK
#define CHECK(c) do { g_flowChecks++; if (!(c)) Failed(#c, __LINE__); } while (0)
static void Failed(const char* what, int line)
{
    printf("  FAILED %s:%d: %s\n", __FILE__, line, what);
    fflush(stdout);
    if (++g_flowFailures >= 20) { printf("too many failures\n"); fflush(stdout); TerminateProcess(GetCurrentProcess(), 1); }
}

// ---------------------------------------------------------------------------------------
// The kernel primitives that only the streaming driver uses
// ---------------------------------------------------------------------------------------
static_assert(sizeof(KSPIN_LOCK) == sizeof(SRWLOCK), "KSPIN_LOCK");
static void KeInitializeSpinLock(KSPIN_LOCK* l) { InitializeSRWLock((SRWLOCK*)l); }
static void KeAcquireSpinLock(KSPIN_LOCK* l, KIRQL* old)
{
    *old = t_irql;
    t_irql = DISPATCH_LEVEL;                // every wait below this counts as a violation
    AcquireSRWLockExclusive((SRWLOCK*)l);
}
static void KeReleaseSpinLock(KSPIN_LOCK* l, KIRQL old) { ReleaseSRWLockExclusive((SRWLOCK*)l); t_irql = old; }

struct EX_TIMER { PTP_TIMER Timer; void (*Fired)(EX_TIMER*, void*); void* Context; };
typedef EX_TIMER* PEX_TIMER;
#define EX_TIMER_HIGH_RESOLUTION 4
static std::atomic<int> g_timers{0};
static void CALLBACK TimerTramp(PTP_CALLBACK_INSTANCE, void* p, PTP_TIMER) { auto* t = (EX_TIMER*)p; t->Fired(t, t->Context); }
static PEX_TIMER ExAllocateTimer(void (*fired)(PEX_TIMER, void*), void* context, ULONG)
{
    auto* t = new EX_TIMER{nullptr, fired, context};
    t->Timer = CreateThreadpoolTimer(TimerTramp, t, nullptr);
    g_timers++;
    return t;
}
static BOOLEAN ExSetTimer(PEX_TIMER t, LONGLONG due, LONGLONG, void*)
{
    FILETIME ft;
    memcpy(&ft, &due, sizeof(ft));
    SetThreadpoolTimer(t->Timer, &ft, 0, 0);
    return FALSE;
}
static BOOLEAN ExCancelTimer(PEX_TIMER t, void*) { SetThreadpoolTimer(t->Timer, nullptr, 0, 0); return TRUE; }
static BOOLEAN ExDeleteTimer(PEX_TIMER t, BOOLEAN, BOOLEAN, void*)
{
    SetThreadpoolTimer(t->Timer, nullptr, 0, 0);
    WaitForThreadpoolTimerCallbacks(t->Timer, TRUE);
    CloseThreadpoolTimer(t->Timer);
    delete t;
    g_timers--;
    return TRUE;
}

#include "../src/epi_stream_client.cxx"
#include "../src/epi_apr_hub.cxx"
#include "../src/epi_audio_engine.cxx"
#include "../src/epi_capture_engine.cxx"
#include "../src/epi_speaker_hw.cxx"
#include "../src/epi_mic_hw.cxx"
#include "../src/epi_headset_hw.cxx"
#include "../src/epi_q6voice.cxx"
#include "../src/epi_voice_hw.cxx"
#include "../src/epi_audio_device.cxx"

static bool Near(double a, double b, double tolerance) { return std::fabs(a - b) <= tolerance; }

// ---------------------------------------------------------------------------------------
// Sample path
// ---------------------------------------------------------------------------------------
static void TestGain()
{
    for (UINT32 ceiling = 0; ceiling <= 60; ceiling++)
    {
        const UINT32 used = std::min(48u, ceiling);
        CHECK(ClampCeiling(ceiling) == used);
        CHECK(Near(CeilingGain(ceiling), std::pow(10.0, -(double)used / 20) * 2147483647.0, 3));
        for (LONG step = 0; step <= 192; step++)
        {
            const LONG level = -step * 0x8000;
            const INT32 g = VolumeGain(level, false, ceiling);
            const double want = step == 192 ? 0 : std::pow(10.0, -(used + step / 2.0) / 20) * 2147483647.0;
            CHECK(Near(g, want, 3) && g <= CeilingGain(ceiling) && VolumeGain(level, true, ceiling) == 0);
        }
    }
    CHECK(VolumeGain(LONG_MAX, false, 12) == CeilingGain(12) && VolumeGain(1, false, 12) == CeilingGain(12));
    CHECK(VolumeGain(LONG_MIN, false, 12) == 0 && VolumeGain(-96 * 65536, false, 12) == 0);
    CHECK(QuantizeVolume(-0x3FFF) == 0 && QuantizeVolume(-0x4000) == -0x8000 && QuantizeVolume(-0xBFFF) == -0x8000);
    CHECK(kCeilingDefaultNegDb == 12 && Near(CeilingGain(12), 0.251188643 * 2147483648.0, 10));
}

static void SettledRamp(GainRamp (&ramp)[2], INT32 left, INT32 right)
{
    ramp[0].Reset(), ramp[1].Reset();
    ramp[0].SetTarget(left), ramp[1].SetTarget(right);
    for (UINT32 i = 0; i < kRampFrames; i++) (void)ramp[0].Next(), (void)ramp[1].Next();
}

static void TestConvert()
{
    // Extremes: nothing passes the ceiling, and full scale reaches it exactly.
    {
        const INT32 c = CeilingGain(0);
        CHECK(ScaleSample(INT_MIN, c, c) == -c && ScaleSample(INT_MAX, c, c) == c - 1 && ScaleSample(0, c, c) == 0);
    }
    for (UINT32 db : {6u, 12u, 20u, 48u})
    {
        const INT32 c = CeilingGain(db);
        CHECK(ScaleSample(INT_MIN, c, c) == -c && ScaleSample(INT_MAX, c, c) == c - 1 && ScaleSample(0, c, c) == 0);
        CHECK(ScaleSample(INT_MIN, INT_MAX, c) == -c && ScaleSample(INT_MAX, INT_MAX, c) == c);    // the clamp alone
        CHECK(ScaleSample(INT_MIN, 0, c) == 0 && ScaleSample(INT_MAX, 0, c) == 0);
    }
    std::mt19937 random(1);
    for (UINT32 bits : {16u, 32u})
        for (UINT32 ringFrames : {480u, 441u, 1000u, 7u, 1u})
        {
            std::vector<UINT8> bytes(ringFrames * PcmFrameBytes(bits));
            for (UINT8& b : bytes) b = (UINT8)random();
            if (bits == 16) ((INT16*)bytes.data())[0] = -32768;
            else ((INT32*)bytes.data())[0] = INT_MIN;
            const PcmRing ring = {bytes.data(), (UINT32)bytes.size(), bits};
            GainRamp ramp[2];
            const INT32 left = VolumeGain(0, false, 12), right = VolumeGain(-0x38000, false, 12);
            SettledRamp(ramp, left, right);
            UINT32 offset = (ringFrames / 3) * PcmFrameBytes(bits);
            std::vector<INT32> out(2 * 512 + 2, 0x55555555);
            INT32 last[2] = {};
            PcmConvert(ring, offset, 512, ramp, CeilingGain(12), out.data(), last);
            for (UINT32 i = 0; i < 512; i++)
                for (UINT32 c = 0; c < 2; c++)
                {
                    const size_t at = 2 * ((offset / PcmFrameBytes(bits) + i) % ringFrames) + c;
                    const INT64 raw = bits == 16 ? (INT64)((INT16*)bytes.data())[at] << 16 : ((INT32*)bytes.data())[at];
                    CHECK(out[2 * i + c] == (INT32)((raw * (c ? right : left)) >> 31));
                }
            CHECK(last[0] == out[1022] && last[1] == out[1023] && out[1024] == 0x55555555);
        }
}

static void TestRamp()
{
    // Constant full-scale input makes the gain visible.
    std::vector<INT32> flat(2 * 480, INT_MAX);
    const PcmRing ring = {(const UINT8*)flat.data(), 480 * 8, 32};
    const INT32 ceiling = CeilingGain(12);
    GainRamp ramp[2];
    ramp[0].Reset(), ramp[1].Reset();
    std::vector<INT32> all;
    INT32 last[2] = {};
    const INT32 targets[] = {ceiling, 0, ceiling / 3, ceiling, ceiling, 0};
    INT32 from = 0;
    for (INT32 target : targets)
    {
        ramp[0].SetTarget(target), ramp[1].SetTarget(target);
        INT32 out[960];
        PcmConvert(ring, 0, 480, ramp, ceiling, out, last);
        for (UINT32 i = 0; i < 480; i++)
        {
            const double k = std::min(1.0, (i + 1) / 240.0);
            CHECK(Near(out[2 * i], from + ((double)target - from) * k, 4) && out[2 * i] == out[2 * i + 1]);
        }
        CHECK(std::abs(out[958] - target) <= 1 && ramp[0].Target() == target);
        from = target;
    }
    // A new target in the middle starts from where the gain is.
    ramp[0].Reset();
    ramp[0].SetTarget(1 << 30);
    INT32 gain = 0;
    for (int i = 0; i < 100; i++) gain = ramp[0].Next();
    ramp[0].SetTarget(0);
    const INT32 next = ramp[0].Next();
    CHECK(next < gain && gain - next <= gain / 240 + 2);
    for (UINT32 i = 1; i < kRampFrames; i++) gain = ramp[0].Next();
    CHECK(gain == 0);

    for (INT32 start : {ceiling, -ceiling, 1, 0})
    {
        INT32 out[960], hold[2] = {start, -start};
        PcmFadeOut(out, 480, hold);
        INT32 previous = start;
        for (UINT32 i = 0; i < 480; i++)
        {
            CHECK(std::abs((INT64)previous - out[2 * i]) <= std::abs(start) / 240 + 1 && out[2 * i + 1] == -out[2 * i]);
            if (i >= 239) CHECK(out[2 * i] == 0);
            previous = out[2 * i];
        }
        CHECK(!hold[0] && !hold[1]);
    }
}

static void TestPlan()
{
    for (UINT32 bits : {16u, 32u})
        for (UINT32 n : {0u, 1u, 2u, 3u})
            for (UINT32 bytes = 1; bytes < 200000; bytes += bytes < 9000 ? 1 : 997)
            {
                const RingPlan p = PlanRing(bytes, n, bits);
                const UINT32 frame = bits / 4, frames = p.Bytes / frame, parts = n ? n : 1;
                const UINT32 asked = (bytes + frame - 1) / frame;
                CHECK(p.Bytes && p.Bytes % (frame * parts) == 0 && frames >= asked && frames >= 480);
                CHECK((frames / parts) % p.PeriodFrames == 0 && 2 * p.PeriodFrames <= frames);
                CHECK(p.PeriodFrames >= 240 && p.PeriodFrames <= 512 && p.PeriodFrames % 8 == 0);
                CHECK(p.Depth >= 4 && p.Depth <= 8 && p.Depth * p.PeriodFrames >= 1920);
                if (asked > 512 * parts) CHECK(frames <= asked + asked / 16 + 16 * parts);       // not much more than asked
            }
    const RingPlan shared = PlanRing(960 * 8, 2, 32);
    CHECK(shared.Bytes == 960 * 8 && shared.PeriodFrames == 480 && shared.Depth == 4);          // 2 x 10 ms, as Windows asks
    CHECK(PlanRing(1056 * 2 * 4, 2, 16).PeriodFrames == 352 && PlanRing(1056 * 2 * 4, 2, 16).Bytes == 1056 * 2 * 4);
    // The exact size whenever some split gives it; a whole number of pages always has one.
    const auto exact = [](UINT32 part, UINT32 fewest) { for (UINT32 n = fewest; part / n >= 240; n++) if (part % n == 0 && part / n <= 512 && part / n % 8 == 0) return true; return false; };
    for (UINT32 bits : {16u, 32u})
        for (UINT32 n : {0u, 1u, 2u})
            for (UINT32 frames = 480; frames <= 192000; frames += 8)
            {
                const UINT32 parts = n ? n : 1, bytes = frames * bits / 4;
                if (frames % parts || frames / parts < 240) continue;
                const bool fits = exact(frames / parts, parts == 1 ? 2 : 1);
                CHECK((PlanRing(bytes, n, bits).Bytes == bytes) == fits && (fits || bytes % 4096));
            }
    CHECK(PlanRing(4096 * 8, 0, 32).PeriodFrames == 512 && PlanRing(4800 * 8, 0, 32).PeriodFrames == 480);
    CHECK(PlanRing(7680 * 8, 0, 32).PeriodFrames == 480);        // 15 x 512 would fit, too
    CHECK(PlanRing(882 * 4, 2, 16).Bytes == 896 * 4 && PlanRing(882 * 4, 2, 16).PeriodFrames == 448);
    CHECK(PlanRing(0xFFFFFFFF, 2, 32).Bytes == 192000 * 8);
    CHECK(!PlanRing(0, 2, 16).Bytes && !PlanRing(100, 2, 24).Bytes && !PlanRing(100, 9, 16).Bytes);
}

// ---------------------------------------------------------------------------------------
// Engine on a virtual clock
// ---------------------------------------------------------------------------------------
static INT32 Pattern(UINT64 frame, UINT32 channel, UINT32 bits)
{
    const UINT32 x = (UINT32)(frame * 2654435761u + channel * 0x9E3779B9u) ^ (UINT32)(frame >> 7);
    return bits == 16 ? (INT32)(x & 0xFFFF0000) : (INT32)x;
}

struct Sim : IAudioPlatform, ISpeakerHw
{
    // Clock and lock
    UINT64 Now = 5000000;
    bool Locked = false, Woken = true;
    UINT64 PumpAt = 0;
    AudioConfig Config = {12, false};
    std::vector<std::pair<EngineEvent, HwStatus>> Reports;
    std::map<void*, int> Signals;
    int Commits = 0;                        // events seen by the client since the last one it served

    // Hardware
    INT32 Slots[16][1024];
    std::deque<UINT32> Queue;
    UINT32 Done = 0, NextSequence = 0, PeriodFrames = 0;
    UINT64 DoneAt = 0;
    bool On = false, Dead = false;
    UINT32 BurstOf = 1;                     // periods returned together
    std::deque<HwStatus> StartResults;
    HwStatus Sick = HwStatus::Ok;
    bool RefuseSubmit = false;
    int Starts = 0, Stops = 0;
    UINT64 StartUs = 150000;
    std::vector<INT32> Out;                 // what was played, of all starts
    UINT32 Starved = 0;
    std::vector<UINT64> StartTimes;
    std::function<void()> DuringStart;

    // Client
    AudioEngine Engine;
    VolumeState Volume = {};
    std::vector<UINT8> Ring;
    UINT32 Bits = 16, Parts = 0;
    bool ClientOn = true;
    UINT64 ClientDelay = 3000, ClientAt = 0;
    UINT64 Written = 0;                     // frames
    UINT32 NextPart = 0;
    UINT64 LastPlay = 0, Laps = 0;          // bytes
    int EventStorage = 0;

    UINT64 NowUs() override { return Now; }
    UINT8 Lock() override { CHECK(!Locked); Locked = true; return 0; }
    void Unlock(UINT8) override { CHECK(Locked); Locked = false; }
    void SignalClient(void* e) override { CHECK(Locked); Signals[e]++; if (e == &EventStorage) { Commits++; ClientAt = Now + ClientDelay; } }
    void WakePump() override { Woken = true; }
    AudioConfig ReadConfig() override { CHECK(!Locked); return Config; }
    void Report(EngineEvent e, HwStatus s) override { CHECK(!Locked); Reports.push_back({e, s}); }

    HwStatus Start(const HwStart& s, const volatile LONG* abort) override
    {
        CHECK(!Locked && !On && Queue.empty());
        Starts++;
        StartTimes.push_back(Now);
        if (DuringStart) DuringStart();
        Now += StartUs;
        if (*abort) return HwStatus::Aborted;
        if (!StartResults.empty())
        {
            const HwStatus st = StartResults.front();
            StartResults.pop_front();
            if (st != HwStatus::Ok) return st;
        }
        On = true;
        Sick = HwStatus::Ok;
        PeriodFrames = s.PeriodFrames;
        Done = 0;
        NextSequence = s.Depth;
        memset(Slots, 0, sizeof(Slots));
        for (UINT32 i = 0; i < s.Depth; i++) Queue.push_back(i);
        DoneAt = Now;                       // Start() returns with the first period read
        Tick();
        return HwStatus::Ok;
    }
    INT32* Slot(UINT32 q) override
    {
        for (UINT32 busy : Queue) if (On) CHECK(busy % 16 != q % 16);
        return Slots[q % 16];
    }
    bool Submit(UINT32 q) override
    {
        CHECK(!Locked && On && q == NextSequence);
        if (RefuseSubmit) return false;
        NextSequence++;
        if (Queue.empty()) { Starved++; DoneAt = Now + PeriodFrames * 1000 / 48 * BurstOf; }
        Queue.push_back(q);
        CHECK(Queue.size() <= 8);
        return true;
    }
    UINT32 Completed() override { return Done; }
    HwStatus Health() override { return Sick; }
    void Stop() override { CHECK(!Locked); if (On) Stops++; On = false; Queue.clear(); }

    void Tick()
    {
        while (On && !Dead && !Queue.empty() && Now >= DoneAt)
        {
            for (UINT32 i = 0; i < BurstOf && !Queue.empty(); i++)
            {
                const INT32* p = Slots[Queue.front() % 16];
                Out.insert(Out.end(), p, p + 2 * PeriodFrames);
                Queue.pop_front();
                Done++;
            }
            DoneAt += PeriodFrames * 1000 / 48 * BurstOf;
            Woken = true;
        }
    }

    // ---- client ----
    void WritePart()
    {
        const UINT32 frame = PcmFrameBytes(Bits), frames = (UINT32)Ring.size() / frame / Parts;
        UINT8* p = Ring.data() + NextPart * frames * frame;
        for (UINT32 i = 0; i < frames; i++, Written++)
            for (UINT32 c = 0; c < 2; c++)
                if (Bits == 16) ((INT16*)p)[2 * i + c] = (INT16)(Pattern(Written, c, 16) >> 16);
                else ((INT32*)p)[2 * i + c] = Pattern(Written, c, 32);
        NextPart = (NextPart + 1) % Parts;
    }
    explicit Sim(UINT32 bits = 16, UINT32 frames = 960, UINT32 parts = 2, UINT32 forcePeriod = 0) : Bits(bits), Parts(parts)
    {
        Engine.Init(this, this, &Volume);
        CHECK(Engine.SetFormat(bits));
        RingPlan plan = PlanRing(frames * PcmFrameBytes(bits), parts, bits);
        if (forcePeriod) plan = {frames * PcmFrameBytes(bits), forcePeriod, 4};
        Ring.assign(plan.Bytes, 0xEE);
        CHECK(Engine.AttachRing(Ring.data(), plan, parts));
        CHECK(Engine.AddEvent(&EventStorage));
        for (UINT32 i = 0; i < parts; i++) WritePart();
    }
    UINT64 Position()                       // bytes since Stop
    {
        UINT64 play = 0, write = 0;
        Engine.GetPosition(&play, &write);
        CHECK(play < Ring.size() && write < Ring.size() && play % PcmFrameBytes(Bits) == 0);
        const UINT64 ahead = (write + Ring.size() - play) % Ring.size();
        CHECK(ahead <= Engine.PeriodFrames() * PcmFrameBytes(Bits));
        const UINT64 moved = (play + Ring.size() - LastPlay % Ring.size()) % Ring.size();
        CHECK(moved <= Ring.size() / 2);    // never backwards
        LastPlay += moved;
        return LastPlay;
    }
    void ResetClient()                      // after Stop
    {
        Written = 0;
        NextPart = 0;
        LastPlay = 0;
        Commits = 0;
        for (UINT32 i = 0; i < Parts; i++) WritePart();
    }
    void Run(UINT64 us)
    {
        const UINT64 end = Now + us;
        int spins = 0;
        while (Now < end)
        {
            const UINT64 before = Now;
            UINT64 next = std::min(end, Now + 1000);
            if (!Woken) next = std::min(next, std::max(Now, PumpAt));
            else next = Now;
            if (On && !Dead && !Queue.empty()) next = std::min(next, std::max(Now, DoneAt));
            if (Commits) next = std::min(next, std::max(Now, ClientAt));
            Now = next;
            Tick();
            if (Commits && Now >= ClientAt)
            {
                CHECK(Commits <= 1);        // the client kept up
                Commits = 0;
                if (ClientOn) WritePart();
            }
            if (Woken || Now >= PumpAt)
            {
                Woken = false;
                const UINT32 wait = Engine.Pump();
                PumpAt = wait == kPumpForever ? ~0ull : Now + wait;
                if (!wait) Woken = true;
            }
            (void)Position();
            spins = Now == before ? spins + 1 : 0;
            if (spins > 1000) { CHECK(!"the pump runs in circles"); return; }
        }
    }
    void Set(StreamState s) { Engine.SetState(s); }
    void Play() { Set(StreamState::Acquire); Set(StreamState::Pause); Set(StreamState::Run); }
    // Out[from..] in frames is the pattern from frame `first`, at full gain
    void CheckPattern(size_t from, size_t to, UINT64 first)
    {
        const INT32 gain = CeilingGain(Config.CeilingNegDb);
        size_t wrong = 0;
        for (size_t i = from; i < to; i++)
            for (UINT32 c = 0; c < 2; c++)
                wrong += Out[2 * i + c] != ScaleSample(Pattern(first + i - from, c, Bits), gain, gain);
        CHECK(to > from && wrong == 0);
    }
    size_t OutFrames() const { return Out.size() / 2; }
};

static void TestSimContent()
{
    struct { UINT32 bits, frames, parts, period; } cases[] = {
        {16, 960, 2, 0}, {32, 960, 2, 0}, {32, 1920, 2, 0}, {16, 2112, 2, 0}, {16, 882, 2, 0}, {32, 480, 2, 0}, {16, 9600, 2, 0},
        {32, 5000, 2, 0}, {16, 4096, 2, 0}, {32, 3000, 2, 0},
        {16, 2000, 2, 480}, {32, 1999 * 2, 2, 512}, {16, 7777 * 2, 2, 240},     // the period does not divide the ring
    };
    for (auto& c : cases)
    {
        Sim s(c.bits, c.frames, c.parts, c.period);
        s.ClientDelay = 1000;               // the odd cases leave less time
        s.Play();
        s.Run(3000000);
        const UINT32 period = s.Engine.PeriodFrames(), depth = s.Starts ? (UINT32)s.Engine.LatencyFrames() / period + 1 : 0;
        CHECK(s.Starts == 1 && !s.Starved && !s.Stops && s.Engine.Stats().Underruns == 0 && s.Engine.Stats().Faults == 0);
        const size_t lead = (size_t)depth * period;
        CHECK(s.OutFrames() > 130000);
        for (size_t i = 0; i < 2 * lead; i++) CHECK(s.Out[i] == 0);
        s.CheckPattern(lead + 240, s.OutFrames(), 240);     // every frame once and in order, behind the ramp

        // The position runs at 48 kHz, and events follow it.
        const UINT64 before = s.Position(), at = s.Now;
        const int events = s.Signals[&s.EventStorage];
        s.Run(1000000);
        const double frames = (double)(s.Position() - before) / PcmFrameBytes(c.bits);
        CHECK(Near(frames, (s.Now - at) * 0.048, 2 + (period % 48 ? 60 : 0)));
        const double part = (double)s.Ring.size() / PcmFrameBytes(c.bits) / c.parts;
        CHECK(Near(s.Signals[&s.EventStorage] - events, 48000 / part, 1.5));
        // What is heard is LatencyFrames() behind the position, within one period.
        const double heard = (double)s.OutFrames() - (double)lead;
        const double position = (double)s.Position() / PcmFrameBytes(c.bits);
        CHECK(position - heard <= s.Engine.LatencyFrames() + period + 1.0 && position - heard >= s.Engine.LatencyFrames() - (double)period);
    }
}

static void TestSimJitter()
{
    // The ADSP returns two or three periods at once: nothing may be lost, and the client
    // still gets time to write.
    for (UINT32 burst : {2u, 3u})
    {
        Sim s(32, 1920, 2);
        s.BurstOf = burst;
        s.Play();
        s.Run(3000000);
        CHECK(!s.Starved && !s.Engine.Stats().Underruns);
        s.CheckPattern(1920 + 240, s.OutFrames(), 240);
    }
    // The pump is held up for 100 ms: an underrun, then it recovers in order.
    Sim s(32, 1920, 2);
    s.Play();
    s.Run(1000000);
    s.Now += 100000;
    s.Tick();
    s.Woken = true;
    s.Run(1000000);
    CHECK(s.Starved == 1 && s.Engine.Stats().Underruns == 1 && s.Engine.Stats().Faults == 0 && s.Queue.size() >= 3);
    CHECK(s.Engine.Stats().LongestGapUs >= 90000);
    s.CheckPattern(1920 + 240, s.OutFrames(), 240);
}

static void CheckNoClick(const std::vector<INT32>& out, INT64 limit)
{
    INT64 worst = 0;
    for (size_t i = 2; i < out.size(); i++) worst = std::max(worst, std::abs((INT64)out[i] - out[i - 2]));
    CHECK(worst <= limit);
}

static void TestSimPause()
{
    // A constant full-scale ring: every step in the output is the work of the engine.
    const INT32 ceiling = CeilingGain(12);
    for (UINT64 pauseUs : {0ull, 3000ull, 17000ull, 45000ull, 70000ull, 500000ull})
    {
        Sim s(32, 960, 2);
        s.ClientOn = false;
        for (size_t i = 0; i < s.Ring.size() / 4; i++) ((INT32*)s.Ring.data())[i] = INT_MAX;
        s.Play();
        for (int round = 0; round < 6; round++)
        {
            s.Run(400000 + round * 1700);
            CHECK(*std::max_element(s.Out.end() - 200, s.Out.end()) >= ceiling - 1);
            const UINT64 frozen = s.Position();
            s.Set(StreamState::Pause);
            CHECK(s.Position() == frozen);
            s.Run(pauseUs);
            CHECK(s.Position() == frozen);
            const int signals = s.Signals[&s.EventStorage];
            s.Set(StreamState::Run);
            s.Run(1);
            CHECK(s.Position() - frozen <= 2 * 8 && s.Signals[&s.EventStorage] <= signals + 1);
        }
        s.Set(StreamState::Pause);
        s.Run(300000);
        CHECK(!s.On && s.Engine.Idle() && s.Starts == s.Stops && !s.Engine.Stats().Underruns);
        CHECK(s.Starts == (pauseUs >= 500000 ? 7 : pauseUs <= 45000 ? 1 : s.Starts));
        CHECK(s.Out[s.Out.size() - 1] == 0);
        CheckNoClick(s.Out, ceiling / 240 + 2);
        CHECK(*std::max_element(s.Out.begin(), s.Out.end()) <= ceiling);
        const UINT64 idleAt = s.Now;
        const int stops = s.Stops;
        s.Run(5000000);                     // stays off
        CHECK(s.Now > idleAt && s.Stops == stops && !s.On);
    }
    // No frame is lost or repeated across a pause, except below the ramps.
    for (UINT64 pauseUs : {5000ull, 400000ull})
    {
        Sim s(16, 1920, 2);
        s.Play();
        s.Run(500000);
        s.Set(StreamState::Pause);
        const size_t before = s.OutFrames();
        s.Run(pauseUs);
        s.Set(StreamState::Run);
        s.Run(1000000);
        const UINT64 periods = s.Engine.Stats().Periods;
        // The newest period in the queue ends at periods * 480.
        const UINT64 lastFrame = periods * 480 - s.Queue.size() * 480;
        s.CheckPattern(s.OutFrames() - 9600, s.OutFrames(), lastFrame - 9600);
        s.CheckPattern(1920 + 240, before, 240);
    }
}

static void TestSimStop()
{
    Sim s(32, 1920, 2);
    s.Play();
    s.Run(700000);
    s.Set(StreamState::Pause);
    s.Set(StreamState::Acquire);
    s.Set(StreamState::Stop);
    UINT64 play = 1, write = 1;
    s.Engine.GetPosition(&play, &write);
    CHECK(!play && !write);
    s.ResetClient();
    s.Play();                               // before the hardware is off
    s.Run(700000);
    CHECK(s.Starts == 1 && s.Engine.Stats().Resumes == 1);
    const UINT64 last = s.LastPlay / 8;
    CHECK(last > 28000);
    s.Set(StreamState::Stop);
    s.LastPlay = 0;
    s.Run(200000);
    CHECK(!s.On && s.Engine.Idle() && s.Out.back() == 0);

    // Straight from Run to a detached ring: the memory is gone at once.
    s.ResetClient();
    s.Play();
    s.Run(400000);
    s.Engine.DetachRing();
    memset(s.Ring.data(), 0x7F, s.Ring.size());
    const std::vector<UINT8> gone = s.Ring;
    s.LastPlay = 0;
    s.Engine.GetPosition(&play, &write);
    CHECK(!play && !write);
    const size_t queued = s.OutFrames() + s.Queue.size() * 480;
    s.Set(StreamState::Stop);
    s.Woken = true;
    for (int i = 0; i < 400; i++)
    {
        s.Now += 1000;
        s.Tick();
        if (s.Woken || s.Now >= s.PumpAt) { s.Woken = false; const UINT32 w = s.Engine.Pump(); s.PumpAt = w == kPumpForever ? ~0ull : s.Now + w; s.Woken = !w; }
    }
    CHECK(!s.On && s.OutFrames() == queued + 3 * 480);      // the fade and two silent periods
    // A ring of another size and format while idle, and while the old one drains.
    CHECK(s.Engine.SetFormat(16));
    std::vector<UINT8> other(3000 * 4, 0);
    const RingPlan plan = PlanRing(3000 * 4, 2, 16);
    CHECK(s.Engine.AttachRing(other.data(), plan, 2) && !s.Engine.AttachRing(other.data(), plan, 2) && !s.Engine.SetFormat(32) && s.Engine.SetFormat(16));
    s.Engine.SetState(StreamState::Run);
    CHECK(!s.Engine.AttachRing(other.data(), plan, 2));
    s.Engine.DetachRing();
    s.Engine.SetState(StreamState::Stop);
    CHECK(!s.Engine.AttachRing(nullptr, plan, 2));
    RingPlan bad = plan;
    bad.PeriodFrames = 1024;
    CHECK(!s.Engine.AttachRing(other.data(), bad, 2));
}

static void TestSimNewRingWhileDraining()
{
    Sim s(32, 1920, 2);
    s.Play();
    s.Run(500000);
    s.Set(StreamState::Stop);
    s.Engine.DetachRing();
    const RingPlan plan = PlanRing(1024 * 8, 2, 32);        // another period
    CHECK(plan.PeriodFrames == 512);
    s.Ring.assign(plan.Bytes, 0);
    CHECK(s.Engine.AttachRing(s.Ring.data(), plan, 2));
    s.ResetClient();
    s.Play();
    s.Run(1000000);
    CHECK(s.Starts == 2 && s.Stops == 1 && s.PeriodFrames == 512 && !s.Starved);
    s.CheckPattern(s.OutFrames() - 5120, s.OutFrames(), (s.Engine.Stats().Periods - 0ull) * 0 + (s.LastPlay / 8 / 512 + 1 - s.Queue.size()) * 512 - 5120);
}

static void TestSimVolume()
{
    const INT32 ceiling = CeilingGain(12);
    Sim s(32, 960, 2);
    s.ClientOn = false;
    for (size_t i = 0; i < s.Ring.size() / 4; i++) ((INT32*)s.Ring.data())[i] = INT_MIN;
    s.Play();
    s.Run(400000);
    auto now = [&](UINT32 c) { return -(INT64)s.Out[s.Out.size() - 2 + c]; };
    CHECK(now(0) == ceiling && now(1) == ceiling);
    InterlockedExchange(&s.Volume.Level[0], -6 * 65536);
    s.Run(100000);
    CHECK(Near((double)now(0) / ceiling, 0.501187, 1e-6) && now(1) == ceiling);
    InterlockedExchange(&s.Volume.Mute[1], 1);
    s.Run(100000);
    CHECK(now(1) == 0 && now(0) > 0);
    InterlockedExchange(&s.Volume.Mute[1], 0);
    InterlockedExchange(&s.Volume.Level[0], 0x7FFFFFFF);    // nonsense stays below the ceiling
    s.Run(100000);
    CHECK(now(0) == ceiling && now(1) == ceiling);
    InterlockedExchange(&s.Volume.Level[0], -96 * 65536);
    s.Run(100000);
    CHECK(now(0) == 0);
    CheckNoClick(s.Out, ceiling / 240 + 2);
    CHECK(*std::min_element(s.Out.begin(), s.Out.end()) == -ceiling);
    s.Config.CeilingNegDb = 0;              // full scale (0 dBFS)
    InterlockedExchange(&s.Volume.Level[0], 0);
    s.Set(StreamState::Pause);
    s.Run(300000);
    s.Set(StreamState::Run);
    s.Run(400000);
    CHECK(now(0) == CeilingGain(0));
}

static void TestSimProtection()
{
    // The output is the protector applied to the scaled stream, frame by frame and in order.
    for (UINT32 bits : {16u, 32u})
    {
        Sim s(bits, 1920, 2);
        s.Config = {0, false, true};
        s.Play();
        s.Run(3000000);
        const size_t lead = 1920, n = s.OutFrames() - lead;
        std::vector<UINT8> raw(n * PcmFrameBytes(bits));
        for (size_t i = 0; i < 2 * n; i++)
            if (bits == 16) ((INT16*)raw.data())[i] = (INT16)(Pattern(i / 2, i & 1, 16) >> 16);
            else ((INT32*)raw.data())[i] = Pattern(i / 2, i & 1, 32);
        GainRamp ramp[2];
        for (GainRamp& r : ramp) r.Reset(), r.SetTarget(CeilingGain(0));
        std::vector<INT32> want(2 * n);
        INT32 last[2];
        PcmConvert({raw.data(), (UINT32)raw.size(), bits}, 0, (UINT32)n, ramp, CeilingGain(0), want.data(), last);
        SpeakerProtector reference;
        reference.Reset(true, CeilingGain(0));
        reference.Process(want.data(), (UINT32)n);
        CHECK(n > 100000 && !memcmp(want.data(), &s.Out[2 * lead], want.size() * 4));
        const ProtectStats got = s.Engine.Protection(), stats = reference.Stats();
        CHECK(got.Enabled && got.LimiterHits >= stats.LimiterHits && stats.LimiterHits > 1000 && got.MaxCutMilliDb >= stats.MaxCutMilliDb);
    }

    // A loud 500 Hz tone with pauses: no click, no sample above the limiter, heat is kept over a short
    // pause and forgotten after a restart of the hardware.
    Sim s(32, 1920, 2);
    s.Config = {0, false, true};
    s.ClientOn = false;
    for (size_t i = 0; i < s.Ring.size() / 4; i++) ((INT32*)s.Ring.data())[i] = (INT32)(2147483647.0 * std::sin(2 * 3.14159265358979 * (double)(i / 2) / 96));
    s.Play();
    s.Run(5000000);
    CHECK(s.Engine.Protection().ThermalPeakPermille > 2500 && s.Engine.Protection().MaxCutMilliDb > 4500);
    auto top = [&](size_t frames) { INT64 t = 0; for (size_t i = s.Out.size() - 2 * frames; i < s.Out.size(); i++) t = std::max(t, std::abs((INT64)s.Out[i])); return (double)t / 2147483648.0; };
    const double ducked = top(960);
    for (int round = 0; round < 20; round++)
    {
        s.Set(StreamState::Pause);
        s.Run(5000 + round * 2100);
        s.Set(StreamState::Run);
        s.Run(100000 + round * 700);
    }
    CHECK(s.Starts == 1 && top(960) < ducked * 1.02);
    s.Set(StreamState::Stop);
    s.LastPlay = 0;
    s.Run(400000);
    CHECK(!s.On && s.Out.back() == 0);
    CheckNoClick(s.Out, (INT64)(2147483648.0 * (2 * 3.14159265358979 / 96 + 1.0 / 240)));
    for (INT32 v : s.Out) CHECK(std::abs((INT64)v) <= protectdetail::kLimiterPeak);
    CHECK(s.Engine.Protection().ThermalPeakPermille > 2500);        // still readable after the stop
    s.Play();
    s.Run(400000);
    CHECK(s.Starts == 2 && s.Engine.Protection().ThermalPeakPermille < 600 && top(960) > 0.85);

    // Switched off for the next session.
    s.Config.Protect = false;
    s.Set(StreamState::Pause);
    s.Run(300000);
    s.Set(StreamState::Run);
    s.Run(400000);
    CHECK(s.Starts == 3 && !s.Engine.Protection().Enabled && top(960) > 0.9999);

    // The ceiling holds behind the overshoot of the high-pass too.
    Sim low(16, 1920, 2);
    low.Config = {12, false, true};
    low.Play();
    low.Run(1000000);
    for (INT32 v : low.Out) CHECK(std::abs((INT64)v) <= CeilingGain(12));
}

static void TestSimEvents()
{
    Sim s(16, 960, 2);
    int extra[20] = {};
    for (int i = 0; i < 15; i++) CHECK(s.Engine.AddEvent(&extra[i]));
    CHECK(!s.Engine.AddEvent(&extra[15]) && !s.Engine.AddEvent(&extra[3]) && !s.Engine.AddEvent(nullptr));
    s.Play();
    s.Run(1000000);
    const int count = s.Signals[&s.EventStorage];
    CHECK(count > 80 && count <= 86);
    for (int i = 0; i < 15; i++) CHECK(s.Signals[&extra[i]] == count);
    CHECK(s.Engine.RemoveEvent(&extra[3]) && !s.Engine.RemoveEvent(&extra[3]) && !s.Engine.RemoveEvent(nullptr));
    s.Run(500000);
    CHECK(s.Signals[&extra[3]] == count && s.Signals[&extra[4]] > count + 40);
    CHECK(s.Engine.AddEvent(&extra[15]));

    Sim quiet(16, 4800, 1, 480);            // one event per lap
    quiet.ClientOn = false;
    quiet.Play();
    quiet.Run(1150000);
    CHECK(quiet.Signals[&quiet.EventStorage] >= 9 && quiet.Signals[&quiet.EventStorage] <= 10);
}

static void TestSimFaults()
{
    // Start fails: the client is served by the clock, then a retry succeeds.
    {
        Sim s(32, 960, 2);
        s.StartResults = {HwStatus::NoTransport, HwStatus::AmpFailed, HwStatus::Ok};
        s.Play();
        s.Run(900000);
        CHECK(s.Engine.Faulted() && s.Starts == 1 && s.Signals[&s.EventStorage] > 60);
        CHECK(Near(s.Position() / 8.0, 750000 * 0.048, 500));
        s.Run(6500000);
        CHECK(s.Starts == 3 && s.On && s.Engine.Stats().Faults == 2 && s.Engine.Stats().DroppedPeriods > 400);
        CHECK(s.StartTimes[1] - s.StartTimes[0] >= 1000000 && s.StartTimes[2] - s.StartTimes[1] >= 4000000);
        CHECK(s.Out[s.Out.size() - 100] != 0);
        s.Set(StreamState::Stop);
        s.LastPlay = 0;
        s.Run(200000);
        CHECK(!s.On && s.Engine.Idle());
    }
    // Not worth a retry, or never again after the third.
    const std::pair<HwStatus, bool> kinds[] = {{HwStatus::SmmuUnsafe, false}, {HwStatus::MemoryFault, false}, {HwStatus::Quarantined, false},
                                               {HwStatus::WrongFirmware, false}, {HwStatus::NoMemory, true}, {HwStatus::NoTransport, true}};
    for (const auto& [st, retried] : kinds)
    {
        Sim s(32, 960, 2);
        for (int i = 0; i < 50; i++) s.StartResults.push_back(st);
        s.Play();
        s.Run(40000000);
        CHECK(s.Starts == (retried ? 4 : 1) && s.Engine.Faulted() && s.Out.empty());
        const int events = s.Signals[&s.EventStorage];
        CHECK(events > 3800 && s.Engine.Stats().LastFault == st);
        s.Set(StreamState::Pause);
        s.Run(100000);
        CHECK(s.Engine.Idle() && s.Signals[&s.EventStorage] == events);
        s.Set(StreamState::Run);            // a new Run tries again
        s.Run(100000);
        CHECK(s.Starts == (retried ? 5 : 2));
    }
    // While streaming: a stall, a disconnect, a refused write.
    for (int kind = 0; kind < 3; kind++)
    {
        Sim s(32, 960, 2);
        s.Play();
        s.Run(500000);
        if (kind == 0) s.Dead = true;
        if (kind == 1) s.Sick = HwStatus::Disconnected, s.Woken = true;
        if (kind == 2) s.RefuseSubmit = true;
        const UINT64 at = s.Now;
        s.Run(kind == 0 ? 1300000 : 900000);
        CHECK(s.Stops == 1 && s.Engine.Stats().Faults == 1);
        CHECK(s.Engine.Stats().LastFault == (kind == 0 ? HwStatus::Stalled : kind == 1 ? HwStatus::Disconnected : HwStatus::WriteFailed));
        CHECK(s.Reports.size() >= 2 && s.Reports[1].first == EngineEvent::Fault);
        const int events = s.Signals[&s.EventStorage];
        s.Dead = s.RefuseSubmit = false;
        s.Run(2000000);
        CHECK(s.On && s.Starts == 2 && s.Signals[&s.EventStorage] > events + 150 && s.Now > at);
    }
}

static void TestSimPower()
{
    Sim s(32, 1920, 2);
    s.Play();
    s.Run(500000);
    s.Engine.SetPower(false);
    const UINT64 frozen = s.Position();
    s.Run(200000);
    CHECK(!s.On && s.Engine.Idle() && s.Position() == frozen);
    s.Set(StreamState::Pause);
    s.Set(StreamState::Run);                // without power nothing starts
    s.Run(500000);
    CHECK(s.Starts == 1 && s.Position() == frozen);
    s.Engine.SetPower(true);
    s.Run(1000000);
    CHECK(s.On && s.Starts == 2 && s.Position() > frozen + 8 * 30000);
    const UINT64 lastFrame = (s.Engine.Stats().Periods - s.Queue.size()) * 480;
    s.CheckPattern(s.OutFrames() - 9600, s.OutFrames(), lastFrame - 9600);

    // Power goes in the middle of a start.
    Sim t(32, 1920, 2);
    t.DuringStart = [&] { t.Engine.SetPower(false); };
    t.Play();
    t.Run(1000000);
    CHECK(t.Starts == 1 && !t.On && t.Engine.Idle() && t.Engine.Stats().Faults == 0 && t.Out.empty());
}

static void TestSimToggle()
{
    std::mt19937 random(7);
    for (int seed = 0; seed < 30; seed++)
    {
        Sim s(seed & 1 ? 16 : 32, 1920, 2);
        s.ClientOn = false;
        std::fill(s.Ring.begin(), s.Ring.end(), (UINT8)0x40);
        bool stopped = true;
        for (int i = 0; i < 120; i++)
        {
            const UINT32 what = random() % 6;
            if (what == 0) s.Set(StreamState::Stop), stopped = true;
            else if (what == 1) s.Set(StreamState::Pause);
            else if (what == 2) s.Engine.SetPower(random() % 2 != 0);
            else s.Set(StreamState::Run), stopped = false;
            if (stopped) s.LastPlay = 0;
            UINT64 play, write;
            s.Engine.GetPosition(&play, &write);
            s.LastPlay = play;              // Stop moves it back
            s.Run(random() % 4 ? random() % 30000 : random() % 400000);
            s.StartUs = random() % 200000;
        }
        s.Engine.SetPower(true);
        s.Set(StreamState::Stop);
        s.LastPlay = 0;
        s.Run(400000);
        CHECK(!s.On && s.Engine.Idle() && s.Starts >= s.Stops && !s.Engine.Stats().Faults);
        CheckNoClick(s.Out, CeilingGain(12) / 240 + 2);
        CHECK(s.Out.empty() || s.Out.back() == 0);
    }
}

// ---------------------------------------------------------------------------------------
// AudioDevice on the mock phone
// ---------------------------------------------------------------------------------------
static AudioConfig g_config = {12, false};
static AudioConfig TestConfig() { return g_config; }

// Returns one buffer every 10 ms, like the I2S port.
struct RealPacer
{
    MockGlink& M;
    std::atomic<bool> Stop{false};
    std::atomic<int> Limit{1 << 30};
    std::atomic<int> Count{0};
    std::thread T;
    explicit RealPacer(MockGlink& m) : M(m)
    {
        M.Post([this] { M.dsp.paced = true; });
        T = std::thread([this] {
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
            auto next = std::chrono::steady_clock::now();
            while (!Stop)
            {
                next += std::chrono::milliseconds(10);
                std::this_thread::sleep_until(next);
                M.Post([this] {
                    if (Limit <= 0) return;
                    for (auto& b : M.dsp.NextDone()) { Limit--; Count++; M.DeliverToHost(b); }
                });
            }
        });
    }
    ~RealPacer() { Stop = true; T.join(); M.Sync(); M.dsp.paced = false; }
};

struct Rack
{
    Phone P;
    MockGlink M;
    AprHub Hub;
    std::unique_ptr<AudioDevice> D{new AudioDevice};
    std::vector<UINT8> Ring;
    UINT32 Bits = 32;
    std::vector<std::pair<EngineEvent, HwStatus>> Reports;
    int KeptExpected = 0;
    static Rack* s;

    static void OnReport(const AudioDevice&, EngineEvent e, HwStatus st) { s->Reports.push_back({e, st}); }
    Rack()
    {
        s = this;
        g_phone = &P;
        MockGlink::s = &M;
        g_deviceMissing = false;
        g_contigPa = kGoodPa;
        g_config = {12, false};
        P.AmpAllowed = true;
        M.dsp.onRead = [this](UINT64 address, UINT32 size) { P.AdspReads(address, size); };
        M.LinkUp();
        M.Sync();
        Hub.Init();
        D->Init({TestConfig, OnReport}, &Hub);
    }
    ~Rack()
    {
        D->CloseStream();
        CHECK(Hub.Shutdown() == STATUS_SUCCESS);
        M.Sync();
        CHECK(Quiet() && D->Diag().KeptBuffers == KeptExpected);
        D.reset();
        CHECK(!g_timers && !g_poolCount && !g_irqlViolations && !g_targets);
        MockGlink::s = nullptr;
    }
    bool Quiet() { M.Sync(); return !M.ch && !M.link && !g_targets && M.dsp.Clean() && P.PinsRestored() && P.AmpsOff() && !g_contig; }
    bool TakeKept() { const bool kept = g_contig != nullptr; free(g_contig); g_contig = nullptr; KeptExpected += kept; return kept; }
    AudioEngine& E() { return D->Engine(); }
    void Open(UINT32 bits = 32, UINT32 frames = 960, UINT32 parts = 2)
    {
        Bits = bits;
        CHECK(NT_SUCCESS(D->OpenStream(bits)) && D->OpenStream(bits) == STATUS_DEVICE_BUSY);
        const RingPlan plan = PlanRing(frames * PcmFrameBytes(bits), parts, bits);
        Ring.assign(plan.Bytes, 0);
        for (UINT32 i = 0; i < plan.Bytes / PcmFrameBytes(bits); i++)       // a loop, so the host scheduler cannot spoil it
            for (UINT32 c = 0; c < 2; c++)
                if (bits == 16) ((INT16*)Ring.data())[2 * i + c] = (INT16)(Pattern(i, c, 16) >> 16);
                else ((INT32*)Ring.data())[2 * i + c] = Pattern(i, c, 32);
        CHECK(E().AttachRing(Ring.data(), plan, parts));
        ClearLog();
    }
    void ClearLog()
    {
        std::lock_guard<std::recursive_mutex> l(M.lock);
        M.dsp.log.clear();
        P.AmpSeen = 0;
        P.AmpStoppedLate = false;
        P.Pcm.clear();
    }
    void Play() { E().SetState(StreamState::Acquire); E().SetState(StreamState::Pause); E().SetState(StreamState::Run); }
    template <class F> bool Until(F f, int ms = 5000)
    {
        for (const ULONGLONG begin = GetTickCount64(); GetTickCount64() - begin < (ULONGLONG)ms; Sleep(1)) if (f()) return true;
        return f();
    }
    // Statistics belong to the pump thread; an aligned read is good enough to wait on.
    UINT32 Periods() { return *(const volatile UINT32*)&E().Stats().Periods; }
    UINT32 Faults() { return *(const volatile UINT32*)&E().Stats().Faults; }
    bool WaitPeriods(UINT32 n, int ms = 8000) { const UINT32 from = Periods(); return Until([&] { return Periods() >= from + n; }, ms); }
    bool WaitOff() { return Until([&] { return E().Idle() && P.PinsRestored(); }); }
    void CheckLoop(size_t lead)             // everything after the ramp is the ring, in order
    {
        const INT32 gain = CeilingGain(g_config.CeilingNegDb);
        const size_t frames = P.Pcm.size() / 2, loop = Ring.size() / PcmFrameBytes(Bits);
        size_t wrong = 0;
        for (size_t i = 0; i < 2 * lead; i++) wrong += P.Pcm[i] != 0;
        for (size_t i = lead + 240; i < frames; i++)
            for (UINT32 c = 0; c < 2; c++) wrong += P.Pcm[2 * i + c] != ScaleSample(Pattern((i - lead) % loop, c, Bits), gain, gain);
        CHECK(frames > lead + 240 && wrong == 0);
    }
    std::vector<UINT32> Commands()          // without the buffers
    {
        std::lock_guard<std::recursive_mutex> l(M.lock);
        std::vector<UINT32> log;
        for (UINT32 op : M.dsp.log) if (op != 0x10DAB) log.push_back(op);
        return log;
    }
};
Rack* Rack::s = nullptr;

static const std::vector<UINT32> kStartLog = {0x1292C, 0x100F3, 0x100EF, 0x100E5, 0x10DB3, 0x10D92, 0x10D98, 0x10326, 0x10325, 0x10DAA};
static const std::vector<UINT32> kStopLog = {0x10BCD, 0x10D94, 0x10327, 0x100E6, 0x100F3};
static std::vector<UINT32> Join(std::vector<UINT32> a, const std::vector<UINT32>& b) { a.insert(a.end(), b.begin(), b.end()); return a; }

static void Lifecycle(UINT32 bits, UINT32 frames, bool receiver)
{
    Rack r;
    g_config.Receiver = receiver;
    RealPacer pacer(r.M);
    r.Open(bits, frames);
    CHECK(r.Quiet());                       // opening a stream switches nothing on
    KEVENT events[2];
    for (KEVENT& e : events) { KeInitializeEvent(&e, SynchronizationEvent, FALSE); CHECK(r.E().AddEvent(&e)); }
    r.E().SetState(StreamState::Acquire);
    r.E().SetState(StreamState::Pause);
    Sleep(50);
    CHECK(r.Quiet() && r.Commands().empty());

    r.E().SetState(StreamState::Run);
    CHECK(r.Until([&] { return r.Periods() > 0; }));
    CHECK(r.P.AmpSeen == (receiver ? 1 : 3) && r.P.AmpOnAt == 4); // after the port start, before the stream is opened
    if (receiver) {
        // Receiver (handset): top earpiece (0x34) active without boost, bottom speaker (0x35) stays in Powerdown.
        CHECK((r.P.I2c.Top.Regs[0] & 0x19) == 0x08);        // DCA=0, AMPE=1, PWDN=0
        CHECK((r.P.I2c.Bottom.Regs[0] & 0x19) == 0x01);     // DCA=0, AMPE=0, PWDN=1
    } else {
        // Speaker: both amplifiers active with boost enabled.
        CHECK((r.P.I2c.Top.Regs[0] & 0x19) == 0x18);        // DCA=1, AMPE=1, PWDN=0
        CHECK((r.P.I2c.Bottom.Regs[0] & 0x19) == 0x18);     // DCA=1, AMPE=1, PWDN=0
    }
    // The position is read at DISPATCH_LEVEL all the time.
    std::atomic<bool> done{false};
    std::atomic<int> backwards{0}, signals{0};
    std::thread reader([&] {
        UINT64 last = 0;
        const UINT64 size = r.Ring.size();
        while (!done)
        {
            const KIRQL old = t_irql;
            t_irql = DISPATCH_LEVEL;
            UINT64 play = 0, write = 0;
            r.E().GetPosition(&play, &write);
            t_irql = old;
            if ((play + size - last) % size > size / 2) backwards++;
            last = play;
            YieldProcessor();
        }
    });
    std::thread client([&] { while (!done) if (WaitForSingleObject(events[0].h, 100) == WAIT_OBJECT_0) signals++; });
    const UINT32 from = r.Periods();
    const auto begin = std::chrono::steady_clock::now();
    Sleep(3000);                            // several seconds of periods
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    const UINT32 period = r.E().PeriodFrames();
    CHECK(Near(r.Periods() - from, seconds * 100, 8));      // the pacer returns one period per 10 ms
    done = true;
    reader.join();
    client.join();
    CHECK(!backwards && Near(signals * (double)(r.Ring.size() / PcmFrameBytes(bits) / 2), (r.Periods() - from) * (double)period, 6.0 * period));
    CHECK(r.Commands() == kStartLog);

    r.E().SetState(StreamState::Pause);
    UINT64 play1, write1, play2, write2;
    r.E().GetPosition(&play1, &write1);
    CHECK(r.WaitOff() && r.Quiet());
    r.E().GetPosition(&play2, &write2);
    CHECK(play1 == play2 && write1 == write2);
    CHECK(r.Commands() == Join(kStartLog, kStopLog) && !r.P.AmpStoppedLate);
    CHECK(r.P.Pcm.size() >= 6 * period && !r.P.Pcm.back());
    const std::vector<int32_t> played = r.P.Pcm;
    r.P.Pcm.resize((played.size() / 2 - 3 * period) * 2);   // the fade and the silence behind it
    r.CheckLoop(((1920 + period - 1) / period) * period);
    CHECK(r.M.dsp.maxPending <= 4 + (period < 480 ? 4u : 0u));

    r.ClearLog();
    r.E().SetState(StreamState::Run);
    CHECK(r.WaitPeriods(50));
    r.E().GetPosition(&play2, &write2);
    for (KEVENT& e : events) CHECK(r.E().RemoveEvent(&e));
    r.E().SetState(StreamState::Stop);
    r.E().GetPosition(&play1, &write1);
    CHECK(!play1 && !write1 && r.WaitOff() && r.Quiet());
    CHECK(r.Commands() == Join(kStartLog, kStopLog) && r.P.AmpOffAt == r.M.dsp.log.size() - kStopLog.size());
    r.E().DetachRing();
    r.D->CloseStream();
    CHECK(r.Reports.size() == 4 && r.Reports[0].first == EngineEvent::Started && r.Reports[1].first == EngineEvent::Stopped);
    CHECK(!r.Faults() && r.D->Diag().Step == HwStep::Running && r.D->Diag().StartMs && !r.D->Diag().SafetyResets);
    CHECK((r.D->Diag().AmpStatus1[0] & 0xE000) == 0xE000 && (r.D->Diag().AmpStatus0[0] & 0x40));
    if (receiver) CHECK(r.D->Diag().AmpStatus0[1] == 0 && r.D->Diag().AmpStatus1[1] == 0);
    else CHECK((r.D->Diag().AmpStatus0[1] & 0x40) && (r.D->Diag().AmpStatus1[1] & 0xE000) == 0xE000);
}
static void TestStackLifecycle32() { Lifecycle(32, 960, false); }
static void TestStackLifecycle16() { Lifecycle(16, 1920, true); }

static void TestStackProtection()
{
    Rack r;
    g_config = {0, false, true};
    RealPacer pacer(r.M);
    r.Open();
    r.Play();
    CHECK(r.WaitPeriods(100));
    r.E().SetState(StreamState::Stop);
    CHECK(r.WaitOff() && r.Quiet() && !r.Faults());
    INT64 top = 0;
    for (int32_t v : r.P.Pcm) top = std::max(top, std::abs((INT64)v));
    CHECK(top == protectdetail::kLimiterPeak && !r.P.Pcm.back());
    const ProtectStats stats = r.E().Protection();
    CHECK(stats.Enabled && stats.LimiterHits > 1000 && stats.MaxCutMilliDb > 500 && stats.ThermalPeakPermille > 100);
}

static void TestStackSmmu()
{
    Rack r;
    RealPacer pacer(r.M);
    for (const SmmuCase& c : kSmmuCases)
    {
        const auto saved = r.P.Smmu;
        r.P.Smmu[c.Offset] = c.Value;
        r.Reports.clear();
        r.Open();
        r.Play();
        CHECK(r.Until([&] { return !r.Reports.empty(); }));
        CHECK(r.Reports[0].first == EngineEvent::Fault && r.Reports[0].second == HwStatus::SmmuUnsafe && r.D->Diag().Smmu.Blockers == c.Blocker);
        CHECK(r.Commands().empty() && r.M.opens == 0 && !r.P.Resets && !r.P.AmpSeen && !g_contig);     // nothing at all happened
        UINT64 play1, play2, write;
        r.E().GetPosition(&play1, &write);
        Sleep(12);
        r.E().GetPosition(&play2, &write);
        CHECK(play1 != play2);              // the client is not stuck
        r.D->CloseStream();
        r.P.Smmu = saved;
    }
    // The bank is activated between the first check and the map command.
    r.P.SmmuChecks = 0;
    r.P.OnSmmuCheck = [&](int n) { if (n == 2) r.P.Smmu[0x96000] |= 1; };
    r.Reports.clear();
    r.Open();
    r.Play();
    CHECK(r.Until([&] { return !r.Reports.empty(); }) && r.Reports[0].second == HwStatus::SmmuUnsafe && r.D->Diag().Step == HwStep::SmmuAtMap);
    std::vector<UINT32> log = r.Commands();
    CHECK(std::count(log.begin(), log.end(), 0x10D92u) == 0 && std::count(log.begin(), log.end(), 0x10BCDu) == 1);
    r.D->CloseStream();
    CHECK(r.Quiet());
    r.P.Smmu[0x96000] &= ~1u;
    // The ADSP faults on its first read: no client sample may follow, and the buffer stays.
    r.P.SmmuChecks = 0;
    r.P.OnSmmuCheck = [&](int n) { if (n == 4) r.P.Smmu[0x96058] = 0x402; };
    r.Reports.clear();
    r.Open();
    r.Play();
    CHECK(r.Until([&] { return !r.Reports.empty(); }) && r.Reports[0].second == HwStatus::MemoryFault && r.D->Diag().Step == HwStep::SmmuFirstRead);
    for (int32_t v : r.P.Pcm) CHECK(v == 0);
    CHECK(!r.Periods());
    r.D->CloseStream();
    CHECK(r.TakeKept() && r.Quiet());
    r.P.OnSmmuCheck = nullptr;
    r.P.Smmu[0x96058] = 0x400;
}

static void TestStackRefused()
{
    Rack r;
    RealPacer pacer(r.M);
    // Each command refused in turn: everything is undone and the buffer comes back.
    for (UINT32 op : {0x100F3u, 0x100E5u, 0x10DB3u, 0x10D92u, 0x10D98u, 0x10325u, 0x10DAAu})
    {
        { std::lock_guard<std::recursive_mutex> l(r.M.lock); r.M.dsp.failOpcode[op] = 7; }
        r.Reports.clear();
        r.Open();
        r.Play();
        CHECK(r.Until([&] { return !r.Reports.empty(); }) && r.Reports[0].first == EngineEvent::Fault && r.D->Diag().Code == EPI_APR_DSP_ERROR);
        CHECK(!r.P.AmpOn && r.P.AmpsOff() && !g_contig);
        r.D->CloseStream();
        { std::lock_guard<std::recursive_mutex> l(r.M.lock); r.M.dsp.failOpcode.clear(); }
        CHECK(r.Quiet());
    }
    {
        std::lock_guard<std::recursive_mutex> l(r.M.lock);
        r.M.dsp.failOpcode[0x10326] = 3;    // V5 refused: V8
    }
    r.Open();
    r.Play();
    CHECK(r.WaitPeriods(5));
    std::vector<UINT32> log = r.Commands();
    CHECK(std::count(log.begin(), log.end(), 0x1036Au) == 1);
    r.D->CloseStream();
    CHECK(r.Quiet());
    { std::lock_guard<std::recursive_mutex> l(r.M.lock); r.M.dsp.failOpcode.clear(); }

    // An amplifier is missing, its PLL does not lock, wrong firmware, no memory below 4 GiB, no GLINK device.
    const std::pair<std::function<void(bool)>, HwStatus> broken[] = {
        {[&](bool on) { r.P.BottomFitted = !on; r.P.Refresh(); }, HwStatus::AmpFailed},
        {[&](bool on) { r.P.PllWorks = !on; }, HwStatus::AmpFailed},
        {[&](bool on) { r.M.dsp.admVersion = on ? 3 : 4; }, HwStatus::WrongFirmware},
        {[&](bool on) { g_contigPa = on ? 0x100000000ull : kGoodPa; }, HwStatus::NoMemory},
        {[&](bool on) { g_contigPa = on ? 0xFFFF1000ull : kGoodPa; }, HwStatus::NoMemory},
        {[&](bool on) { g_deviceMissing = on; }, HwStatus::NoTransport},
    };
    for (auto& b : broken)
    {
        b.first(true);
        r.Reports.clear();
        r.Open();
        r.Play();
        CHECK(r.Until([&] { return !r.Reports.empty(); }) && r.Reports[0].second == b.second && !r.P.AmpOn);
        r.D->CloseStream();
        CHECK(r.Commands().empty() || !(std::count(r.M.dsp.log.begin(), r.M.dsp.log.end(), 0x10DB3u)));
        CHECK(r.Quiet());
        b.first(false);
    }
    // One of them goes away again: the engine finds out by itself.
    r.P.PllWorks = false;
    r.Reports.clear();
    r.Open();
    r.Play();
    CHECK(r.Until([&] { return !r.Reports.empty(); }));
    r.P.PllWorks = true;
    CHECK(r.WaitPeriods(20) && r.E().Stats().Starts == 2);
}

static void TestStackTimeout()
{
    Rack r;
    RealPacer pacer(r.M);
    r.Open();
    r.Play();
    CHECK(r.WaitPeriods(30));
    pacer.Limit = 0;                        // WRITE_DONE stops coming
    ULONGLONG begin = GetTickCount64();
    CHECK(r.Until([&] { return r.Faults() == 1; }) && GetTickCount64() - begin < 2000);
    CHECK(r.E().Stats().LastFault == HwStatus::Stalled && r.P.AmpsOff() && r.Quiet());
    pacer.Limit = 1 << 30;
    CHECK(r.WaitPeriods(20) && r.E().Stats().Starts == 2);          // recovered by itself

    // The ADSP does not answer at all: Close still returns.
    pacer.Limit = 0;
    {
        std::lock_guard<std::recursive_mutex> l(r.M.lock);
        for (UINT32 op : {0x10BCDu, 0x10D94u, 0x10327u, 0x100E6u, 0x100F3u}) r.M.dsp.mute[op] = 1000;
    }
    begin = GetTickCount64();
    r.E().SetState(StreamState::Pause);
    CHECK(GetTickCount64() - begin < 50);   // SetState does not wait for the hardware
    r.D->CloseStream();
    const ULONGLONG took = GetTickCount64() - begin;
    CHECK(took < 4500 && r.P.AmpsOff() && r.P.PinsRestored() && r.TakeKept());
    printf("  close against a silent ADSP: %llu ms\n", took);
    r.M.LinkDown();                         // a restarted ADSP
    r.M.Sync();
    r.M.LinkUp();
    r.M.Post([&] { r.M.dsp.mute.clear(); r.M.dsp.paced = true; });
    r.M.Sync();
    pacer.Limit = 1 << 30;
    r.Open();
    r.Play();
    CHECK(r.WaitPeriods(20));
}

static void TestStackDisconnect()
{
    Rack r;
    RealPacer pacer(r.M);
    r.Open();
    r.Play();
    CHECK(r.WaitPeriods(30));
    const ULONGLONG begin = GetTickCount64();
    r.M.LinkDown();
    CHECK(r.Until([&] { return r.Faults() == 1; }) && GetTickCount64() - begin < 1500);
    CHECK(r.E().Stats().LastFault == HwStatus::Disconnected && r.P.AmpsOff() && r.P.PinsRestored() && r.D->Diag().KeptBuffers == 1);
    CHECK(r.TakeKept());                    // before the retry allocates another one
    r.M.LinkUp();
    r.M.Post([&] { r.M.dsp.paced = true; });
    CHECK(r.WaitPeriods(20));               // plays again
    r.E().SetState(StreamState::Stop);
    CHECK(r.WaitOff() && r.Quiet());
    r.D->CloseStream();

    // Every crash costs one buffer; after the fourth nothing is lent any more.
    for (int i = 0; i < 3; i++)
    {
        r.Open();
        r.Play();
        CHECK(r.WaitPeriods(5));
        r.M.LinkDown();
        CHECK(r.Until([&] { return r.D->Diag().KeptBuffers == i + 2 && r.E().Faulted(); }));
        CHECK(r.TakeKept());
        r.D->CloseStream();
        r.M.LinkUp();
        r.M.Post([&] { r.M.dsp.paced = true; });
        r.M.Sync();
    }
    r.Open();
    r.Reports.clear();
    r.Play();
    CHECK(r.Until([&] { return !r.Reports.empty(); }) && r.Reports[0].second == HwStatus::Quarantined);
    CHECK(r.Commands().empty() && !g_contig);
}

static void TestStackPower()
{
    Rack r;
    RealPacer pacer(r.M);
    r.D->SetPower(false);                   // no stream at all
    r.D->SetPower(true);
    r.Open();
    r.D->SetPower(false);                   // stream open, never started
    r.D->SetPower(true);
    for (int i = 0; i < 3; i++)
    {
        r.Play();
        CHECK(r.WaitPeriods(20 + i * 7));
        const ULONGLONG begin = GetTickCount64();
        r.D->SetPower(false);               // D3 while playing: everything is off when it returns
        CHECK(GetTickCount64() - begin < 2000 && r.P.AmpsOff() && r.P.PinsRestored() && r.E().Idle() && r.Quiet());
        UINT64 play1, play2, write;
        r.E().GetPosition(&play1, &write);
        Sleep(50);
        r.E().GetPosition(&play2, &write);
        CHECK(play1 == play2 && r.Quiet());
        r.D->SetPower(true);                // D0: goes on by itself
        CHECK(r.WaitPeriods(20));
    }
    // D3 during the start.
    r.E().SetState(StreamState::Stop);
    CHECK(r.WaitOff());
    for (DWORD ms : {1u, 20u, 60u, 120u})
    {
        r.Play();
        Sleep(ms);
        r.D->SetPower(false);
        CHECK(r.Quiet() && r.E().Idle());
        r.E().SetState(StreamState::Stop);
        r.D->SetPower(true);
        Sleep(5);
        CHECK(r.Quiet());
    }
    // D3 races with the close of the stream.
    for (int i = 0; i < 5; i++)
    {
        r.Play();
        CHECK(r.WaitPeriods(3));
        std::thread power([&] { r.D->SetPower(false); CHECK(r.P.AmpsOff()); });
        r.D->CloseStream();
        const ULONGLONG begin = GetTickCount64();
        power.join();
        CHECK(GetTickCount64() - begin < 3000);
        r.D->SetPower(true);
        r.Open();
    }
    CHECK(!r.Faults());
}

static void TestStackToggle()
{
    Rack r;
    RealPacer pacer(r.M);
    r.Open(16, 960);
    std::mt19937 random(3);
    ULONGLONG slowest = 0;
    for (int i = 0; i < 150; i++)
    {
        const ULONGLONG begin = GetTickCount64();
        r.E().SetState(StreamState::Run);
        const int kind = random() % 3;
        if (kind) Sleep(random() % (kind == 1 ? 20 : 120));
        r.E().SetState(random() % 2 ? StreamState::Pause : StreamState::Stop);
        slowest = std::max(slowest, GetTickCount64() - begin);
        if (random() % 4 == 0) Sleep(random() % 60);
    }
    CHECK(slowest < 250);                   // the sleeps and nothing else
    r.E().SetState(StreamState::Run);
    CHECK(r.WaitPeriods(20));
    for (int i = 0; i < 5; i++)             // close and reopen without a pause
    {
        r.D->CloseStream();
        CHECK(r.Quiet());
        r.Open(i & 1 ? 32 : 16, 1000 + 333 * i);
        r.Play();
        CHECK(r.WaitPeriods(2));
    }
    r.E().SetState(StreamState::Stop);
    CHECK(r.WaitOff() && r.Quiet() && !r.Faults() && !r.D->Diag().KeptBuffers);
}

static void TestStackUnconfirmedClose()
{
    Rack r;
    RealPacer pacer(r.M);
    r.Open();
    r.Play();
    CHECK(r.WaitPeriods(5));
    r.M.holdCloseAck = true;                // GLINK never confirms the close
    r.D->CloseStream();
    CHECK(r.P.AmpsOff() && r.P.PinsRestored() && !g_contig);
    CHECK(r.Hub.Shutdown() == STATUS_DEVICE_BUSY && r.D->Diag().Release == STATUS_DEVICE_BUSY);
    r.Reports.clear();
    r.Open();
    r.Play();                               // no second channel on top of it
    CHECK(r.Until([&] { return !r.Reports.empty(); }) && r.Reports[0].second == HwStatus::NoTransport && r.M.opens == 1);
    r.M.ReleaseCloseAck();
    CHECK(r.WaitPeriods(5));                // the retry works
}

#ifndef EPIAUDIO_WAVERT_MAIN             // duplex_capture_test.cxx includes this file for its mocks
#define EPIAUDIO_WAVERT_MAIN main
#endif
int EPIAUDIO_WAVERT_MAIN(int argc, char** argv)
{
    timeBeginPeriod(1);
    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    struct { const char* name; void (*run)(); } tests[] = {
        {"pcm: gain table and ceiling", TestGain},
        {"pcm: 16 and 32 bit conversion, wrap", TestConvert},
        {"pcm: ramps and fade-out", TestRamp},
        {"plan: ring sizes and periods", TestPlan},
        {"sim: content, position, events", TestSimContent},
        {"sim: bursts and a late pump", TestSimJitter},
        {"sim: pause and resume", TestSimPause},
        {"sim: stop and detach", TestSimStop},
        {"sim: another ring while draining", TestSimNewRingWhileDraining},
        {"sim: volume and mute", TestSimVolume},
        {"sim: speaker protection", TestSimProtection},
        {"sim: notification events", TestSimEvents},
        {"sim: faults and retries", TestSimFaults},
        {"sim: power", TestSimPower},
        {"sim: random toggling", TestSimToggle},
        {"stack: lifecycle 32 bit speaker", TestStackLifecycle32},
        {"stack: lifecycle 16 bit receiver", TestStackLifecycle16},
        {"stack: speaker protection", TestStackProtection},
        {"stack: SMMU refusal and fault", TestStackSmmu},
        {"stack: refused commands and broken parts", TestStackRefused},
        {"stack: WRITE_DONE timeout, silent ADSP", TestStackTimeout},
        {"stack: GLINK disconnect", TestStackDisconnect},
        {"stack: D3 and D0", TestStackPower},
        {"stack: rapid toggling", TestStackToggle},
        {"stack: close never confirmed", TestStackUnconfirmedClose},
    };
    int ran = 0;
    for (auto& t : tests)
    {
        if (argc > 1 && !strstr(t.name, argv[1])) continue;
        const ULONGLONG begin = GetTickCount64();
        const int failed = g_flowFailures;
        t.run();
        printf("%s: %.1f s%s\n", t.name, (GetTickCount64() - begin) / 1000.0, g_flowFailures != failed ? "  <-- FAILED" : "");
        fflush(stdout);
        ran++;
    }
    if (!ran) { printf("no test with that name\n"); return 2; }
    if (g_failures) g_flowFailures += g_failures;       // checks inside the mocks
    printf("%s: %d checks, %d failures\n", g_flowFailures ? "FAIL" : "PASS", g_flowChecks + g_i2cChecks, g_flowFailures);
    return g_flowFailures ? 1 : 0;
}
