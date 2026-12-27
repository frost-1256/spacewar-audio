// SPDX-License-Identifier: MIT
//
// Host tests of the microphones and of both directions together, below PortCls. No device
// access. Build and run with src/probe/build_host_tests.cmd duplex_capture_test. An
// argument runs only the tests whose name contains it.
//
//   "sim":     CaptureEngine on a virtual clock, against a simulated ADSP and an event-driven
//              client that compares every frame it reads.
//   "mic", "duplex": AudioCore as the driver uses it (two pump threads, one shared GLINK
//              channel, APR, LPASS, SoundWire, codec, amplifiers) on the mock phone, in real
//              time. mic_model.hxx fails the test for every LPASS access without votes,
//              clocks and a running ADSP.
#define EPIAUDIO_WAVERT_MAIN wavert_main
#include "wavert_engine_test.cxx"
#include "mic_model.hxx"

// ---------------------------------------------------------------------------------------
// Samples
// ---------------------------------------------------------------------------------------
static void TestMicPcm()
{
    const INT32 full = VolumeGain(0, false, 0);
    for (int s = -32768; s <= 32767; s++) CHECK(ScaleMicSample((INT16)s, full, 4096) == s);         // untouched at 0 dB
    for (UINT32 db = 0; db <= kMicBoostMaxDb; db++)
        for (LONG level : {0, -6 * 65536, -20 * 65536, -60 * 65536})
            for (int s : {-32768, -20000, -331, -1, 0, 1, 77, 4096, 32767})
            {
                const double want = s * std::pow(10.0, (db + level / 65536.0) / 20);
                CHECK(Near(ScaleMicSample((INT16)s, VolumeGain(level, false, 0), pcmdetail::kBoost.Q12[db]), std::min(32767.0, std::max(-32768.0, want)),
                           0.51 + std::fabs(want) * 2e-4));
            }
    for (int s : {-32768, 32767}) CHECK(ScaleMicSample((INT16)s, 0, pcmdetail::kBoost.Q12[30]) == 0);

    // Mute is hard: the whole period, from its first sample. The way back is a ramp.
    GainRamp ramp[2];
    INT16 pcm[2 * 480];
    const INT32 gain[2] = {full, full};
    const auto run = [&](bool left, bool right, INT32 boost = 4096) {
        for (INT16& s : pcm) s = 10000;
        ProcessMicPeriod(pcm, 480, 2, ramp, gain, {left, right}, boost);
    };
    run(false, false);
    CHECK(pcm[0] < 100 && pcm[2 * 239] == 10000 && pcm[2 * 479 + 1] == 10000);
    run(true, false);
    for (UINT32 i = 0; i < 480; i++) CHECK(pcm[2 * i] == 0 && pcm[2 * i + 1] == 10000);
    run(false, false);
    for (UINT32 i = 0; i < 480; i++) CHECK(pcm[2 * i + 1] == 10000 && (i ? pcm[2 * i] >= pcm[2 * i - 2] : pcm[0] < 100));
    CHECK(pcm[2 * 240] == 10000);

    MicMeter meter;
    CHECK(!meter.Peak() && !meter.Rms());
    std::vector<INT16> wave;
    for (int i = 0; i < 48000; i++) wave.push_back((INT16)(i & 1 ? 3000 : -3000));
    meter.Add(wave.data(), 48000);
    CHECK(meter.Peak() == 3000 && meter.Rms() == 3000);
    const INT16 low = -32768;
    meter.Add(&low, 1);
    CHECK(meter.Peak() == 32768 && meter.Rms() >= 3000 && meter.Rms() < 3010);
    meter.Reset();
    for (int i = 0; i < 100; i++) meter.Add(&low, 1);
    CHECK(meter.Rms() == 32768 || meter.Rms() == 32767);
    meter.Reset();
    const INT16 pairs[] = {5, 20000, -5, 20000, 5, 20000};
    meter.Add(pairs, 3, 2);
    CHECK(meter.Peak() == 5 && meter.Rms() == 5);

    INT16 copy[8] = {1, 2, 3, -4, 99, 99, 99, 99};
    DuplicateMono(copy, 4);
    for (int i = 0; i < 8; i++) CHECK(copy[i] == (i / 2 == 3 ? -4 : i / 2 + 1));
}

static void TestMicPlan()
{
    for (UINT32 channels : {1u, 2u})
        for (UINT32 n : {0u, 1u, 2u, 3u})
            for (UINT32 bytes = 1; bytes < 100000; bytes += bytes < 9000 ? 1 : 997)
            {
                const RingPlan p = PlanCaptureRing(bytes, n, channels);
                const UINT32 frame = 2 * channels, frames = p.Bytes / frame, parts = n ? n : 1, asked = (bytes + frame - 1) / frame;
                CHECK(p.Bytes && p.Bytes % (frame * parts) == 0 && frames >= asked && (frames / parts) % p.PeriodFrames == 0 && 2 * p.PeriodFrames <= frames);
                CHECK(p.PeriodFrames >= 240 && p.PeriodFrames <= 512 && p.PeriodFrames * frame % 32 == 0 && p.Depth == 8);     // the ADSP needs 32 bytes
            }
    // Whole pages, as Windows asks for an exclusive stream. 8192 in mono: IAudioClient::Initialize() with duration 0.
    CHECK(PlanCaptureRing(8192, 0, 1).Bytes == 8192 && PlanCaptureRing(8192, 0, 1).PeriodFrames == 512);
    for (UINT32 channels : {1u, 2u})
        for (UINT32 n : {0u, 1u, 2u})
            for (UINT32 bytes = 4096; bytes <= 192000 * 2 * channels; bytes += 4096) CHECK(PlanCaptureRing(bytes, n, channels).Bytes == bytes);
    CHECK(PlanCaptureRing(1920, 2, 1).Bytes == 1920 && PlanCaptureRing(1920, 2, 1).PeriodFrames == 480);
    CHECK(PlanCaptureRing(3840, 2, 2).Bytes == 3840 && !PlanCaptureRing(3840, 2, 3).Bytes && !PlanCaptureRing(3840, 2, 0).Bytes && !PlanCaptureRing(0, 2, 1).Bytes);
}

// ---------------------------------------------------------------------------------------
// Engine on a virtual clock
// ---------------------------------------------------------------------------------------
constexpr int kSimCycle = 29989;
static INT16 SimVoice(UINT64 frame, UINT32 channel) { return (INT16)(1 + (frame + 5000 * channel) % kSimCycle); }
static int SimNext(int v) { return v % kSimCycle + 1; }

struct MicSim : IAudioPlatform, IMicHw
{
    UINT64 Now = 5000000;
    bool Locked = false, Woken = true;
    UINT64 PumpAt = 0, PumpBlockedUntil = 0;
    CaptureConfig Config = {10, 0, {1, 5}};
    UINT32 Input[2] = {};
    std::vector<std::pair<EngineEvent, HwStatus>> Reports;

    // Hardware
    bool On = false, Dead = false;
    std::deque<UINT32> Queue;               // empty periods at the ADSP
    std::map<UINT32, UINT64> Filled;        // returned, not read yet -> first frame
    UINT32 Done = 0, NextSequence = 0, NextRead = 0, Frames = 0, Channels = 0;
    UINT64 DoneAt = 0, Frame = 0, OpenAt = 0;
    UINT32 BurstOf = 1;
    UINT64 StartUs = 120000, SettleUs = 380000;
    std::deque<HwStatus> StartResults;
    HwStatus Sick = HwStatus::Ok, ReadResult = HwStatus::Ok;
    bool RefuseSubmit = false;
    int Starts = 0, Stops = 0, Lost = 0;
    UINT32 Gain = 0;
    UINT64 OffAt = 0;
    std::vector<UINT64> StartTimes;
    std::function<void()> DuringStart;

    // Client
    CaptureEngine Engine;
    VolumeState Volume = {};
    std::vector<UINT8> Ring;
    UINT32 Parts = 2, NextPart = 0;
    int Commits = 0, Events = 0, EventStorage = 0;
    UINT64 ClientDelay = 3000, ClientAt = 0, LastPlay = 0;
    std::vector<INT16> In;                  // what the client read, interleaved

    UINT64 NowUs() override { return Now; }
    UINT8 Lock() override { CHECK(!Locked); Locked = true; return 0; }
    void Unlock(UINT8) override { CHECK(Locked); Locked = false; }
    void SignalClient(void* e) override { CHECK(Locked && e == &EventStorage); Commits++; Events++; ClientAt = Now + ClientDelay; }
    void WakePump() override { Woken = true; }
    CaptureConfig ReadCaptureConfig() override { CHECK(!Locked); return Config; }
    void Report(EngineEvent e, HwStatus s) override { CHECK(!Locked); Reports.push_back({e, s}); }

    HwStatus Start(const MicStart& s, const volatile LONG* abort) override
    {
        CHECK(!Locked && !On && s.Depth == 8 && s.PeriodFrames == Engine.PeriodFrames());
        CHECK(s.Channels == (Engine.Format().Channels == 2 && s.Input[0] != s.Input[1] ? 2u : 1u));
        Input[0] = s.Input[0], Input[1] = s.Input[1];
        Starts++;
        StartTimes.push_back(Now);
        Gain = s.AnalogGain;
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
        Sick = ReadResult = HwStatus::Ok;
        Frames = s.PeriodFrames;
        Channels = s.Channels;
        Queue.clear();
        Filled.clear();
        Done = NextRead = 0;
        NextSequence = s.Depth;
        for (UINT32 i = 0; i < s.Depth; i++) Queue.push_back(i);
        OpenAt = Now + SettleUs;
        DoneAt = Now;                       // Start() returns with the first period written
        Tick();
        return HwStatus::Ok;
    }
    HwStatus Poll(bool* settled) override { CHECK(!Locked && On); *settled = Now >= OpenAt; return Sick; }
    UINT32 Completed() override { return Done; }
    HwStatus Read(UINT32 q, INT16* out) override
    {
        CHECK(!Locked && On && q == NextRead && Filled.count(q));
        NextRead++;
        if (ReadResult != HwStatus::Ok) return ReadResult;
        for (UINT32 i = 0; i < Frames; i++) for (UINT32 c = 0; c < Channels; c++) out[i * Channels + c] = SimVoice(Filled[q] + i, c);
        Filled.erase(q);
        return HwStatus::Ok;
    }
    bool Submit(UINT32 q) override
    {
        CHECK(!Locked && On && q == NextSequence);
        if (RefuseSubmit) return false;
        NextSequence++;
        Queue.push_back(q);
        CHECK(Queue.size() + Filled.size() <= 8);
        return true;
    }
    void Stop() override { CHECK(!Locked); if (On) { Stops++; OffAt = Now; } On = false; Queue.clear(); Filled.clear(); }
    void Tick()
    {
        while (On && !Dead && Now >= DoneAt)
        {
            for (UINT32 i = 0; i < BurstOf; i++)
            {
                if (Queue.empty()) Lost++;
                else { Filled[Queue.front()] = Frame; Queue.pop_front(); Done++; Woken = true; }
                Frame += Frames;
            }
            DoneAt += Frames * 1000 / 48 * BurstOf;
        }
    }

    explicit MicSim(UINT32 channels = 1, UINT32 frames = 960, UINT32 parts = 2, UINT32 forcePeriod = 0) : Parts(parts)
    {
        Engine.Init(this, this, &Volume);
        CHECK(Engine.SetFormat(channels) && !Engine.SetFormat(3) && !Engine.SetFormat(0));
        RingPlan plan = PlanCaptureRing(frames * 2 * channels, parts, channels);
        if (forcePeriod) plan = {frames * 2 * channels, forcePeriod, 8};
        Ring.assign(plan.Bytes, 0xEE);
        CHECK(Engine.AttachRing(Ring.data(), plan, parts) && Engine.AddEvent(&EventStorage) && !Engine.SetFormat(3 - channels));
    }
    UINT32 Frame2() const { return FrameBytes(Engine.Format()); }
    void ReadPart()                         // the part that the event completed
    {
        const size_t samples = Ring.size() / 2 / Parts;
        const INT16* p = (const INT16*)Ring.data() + NextPart * samples;
        In.insert(In.end(), p, p + samples);
        NextPart = (NextPart + 1) % Parts;
    }
    UINT64 Position()
    {
        UINT64 play = 0, write = 0;
        Engine.GetPosition(&play, &write);
        CHECK(play == write && play < Ring.size() && play % Frame2() == 0);
        const UINT64 moved = (play + Ring.size() - LastPlay % Ring.size()) % Ring.size();
        CHECK(moved <= Ring.size() / 2);    // never backwards
        LastPlay += moved;
        // Nothing the position covers is unwritten memory.
        if (moved && Commits + Events) CHECK(*(const UINT16*)(Ring.data() + (play + Ring.size() - 2) % Ring.size()) != 0xEEEE);
        return LastPlay;
    }
    void ResetClient() { NextPart = 0; LastPlay = 0; Commits = 0; In.clear(); }
    void Run(UINT64 us)
    {
        const UINT64 end = Now + us;
        int spins = 0;
        while (Now < end)
        {
            const UINT64 before = Now;
            UINT64 next = std::min(end, Now + 1000);
            const UINT64 pump = std::max(Woken ? Now : std::max(Now, PumpAt), PumpBlockedUntil);
            next = std::min(next, std::max(Now, pump));
            if (On && !Dead) next = std::min(next, std::max(Now, DoneAt));
            if (Commits) next = std::min(next, std::max(Now, ClientAt));
            Now = next;
            Tick();
            if (Commits && Now >= ClientAt)
            {
                CHECK(Commits == 1);        // one event for each part
                Commits = 0;
                // The part is complete: the position is behind it.
                const UINT64 behind = Position() % Ring.size(), part = Ring.size() / Parts, at = NextPart * part;
                CHECK((behind + Ring.size() - at) % Ring.size() >= part || Parts == 1);
                ReadPart();
            }
            if ((Woken || Now >= PumpAt) && Now >= PumpBlockedUntil)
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
    size_t InFrames() const { return In.size() / Engine.Format().Channels; }
    INT16 At(size_t frame, UINT32 c) const { return In[frame * Engine.Format().Channels + c]; }
    size_t Lead() const { size_t i = 0; while (i < In.size() && !In[i]) i++; return i / Engine.Format().Channels; }
    // From `from` on every frame follows the one before. Returns the number of breaks.
    int Breaks(size_t from, size_t to) const
    {
        int breaks = 0;
        for (size_t i = from + 1; i < to; i++)
            for (UINT32 c = 0; c < Engine.Format().Channels; c++) breaks += At(i, c) != SimNext(At(i - 1, c));
        return breaks;
    }
};

static void TestSimMicContent()
{
    const struct { UINT32 channels, frames, parts; } cases[] = {
        {1, 960, 2}, {2, 960, 2}, {1, 1920, 2}, {2, 882, 2}, {1, 480, 2}, {2, 9600, 2}, {1, 5000, 2}, {2, 3000, 3}, {1, 4096, 1}, {2, 1000, 1}};
    for (const auto& c : cases)
    {
        MicSim s(c.channels, c.frames, c.parts);
        s.ClientDelay = 1000;
        s.Play();
        s.Run(3000000);
        const UINT32 period = s.Engine.PeriodFrames();
        CHECK(s.Starts == 1 && !s.Stops && !s.Lost && s.Gain == 10 && s.Engine.LatencyFrames() == 2 * period);
        const CaptureStats stats = s.Engine.Stats();
        CHECK(!stats.Overruns && !stats.Faults && stats.Channels == c.channels);
        for (UINT32 ch = 0; ch < 2; ch++)
            CHECK(ch < c.channels ? stats.PeakAbs[ch] > 29000 && stats.RmsAbs[ch] > 10000 && stats.RmsAbs[ch] < 25000 : !stats.PeakAbs[ch] && !stats.RmsAbs[ch]);
        // Zeros until the filters are through, then a ramp of 5 ms, then every frame once and in order.
        // With a single event for the whole ring its first period is written again before the client can read it.
        const size_t lead = c.parts > 1 ? s.Lead() : 0;
        if (c.parts > 1)
        {
            CHECK(Near((double)lead / 48, s.SettleUs / 1000.0, 25) && stats.SilentPeriods * period <= lead && lead < (stats.SilentPeriods + 1) * period);
            CHECK(s.InFrames() > lead + 100000 && s.Breaks(lead + 240, s.InFrames()) == 0);
            for (UINT32 ch = 0; ch < c.channels; ch++) CHECK(s.At(lead + 240, ch) == SimVoice((UINT64)stats.SilentPeriods * period + 240, ch));
        }

        const UINT64 before = s.Position(), at = s.Now;
        const int events = s.Events;
        s.Run(1000000);
        CHECK(Near((double)(s.Position() - before) / s.Frame2(), (s.Now - at) * 0.048, 60));
        CHECK(Near(s.Events - events, 48000.0 / (s.Ring.size() / s.Frame2() / c.parts), 1.5));
    }
}

// One microphone for both channels: the hardware runs in mono, the client gets it twice. Numbers that are no microphone
// mean the default.
static void TestSimMicInputs()
{
    const struct { UINT32 Left, Right, UsedLeft, UsedRight; } cases[] = {{5, 5, 5, 5}, {3, 3, 3, 3}, {5, 3, 5, 3}, {0, 0, 5, 5}, {2, 5, 5, 5}, {1, 9, 1, 5}};
    for (UINT32 channels : {1u, 2u})
        for (const auto& c : cases)
            for (UINT32 frames : {960u, 1024u, 3000u})
            {
                MicSim s(channels, frames);
                s.Config.Input[0] = c.Left;
                s.Config.Input[1] = c.Right;
                s.ClientDelay = 1000;
                s.Play();
                s.Run(1500000);
                const bool twice = channels == 2 && c.UsedLeft == c.UsedRight;
                CHECK(s.Starts == 1 && s.Input[0] == c.UsedLeft && s.Input[1] == c.UsedRight && s.Channels == (channels == 2 && !twice ? 2u : 1u));
                const CaptureStats stats = s.Engine.Stats();
                CHECK(stats.Channels == channels && stats.Config.Input[0] == c.UsedLeft && stats.Config.Input[1] == c.UsedRight && !stats.Overruns);
                const size_t lead = s.Lead();
                CHECK(s.InFrames() > lead + 40000 && s.Breaks(lead + 240, s.InFrames()) == 0);
                if (!twice) continue;
                size_t wrong = 0;
                for (size_t i = 0; i < s.InFrames(); i++) wrong += s.At(i, 0) != s.At(i, 1);
                CHECK(!wrong && stats.PeakAbs[0] == stats.PeakAbs[1] && stats.RmsAbs[0] == stats.RmsAbs[1] && stats.RmsAbs[0] > 10000);
            }
}

// PlanCaptureRing() never does this, but the engine has to stay inside the ring.
static void TestSimMicOddRing()
{
    const struct { UINT32 channels, frames, period; } cases[] = {{1, 2000, 480}, {2, 1999, 512}, {1, 7777, 240}, {2, 1000, 400}};
    for (const auto& c : cases)
    {
        MicSim s(c.channels, c.frames, 1, c.period);
        std::vector<UINT8> guarded(s.Ring.size() + 256, 0xC3);
        s.Engine.DetachRing();
        CHECK(s.Engine.AttachRing(guarded.data() + 128, {(UINT32)s.Ring.size(), c.period, 8}, 0));
        s.Engine.RemoveAllEvents();
        // Follow the position. The data behind it is complete.
        std::vector<INT16> heard;
        s.Play();
        UINT64 last = 0;
        for (int i = 0; i < 2000; i++)
        {
            s.Run(1000);
            UINT64 play, write;
            s.Engine.GetPosition(&play, &write);
            for (; last != play; last = (last + 2) % s.Ring.size()) heard.push_back(*(const INT16*)(guarded.data() + 128 + last));
        }
        size_t lead = 0;
        while (lead < heard.size() && !heard[lead]) lead++;
        lead -= lead % c.channels;
        size_t wrong = 0;
        for (size_t i = lead + 241 * c.channels; i < heard.size(); i++) wrong += heard[i] != SimNext(heard[i - c.channels]);
        CHECK(heard.size() > lead + 48000 && wrong == 0);
        for (size_t i = 0; i < 128; i++) CHECK(guarded[i] == 0xC3 && guarded[guarded.size() - 1 - i] == 0xC3);
        s.Engine.DetachRing();
    }
}

static void TestSimMicLate()
{
    for (UINT32 burst : {2u, 3u})
    {
        MicSim s(1, 960, 2);                // the ADSP returns several periods at once
        s.BurstOf = burst;
        s.Play();
        s.Run(3000000);
        const size_t lead = s.Lead();
        CHECK(!s.Lost && !s.Engine.Stats().Overruns && s.InFrames() > lead + 90000 && s.Breaks(lead + 240, s.InFrames()) == 0);
    }
    for (UINT64 block : {15000ull, 25000ull, 50000ull, 75000ull, 200000ull})
    {
        MicSim s(2, 960, 2);                // the pump thread does not get the processor
        s.Play();
        s.Run(1500000);
        const size_t from = s.InFrames();
        s.PumpBlockedUntil = s.Now + block;
        s.Run(1500000);
        // Short delays are absorbed. Long ones cost samples, once, and are counted; the client goes on.
        const int breaks = s.Breaks(from - 960, s.InFrames());
        CHECK(s.Engine.Stats().Faults == 0 && (s.Lost != 0) == (block > 80000));
        if (block <= 25000) CHECK(!breaks && !s.Engine.Stats().Overruns);
        else CHECK(breaks && breaks <= 4 && s.Engine.Stats().Overruns);
        CHECK(s.InFrames() > from + 48000);
    }
}

static void TestSimMicStop()
{
    for (StreamState to : {StreamState::Pause, StreamState::Stop, StreamState::Acquire})
    {
        MicSim s(1, 960, 2);
        s.Play();
        s.Run(1004000);
        const UINT64 play = s.Position(), at = s.Now;
        s.Set(to);
        if (to == StreamState::Stop) s.ResetClient();
        else CHECK(s.Position() == play);
        s.Run(2000);
        CHECK(!s.On && s.Stops == 1 && s.OffAt - at < 1500 && s.Engine.Idle());         // off at once
        const UINT64 frozen = s.Position();
        CHECK(frozen == (to == StreamState::Stop ? 0 : play));
        s.Run(500000);
        CHECK(s.Position() == frozen && s.Starts == 1 && s.Reports.size() == 2 && s.Reports[1].first == EngineEvent::Stopped);

        const std::vector<UINT8> kept = s.Ring;
        s.Set(StreamState::Run);            // and again: silence first, like the first time
        s.Run(300000);
        CHECK(s.Starts == 2 && s.Engine.Stats().Starts == 2 && s.Position() > frozen);
        s.Run(1200000);
        CHECK(s.In.back() != 0 && !s.Lost);
        s.Engine.DetachRing();
        std::fill(s.Ring.begin(), s.Ring.end(), (UINT8)0x77);
        s.LastPlay = 0;
        s.Commits = 0;
        s.Run(100000);
        CHECK(!s.On && std::count(s.Ring.begin(), s.Ring.end(), (UINT8)0x77) == (ptrdiff_t)s.Ring.size());      // not touched again
        s.Set(StreamState::Stop);
        CHECK(s.Engine.RemoveEvent(&s.EventStorage));
    }
    MicSim s(1, 960, 2);                    // the client changes its mind while the hardware starts
    s.DuringStart = [&] { s.Set(StreamState::Pause); };
    s.Play();
    s.Run(300000);
    CHECK(s.Starts == 1 && !s.On && s.Engine.Idle() && s.Reports.empty());
    s.DuringStart = [&] { s.Set(StreamState::Pause); s.Set(StreamState::Run); s.DuringStart = nullptr; };
    s.Set(StreamState::Run);
    s.Run(1000000);
    CHECK(s.Starts == 3 && s.On && !s.Engine.Stats().Faults);
    s.Engine.SetPower(false);               // D3 while recording
    s.Run(5000);
    CHECK(!s.On && s.Engine.Idle());
    s.Engine.SetPower(true);
    s.Run(1000000);
    CHECK(s.On && s.Starts == 4);
}

static void TestSimMicVolume()
{
    MicSim s(2, 960, 2);
    s.Play();
    s.Run(1500000);
    const auto settle = [&] { s.Run(100000); s.In.clear(); s.Run(200000); };
    settle();
    CHECK(s.Breaks(0, s.InFrames()) == 0);
    s.Volume.Mute[0] = s.Volume.Mute[1] = 1;
    settle();
    CHECK(s.In.size() > 10000 && std::count(s.In.begin(), s.In.end(), (INT16)0) == (ptrdiff_t)s.In.size());     // exact zeros
    s.Volume.Mute[0] = 0;                   // one channel
    settle();
    for (size_t i = 0; i < s.InFrames(); i++) if (s.At(i, 1) || !s.At(i, 0)) { CHECK(!"mute of one channel"); break; }
    s.Volume.Mute[1] = 0;
    s.Volume.Level[0] = -6 * 65536;
    s.Volume.Level[1] = kVolumeMin;
    settle();
    for (size_t i = 0; i < s.InFrames(); i++) if (s.At(i, 1) || s.At(i, 0) > 29989 * 0.502) { CHECK(!"volume"); break; }
    s.Volume.Level[0] = s.Volume.Level[1] = 0;
    settle();
    CHECK(s.Breaks(0, s.InFrames()) == 0 && !s.Engine.Stats().Faults);
    // The meter does not depend on any of this.
    CHECK(s.Engine.Stats().PeakAbs[0] > 29000);

    MicSim mono(1, 960, 2);                 // mute on either channel silences a mono stream
    mono.Volume.Mute[1] = 1;
    mono.Config = {99, 99};                 // out of range
    mono.Play();
    mono.Run(1500000);
    CHECK(std::count(mono.In.begin(), mono.In.end(), (INT16)0) == (ptrdiff_t)mono.In.size() && mono.Gain == 20 && mono.Engine.Stats().Config.BoostDb == 30);
    mono.Volume.Mute[1] = 0;
    mono.Run(500000);
    CHECK(mono.In.back() == 32767);         // the boost saturates instead of wrapping
}

static void TestSimMicFaults()
{
    const HwStatus all[] = {HwStatus::SmmuUnsafe, HwStatus::NoMemory, HwStatus::NoTransport, HwStatus::WrongFirmware, HwStatus::PinsFailed, HwStatus::PortFailed,
                            HwStatus::StreamFailed, HwStatus::MemoryFault, HwStatus::Disconnected, HwStatus::WriteFailed, HwStatus::Stalled, HwStatus::Quarantined,
                            HwStatus::PowerFailed, HwStatus::CodecFailed, HwStatus::WrongHardware};
    for (HwStatus bad : all)
    {
        MicSim s(1, 960, 2);
        s.StartResults = {bad, bad, bad, bad, bad};
        s.Play();
        s.Run(30000000);
        CHECK(s.Starts == (HwRetryable(bad) ? 4 : 1) && s.Engine.Stats().LastFault == bad && s.Engine.Faulted() && !s.On);
        if (HwRetryable(bad)) CHECK(Near((double)(s.StartTimes[1] - s.StartTimes[0]), 1.12e6, 2e4) && Near((double)(s.StartTimes[3] - s.StartTimes[2]), 16.12e6, 2e4));
        // The client gets silence at the nominal rate.
        CHECK(s.In.size() > 48000 * 28 && std::count(s.In.begin(), s.In.end(), (INT16)0) == (ptrdiff_t)s.In.size());
        s.Set(StreamState::Stop);
        s.ResetClient();
        s.Run(50000);
        s.StartResults.clear();
        s.Set(StreamState::Run);            // a new Run starts from the beginning
        s.Run(1000000);
        CHECK(s.On && s.In.back() != 0);
    }
    for (int kind = 0; kind < 4; kind++)
    {
        MicSim s(1, 960, 2);
        s.Play();
        s.Run(1000000);
        if (kind == 0) s.Sick = HwStatus::Disconnected;
        if (kind == 1) s.Dead = true;       // READ_DONE stops coming
        if (kind == 2) s.RefuseSubmit = true;
        if (kind == 3) s.ReadResult = HwStatus::MemoryFault;
        s.Run(kind == 1 ? 1100000 : 100000);
        CHECK(s.Engine.Faulted() && !s.On && s.Stops == 1);
        CHECK(s.Engine.Stats().LastFault == (kind == 0 ? HwStatus::Disconnected : kind == 1 ? HwStatus::Stalled : kind == 2 ? HwStatus::WriteFailed : HwStatus::MemoryFault));
        const size_t from = s.In.size();    // silence instead of the old data in the ring
        s.Run(200000);
        CHECK(s.In.size() > from + 7000 && std::count(s.In.begin() + (ptrdiff_t)from + 1920, s.In.end(), (INT16)0) == (ptrdiff_t)(s.In.size() - from - 1920));
        s.Dead = s.RefuseSubmit = false;
        s.Run(3000000);
        CHECK(s.On == (kind != 3) && (kind == 3 || s.In.back() != 0));      // a memory fault is not repeated
    }
}

static void TestSimMicToggle()
{
    std::mt19937 random(4711);
    for (int seed = 0; seed < 150; seed++)
    {
        MicSim s(1 + seed % 2, 960, 2);
        s.ClientDelay = 0;
        for (int i = 0; i < 60; i++)
        {
            const int what = (int)(random() % 6);
            if (what == 0) { s.Set(StreamState::Stop); s.ResetClient(); }
            else if (what == 1) s.Set(StreamState::Pause);
            else if (what == 2) s.Engine.SetPower(random() % 2 != 0);
            else s.Set(StreamState::Run);
            UINT64 play, write;
            s.Engine.GetPosition(&play, &write);
            s.LastPlay = play;
            s.StartUs = random() % 200000;
            s.Commits = 0;
            s.NextPart = (UINT32)(play / (s.Ring.size() / 2));
            s.Run(random() % 4 ? random() % 30000 : random() % 700000);
        }
        s.Engine.SetPower(true);
        s.Set(StreamState::Stop);
        s.ResetClient();
        s.Run(300000);
        CHECK(!s.On && s.Engine.Idle() && !s.Engine.Stats().Faults && !s.Lost);
    }
}

// ---------------------------------------------------------------------------------------
// AudioCore on the mock phone
// ---------------------------------------------------------------------------------------
static const CaptureConfig kMicTestConfig = {10, 0, {kMicInputDefault, 3}};
static CaptureConfig g_micConfig = kMicTestConfig;

struct Duplex
{
    Phone P;
    MockGlink M;
    MicModel H;
    std::unique_ptr<AudioCore> C{new AudioCore};
    std::vector<UINT8> Ring, MicRing;
    std::mutex ReportLock;
    std::vector<std::pair<EngineEvent, HwStatus>> Reports, MicReports;
    UINT64 Frame = 1;
    int KeptSpeaker = 0, KeptMic = 0;
    std::function<void(MockDsp::ReadReply&, UINT8*)> Tamper;
    bool Running = true;
    static Duplex* s;

    static void OnReport(const AudioDevice&, EngineEvent e, HwStatus st) { std::lock_guard<std::mutex> l(s->ReportLock); s->Reports.push_back({e, st}); }
    static void OnMicReport(const CaptureDevice&, EngineEvent e, HwStatus st) { std::lock_guard<std::mutex> l(s->ReportLock); s->MicReports.push_back({e, st}); }
    static CaptureConfig MicConfig() { return g_micConfig; }
    Duplex()
    {
        s = this;
        g_phone = &P;
        MockGlink::s = &M;
        g_extra = &H;
        g_deviceMissing = false;
        g_contigPa = kGoodPa;
        g_contigDual = true;
        g_contigMicPa = kMicPa;
        g_config = {12, false, false};
        g_micConfig = kMicTestConfig;
        P.AmpAllowed = true;
        // As found on the phone.
        H.LogRequired = false;
        H.PinCtl = H.PinCtl0 = 0x001;
        H.PinIo = H.PinIo0 = 0;
        for (UINT32 pin : {0u, 0x1000u, 0x2000u, 0xE000u}) H.Preset(MicModel::LPI + pin, 0xC01);
        H.Efuse = 0x0A;
        H.ResetCodec();
        M.dsp.onRead = [this](UINT64 address, UINT32 size) { P.AdspReads(address, size); };
        M.dsp.onWrite = [this](MockDsp::ReadReply& r) { Hear(r); };
        M.LinkUp();
        M.Sync();
        C->Init({TestConfig, OnReport}, {MicConfig, OnMicReport});
        CHECK(NT_SUCCESS(C->Speaker().OpenStream(32)));
        const RingPlan plan = PlanRing(960 * 8, 2, 32);
        Ring.assign(plan.Bytes, 0);
        for (UINT32 i = 0; i < 960; i++) for (UINT32 c = 0; c < 2; c++) ((INT32*)Ring.data())[2 * i + c] = Pattern(i, c, 32);
        CHECK(Spk().AttachRing(Ring.data(), plan, 2));
        OpenMic(1);
        ClearLog();
    }
    ~Duplex()
    {
        C->CloseStreams();
        CHECK(C->Release() == STATUS_SUCCESS);
        CHECK(Quiet() && C->Speaker().Diag().KeptBuffers == KeptSpeaker && C->Mic().Diag().KeptBuffers == KeptMic);
        C.reset();
        CHECK(!g_timers && !g_poolCount && !g_irqlViolations && !g_targets);
        g_extra = nullptr;
        g_contigDual = false;
        MockGlink::s = nullptr;
    }
    AudioEngine& Spk() { return C->Speaker().Engine(); }
    CaptureEngine& Mic() { return C->Mic().Engine(); }
    void OpenMic(UINT32 channels, UINT32 frames = 960)
    {
        CHECK(NT_SUCCESS(C->Mic().OpenStream(StreamFormat{channels, 16})));
        CHECK(C->Mic().OpenStream(StreamFormat{channels, 16}) == STATUS_DEVICE_BUSY);
        const RingPlan plan = PlanCaptureRing(frames * 2 * channels, 2, channels);
        MicRing.assign(plan.Bytes, 0);
        CHECK(Mic().AttachRing(MicRing.data(), plan, 2));
    }
    void ReopenMic(UINT32 channels, UINT32 frames = 960) { C->Mic().CloseStream(); OpenMic(channels, frames); }
    void Hear(MockDsp::ReadReply& r)
    {
        const UINT64 ring = (g_contigMicPa + 0x1000) | 1ull << 32, offset = r.address - ring;
        CHECK(g_contigMic && offset % 0x1000 == 0 && offset < 0x10000 && r.size <= 0x1000);
        if (!g_contigMic || offset >= 0x10000) return;
        UINT8* slot = g_contigMic + 0x1000 + offset;
        for (UINT32 i = 0; i < 0x1000; i++) if (slot[i] != 0xA5) { CHECK(!"the buffer was not filled again"); break; }
        const UINT32 frames = r.size / (2 * M.dsp.readChannels);
        HearPeriod(H, slot, M.dsp.readChannels, Frame, frames);
        Frame += frames;
        if (Tamper) Tamper(r, slot);
    }
    void ClearLog()
    {
        std::lock_guard<std::recursive_mutex> l(M.lock);
        M.dsp.log.clear();
        M.dsp.rejected.clear();
        P.Pcm.clear();
    }
    bool Quiet()
    {
        M.Sync();
        const bool quiet = !M.ch && !M.link && !g_targets && M.dsp.Clean() && P.PinsRestored() && P.AmpsOff() && H.AllBack() && !g_contig && !g_contigMic;
        if (!quiet)
            printf("    channel %d/%d/%d, ADSP %d, speaker %d/%d, microphones %d (mapped %zu, bus %u, pin %X/%X, codec %d/%d), buffers %d/%d\n", M.ch != nullptr, M.link != nullptr,
                   g_targets.load(), M.dsp.Clean(), P.PinsRestored(), P.AmpsOff(), H.AllBack(), H.Mapped.size(), H.Swr[4], H.PinCtl, H.PinIo, H.WasReset, H.CodecWrites,
                   g_contig != nullptr, g_contigMic != nullptr);
        return quiet;
    }
    bool TakeKept() { const bool kept = g_contig != nullptr; free(g_contig); g_contig = nullptr; KeptSpeaker += kept; return kept; }
    bool TakeKeptMic() { const bool kept = g_contigMic != nullptr; free(g_contigMic); g_contigMic = nullptr; KeptMic += kept; return kept; }
    void SpkRun(bool on) { Spk().SetState(on ? StreamState::Run : StreamState::Stop); }
    void MicRun(bool on) { Mic().SetState(on ? StreamState::Run : StreamState::Stop); }
    template <class F> bool Until(F f, int ms = 6000)
    {
        for (const ULONGLONG begin = GetTickCount64(); GetTickCount64() - begin < (ULONGLONG)ms; Sleep(1)) if (f()) return true;
        return f();
    }
    static UINT32 Peek(const UINT32& v) { return *(const volatile UINT32*)&v; }
    UINT32 SpkPeriods() { return Peek(Spk().Stats().Periods); }
    UINT32 MicPeriods() { return Mic().Stats().Periods; }
    bool WaitSpk(UINT32 n, int ms = 8000) { const UINT32 from = SpkPeriods(); return Until([&] { return SpkPeriods() >= from + n; }, ms); }
    bool WaitMic(UINT32 n, int ms = 8000) { const UINT32 from = MicPeriods(); return Until([&] { return MicPeriods() >= from + n; }, ms); }
    bool SpkOff() { return Until([&] { return Spk().Idle() && P.PinsRestored(); }); }
    bool MicOff() { return Until([&] { return Mic().Idle() && !H.Mapped.size(); }); }
    std::vector<UINT32> Commands()
    {
        std::lock_guard<std::recursive_mutex> l(M.lock);
        std::vector<UINT32> log;
        for (UINT32 op : M.dsp.log) if (op != 0x10DAB && op != 0x10DAC) log.push_back(op);
        return log;
    }
    size_t Rejected() { std::lock_guard<std::recursive_mutex> l(M.lock); return M.dsp.rejected.size(); }
};
Duplex* Duplex::s = nullptr;

// Follows the capture position like a client and keeps what it reads.
struct Listener
{
    Duplex& D;
    std::vector<INT16> In;
    KEVENT Event;
    std::atomic<bool> Stop{false};
    std::thread T;
    int Backwards = 0;
    explicit Listener(Duplex& d) : D(d)
    {
        KeInitializeEvent(&Event, SynchronizationEvent, FALSE);
        CHECK(D.Mic().AddEvent(&Event));
        T = std::thread([this] {
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
            UINT64 last = 0;
            const UINT64 size = D.MicRing.size();
            while (!Stop)
            {
                WaitForSingleObject(Event.h, 2);
                UINT64 play = 0, write = 0;
                D.Mic().GetPosition(&play, &write);
                if ((play + size - last) % size > size * 3 / 4) { Backwards++; last = play; continue; }
                for (; last != play; last = (last + 2) % size) In.push_back(*(const INT16*)(D.MicRing.data() + last));
            }
        });
    }
    ~Listener() { Finish(); }
    void Finish() { if (!T.joinable()) return; Stop = true; T.join(); CHECK(D.Mic().RemoveEvent(&Event)); }
    // Zeros, a ramp, and then the microphones of g_micConfig without a break.
    void Check(UINT32 channels, size_t minimum)
    {
        size_t lead = 0;
        while (lead < In.size() && !In[lead]) lead++;
        lead -= lead % channels;
        const size_t frames = In.size() / channels, from = lead / channels + 240;
        CHECK(!Backwards && from > 48000 * 25 / 100 && frames > from + minimum);
        if (frames <= from + 1) return;
        size_t wrong = 0;
        for (size_t i = from + 1; i < frames; i++)
        {
            for (UINT32 c = 0; c < channels; c++) wrong += !VoiceOf(g_micConfig.Input[c]).Follows(In[(i - 1) * channels + c], In[i * channels + c]);
        }
        CHECK(wrong == 0);
    }
};

static void CheckSpeakerLoop(Duplex& d, size_t lead = 1920)
{
    std::lock_guard<std::recursive_mutex> l(d.M.lock);
    const INT32 gain = CeilingGain(g_config.CeilingNegDb);
    const auto& pcm = d.P.Pcm;
    const size_t frames = pcm.size() / 2;
    size_t wrong = 0;
    for (size_t i = 0; i < 2 * lead && i < pcm.size(); i++) wrong += pcm[i] != 0;
    for (size_t i = lead + 240; i < frames; i++)
        for (UINT32 c = 0; c < 2; c++) wrong += pcm[2 * i + c] != ScaleSample(Pattern((i - lead) % 960, c, 32), gain, gain);
    CHECK(frames > lead + 240 && wrong == 0);
}

static const std::vector<UINT32> kMicStartLog = {0x1292C, 0x100F4, 0x100F4, 0x100F3, 0x100F3, 0x100EF, 0x100E5, 0x10DB4, 0x10C10, 0x10D92, 0x10326, 0x10325, 0x10DAA};
static const std::vector<UINT32> kMicStopLog = {0x10BCD, 0x10D94, 0x10327, 0x100E6, 0x100F3, 0x100F3, 0x100F6, 0x100F6};

static void MicLifecycle(UINT32 channels, UINT32 frames)
{
    Duplex d;
    d.ReopenMic(channels, frames);
    RealPacer pacer(d.M);
    d.Mic().SetState(StreamState::Acquire);
    d.Mic().SetState(StreamState::Pause);
    Sleep(50);
    CHECK(d.Quiet() && d.Commands().empty() && !d.H.Accesses);      // an open stream switches nothing on
    for (int round = 0; round < 2; round++)
    {
        d.ClearLog();
        Listener ear(d);
        d.MicRun(true);
        CHECK(d.WaitMic(200));
        CHECK(d.Commands() == kMicStartLog && !d.M.dsp.missedReads && d.M.dsp.maxPendingReads <= 8);
        CHECK(d.H.Codec[0x3011] == 10 && d.H.Codec[0x3026] == 0x63 && !d.H.Codec[0x3022] && d.H.Codec[0x3025] == (channels == 2 ? 0x63u : 0u));
        ear.Finish();
        ear.Check(channels, 48000);
        const ULONGLONG begin = GetTickCount64();
        d.Mic().SetState(round ? StreamState::Stop : StreamState::Pause);
        CHECK(d.MicOff() && GetTickCount64() - begin < 400);
        CHECK(d.Quiet() && !d.H.ResetHigh() && d.Commands() == Join(kMicStartLog, kMicStopLog) && !d.Rejected());
        d.Mic().SetState(StreamState::Stop);
    }
    const MicDiag& diag = d.C->Mic().Diag();
    const CaptureStats stats = d.Mic().Stats();
    CHECK(diag.CodecId == 0x010D && diag.Variant == 5 && diag.SwrDevice == 1 && diag.Step == MicStep::Running && diag.StartMs && diag.StartMs < 1000);
    CHECK(!diag.VotesLeft && !diag.UndoFailures && !diag.StrayWrites && !diag.KeptBuffers && !diag.TimeJumps && diag.BufferPa == kMicPa + 0x1000);
    CHECK(stats.Starts == 2 && !stats.Faults && !stats.Overruns && stats.PeakAbs[0] == 3996 && stats.RmsAbs[0] > 1000);
    CHECK(stats.PeakAbs[1] == (channels == 2 ? 6982u : 0u));
    CHECK(d.MicReports.size() == 4 && d.MicReports[0].first == EngineEvent::Started && d.MicReports[3].first == EngineEvent::Stopped && d.Reports.empty());
}
static void TestMicMono() { MicLifecycle(1, 960); }
static void TestMicStereo() { MicLifecycle(2, 1920); }

// What an installation without any setting records: AMIC5 on every channel, never AMIC1, which is silent on the phone.
// Then every other choice.
static void TestMicInputs()
{
    Duplex d;
    RealPacer pacer(d.M);
    for (UINT32 channels : {1u, 2u})
        for (UINT32 n = 0; n < 10; n++)
        {
            static const UINT32 amic[] = {1, 3, 5};
            g_micConfig = kMicConfigDefault;
            CHECK(g_micConfig.Input[0] == 5 && g_micConfig.Input[1] == 5 && g_micConfig.AnalogGain == 18 && g_micConfig.BoostDb == 6);
            if (n) g_micConfig.Input[0] = amic[(n - 1) / 3], g_micConfig.Input[1] = amic[(n - 1) % 3];
            g_micConfig.BoostDb = 0;
            if (channels == 1 && n > 1 && n % 3 != 1) continue;     // the right one does not matter
            d.ReopenMic(channels);
            Listener ear(d);
            d.MicRun(true);
            CHECK(d.WaitMic(60));
            ear.Finish();
            ear.Check(channels, 4000);
            const CaptureStats stats = d.Mic().Stats();
            for (UINT32 c = 0; c < channels; c++) CHECK(stats.PeakAbs[c] && stats.PeakAbs[c] <= VoiceOf(g_micConfig.Input[c]).Peak());
            CHECK(d.M.dsp.micChannels == (channels == 2 && g_micConfig.Input[0] != g_micConfig.Input[1] ? 2 : 1));
            d.MicRun(false);
            CHECK(d.MicOff() && d.Quiet() && !stats.Faults);
        }
}

// Whatever the pin was before, it comes back, and the codec has been through its reset.
static void TestMicResetPin()
{
    const struct { UINT32 Ctl, Io; } pins[] = {{0x3C0, 2}, {0x3C0, 0}, {0x001, 0}, {0x201, 2}};
    for (const auto& p : pins)
    {
        Duplex d;
        d.H.PinCtl = d.H.PinCtl0 = p.Ctl;
        d.H.PinIo = d.H.PinIo0 = p.Io;
        RealPacer pacer(d.M);
        d.MicRun(true);
        CHECK(d.WaitMic(3));
        d.MicRun(false);
        CHECK(d.MicOff() && d.Quiet() && d.H.WasReset && !d.C->Mic().Diag().UndoFailures);
    }
}

static void TestMicVolumeStack()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.MicRun(true);
    CHECK(d.WaitMic(80));
    for (LONG& v : d.MicRing.size() ? (LONG(&)[2])d.C->Mic().Volume().Mute : (LONG(&)[2])d.C->Mic().Volume().Mute) v = TRUE;
    CHECK(d.WaitMic(5));
    const size_t loud = (size_t)std::count_if(d.MicRing.begin(), d.MicRing.end(), [](UINT8 b) { return b != 0; });
    CHECK(loud == 0);
    for (volatile LONG& v : d.C->Mic().Volume().Mute) v = FALSE;
    CHECK(d.WaitMic(5));
    CHECK(std::count(d.MicRing.begin(), d.MicRing.end(), (UINT8)0) < (ptrdiff_t)d.MicRing.size() / 4);
    d.MicRun(false);
    CHECK(d.MicOff() && d.Quiet());
}

static void TestMicSmmu()
{
    Duplex d;
    RealPacer pacer(d.M);
    for (const SmmuCase& c : kSmmuCases)
    {
        const auto saved = d.P.Smmu;
        d.P.Smmu[c.Offset] = c.Value;
        const size_t reports = d.MicReports.size();
        d.MicRun(true);
        CHECK(d.Until([&] { return d.MicReports.size() > reports; }));
        CHECK(d.MicReports.back().second == HwStatus::SmmuUnsafe && d.C->Mic().Diag().Smmu.Blockers == c.Blocker);
        Sleep(30);
        CHECK(d.Commands().empty() && !d.H.Accesses && d.M.opens == 0 && !g_contigMic);     // nothing at all happened
        d.MicRun(false);
        CHECK(d.MicOff());
        d.P.Smmu = saved;
    }
    // The bank changes at each of the later checks, or records a fault.
    for (int n = 2; n <= 5; n++)
        for (int kind = 0; kind < 2; kind++)
        {
            d.P.SmmuChecks = 0;
            d.P.OnSmmuCheck = [&](int check) { if (check == n) { if (kind) d.P.Smmu[0x96058] = 0x402; else d.P.Smmu[0x96000] |= 1; } };
            const size_t reports = d.MicReports.size();
            d.MicRun(true);
            CHECK(d.Until([&] { return d.MicReports.size() > reports; }));
            if (n < 5) CHECK(d.MicReports.back().second == (n == 2 ? HwStatus::SmmuUnsafe : HwStatus::MemoryFault));
            else CHECK(d.MicReports.back().first == EngineEvent::Started);
            d.MicRun(false);
            CHECK(d.MicOff() && d.TakeKeptMic() == (n > 2));
            d.P.OnSmmuCheck = nullptr;
            d.P.Smmu[0x96000] &= ~1u;
            d.P.Smmu[0x96058] = 0x400;
            CHECK(d.Quiet());
            if (d.KeptMic == 4)             // enough: no more memory for this ADSP
            {
                d.MicRun(true);
                CHECK(d.Until([&] { return d.MicReports.back().second == HwStatus::Quarantined; }) && d.Quiet());
                d.MicRun(false);
                CHECK(d.MicOff());
                return;
            }
        }
    CHECK(!"the quarantine was not reached");
}

// Every command of the start refused, with playback going on. The speaker must not notice.
static void TestMicCommands()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.SpkRun(true);
    CHECK(d.WaitSpk(5));
    const size_t base = d.Commands().size();
    // 13 commands after the version query, less the buffers, which are not counted in advance.
    for (int n = 1; n <= 12; n++)
    {
        const size_t reports = d.MicReports.size();
        std::atomic<int> count{0};
        {
            std::lock_guard<std::recursive_mutex> l(d.M.lock);
            d.M.dsp.failMic = n;
        }
        d.MicRun(true);
        CHECK(d.Until([&] { return d.MicReports.size() > reports; }));
        const auto result = d.MicReports.back();
        if (n == 10) CHECK(result.first == EngineEvent::Started);           // ADM V5 refused: V8
        else CHECK(result.first == EngineEvent::Fault && HwRetryable(result.second));
        d.MicRun(false);
        CHECK(d.MicOff());
        d.M.Sync();
        CHECK(!g_contigMic && !d.C->Mic().Diag().VotesLeft && d.H.AllBack() && !d.M.dsp.votes.size() && !d.M.dsp.clocks.size() && !d.M.dsp.reading && d.M.dsp.readCopp < 0);
    }
    CHECK(d.Commands().size() > base && d.M.opens == 1);
    CHECK(d.WaitSpk(20) && !d.Spk().Stats().Faults && !d.Spk().Stats().Underruns);
    d.SpkRun(false);
    CHECK(d.SpkOff() && d.Quiet());
}

static void TestMicBroken()
{
    Duplex d;
    RealPacer pacer(d.M);
    const auto fails = [&](HwStatus expected, MicStep step) {
        const size_t reports = d.MicReports.size();
        d.MicRun(true);
        CHECK(d.Until([&] { return d.MicReports.size() > reports; }) && d.MicReports.back().second == expected && d.C->Mic().Diag().Step == step);
        d.MicRun(false);
        CHECK(d.MicOff() && d.Quiet());
    };
    d.H.EnumerateAs = 0;
    fails(HwStatus::CodecFailed, MicStep::Enumerate);
    d.H.EnumerateAs = 1;
    d.H.CodecChip = 0x0A;
    d.H.ResetCodec();
    fails(HwStatus::WrongHardware, MicStep::CodecInit);
    d.H.CodecChip = 0x0D;
    d.H.ResetCodec();
    d.H.Preset(MicModel::VA + 0xC4, 0x0E);
    const int writes = d.H.Writes;
    fails(HwStatus::WrongHardware, MicStep::Bolero);
    CHECK(d.H.Writes == writes);
    d.H.Preset(MicModel::VA + 0xC4, 0x0F);
    d.H.Preset(MicModel::TX, 1);            // another owner
    fails(HwStatus::WrongHardware, MicStep::MacroClocks);
    d.H.Preset(MicModel::TX, 0);
    d.H.BankStuck = true;
    fails(HwStatus::CodecFailed, MicStep::SwrPorts);
    d.H.BankStuck = false;
    d.H.NoAnswers = true;
    fails(HwStatus::CodecFailed, MicStep::CodecId);
    d.H.NoAnswers = false;
    d.M.dsp.admVersion = 3;
    fails(HwStatus::WrongFirmware, MicStep::Version);
    d.M.dsp.admVersion = 4;
    d.H.FailMap = 0x03230000;
    fails(HwStatus::CodecFailed, MicStep::MapRegs);
    d.H.FailMap = MicModel::RESET;
    fails(HwStatus::PinsFailed, MicStep::MapReset);
    d.H.FailMap = 0;
    for (UINT64 pa : {0ull, 0x100000000ull, 0xFFFF0000ull})
    {
        g_contigMicPa = pa;
        fails(HwStatus::NoMemory, MicStep::Alloc);
    }
    g_contigMicPa = kMicPa;
    g_deviceMissing = true;
    fails(HwStatus::NoTransport, MicStep::Glink);
    g_deviceMissing = false;

    // The ADSP writes nothing, beside the period, or into the guard page.
    for (int kind = 0; kind < 3; kind++)
    {
        d.Tamper = [&](MockDsp::ReadReply&, UINT8* slot) {
            if (kind == 0) memset(slot, 0xA5, 0x1000);
            else if (kind == 1) slot[960] = 0;
            else g_contigMic[0xFFF] = 0;
        };
        const size_t reports = d.MicReports.size();
        d.MicRun(true);
        if (kind < 2) CHECK(d.Until([&] { return d.MicReports.size() > reports && d.MicReports.back().second == HwStatus::MemoryFault; }));
        else CHECK(d.WaitMic(5));
        d.MicRun(false);
        CHECK(d.MicOff() && d.TakeKeptMic() == (kind == 2) && d.Quiet());
        CHECK((d.C->Mic().Diag().StrayWrites != 0) == (kind > 0));
    }
    d.Tamper = nullptr;
    d.MicRun(true);                         // and everything still works
    CHECK(d.WaitMic(60) && d.MicReports.back().first == EngineEvent::Started);
}

// The ADSP dies after the n-th LPASS access of the start, with playback going on. The model
// fails the test for every access after that.
static void MicDeath(int first)
{
    Duplex d;
    RealPacer pacer(d.M);
    d.SpkRun(true);
    d.MicRun(true);
    CHECK(d.WaitMic(5));
    d.MicRun(false);
    CHECK(d.MicOff());
    const int total = d.H.Accesses;
    int runs = 0;
    for (int n = first; n <= total; n += 97, runs++)
    {
        d.H.Accesses = 0;
        d.H.Dead = false;
        d.H.DieAt = n;
        const UINT32 speakerFaults = d.Spk().Stats().Faults;
        d.MicRun(true);
        CHECK(d.Until([&] { return d.H.Dead; }) && d.Until([&] { return d.Mic().Faulted(); }));
        const int accesses = d.H.Accesses;
        d.H.DieAt = 0;
        CHECK(d.Until([&] { return Duplex::Peek(d.Spk().Stats().Faults) > speakerFaults; }));
        CHECK(d.Spk().Stats().LastFault == HwStatus::Disconnected && d.Mic().Stats().LastFault == HwStatus::Disconnected);
        CHECK(accesses == n && d.H.Accesses == n && d.H.Mapped.empty() && !d.H.ResetHigh());
        CHECK(d.TakeKept());                // the speaker had memory there; the mic had not, or lost it too
        (void)d.TakeKeptMic();
        d.MicRun(false);
        CHECK(d.MicOff());
        d.H.Dead = false;
        d.M.LinkUp();
        d.SpkRun(false);
        CHECK(d.SpkOff() && d.Quiet());
        if (d.KeptSpeaker >= 4) break;      // quarantine
        d.SpkRun(true);
        CHECK(d.WaitSpk(3));
    }
    printf("  %d register accesses, %d runs\n", total, runs);
}
template <int kFirst> static void TestMicDeath() { MicDeath(kFirst); }

// The same without playback and much denser: start, recording and stop.
static void MicDeathSweep(int first)
{
    int runs = 0, total = 0;
    for (int n = first; !total || n <= total;)
    {
        Duplex d;                           // a new device before the quarantine begins
        RealPacer pacer(d.M);
        if (!total)
        {
            d.MicRun(true);
            CHECK(d.WaitMic(5));
            d.MicRun(false);
            CHECK(d.MicOff());
            total = d.H.Accesses;
        }
        for (; n <= total && d.KeptMic < 3; n += 6, runs++)
        {
            d.H.Accesses = 0;
            d.H.DieAt = n;
            const UINT32 periods = d.MicPeriods();
            d.MicRun(true);
            CHECK(d.Until([&] { return d.H.Dead || d.MicPeriods() >= periods + 5; }));
            d.MicRun(false);
            CHECK(d.Until([&] { return d.H.Dead; }) && d.MicOff());
            d.H.DieAt = 0;
            CHECK(d.H.Accesses == n && d.H.Mapped.empty() && !d.H.ResetHigh() && !d.C->Mic().Diag().VotesLeft);
            (void)d.TakeKeptMic();
            d.H.Dead = false;
            d.M.LinkUp();
            CHECK(d.Quiet());
        }
    }
    printf("  %d register accesses, %d runs\n", total, runs);
}
template <int kFirst> static void TestMicDeathSweep() { MicDeathSweep(kFirst); }

static void TestMicUnconfirmedClose()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.MicRun(true);
    CHECK(d.WaitMic(5));
    d.M.holdCloseAck = true;
    d.MicRun(false);
    CHECK(d.MicOff() && d.H.AllBack() && !g_contigMic);
    CHECK(d.C->Release() == STATUS_DEVICE_BUSY && d.C->Mic().Diag().Release == STATUS_DEVICE_BUSY);
    d.SpkRun(true);                         // no second channel on top of it, for nobody
    CHECK(d.Until([&] { return !d.Reports.empty(); }) && d.Reports[0].second == HwStatus::NoTransport && d.M.opens == 1);
    d.M.ReleaseCloseAck();
    CHECK(d.WaitSpk(5));                    // the retry works
}

// ---------------------------------------------------------------------------------------
// Both directions
// ---------------------------------------------------------------------------------------

// Every order of start and stop. One channel, no foreign command, no lost sample.
static void TestDuplexOrders()
{
    Duplex d;
    RealPacer pacer(d.M);
    int opens = 0;
    for (int order = 0; order < 4; order++)
    {
        const bool micFirst = (order & 1) != 0, micLast = (order & 2) != 0;
        d.ReopenMic(1 + (UINT32)order % 2);
        d.ClearLog();
        Listener ear(d);
        if (micFirst) d.MicRun(true); else d.SpkRun(true);
        CHECK(micFirst ? d.WaitMic(60) : d.WaitSpk(20));
        if (micFirst) d.SpkRun(true); else d.MicRun(true);
        CHECK(d.WaitMic(120) && d.WaitSpk(20));
        CHECK(++opens == d.M.opens && !d.Rejected() && !d.M.dsp.missedReads);
        if (!micLast) { ear.Finish(); ear.Check(1 + (UINT32)order % 2, 24000); }
        if (micLast) d.SpkRun(false); else { CheckSpeakerLoop(d); d.MicRun(false); }
        CHECK(micLast ? d.SpkOff() : d.MicOff());
        CHECK(d.M.ch && d.M.opens == opens);                    // the other one keeps the channel
        CHECK(micLast ? d.WaitMic(60) : d.WaitSpk(60));
        if (micLast) { ear.Finish(); ear.Check(1 + (UINT32)order % 2, 24000); d.MicRun(false); }
        else { CheckSpeakerLoop(d); d.SpkRun(false); }
        CHECK(d.SpkOff() && d.MicOff() && d.Quiet() && !d.Rejected());
    }
    CHECK(!d.Spk().Stats().Faults && !d.Mic().Stats().Faults && !d.Spk().Stats().Underruns && !d.Mic().Stats().Overruns);
    CHECK(d.Spk().Stats().Starts == 4 && d.Mic().Stats().Starts == 4 && !d.C->Hub().Stats().Losses == false);
}

// One direction starts and stops all the time; the other must not lose anything.
static void TestDuplexRestartSpeaker()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.MicRun(true);
    CHECK(d.WaitMic(60));
    Listener ear(d);
    for (int i = 0; i < 12; i++)
    {
        d.SpkRun(true);
        CHECK(d.WaitSpk(2 + i % 3));
        d.SpkRun(false);
        CHECK(d.SpkOff());
    }
    ear.Finish();
    size_t wrong = 0;
    for (size_t i = 1; i < ear.In.size(); i++) wrong += !VoiceOf(g_micConfig.Input[0]).Follows(ear.In[i - 1], ear.In[i]);
    CHECK(ear.In.size() > 48000 && wrong <= 1 && !ear.Backwards);       // the first jump to the position
    CHECK(d.M.opens == 1 && !d.Rejected() && !d.M.dsp.missedReads && !d.Mic().Stats().Overruns && d.Spk().Stats().Starts == 12);
    d.MicRun(false);
    CHECK(d.MicOff() && d.Quiet());
}
static void TestDuplexRestartMic()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.SpkRun(true);
    CHECK(d.WaitSpk(10));
    for (int i = 0; i < 12; i++)
    {
        d.MicRun(true);
        CHECK(d.WaitMic(2 + i % 3));
        d.MicRun(false);
        CHECK(d.MicOff());
    }
    CheckSpeakerLoop(d);
    CHECK(d.M.opens == 1 && !d.Rejected() && !d.Spk().Stats().Underruns && !d.Spk().Stats().Faults && d.Mic().Stats().Starts == 12 && !d.Mic().Stats().Faults);
    d.SpkRun(false);
    CHECK(d.SpkOff() && d.Quiet());
}

static void TestDuplexToggle()
{
    Duplex d;
    RealPacer pacer(d.M);
    std::atomic<bool> stop{false};
    const auto toggle = [&](RingClient& client, unsigned seed) {
        std::mt19937 random(seed);
        while (!stop)
        {
            const int what = (int)(random() % 5);
            client.SetState(what == 0 ? StreamState::Stop : what == 1 ? StreamState::Pause : StreamState::Run);
            Sleep(random() % 3 ? random() % 40 : random() % 400);
        }
        client.SetState(StreamState::Stop);
    };
    std::thread a([&] { toggle(d.Spk(), 1); }), b([&] { toggle(d.Mic(), 2); }), power([&] {
        std::mt19937 random(3);
        while (!stop) { Sleep(500 + random() % 1000); d.C->SetPower(false); CHECK(d.Spk().Idle() && d.Mic().Idle()); d.C->SetPower(true); }
    });
    Sleep(12000);
    stop = true;
    a.join();
    b.join();
    power.join();
    CHECK(d.SpkOff() && d.MicOff() && d.Quiet());
    CHECK(!d.Spk().Stats().Faults && !d.Mic().Stats().Faults && d.Spk().Stats().Starts > 10 && d.Mic().Stats().Starts > 10 && !d.Rejected());
    printf("  %u speaker starts, %u microphone starts, %d channels\n", d.Spk().Stats().Starts, d.Mic().Stats().Starts, d.M.opens);
}

static void TestDuplexPower()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.SpkRun(true);
    d.MicRun(true);
    CHECK(d.WaitSpk(5) && d.WaitMic(5));
    for (int i = 0; i < 6; i++)
    {
        const ULONGLONG begin = GetTickCount64();
        d.C->SetPower(false);
        CHECK(GetTickCount64() - begin < 2000 && d.Quiet() && !d.H.ResetHigh());        // both are off when it returns
        const UINT32 speaker = d.SpkPeriods(), mic = d.MicPeriods();
        const int accesses = d.H.Accesses;
        Sleep(50);
        CHECK(d.SpkPeriods() == speaker && d.MicPeriods() == mic && d.H.Accesses == accesses);
        d.C->SetPower(true);                // they go on by themselves
        if (i % 2) CHECK(d.WaitSpk(3) && d.WaitMic(3));
        else Sleep((DWORD)i * 30);          // D3 again while they start
    }
    d.C->SetPower(false);
    d.SpkRun(false);                        // stopped in D3: only one comes back
    d.C->SetPower(true);
    CHECK(d.WaitMic(3) && d.Spk().Idle());
    d.MicRun(false);
    CHECK(d.MicOff() && d.Quiet() && !d.Rejected() && !d.Spk().Stats().Faults && !d.Mic().Stats().Faults);
}

static void TestDuplexCrash()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.SpkRun(true);
    d.MicRun(true);
    CHECK(d.WaitSpk(10) && d.WaitMic(60));
    for (int i = 0; i < 3; i++)
    {
        d.H.RaceAllowed = 1;                // it runs in another thread
        d.H.KillAdsp();
        CHECK(d.Until([&] { return d.Spk().Faulted() && d.Mic().Faulted(); }));
        d.H.RaceAllowed = 0;
        d.H.PowerLost();
        CHECK(d.Spk().Stats().LastFault == HwStatus::Disconnected && d.Mic().Stats().LastFault == HwStatus::Disconnected);
        CHECK(d.H.Mapped.empty() && !d.H.ResetHigh() && d.P.AmpsOff() && d.P.PinsRestored());
        CHECK(!d.C->Mic().Diag().VotesLeft && d.TakeKept() && d.TakeKeptMic());
        d.ClearLog();
        d.M.LinkUp();                       // back: both start again, and nothing of the old streams reaches the new ADSP
        CHECK(d.WaitSpk(20, 9000) && d.WaitMic(20, 9000));
        CHECK(!d.Rejected());
        const std::vector<UINT32> log = d.Commands();
        CHECK(std::count(log.begin(), log.end(), 0x10BCDu) == 0 && std::count(log.begin(), log.end(), 0x10D94u) == 0 && std::count(log.begin(), log.end(), 0x100F6u) == 0);
        d.SpkRun(false);                    // a new Run, so that the retries start from 1 s again
        d.MicRun(false);
        CHECK(d.SpkOff() && d.MicOff() && d.Quiet());
        d.SpkRun(true);
        d.MicRun(true);
        CHECK(d.WaitSpk(5) && d.WaitMic(5));
    }
    CHECK(d.C->Hub().Stats().Losses >= 3);
}

// The ADSP comes back at once, while the old streams still clean up. Their numbers are in use again.
static void TestDuplexFastRestart()
{
    Duplex d;
    RealPacer pacer(d.M);
    for (int i = 0; i < 3; i++)
    {
        d.SpkRun(true);
        d.MicRun(true);
        CHECK(d.WaitSpk(5) && d.WaitMic(10));
        d.ClearLog();
        d.H.RaceAllowed = 1;
        d.H.KillAdsp();
        d.M.LinkUp();
        CHECK(d.Until([&] { return Duplex::Peek(d.Spk().Stats().Faults) == (UINT32)i + 1 && d.Mic().Stats().Faults == (UINT32)i + 1; }));
        d.H.RaceAllowed = 0;
        d.H.PowerLost();
        CHECK(d.TakeKept() && d.TakeKeptMic());
        CHECK(d.WaitSpk(20, 9000) && d.WaitMic(20, 9000) && !d.Rejected());
        d.SpkRun(false);
        d.MicRun(false);
        CHECK(d.SpkOff() && d.MicOff() && d.Quiet());
    }
}

// No answer to a command of one direction: the other one keeps its sound.
static void TestDuplexSilentCommand()
{
    Duplex d;
    RealPacer pacer(d.M);
    d.SpkRun(true);
    CHECK(d.WaitSpk(10));
    d.M.dsp.mute[0x100F4] = 1;              // 3 s
    d.MicRun(true);
    CHECK(d.WaitSpk(280));
    CHECK(d.Until([&] { return d.Mic().Stats().Faults == 1; }) && d.Mic().Stats().LastFault == HwStatus::PowerFailed && d.C->Mic().Diag().VotesLeft == 1);
    CHECK(!d.Spk().Stats().Underruns && !d.Spk().Stats().Faults);
    CheckSpeakerLoop(d);
    CHECK(d.WaitMic(60));                   // the retry
    d.M.dsp.mute[0x100E5] = 1;              // now the other way round
    d.SpkRun(false);
    CHECK(d.SpkOff());
    Listener ear(d);
    const UINT32 from = d.MicPeriods();
    d.SpkRun(true);
    CHECK(d.Until([&] { return Duplex::Peek(d.Spk().Stats().Faults) == 1; }) && d.MicPeriods() > from + 200);
    ear.Finish();
    CHECK(!d.M.dsp.missedReads && !d.Mic().Stats().Overruns && d.Mic().Stats().Faults == 1);
}

// The engine as the hub sets it up: commands of several threads one after the other.
static void TestDuplexSerial()
{
    Loop l;
    l.apr.SetSerialized(TRUE);
    std::atomic<int> open{0}, most{0}, done{0};
    l.onSend = [&](const Bytes& b) {
        const int now = ++open;
        if (now > most) most = now;
        std::thread([&, b] { Sleep(2); open--; l.Reply(MockDsp::Basic(b.data(), 0)); }).detach();
    };
    std::vector<std::thread> t;
    for (int i = 0; i < 12; i++)            // more than there are slots
        t.emplace_back([&] { for (int k = 0; k < 10; k++) if (EpiAfePortStart(&l.apr, 0x1000) == EPI_APR_OK) done++; });
    for (auto& x : t) x.join();
    CHECK(done == 120 && most == 1);
    // A lost connection lets everybody go at once.
    l.onSend = nullptr;
    std::atomic<int> cut{0};
    t.clear();
    for (int i = 0; i < 12; i++)
        t.emplace_back([&] { const EPI_APR_STATUS st = EpiAfePortStart(&l.apr, 0x1000); cut += st == EPI_APR_DISCONNECTED || st == EPI_APR_NOT_READY; });
    Sleep(50);
    const ULONGLONG begin = GetTickCount64();
    l.apr.SetOnline(FALSE);
    for (auto& x : t) x.join();
    CHECK(cut == 12 && GetTickCount64() - begin < 500);
    Sleep(20);
}

static void TestDuplexClose()
{
    for (int i = 0; i < 6; i++)             // removal while both run, or start
    {
        Duplex d;
        RealPacer pacer(d.M);
        d.SpkRun(true);
        d.MicRun(true);
        if (i < 2) CHECK(d.WaitSpk(3) && d.WaitMic(3));
        else Sleep((DWORD)i * 25);
        if (i % 2) d.C->CloseStreams();
        else { std::thread a([&] { d.C->Speaker().CloseStream(); }); d.C->Mic().CloseStream(); a.join(); }
        CHECK(d.Quiet() && d.C->Release() == STATUS_SUCCESS);
    }
}

int main(int argc, char** argv)
{
    timeBeginPeriod(1);
    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    setvbuf(stdout, nullptr, _IONBF, 0);
    struct { const char* name; void (*run)(); } tests[] = {
        {"sim: samples, mute, meter", TestMicPcm},
        {"sim: ring sizes and periods", TestMicPlan},
        {"sim: inputs", TestSimMicInputs},
        {"sim: content, position, events", TestSimMicContent},
        {"sim: a ring that is no whole number of periods", TestSimMicOddRing},
        {"sim: bursts and a late pump", TestSimMicLate},
        {"sim: stop, pause, detach, D3", TestSimMicStop},
        {"sim: volume, mute, boost", TestSimMicVolume},
        {"sim: faults and retries", TestSimMicFaults},
        {"sim: random toggling", TestSimMicToggle},
        {"mic: lifecycle mono", TestMicMono},
        {"mic: lifecycle stereo", TestMicStereo},
        {"mic: inputs", TestMicInputs},
        {"mic: mute in the whole stack", TestMicVolumeStack},
        {"mic: reset pin", TestMicResetPin},
        {"mic: SMMU refusal, faults, quarantine", TestMicSmmu},
        {"mic: each command refused during playback", TestMicCommands},
        {"mic: broken parts and stray writes", TestMicBroken},
        {"mic: ADSP dies during playback, part 1", TestMicDeath<1>},
        {"mic: ADSP dies anywhere, part 1", TestMicDeathSweep<1>},
        {"mic: ADSP dies during playback, part 2", TestMicDeath<30>},
        {"mic: ADSP dies anywhere, part 2", TestMicDeathSweep<3>},
        {"mic: ADSP dies during playback, part 3", TestMicDeath<64>},
        {"mic: ADSP dies anywhere, part 3", TestMicDeathSweep<5>},
        {"mic: close never confirmed", TestMicUnconfirmedClose},
        {"duplex: every order of start and stop", TestDuplexOrders},
        {"duplex: speaker restarts while recording", TestDuplexRestartSpeaker},
        {"duplex: microphone restarts while playing", TestDuplexRestartMic},
        {"duplex: random toggling with D3", TestDuplexToggle},
        {"duplex: D3 and D0", TestDuplexPower},
        {"duplex: ADSP crash", TestDuplexCrash},
        {"duplex: ADSP back at once", TestDuplexFastRestart},
        {"duplex: a command without an answer", TestDuplexSilentCommand},
        {"duplex: one command at a time", TestDuplexSerial},
        {"duplex: removal while running", TestDuplexClose},
    };
    int ran = 0;
    for (auto& t : tests)
    {
        if (argc > 1 && !strstr(t.name, argv[1])) continue;
        printf("%s\n", t.name);
        const ULONGLONG begin = GetTickCount64();
        t.run();
        printf("  %.1f s\n", (GetTickCount64() - begin) / 1000.0);
        ran++;
    }
    if (!ran) { printf("no test with that name\n"); return 2; }
    if (g_failures) g_flowFailures += g_failures;       // checks inside the mocks
    printf("%s: %d checks, %d failures\n", g_flowFailures ? "FAIL" : "PASS", g_flowChecks, g_flowFailures);
    return g_flowFailures ? 1 : 0;
}
