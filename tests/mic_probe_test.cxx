// SPDX-License-Identifier: MIT
//
// Host test of the microphone part of the probe driver: epi_swr.hxx, epi_wcd938x.hxx,
// epi_lpass_tx.hxx, epi_mic_probe.hxx and epi_wav.hxx. No device access.
//
// The real driver runs on the mocks of probe_flow_test.cxx. This file adds a model of the
// LPASS registers, the SoundWire master, the WCD938x and the PMIC interface. It knows the
// registers of WCD938X_MIC_SPEC.md by literal address and nothing else, and it fails the
// test for
//   - any LPASS access without both votes, both clocks and a running ADSP,
//   - any register that the specification does not list,
//   - a SoundWire register without the macro clock, a command FIFO overrun, an empty read,
//   - a write below level 3, and SoundWire registers in level 2,
//   - a new register block that the log on the disk does not name yet.
// The recorded signal is only right when the whole chain is set up as specified.
//
// Time: delays of the driver advance a clock of their own (g_fastClock), so that hundreds
// of runs with a fault at a different place each take seconds.
//
//   mic_probe_test.exe [PART]    only the tests whose name contains PART
#define EPIAP_FLOW_MAIN probe_flow_main
#include "../src/probe/probe_flow_test.cxx"
#include "../src/probe/epi_wav.hxx"
#include "mic_model.hxx"

// ---------------------------------------------------------------------------------------------------------------
// The microphones as the ADSP hears them
// ---------------------------------------------------------------------------------------------------------------

struct MicFixture : Fixture
{
    MicModel H;
    UINT64 Frame = 0;
    int  Written = 0;                           // buffers
    std::function<void(MockDsp::ReadReply&, UINT8*)> Tamper;    // after the samples are stored
    std::map<UINT32, UINT32> HeldAtEnd;

    MicFixture()
    {
        g_extra = &H;
        g_files = &H;
        g_fastClock = true;
        g_skippedUs = 0;
        M.dsp.onWrite = [this](MockDsp::ReadReply& r) { Capture(r); };
    }
    ~MicFixture()
    {
        H.Collect();
        CHECK(H.AllBack());
        g_fastClock = false;
        g_extra = nullptr;
        g_files = nullptr;
    }
    UINT8* Ring() { return g_contig + 0x1000; }
    void Capture(MockDsp::ReadReply& r)
    {
        const UINT64 ring = (g_contigPa + 0x1000) | 1ull << 32;
        CHECK(g_contig && M.dsp.mapBase == ring && M.dsp.mapSize == 0x10000 && g_contigSize == 0x12000);
        const UINT64 offset = r.address - ring;
        CHECK(offset % 0x1000 == 0 && offset < 0x10000 && r.size == 960u * M.dsp.readChannels);
        if (!g_contig || offset + r.size > 0x10000) return;
        UINT8* slot = Ring() + offset;
        for (UINT32 i = 0; i < 0x1000; i++) if (slot[i] != 0xA5) { CHECK(!"the buffer was not filled again"); break; }
        HearPeriod(H, slot, M.dsp.readChannels, Frame, 480);
        Frame += 480;
        Written++;
        g_skippedUs += 10000;                   // it takes that long
        if (Tamper) Tamper(r, slot);
    }
    bool Quiet()
    {
        M.Sync();
        H.Collect();
        return !M.ch && !M.link && !g_probeLink && g_targets == 0 && M.dsp.Clean() && H.AllBack() && !g_contig && g_priority == 8 && P.SmmuPages == 0;
    }
    // After a run that left something in the ADSP on purpose.
    void RestartAdsp()
    {
        M.LinkDown();
        M.LinkUp();
        M.Sync();
        H.PowerLost();
        H.Collect();
        M.dsp.failCommand = M.dsp.muteCommand = 0;
    }
    void ClearLog() { std::lock_guard<std::recursive_mutex> l(M.lock); M.dsp.log.clear(); }
};

static EPIAP_MIC_POWER_RESULT power;
static EPIAP_MIC_VOTE_RESULT  vote;
static EPIAP_MIC_REGS_RESULT  regsResult;
static EPIAP_MIC_BUS_RESULT   bus;
static std::vector<UINT8>     recBuffer;
static EPIAP_MIC_RECORD_RESULT* rec = nullptr;

static NTSTATUS Send(ULONG code, const void* in, ULONG inSize, void* out, ULONG outSize, ULONG_PTR* information)
{
    IRP irp = {};
    memset(out, 0xCC, outSize);
    memcpy(out, in, inSize);                    // METHOD_BUFFERED: one buffer for both directions
    irp.AssociatedIrp.SystemBuffer = out;
    irp.Stack.Parameters.DeviceIoControl.InputBufferLength = inSize;
    irp.Stack.Parameters.DeviceIoControl.OutputBufferLength = outSize;
    irp.Stack.Parameters.DeviceIoControl.IoControlCode = code;
    const NTSTATUS st = g_driver.MajorFunction[IRP_MJ_DEVICE_CONTROL](&g_mockDevice, &irp);
    CHECK(irp.Completed && irp.IoStatus.Status == st);
    *information = irp.IoStatus.Information;
    if (!NT_SUCCESS(st)) CHECK(*information == 0);
    return st;
}
static NTSTATUS Power(MicFixture& f) { f.H.Begin(0); return Request(IOCTL_EPIAUDIO_MIC_POWER, &power); }
static NTSTATUS Vote(MicFixture& f) { f.H.Begin(1); f.ClearLog(); return Request(IOCTL_EPIAUDIO_MIC_VOTE, &vote); }
static NTSTATUS Regs(MicFixture& f) { f.H.Begin(2); return Request(IOCTL_EPIAUDIO_MIC_REGS, &regsResult); }
static NTSTATUS RunBus(MicFixture& f, bool codec, UINT32 flags = 0, ULONG inSize = sizeof(EPIAP_MIC_BUS_INPUT), ULONG outSize = sizeof(bus))
{
    f.H.Begin(3);
    f.H.Cpu0 = (flags & EPIAP_MIC_FIFO_CPU0) != 0;
    const EPIAP_MIC_BUS_INPUT in = {flags};
    ULONG_PTR information = 0;
    const NTSTATUS st = Send(codec ? IOCTL_EPIAUDIO_MIC_CODEC : IOCTL_EPIAUDIO_MIC_SWR, &in, inSize, &bus, outSize, &information);
    if (NT_SUCCESS(st)) CHECK(information == sizeof(bus) && bus.Header.Magic == EPIAP_MAGIC && bus.Header.Version == 4 && bus.Header.Size == sizeof(bus));
    return st;
}
static NTSTATUS Rec(MicFixture& f, UINT32 ms = 100, UINT32 channels = 1, UINT32 gain = 6, UINT32 flags = 0,
                    ULONG inSize = sizeof(EPIAP_MIC_RECORD_INPUT), LONG extra = 0, UINT32 left = 1, UINT32 right = 5)
{
    f.H.Begin(3);
    f.H.Cpu0 = (flags & EPIAP_MIC_FIFO_CPU0) != 0;
    f.Written = 0;
    f.P.SmmuChecks = 0;
    f.ClearLog();
    const UINT32 used = ms == 0 ? 3000 : std::min(std::max(ms, 100u), 5000u);
    const ULONG size = (ULONG)((LONG)(sizeof(*rec) + used * 96 * channels) + extra);
    recBuffer.assign(size + 64, 0xCC);
    rec = (EPIAP_MIC_RECORD_RESULT*)recBuffer.data();
    const EPIAP_MIC_RECORD_INPUT in = {ms, channels, gain, flags, {left, right}};
    ULONG_PTR information = 0;
    const NTSTATUS st = Send(IOCTL_EPIAUDIO_MIC_RECORD, &in, inSize, recBuffer.data(), size, &information);
    for (UINT32 i = 0; i < 64; i++) CHECK(recBuffer[size + i] == 0xCC);     // nothing behind the buffer
    if (NT_SUCCESS(st))
    {
        CHECK(information == sizeof(*rec) + rec->PcmBytes && rec->Header.Size == information && information <= size);
        CHECK(rec->PcmOffset == sizeof(*rec) && rec->PcmBytes % (2 * channels) == 0 && rec->Channels == channels && rec->DurationMs == used);
    }
    return st;
}
static bool TakeKeptMic()
{
    const bool kept = rec->BufferKept && g_contig;
    free(g_contig);
    g_contig = nullptr;
    return kept;
}

// ---------------------------------------------------------------------------------------------------------------
// Levels 0 to 2
// ---------------------------------------------------------------------------------------------------------------
static void TestPower()
{
    MicFixture f;
    CHECK(Power(f) == STATUS_SUCCESS && power.Header.Overall == 0);
    CHECK(power.ResetPin.Ctl == 0x3C0 && !power.MapPin.Code && !power.OpenSpmi.Code && f.H.SpmiReads == 8);
    CHECK(power.Rail[0].Page == 0xD100 && power.Rail[0].State == EPIAP_RAIL_OFF);       // L17 off is no problem
    CHECK(power.Rail[1].Page == 0xD200 && power.Rail[1].State == EPIAP_RAIL_ON && power.Rail[1].Millivolts == 1800 && power.Rail[1].Type == 4 &&
          power.Rail[1].EnCtl == 0x80 && power.Rail[1].Status1 == 0x80);
    CHECK(f.Quiet() && !f.H.Accesses && !f.H.Writes && f.M.opens == 0 && f.M.dsp.log.empty());   // no ADSP, no LPASS, no write

    f.H.SpmiPending = true;
    CHECK(Power(f) == STATUS_SUCCESS && power.Rail[1].State == EPIAP_RAIL_ON && f.Quiet());
    f.H.SpmiPending = false;
    f.H.Pmic[0xD246] = 0x7F;
    CHECK(Power(f) == STATUS_SUCCESS && power.Header.Overall == STATUS_DEVICE_POWER_FAILURE && power.Rail[1].State == EPIAP_RAIL_OFF && f.Quiet());
    f.H.Pmic[0xD246] = 0x80;
    f.H.Pmic[0xD204] = 9;                       // not an LDO: the rest of the page is not even read
    CHECK(Power(f) == STATUS_SUCCESS && power.Header.Overall == 0 && power.Rail[1].State == EPIAP_RAIL_UNKNOWN && f.H.SpmiReads == 5 && f.Quiet());
    f.H.Pmic[0xD204] = 4;
    f.H.SpmiStatus = STATUS_UNSUCCESSFUL;
    CHECK(Power(f) == STATUS_SUCCESS && power.Header.Overall == 0 && power.Rail[1].Read.Code == STATUS_UNSUCCESSFUL &&
          power.Rail[1].State == EPIAP_RAIL_UNKNOWN && f.H.SpmiReads == 2 && f.Quiet());
    f.H.SpmiStatus = STATUS_SUCCESS;
    f.H.SpmiShort = true;
    CHECK(Power(f) == STATUS_SUCCESS && power.Rail[1].Read.Code == STATUS_INFO_LENGTH_MISMATCH && !power.Rail[1].Type && f.Quiet());
    f.H.SpmiShort = false;
    f.H.SpmiOpen = STATUS_OBJECT_NAME_NOT_FOUND;
    CHECK(Power(f) == STATUS_SUCCESS && power.Header.Overall == 0 && !power.Rail[1].Read.Ran && f.H.SpmiReads == 0 && f.Quiet());
    f.H.SpmiOpen = STATUS_SUCCESS;
    f.H.FailMap = MicModel::RESET;
    CHECK(Power(f) == STATUS_SUCCESS && power.Header.Overall == STATUS_INSUFFICIENT_RESOURCES && power.Rail[1].State == EPIAP_RAIL_ON && f.Quiet());
    f.H.FailMap = 0;

    // The address check in front of the PMIC.
    UINT8 b[8];
    for (UINT32 address : {0xD0FFu, 0xD300u, 0xD2FFu}) CHECK(SpmiRead(nullptr, address, b, 2) == STATUS_INVALID_PARAMETER);
    CHECK(SpmiRead(nullptr, 0xD204, b, 0) == STATUS_INVALID_PARAMETER && SpmiRead(nullptr, 0xD204, b, 5) == STATUS_INVALID_PARAMETER);
}

static const std::vector<UINT32> kVoteCommands = {0x1292C, 0x100F4, 0x100F4, 0x100F3, 0x100F3, 0x100F3, 0x100F3, 0x100F6, 0x100F6};
static void TestVote()
{
    MicFixture f;
    for (int i = 0; i < 20; i++)                // the acceptance test of the specification
    {
        CHECK(Vote(f) == STATUS_SUCCESS && vote.Header.Overall == 0 && vote.Votes.HandleMacro == 0x40000003 && vote.Votes.HandleDcodec == 0x40000004);
        CHECK(!vote.Votes.VotesLeft && vote.Votes.HeldUs >= 100000 && f.M.dsp.log == kVoteCommands && f.Quiet());
        CHECK(f.H.Accesses == 0 && f.H.Log.empty());    // no register at all
    }
    // Every command refused in turn.
    for (int n = 1; n <= 9; n++)
    {
        f.M.dsp.failCommand = n;
        CHECK(Vote(f) == STATUS_SUCCESS);
        if (n == 1) CHECK(!vote.Votes.VoteMacro.Ran);
        CHECK(!NT_SUCCESS(vote.Header.Overall));
        // A release that was refused is reported.
        CHECK(vote.Votes.VotesLeft == (n == 8 ? EPIAP_VOTE_DCODEC : n == 9 ? EPIAP_VOTE_MACRO : 0u) ||
              (n >= 6 && vote.Votes.VotesLeft));        // the ADSP model keeps the rest when a clock or block 4 stays on
        if (n <= 5) CHECK(f.Quiet());
        f.RestartAdsp();
    }
    // No answer to a vote: the ADSP may hold it, and nobody has the handle.
    for (int n : {2, 3})
    {
        f.M.dsp.muteCommand = n;
        CHECK(Vote(f) == STATUS_SUCCESS && !NT_SUCCESS(vote.Header.Overall));
        CHECK(vote.Votes.VotesLeft == (n == 2 ? EPIAP_VOTE_MACRO : EPIAP_VOTE_DCODEC) && !vote.Votes.Mclk.Ran && f.Quiet());
    }
    f.M.dsp.admVersion = 3;                     // another firmware: no vote
    CHECK(Vote(f) == STATUS_SUCCESS && vote.Header.Overall == STATUS_REVISION_MISMATCH && !vote.Votes.VoteMacro.Ran && f.Quiet());
    f.M.dsp.admVersion = 4;
    g_deviceMissing = true;
    CHECK(Vote(f) == STATUS_SUCCESS && !NT_SUCCESS(vote.Header.Overall) && !vote.Votes.Query.Ran && f.Quiet());
    g_deviceMissing = false;
}

static void TestRegs()
{
    MicFixture f;
    CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == 0 && !regsResult.Unexpected && !regsResult.Log.Status && regsResult.Log.Lines == 6);
    CHECK(f.H.Accesses == 14 && !f.H.Writes && f.Quiet());
    static const UINT32 order[14] = {0x033700C0, 0x033700C4, 0x033C0000, 0x033C1000, 0x033C2000, 0x033CE000, 0x0355A000,
                                     0x03220000, 0x03220004, 0x03220008, 0x03220090, 0x03220480, 0x03220484, 0x03220498};
    for (UINT32 i = 0; i < 14; i++) CHECK(regsResult.Regs[i].Read && regsResult.Regs[i].Address == order[i] && regsResult.Regs[i].Value == f.H.Initial[order[i]]);
    CHECK(!f.H.Blocks.count(MicModel::S) && !f.H.Blocks.count(MicModel::GATE));

    // Blocked, or another version: stop at that register.
    for (UINT32 i = 0; i < 14; i++)
        for (UINT32 value : {0xFFFFFFFFu, 0xDEADBEEFu})
        {
            const UINT32 normal = f.H.Initial[order[i]];
            f.H.Preset(order[i], value);
            CHECK(Regs(f) == STATUS_SUCCESS);
            CHECK(regsResult.Header.Overall == STATUS_DEVICE_NOT_READY && regsResult.Read.Code == (INT32)LpassStatus::Blocked && f.H.Accesses == (int)i + 1);
            CHECK(f.Quiet());
            f.H.Preset(order[i], normal);
        }
    f.H.Preset(0x033700C0, 2);
    CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == STATUS_REVISION_MISMATCH && f.H.Accesses == 1 && regsResult.Read.Code == (INT32)LpassStatus::BadVersion && f.Quiet());
    f.H.Preset(0x033700C0, 1);
    f.H.Preset(0x033700C4, 0x0E);
    CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == STATUS_REVISION_MISMATCH && f.H.Accesses == 2 && f.Quiet());
    f.H.Preset(0x033700C4, 0x0F);
    f.H.Preset(0x03220000, 1);                  // only recorded
    CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == 0 && regsResult.Unexpected == 1u << 7 && f.Quiet());
    f.H.Preset(0x03220000, 0);

    // The ADSP dies after any of the reads: not one more access.
    for (int n = 1; n <= 14; n++)
    {
        f.H.DieAt = n;
        CHECK(Regs(f) == STATUS_SUCCESS && !NT_SUCCESS(regsResult.Header.Overall) && f.H.Accesses == n);
        f.H.DieAt = 0;
        CHECK(f.Quiet());
        f.RestartAdsp();
    }
    for (UINT64 a : {0x03370000ull, 0x03220000ull, 0x033C0000ull, 0x0355A000ull})
    {
        f.H.FailMap = a;
        CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == STATUS_INSUFFICIENT_RESOURCES && !f.H.Accesses && f.Quiet());
    }
    f.H.FailMap = 0;
    f.H.LogFails = true;                        // the test goes on and says so
    CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == 0 && regsResult.Log.Status == STATUS_ACCESS_DENIED && !regsResult.Log.Lines && f.Quiet());
    f.H.LogFails = false;
    f.H.LogWriteFails = true;
    CHECK(Regs(f) == STATUS_SUCCESS && regsResult.Header.Overall == 0 && regsResult.Log.Status == STATUS_DISK_FULL && !regsResult.Log.Lines && f.Quiet());
    f.H.LogWriteFails = false;
    // No vote: nothing is mapped.
    f.M.dsp.failOpcode[0x100F4] = 1;
    CHECK(Regs(f) == STATUS_SUCCESS && !NT_SUCCESS(regsResult.Header.Overall) && !regsResult.Map.Ran && !f.H.Accesses && f.Quiet());
    f.M.dsp.failOpcode.clear();
}

// ---------------------------------------------------------------------------------------------------------------
// Levels 3 and 4
// ---------------------------------------------------------------------------------------------------------------
static void CheckGoodBus(MicFixture& f, bool codec)
{
    const EPIAP_MIC_HW& h = bus.Hw;
    CHECK(bus.Header.Overall == 0 && h.VaId0 == 1 && h.VaId1 == 0x0F && h.SwrVersion == 0x01060000 && h.SwrLink == 1);
    CHECK(h.Device == (UINT32)f.H.EnumerateAs && h.SwrIdLow[h.Device - 1] == 0x01170223 && h.SwrIdHigh[h.Device - 1] == 0x000D);
    CHECK((h.ResetActive.Ctl & 0x3FF) == 0x3C0 && (h.ResetActive.Io & 2) && h.ResetBefore.Ctl == h.ResetAfter.Ctl && !((h.ResetBefore.Io ^ h.ResetAfter.Io) & 2));
    CHECK((h.ReadId.Ran != 0) == codec && (h.AnalogOff.Ran != 0) == codec && !h.Decimators.Ran && !h.Ports.Ran && !h.LpassOff.Code);
    if (codec)
    {
        CHECK(h.IdReads == 10 && !h.IdMismatches && h.Id[0] == 0 && h.Id[1] == 0 && h.Id[2] == 0x0D && h.Id[3] == 1);
        CHECK(h.Bias1 == 0x63 && h.Bias3 == 0x63 && h.Bias4 == 0x63 && !h.PathRegsRead && !h.SwrReadRetries);
    }
    CHECK(f.Quiet() && bus.Log.Lines >= 8 && f.H.Log.find("end\r\n") != std::string::npos);
}

static void TestBus()
{
    MicFixture f;
    for (UINT32 flags : {0u, EPIAP_MIC_FIFO_CPU0})
        for (bool codec : {false, true})
        {
            CHECK(RunBus(f, codec, flags) == STATUS_SUCCESS);
            CheckGoodBus(f, codec);
            if (!codec) CHECK(f.H.CommandLog.size() == 1 && f.H.CommandLog[0] == 0x04F00041);
        }
    // Whatever the pin was before: driven high, an input, driven low.
    const struct { UINT32 Ctl, Io; } pins[] = {{0x3C0, 2}, {0x001, 0}, {0x3C0, 0}, {0x80000201, 0}};
    for (const auto& p : pins)
    {
        f.H.PinCtl = f.H.PinCtl0 = p.Ctl;
        f.H.PinIo = f.H.PinIo0 = p.Io;
        CHECK(RunBus(f, true) == STATUS_SUCCESS);
        CheckGoodBus(f, true);
        CHECK(bus.Hw.ResetBefore.Ctl == p.Ctl);
    }
    f.H.PinCtl = f.H.PinCtl0 = 0x3C0;
    f.H.PinIo = f.H.PinIo0 = 0;
    f.H.EnumerateAs = 3;                        // another device number is fine
    CHECK(RunBus(f, true) == STATUS_SUCCESS);
    CheckGoodBus(f, true);
    f.H.EnumerateAs = 1;
    f.H.SlowCommandUs = 2000;                   // the queue fills up: the driver has to wait, not overrun it
    CHECK(RunBus(f, true) == STATUS_SUCCESS);
    CheckGoodBus(f, true);
    f.H.SlowCommandUs = 100;
    f.H.WrongIds = 1;                           // one bad answer: asked again before the last try
    CHECK(RunBus(f, true) == STATUS_SUCCESS && bus.Header.Overall == 0 && bus.Hw.SwrReadRetries == 3 && f.Quiet());

    CHECK(RunBus(f, false, 2) == STATUS_INVALID_PARAMETER && RunBus(f, false, 0, 0) == STATUS_INVALID_PARAMETER);
    CHECK(RunBus(f, false, 0, 4, sizeof(bus) - 1) == STATUS_BUFFER_TOO_SMALL && f.Quiet());
}

static void TestBusFaults()
{
    MicFixture f;
    const auto fails = [&](bool codec, LpassStatus expected, const EPIAP_STEP& step) {
        CHECK(RunBus(f, codec) == STATUS_SUCCESS && bus.Header.Overall == LpassToNt(expected) && step.Ran && step.Code == (INT32)expected);
        CHECK(f.Quiet());
        if (step.Code != (INT32)expected) printf("    expected %d, got %d\n", (int)expected, step.Code);
    };
    f.H.Preset(MicModel::VA + 0xC4, 0x0E);
    fails(false, LpassStatus::BadVersion, bus.Hw.Version);
    CHECK(f.H.Accesses == 2 && !f.H.Writes && !bus.Hw.MapReset.Ran);
    f.H.Preset(MicModel::VA + 0xC4, 0x0F);
    for (UINT32 r : {MicModel::TX + 0x000, MicModel::TX + 0x008})       // another owner: hands off
    {
        f.H.Preset(r, 1);
        fails(false, LpassStatus::InUse, bus.Hw.Clocks);
        CHECK(!bus.Hw.Identify.Ran && !bus.Hw.MapReset.Ran);
        f.H.Preset(r, 0);
    }
    // Registers that do not take their value.
    const struct { UINT32 Register, Bits; const EPIAP_STEP* Step; } stuck[] = {
        {MicModel::LPI, 0x001, &bus.Hw.Pins}, {MicModel::LPI + 0x2000, 0x3, &bus.Hw.Pins}, {MicModel::LPI + 0xE000, 0x3, &bus.Hw.Pins},
        {MicModel::SLEW, 0xFF, &bus.Hw.Pins}, {MicModel::TX, 1, &bus.Hw.Clocks}, {MicModel::TX + 4, 1, &bus.Hw.Clocks},
        {MicModel::TX + 8, 1, &bus.Hw.Clocks}, {MicModel::GATE, 2, &bus.Hw.Gate}};
    for (const auto& s : stuck)
    {
        f.H.Stuck[s.Register] = s.Bits;
        fails(false, LpassStatus::VerifyFailed, *s.Step);
        f.H.Stuck.clear();
        CHECK(f.H.Regs == f.H.Initial);
    }
    f.H.LinkStuck = true;
    fails(false, LpassStatus::LinkTimeout, bus.Hw.SwrStart);
    CHECK(!bus.Hw.ResetHigh.Ran);               // the codec stays in reset
    f.H.LinkStuck = false;
    f.H.EnumerateAs = 0;
    fails(true, LpassStatus::NotEnumerated, bus.Hw.Enumerate);
    CHECK(!bus.Hw.ReadId.Ran && !bus.Hw.Device && !f.H.Commands);
    f.H.EnumerateAs = 1;
    f.H.IdLow = 0x01170224;                     // the RX slave is not the one
    fails(true, LpassStatus::NotEnumerated, bus.Hw.Enumerate);
    CHECK(bus.Hw.SwrIdLow[0] == 0x01170224);
    f.H.IdLow = 0x01170223;
    f.H.FifoStuck = true;
    fails(true, LpassStatus::FifoTimeout, bus.Hw.Enumerate);
    CHECK(!f.H.Commands);
    f.H.FifoStuck = false;
    f.H.NoAnswers = true;
    fails(true, LpassStatus::NoResponse, bus.Hw.ReadId);
    f.H.NoAnswers = false;
    f.H.WrongIds = 1000;
    fails(true, LpassStatus::NoResponse, bus.Hw.ReadId);
    f.H.WrongIds = 0;
    f.H.CodecChip = 0x0A;
    f.H.ResetCodec();
    fails(true, LpassStatus::WrongChip, bus.Hw.ReadId);
    CHECK(!f.H.CodecWrites && bus.Hw.Id[2] == 0x0A);
    f.H.CodecChip = 0x0D;
    f.H.ResetCodec();
    f.H.IdGlitchAt = 7;
    fails(true, LpassStatus::VerifyFailed, bus.Hw.ReadId);
    CHECK(bus.Hw.IdMismatches == 1 && bus.Hw.IdReads == 10 && !f.H.CodecWrites);
    f.H.IdGlitchAt = 0;
    for (int reg : {0x3103, 0x3001, 0x3022, 0x3026})
    {
        f.H.CodecStuckReg = reg;
        fails(true, LpassStatus::VerifyFailed, reg < 0x3010 || reg > 0x3100 ? bus.Hw.CodecInit : bus.Hw.Bias);
        CHECK(!bus.Hw.AnalogOff.Code);
    }
    f.H.CodecStuckReg = 0;
    for (UINT64 a : {0x03370000ull, 0x03230000ull, 0x032A9000ull, 0x0F153000ull})
    {
        f.H.FailMap = a;
        CHECK(RunBus(f, true) == STATUS_SUCCESS && bus.Header.Overall == STATUS_INSUFFICIENT_RESOURCES && f.Quiet() && !f.H.Commands);
    }
    f.H.FailMap = 0;
    CHECK(RunBus(f, true) == STATUS_SUCCESS);
    CheckGoodBus(f, true);
}

// The ADSP dies after the n-th register access, for every n. Not one access may follow, and
// everything outside the LPASS is undone.
template <class Run, class Failed> static int DeathSweep(MicFixture& f, int step, Run run, Failed failed)
{
    f.H.DieAt = 0;
    run();
    const int total = f.H.Accesses;
    int runs = 0;
    CHECK(f.Quiet() && total > 0);
    for (int n = 1; n <= total; n += step, runs++)
    {
        f.H.DieAt = n;
        run();
        f.H.DieAt = 0;
        // With the link gone but the channel open, the ADSP still takes the commands after the last access.
        CHECK(f.H.Dead && f.H.Accesses == n && (failed() || (n == total && f.H.Death == MicModel::LinkOnly)));
        CHECK(f.Quiet());
        f.RestartAdsp();
    }
    printf("  %d register accesses, %d runs\n", total, runs);
    return total;
}

static void TestBusDeath()
{
    MicFixture f;
    f.H.PinIo = f.H.PinIo0 = 2;
    DeathSweep(f, 1, [&] { CHECK(RunBus(f, false) == STATUS_SUCCESS); }, [&] { return !NT_SUCCESS(bus.Header.Overall); });
}
static void TestLinkDeath()
{
    MicFixture f;
    f.H.PinIo = f.H.PinIo0 = 2;
    f.H.Death = MicModel::LinkOnly;
    DeathSweep(f, 1, [&] { CHECK(RunBus(f, false) == STATUS_SUCCESS); }, [&] { return !NT_SUCCESS(bus.Header.Overall); });
}
static void TestRestart()
{
    MicFixture f;
    f.H.PinIo = f.H.PinIo0 = 2;
    f.H.Death = MicModel::Restart;
    DeathSweep(f, 3, [&] { CHECK(RunBus(f, false) == STATUS_SUCCESS); }, [&] { return !NT_SUCCESS(bus.Header.Overall) && bus.Glink.Disconnects == 1; });
    // Even with the flag of the votes still set.
    CHECK(OpenSession(&bus.Glink) == STATUS_SUCCESS);
    g_MicPowered = 1;
    CHECK(MicGate(nullptr));
    f.M.LinkDown();
    f.M.LinkUp();
    for (int i = 0; i < 2000 && !(g_Session.Disconnects && g_Session.Connected); i++) Sleep(1);
    g_MicPowered = 1;
    CHECK(g_Session.Connected && !MicGate(nullptr));
    g_MicPowered = 0;
    CloseSession(&bus.Header, &bus.Glink);
    f.RestartAdsp();
}
static void TestCodecDeath()
{
    MicFixture f;
    f.H.PinIo = f.H.PinIo0 = 2;
    DeathSweep(f, 1, [&] { CHECK(RunBus(f, true) == STATUS_SUCCESS); }, [&] { return !NT_SUCCESS(bus.Header.Overall); });
}

// ---------------------------------------------------------------------------------------------------------------
// Level 5
// ---------------------------------------------------------------------------------------------------------------
static void CheckGoodRec(MicFixture& f, UINT32 ms, UINT32 channels)
{
    CHECK(rec->Header.Overall == 0 && rec->PcmBytes == ms * 96 * channels && !rec->BufferKept);
    CHECK(rec->BufferPa == g_contigPa + 0x1000 && rec->DspAddress == (rec->BufferPa | 1ull << 32) && rec->BufferBytes == 0x10000);
    CHECK(!rec->Untouched && !rec->SlackDamaged && !rec->GuardDamaged && !rec->ReadErrors && !rec->PeriodsShort && !rec->TimeJumps);
    if (g_verbose) printf("    %u skipped, %u done, %u queued, first %u us, gaps %u..%u us\n", rec->PeriodsSkipped, rec->PeriodsDone, rec->PeriodsQueued, rec->FirstDoneUs, rec->ShortestGapUs, rec->LongestGapUs);
    CHECK(rec->PeriodsSkipped >= 30 && rec->PeriodsSkipped <= 60 && rec->PeriodsDone >= rec->PeriodsSkipped + ms / 10 && f.M.dsp.maxPendingReads <= 8);
    CHECK(rec->FirstDoneUs >= 10000 && rec->FirstDoneUs < 1000000 && rec->LongestGapUs >= 10000 && rec->LongestGapUs >= rec->ShortestGapUs && rec->LongestGapUs < 1000000);
    CHECK(rec->SmmuAtMap.SafeToMap && rec->SmmuMapped.SafeToMap && rec->SmmuFirstWrite.SafeToMap && rec->SmmuAfter.SafeToMap && f.P.SmmuChecks == 5);
    CHECK(rec->Hw.Unmute.Ran && rec->Hw.HighPass.Ran && !rec->Hw.BusCheck.Code && !rec->Hw.PortsOff.Code && !rec->Hw.AnalogOff.Code && !rec->Votes.VotesLeft);
    // The right microphones, without a gap, from the first sample on.
    const INT16* pcm = (const INT16*)(rec + 1);
    const UINT32 frames = rec->PcmBytes / (2 * channels);
    size_t wrong = 0;
    for (UINT32 c = 0; c < channels; c++)
    {
        const VoiceOf voice(rec->Input[c]);
        CHECK(voice.Phase(pcm[c]) >= 0);
        for (UINT32 i = 1; i < frames; i++) wrong += !voice.Follows(pcm[(i - 1) * channels + c], pcm[i * channels + c]);
    }
    CHECK(wrong == 0 && (channels == 2 || !rec->Input[1]));
    // What the program prints to compare two microphones.
    static const UINT32 regs[] = EPIAP_MIC_PATH_REG_LIST;
    CHECK(rec->Hw.PathRegsRead == EPIAP_MIC_PATH_REGS);
    const auto used = [&](UINT32 amic) { return rec->Input[0] == amic || rec->Input[1] == amic; };
    for (UINT32 i = 0; i < EPIAP_MIC_PATH_REGS; i++)
    {
        if (regs[i] == 0x300E) CHECK(rec->Hw.PathRegs[i] == (used(1) ? 0x20 | rec->Gain : 0));
        if (regs[i] == 0x300F) CHECK(rec->Hw.PathRegs[i] == (used(3) ? rec->Gain : 0));
        if (regs[i] == 0x3011) CHECK(rec->Hw.PathRegs[i] == (used(5) ? rec->Gain : 0));
        if (regs[i] == 0x345A) CHECK(rec->Hw.PathRegs[i] == 0x0F);
    }
    std::vector<UINT32> log;
    for (UINT32 op : f.M.dsp.log) if (op != 0x10DAC) log.push_back(op);
    const std::vector<UINT32> expected = {0x1292C, 0x100F4, 0x100F4, 0x100F3, 0x100F3, 0x100EF, 0x100E5, 0x10DB4, 0x10C10, 0x10D92,
                                          rec->AdmOpenV8.Ran ? 0x1036Au : 0x10326u, 0x10325, 0x10DAA, 0x10BCD, 0x10D94, 0x10327, 0x100E6,
                                          0x100F3, 0x100F3, 0x100F6, 0x100F6};
    CHECK(log == expected);
    CHECK(rec->Glink.TraceTotal <= EPIAP_TRACE_MAX && f.Quiet());
}

static void TestRecGood()
{
    MicFixture f;
    for (UINT32 channels : {1u, 2u})
    {
        CHECK(Rec(f, 100, channels) == STATUS_SUCCESS);
        CheckGoodRec(f, 100, channels);
        CHECK(Rec(f, 0, channels, 20) == STATUS_SUCCESS && rec->Gain == 20);        // the default length
        CheckGoodRec(f, 3000, channels);
        CHECK(Rec(f, 0xFFFFFFFF, channels, 0) == STATUS_SUCCESS && rec->Gain == 0);  // the longest
        CheckGoodRec(f, 5000, channels);
        CHECK(Rec(f, 1, channels) == STATUS_SUCCESS);
        CheckGoodRec(f, 100, channels);
        CHECK(Rec(f, 1234, channels, 6, EPIAP_MIC_FIFO_CPU0) == STATUS_SUCCESS);     // ends inside a period
        CheckGoodRec(f, 1234, channels);
    }
    f.M.dsp.failOpcode[0x10326] = 3;            // V5 refused: V8
    CHECK(Rec(f, 100, 2) == STATUS_SUCCESS && rec->AdmOpenV5.DspStatus == 3 && rec->AdmOpenV8.Ran && rec->CoppId == 8);
    CheckGoodRec(f, 100, 2);
    f.M.dsp.failOpcode.clear();
    g_contigPa = 0xFFFEE000;                    // the last block that fits below 4 GiB
    CHECK(Rec(f) == STATUS_SUCCESS && rec->DspAddress == 0x1FFFEF000ull);
    CheckGoodRec(f, 100, 1);
    g_contigPa = kGoodPa;
    // The speaker still works in the same driver.
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == 0 && f.Quiet());
}

// Every microphone alone, and every pair.
static void TestRecInputs()
{
    MicFixture f;
    for (UINT32 left : {1u, 3u, 5u})
    {
        CHECK(Rec(f, 100, 1, 20, 0, sizeof(EPIAP_MIC_RECORD_INPUT), 0, left, 77) == STATUS_SUCCESS && rec->Input[0] == left);
        CheckGoodRec(f, 100, 1);
        for (UINT32 right : {1u, 3u, 5u})
        {
            if (left == right) continue;
            CHECK(Rec(f, 100, 2, 9, 0, sizeof(EPIAP_MIC_RECORD_INPUT), 0, left, right) == STATUS_SUCCESS && rec->Input[0] == left && rec->Input[1] == right);
            CheckGoodRec(f, 100, 2);
        }
    }
    for (UINT32 bad : {0u, 2u, 4u, 6u, 7u, 0xFFFFFFFFu})
    {
        CHECK(Rec(f, 100, 1, 6, 0, sizeof(EPIAP_MIC_RECORD_INPUT), 0, bad) == STATUS_INVALID_PARAMETER);
        CHECK(Rec(f, 100, 2, 6, 0, sizeof(EPIAP_MIC_RECORD_INPUT), 0, 5, bad) == STATUS_INVALID_PARAMETER);
    }
    CHECK(Rec(f, 100, 2, 6, 0, sizeof(EPIAP_MIC_RECORD_INPUT), 0, 5, 5) == STATUS_INVALID_PARAMETER && !f.H.Accesses && f.Quiet());
}

static void TestRecRefused()
{
    MicFixture f;
    CHECK(Rec(f, 100, 0) == STATUS_INVALID_PARAMETER && Rec(f, 100, 3) == STATUS_INVALID_PARAMETER && Rec(f, 100, 1, 21) == STATUS_INVALID_PARAMETER);
    CHECK(Rec(f, 100, 1, 6, 2) == STATUS_INVALID_PARAMETER && Rec(f, 100, 1, 6, 0, 8) == STATUS_INVALID_PARAMETER);
    CHECK(Rec(f, 100, 1, 6, 0, sizeof(EPIAP_MIC_RECORD_INPUT), -1) == STATUS_BUFFER_TOO_SMALL);
    CHECK(Rec(f, 5000, 2, 6, 0, sizeof(EPIAP_MIC_RECORD_INPUT), -4) == STATUS_BUFFER_TOO_SMALL && f.Quiet());
    for (const SmmuCase& c : kSmmuCases)
    {
        const auto saved = f.P.Smmu;
        f.P.Smmu[c.Offset] = c.Value;
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_ACCESS_DENIED && rec->SmmuBefore.Blockers == c.Blocker && !rec->PcmBytes);
        CHECK(!rec->Alloc.Ran && !rec->Glink.Acquire.Ran && f.M.dsp.log.empty() && f.M.opens == 0 && !f.H.Accesses);
        f.P.Smmu = saved;
    }
    for (UINT64 pa : {0x100000000ull, 0xFFFEF000ull, 0x9ABC0800ull, 0ull})
    {
        g_contigPa = pa;
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == (NTSTATUS)(pa ? STATUS_INVALID_ADDRESS : STATUS_INSUFFICIENT_RESOURCES));
        CHECK(!g_contig && !rec->Glink.Acquire.Ran && !f.H.Accesses);
    }
    g_contigPa = kGoodPa;
    f.M.dsp.asmVersion = 1;
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_REVISION_MISMATCH && !rec->Votes.VoteMacro.Ran && f.Quiet());
    f.M.dsp.asmVersion = 2;
}

// Each command of the ADSP refused in turn, in a whole recording.
static void TestRecCommands()
{
    MicFixture f;
    CHECK(Rec(f) == STATUS_SUCCESS && f.Quiet());
    int good = 0;
    // 13 commands and 8 buffers up to RUN; the rest is the way back.
    for (int n = 1; n <= 21; n++)
    {
        f.M.dsp.failCommand = n;
        CHECK(Rec(f) == STATUS_SUCCESS);
        f.M.dsp.failCommand = 0;
        if (rec->Header.Overall == 0) { good++; CHECK(rec->AdmOpenV8.Ran); }
        else CHECK(!rec->PcmBytes);
        CHECK(f.Quiet());                       // the buffer came back, too
    }
    CHECK(good == 1);                           // the one command with a second choice

    // On the way back: the stream, the mapping, the device, the port, the clocks, the votes.
    const struct { UINT32 Opcode; bool Keeps; } back[] = {{0x10BCD, true}, {0x10D94, true}, {0x10327, false}, {0x100E6, false}, {0x100F6, false}};
    for (const auto& b : back)
    {
        f.M.dsp.failOpcode[b.Opcode] = 1;
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_IO_DEVICE_ERROR && rec->PcmBytes == 9600);
        CHECK((rec->BufferKept != 0) == b.Keeps && (g_contig != nullptr) == b.Keeps && (rec->Votes.VotesLeft == 3) == (b.Opcode == 0x100F6));
        if (b.Keeps) CHECK(TakeKeptMic());
        CHECK(!rec->Hw.LpassOff.Code && !rec->Hw.ResetHeld.Code);       // the hardware is off all the same
        f.M.dsp.failOpcode.clear();
        f.RestartAdsp();
        CHECK(f.Quiet());
    }
    f.M.dsp.mute[0x10D92] = 1;                  // no answer: the ADSP may have mapped the buffer
    CHECK(Rec(f) == STATUS_SUCCESS && rec->AsmMap.Code == EPI_APR_TIMEOUT && !rec->Stream.Ran && TakeKeptMic());
    CHECK(rec->PortStop.Ran && !rec->Hw.PortsOff.Code);
    f.RestartAdsp();
    CHECK(Rec(f) == STATUS_SUCCESS);
    CheckGoodRec(f, 100, 1);
}

static void TestRecHardware()
{
    MicFixture f;
    f.H.BankStuck = true;
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_IO_TIMEOUT && rec->Hw.Ports.Code == (INT32)LpassStatus::BankTimeout);
    CHECK(!rec->AsmOpen.Ran && !Sent(0x10D92) && f.Quiet());
    f.H.BankStuck = false;
    for (UINT32 bit : {0x8u, 0x40u, 0x80u, 0x100u, 0x200u, 0x40000u, 0x80000u})
    {
        f.H.ErrorBits = bit;
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Hw.Ports.Code == (INT32)LpassStatus::BusError && !rec->AsmOpen.Ran && f.Quiet());
        CHECK(rec->Hw.SwrInterrupts & bit);
    }
    f.H.ErrorBits = 0x00100000;                 // "special command finished" is not an error
    CHECK(Rec(f) == STATUS_SUCCESS);
    CheckGoodRec(f, 100, 1);
    f.H.ErrorBits = 0;
    for (int reg : {0x300E, 0x3410})
    {
        f.H.CodecStuckReg = reg;
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Hw.Converters.Code == (INT32)LpassStatus::VerifyFailed && !rec->PortConfig.Ran && f.Quiet());
    }
    for (int reg : {0x3011, 0x3411})
    {
        f.H.CodecStuckReg = reg;
        CHECK(Rec(f, 100, 2) == STATUS_SUCCESS && rec->Hw.Converters.Code == (INT32)LpassStatus::VerifyFailed && f.Quiet());
    }
    for (int reg : {0x300F, 0x3127, 0x3410})
    {
        f.H.CodecStuckReg = reg;
        CHECK(Rec(f, 100, 1, 6, 0, sizeof(EPIAP_MIC_RECORD_INPUT), 0, 3) == STATUS_SUCCESS && rec->Hw.Converters.Code == (INT32)LpassStatus::VerifyFailed && f.Quiet());
    }
    f.H.CodecStuckReg = 0;
    for (UINT32 r : {0x108u, 0x10Cu})
    {
        f.H.Stuck[MicModel::TX + r] = 0xF;
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Hw.Decimators.Code == (INT32)LpassStatus::VerifyFailed && !rec->Hw.Ports.Ran && rec->PortStop.Ran && f.Quiet());
        f.H.Stuck.clear();
    }
    // An error on the bus while recording: the samples are still returned, with the failure.
    f.Tamper = [&](MockDsp::ReadReply&, UINT8*) { f.H.Swr[0x200] |= 0x8; };
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_IO_DEVICE_ERROR && rec->Hw.BusCheck.Code == (INT32)LpassStatus::BusError &&
          rec->PcmBytes == 9600 && f.Quiet());
    f.Tamper = nullptr;
}

// The codec stops answering from the n-th command on, for every n.
static void TestRecSilentCodec()
{
    MicFixture f;
    CHECK(Rec(f, 100, 2) == STATUS_SUCCESS && f.Quiet());
    const int total = f.H.Commands;
    int recorded = 0;
    for (int n = 1; n <= total; n++)
    {
        f.H.SilentFrom = n;
        CHECK(Rec(f, 100, 2) == STATUS_SUCCESS);
        f.H.SilentFrom = 0;
        // Only the last commands of the way back are writes, which nobody confirms.
        CHECK(!NT_SUCCESS(rec->Header.Overall) || n > total - 6);
        if (rec->PcmBytes) { recorded++; CHECK(rec->PcmBytes == 19200); }
        CHECK(!rec->Hw.LpassOff.Code && !rec->BufferKept && !rec->Votes.VotesLeft && f.Quiet());
    }
    printf("  %d commands, %d runs got as far as the samples\n", total, recorded);
}

static void TestRecMemory()
{
    MicFixture f;
    using Reply = MockDsp::ReadReply;
    // The write never arrives although the ADSP says so.
    f.Tamper = [&](Reply&, UINT8* slot) { memset(slot, 0xA5, 0x1000); };
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_DATA_ERROR && rec->Untouched >= 40 && rec->PcmBytes == 9600);
    for (UINT32 i = 0; i < 9600; i++) if (recBuffer[sizeof(*rec) + i]) { CHECK(!"the fill pattern was returned as sound"); break; }
    CHECK(f.Quiet());
    f.Tamper = [&](Reply&, UINT8* slot) { if (f.Written == 5) memset(slot, 0xA5, 0x1000); };
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_DATA_ERROR && rec->Untouched == 1 && f.Quiet());
    f.Tamper = [&](Reply&, UINT8* slot) { if (f.Written == 5) memset(slot, 0, 960); };       // zeros are data
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == 0 && f.Quiet());

    // It writes too much: into the slot behind the period, or into the guard pages.
    f.Tamper = [&](Reply&, UINT8* slot) { if (f.Written == 5) slot[960] = 0; };
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_DATA_ERROR && rec->SlackDamaged == 1 && rec->PeriodsSkipped == 5 && !rec->PcmBytes && f.Quiet());
    for (UINT32 at : {0u, 0xFFFu, 0x11000u, 0x11FFFu})
    {
        f.Tamper = [&](Reply&, UINT8*) { if (f.Written == 5) g_contig[at] = 0; };
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_IO_DEVICE_ERROR && rec->GuardDamaged && TakeKeptMic() && f.Quiet());
    }

    // SMMU: the bank changes at each of the five checks, or records a fault.
    for (int n = 2; n <= 5; n++)
        for (int kind = 0; kind < 2; kind++)
        {
            f.Tamper = nullptr;
            f.P.OnSmmuCheck = [&](int check) { if (check == n) { if (kind) f.P.Smmu[0x96058] = 0x402; else f.P.Smmu[0x96000] |= 1; } };
            CHECK(Rec(f) == STATUS_SUCCESS && !NT_SUCCESS(rec->Header.Overall));
            CHECK((rec->AsmMap.Ran != 0) == (n > 2) && (rec->Stream.Ran != 0) == (n > 3) && (rec->PcmBytes != 0) == (n == 5));
            CHECK((rec->BufferKept != 0) == (n > 2));   // the state is still bad at the end
            if (n > 2) CHECK(TakeKeptMic());
            CHECK(rec->AsmClose.Ran && !rec->AsmClose.Code && f.Quiet());
            f.P.OnSmmuCheck = nullptr;
            f.P.Smmu[0x96000] &= ~1u;
            f.P.Smmu[0x96058] = 0x400;
        }
    CHECK(Rec(f) == STATUS_SUCCESS);
    CheckGoodRec(f, 100, 1);
}

static void TestRecEvents()
{
    MicFixture f;
    using Reply = MockDsp::ReadReply;
    // Answers that do not fit the request: no byte of them is used.
    const struct { const char* Name; std::function<void(Reply&)> Change; } bad[] = {
        {"status", [](Reply& r) { r.status = 1; }},
        {"token", [](Reply& r) { r.token++; }},
        {"other slot", [](Reply& r) { r.address += 0x1000; }},
        {"address", [](Reply& r) { r.address ^= 1ull << 32; }},
        {"handle", [](Reply& r) { r.handle++; }},
        {"too long", [](Reply& r) { r.bytes += 4; }},
        {"offset beyond the end", [](Reply& r) { r.offset = 4; }},
        {"huge offset", [](Reply& r) { r.offset = 0xFFFFFFFC; r.bytes = 4; }},
        {"empty", [](Reply& r) { r.bytes = 0; }},
        {"half a sample", [](Reply& r) { r.bytes = 959; }},
        {"odd offset", [](Reply& r) { r.offset = 1; r.bytes = 100; }}};
    for (const auto& b : bad)
        for (int at : {1, 20, 38})
        {
            f.Tamper = [&](Reply& r, UINT8*) { if (f.Written == at) b.Change(r); };
            CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_IO_DEVICE_ERROR && rec->ReadErrors && !rec->BufferKept && f.Quiet());
            if (rec->PeriodsDone != (UINT32)at - 1) printf("    %s at %d: %u done\n", b.Name, at, rec->PeriodsDone);
            CHECK(rec->PeriodsDone == (UINT32)at - 1);
        }
    // A short period with an offset is legal; the samples are joined.
    f.Tamper = [&](Reply& r, UINT8*) { if (f.Written == 40) { r.offset = 64; r.bytes = 320; } };
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == 0 && rec->PeriodsShort == 1 && rec->PcmBytes == 9600 && f.Quiet());
    // The ADSP had no buffer for a while.
    f.Tamper = [&](Reply& r, UINT8*) { if (f.Written >= 40) r.time += 30000; };
    CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == 0 && rec->TimeJumps == 1 && f.Quiet());
    f.Tamper = [&](Reply& r, UINT8*) { if (f.Written >= 40) r.time += 30000; r.flags = 0; };    // the stamps are not valid
    CHECK(Rec(f) == STATUS_SUCCESS && rec->TimeJumps == 0 && f.Quiet());
    // It stops: at the start (no routing), or in the middle.
    for (int at : {1, 30})
    {
        f.Tamper = [&](Reply& r, UINT8*) { if (f.Written >= at) r.drop = true; };
        CHECK(Rec(f) == STATUS_SUCCESS && rec->Header.Overall == STATUS_IO_TIMEOUT && rec->PeriodsDone == (UINT32)at - 1 && !rec->PcmBytes && f.Quiet());
        CHECK(!rec->AsmClose.Code && !rec->BufferKept);
    }
    f.Tamper = nullptr;
    f.M.dsp.failOpcode[0x10DAC] = 2;            // buffers refused
    CHECK(Rec(f) == STATUS_SUCCESS && rec->ReadErrors && rec->LastReadStatus == 2 && !rec->BufferKept && f.Quiet());
    f.M.dsp.failOpcode.clear();
}

static void TestRecDeath(int first)
{
    // Every access of a stereo recording, in five parts.
    MicFixture f;
    CHECK(Rec(f, 100, 2) == STATUS_SUCCESS && f.Quiet());
    const int total = f.H.Accesses;
    int runs = 0;
    for (int n = first; n <= total; n += 5, runs++)
    {
        f.H.DieAt = n;
        CHECK(Rec(f, 100, 2) == STATUS_SUCCESS && !NT_SUCCESS(rec->Header.Overall) && f.H.Dead && f.H.Accesses == n);
        f.H.DieAt = 0;
        if (rec->AsmMap.Ran && !(rec->AsmUnmap.Ran && !rec->AsmUnmap.Code)) CHECK(TakeKeptMic());
        CHECK(f.Quiet());
        f.RestartAdsp();
    }
    printf("  %d register accesses, %d runs\n", total, runs);
}
template <int kFirst> static void TestRecDeathPart() { TestRecDeath(kFirst); }

static void TestRecDeathStreaming()
{
    MicFixture f;
    for (int at : {1, 2, 8, 9, 15, 30, 35, 40})
    {
        f.H.RaceAllowed = 1;
        f.Tamper = [&](MockDsp::ReadReply& r, UINT8*) { if (f.Written == at) { r.drop = true; f.H.KillAdsp(); } };
        CHECK(Rec(f) == STATUS_SUCCESS && !NT_SUCCESS(rec->Header.Overall) && !rec->Glink.LinkUp && TakeKeptMic());
        f.H.RaceAllowed = 0;
        f.H.PowerLost();                        // the driver could not and must not write these any more
        CHECK(f.Quiet());
        f.RestartAdsp();
    }
    f.Tamper = nullptr;
    CHECK(Rec(f) == STATUS_SUCCESS);
    CheckGoodRec(f, 100, 1);
}

// ---------------------------------------------------------------------------------------------------------------
// WAV and levels
// ---------------------------------------------------------------------------------------------------------------
static void TestWav()
{
    UINT8 h[kWavHeaderBytes];
    WavHeader(h, 48000, 2, 576000);
    W w;
    for (char c : std::string("RIFF")) w.u8((UINT8)c);
    w.u32(576036);
    for (char c : std::string("WAVEfmt ")) w.u8((UINT8)c);
    w.u32(16).u16(1).u16(2).u32(48000).u32(192000).u16(4).u16(16);
    for (char c : std::string("data")) w.u8((UINT8)c);
    w.u32(576000);
    CHECK(Same(h, sizeof(h), w));
    WavHeader(h, 48000, 1, 960);
    CHECK(U16(h + 22) == 1 && U32(h + 28) == 96000 && U16(h + 32) == 2 && U32(h + 4) == 996 && U32(h + 40) == 960);

    // A square wave of 1000 on a DC offset of 100 on the left; full scale and zeros on the right.
    std::vector<INT16> pcm;
    for (int i = 0; i < 4800; i++) { pcm.push_back((INT16)(i & 1 ? 1100 : -900)); pcm.push_back((INT16)(i < 10 ? -32768 : i < 15 ? 32767 : 0)); }
    PcmLevels l = MeasurePcm(pcm.data(), 4800, 2, 0);
    CHECK(l.Peak == 1100 && std::fabs(l.Dc - 100) < 1e-6 && std::fabs(l.Rms - 1000) < 1e-6 && l.Zeros == 0 && l.Clipped == 0);
    l = MeasurePcm(pcm.data(), 4800, 2, 1);
    CHECK(l.Peak == 32768 && l.Zeros == 4785 && l.Clipped == 15);
    l = MeasurePcm(pcm.data(), 0, 2, 1);
    CHECK(l.Peak == 0 && l.Rms == 0 && PcmDb(0) == -200 && std::fabs(PcmDb(32768)) < 1e-9 && std::fabs(PcmDb(3276.8) + 20) < 1e-9);
}

int main(int argc, char** argv)
{
    setvbuf(stdout, nullptr, _IONBF, 0);
    g_verbose = argc > 2;
    struct { const char* name; void (*run)(); } tests[] = {
        {"level 0: reset pin and rails", TestPower},
        {"level 1: votes and clocks", TestVote},
        {"level 2: first reads", TestRegs},
        {"level 3+4: SoundWire and codec", TestBus},
        {"level 3+4: faults", TestBusFaults},
        {"level 3: ADSP dies at every access", TestBusDeath},
        {"level 3: link down, channel still open", TestLinkDeath},
        {"level 3: votes lost in an ADSP restart", TestRestart},
        {"level 4: ADSP dies at every access", TestCodecDeath},
        {"level 5: recordings", TestRecGood},
        {"level 5: inputs", TestRecInputs},
        {"level 5: refused before anything is sent", TestRecRefused},
        {"level 5: each ADSP command fails", TestRecCommands},
        {"level 5: hardware faults", TestRecHardware},
        {"level 5: codec stops answering", TestRecSilentCodec},
        {"level 5: fill pattern, guard pages, SMMU", TestRecMemory},
        {"level 5: wrong READ_DONE events", TestRecEvents},
        {"level 5: ADSP dies while recording", TestRecDeathStreaming},
        {"death part 1", TestRecDeathPart<1>},
        {"death part 2", TestRecDeathPart<2>},
        {"death part 3", TestRecDeathPart<3>},
        {"death part 4", TestRecDeathPart<4>},
        {"death part 5", TestRecDeathPart<5>},
        {"WAV header and levels", TestWav},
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
