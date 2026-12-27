// SPDX-License-Identifier: MIT
//
// The microphone tests of EpiAudioProbe.sys, WCD938X_MIC_SPEC.md, section 8:
//   level 0  MicPower    codec reset pin and two rails, read only
//   level 1  MicVote     LPASS votes and clocks through the ADSP, no register
//   level 2  MicRegs     first LPASS reads
//   level 3  MicBus      SoundWire master and enumeration of the codec
//   level 4  MicBus      codec identification, setup and microphone bias
//   level 5  MicRecord   a recording through the ADSP
//
// Included by epi_audio_probe.cxx inside its anonymous namespace; uses its session, step
// and SMMU helpers. PASSIVE_LEVEL, g_Lock held.
//
// An LPASS register without votes, clocks or a running ADSP is a bus error that ends in a
// bugcheck. All accesses go through LpassKernelMmio, which asks MicGate() before each one.
#pragma once

// ---------------------------------------------------------------------------------------------------------------
// Level 0: GPIO83 and PM7325 L17/L18
// ---------------------------------------------------------------------------------------------------------------

// qcspmi7325.sys. Only the read request is defined here: 0x85B52410, 0x85B52414 and 0x85B52418 write.
constexpr ULONG kIoctlSpmiRead = 0x85B5240C;
constexpr UINT32 kSpmiSlave = 1;                // PM7325
constexpr UINT32 kSpmiFirstPage = 0xD100;       // L17; L18 follows
constexpr UINT32 kSpmiLdoType = 0x04;
struct SPMI_READ { ULONG Reserved; ULONG Address; ULONG Count; };
static_assert(sizeof(SPMI_READ) == 12, "SPMI request");

// Out gets Count bytes, or zeros.
NTSTATUS SpmiRead(HANDLE Spmi, UINT32 Address, UINT8* Out, UINT32 Count)
{
    UINT8 data[4] = {};
    if (Count == 0 || Count > sizeof(data) || Address < kSpmiFirstPage || Address + Count > kSpmiFirstPage + 0x200)
        return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(Out, Count);
    SPMI_READ in = { 0, (kSpmiSlave << 16) | Address, Count };
    IO_STATUS_BLOCK iosb = {};
    NTSTATUS st = ZwDeviceIoControlFile(Spmi, nullptr, nullptr, nullptr, &iosb, kIoctlSpmiRead, &in, sizeof(in), data, Count);
    if (st == STATUS_PENDING) st = iosb.Status;     // the handle is synchronous
    if (!NT_SUCCESS(st)) return st;
    if (iosb.Information != Count) return STATUS_INFO_LENGTH_MISMATCH;
    RtlCopyMemory(Out, data, Count);
    return STATUS_SUCCESS;
}

NTSTATUS ReadRail(HANDLE Spmi, EPIAP_RAIL* Out)
{
    UINT8 b[2] = {};
    NTSTATUS st = SpmiRead(Spmi, Out->Page + 0x04, b, 2);
    if (!NT_SUCCESS(st)) return st;
    Out->Type = b[0];
    Out->Subtype = b[1];
    if (Out->Type != kSpmiLdoType) return STATUS_SUCCESS;       // another kind of block: the offsets below mean nothing
    st = SpmiRead(Spmi, Out->Page + 0x08, b, 1);
    if (!NT_SUCCESS(st)) return st;
    Out->Status1 = b[0];
    st = SpmiRead(Spmi, Out->Page + 0x40, b, 2);
    if (!NT_SUCCESS(st)) return st;
    Out->Millivolts = b[0] | (UINT32)b[1] << 8;
    st = SpmiRead(Spmi, Out->Page + 0x46, b, 1);
    if (!NT_SUCCESS(st)) return st;
    Out->EnCtl = b[0];
    Out->State = (b[0] & 0x80) ? EPIAP_RAIL_ON : EPIAP_RAIL_OFF;
    return STATUS_SUCCESS;
}

void ReadResetPin(WcdResetMmio& Mmio, EPIAP_PINREG* Out)
{
    Out->Ctl = Mmio.Read32(TlmmCtlOffset(kPinWcdReset));
    Out->Io = Mmio.Read32(TlmmIoOffset(kPinWcdReset));
}

void MicPower(EPIAP_MIC_POWER_RESULT* Out)
{
    {
        WcdResetMmio mmio;
        const NTSTATUS st = RunStep(&Out->MapPin, [&] { return mmio.Map(false); });
        if (NT_SUCCESS(st)) ReadResetPin(mmio, &Out->ResetPin);
        SetOverall(&Out->Header, st);
        if (NT_SUCCESS(st) && Out->ResetPin.Ctl == 0xFFFFFFFFu) SetOverall(&Out->Header, STATUS_DEVICE_NOT_READY);
    }
    for (UINT32 i = 0; i < 2; i++) Out->Rail[i].Page = kSpmiFirstPage + 0x100 * i;

    // The provider allows three handles system-wide and two are taken: open, read, close.
    HANDLE spmi = nullptr;
    const NTSTATUS st = RunStep(&Out->OpenSpmi, [&]() -> NTSTATUS {
        UNICODE_STRING name = RTL_CONSTANT_STRING(L"\\Device\\Spmi\\SUPERUSER");
        OBJECT_ATTRIBUTES attributes;
        InitializeObjectAttributes(&attributes, &name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, nullptr, nullptr);
        IO_STATUS_BLOCK iosb = {};
        return ZwCreateFile(&spmi, GENERIC_READ | GENERIC_WRITE, &attributes, &iosb, nullptr, FILE_ATTRIBUTE_NORMAL, 0, FILE_OPEN,
                            FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, nullptr, 0);
    });
    if (!NT_SUCCESS(st) || !spmi) return;       // unknown is not off; the program says so
    for (EPIAP_RAIL& rail : Out->Rail) (void)RunStep(&rail.Read, [&] { return ReadRail(spmi, &rail); });
    (void)ZwClose(spmi);
    if (Out->Rail[1].State == EPIAP_RAIL_OFF) SetOverall(&Out->Header, STATUS_DEVICE_POWER_FAILURE);
}

// ---------------------------------------------------------------------------------------------------------------
// Level 1: votes and clocks
// ---------------------------------------------------------------------------------------------------------------
constexpr UINT32 kVoteHoldMs = 100;

BOOLEAN MayHaveRun(const EPIAP_STEP& Step);     // epi_audio_probe.cxx

// Whether LPASS registers may be touched right now. An ADSP that went away and came back
// has forgotten the votes, so one disconnect ends it for this request.
bool MicGate(void*)
{
    return InterlockedCompareExchange(&g_MicPowered, 0, 0) && InterlockedCompareExchange(&g_Session.Connected, 0, 0) &&
           !InterlockedCompareExchange(&g_Session.Disconnects, 0, 0) &&
           !(InterlockedCompareExchange(&g_Session.LinkSeen, 0, 0) && !InterlockedCompareExchange(&g_Session.LinkUp, 0, 0));
}

NTSTATUS MicPowerOn(EPIAP_MIC_VOTES* Out)
{
    EpiQ6Apr* apr = &g_Session.Apr;
    EPI_Q6CORE_VERSION v = {};
    if (!RunAprStep(&Out->Query, [&] { return EpiCoreQueryVersion(apr, &v); })) return STATUS_IO_DEVICE_ERROR;
    Out->Major = v.Major;
    Out->Minor = v.Minor;
    Out->AsmVersion = EpiCoreServiceVersion(&v, EPI_APR_SVC_ASM);
    Out->AdmVersion = EpiCoreServiceVersion(&v, EPI_APR_SVC_ADM);
    if (Out->AsmVersion != 2 || Out->AdmVersion != 4) return STATUS_REVISION_MISMATCH;     // the packets fit this firmware only
    const BOOLEAN ok =
        RunAprStep(&Out->VoteMacro, [&] { return EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &Out->HandleMacro); }) &&
        RunAprStep(&Out->VoteDcodec, [&] { return EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &Out->HandleDcodec); }) &&
        RunAprStep(&Out->Mclk, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, EPI_SPACEWAR_MIC_CLK_HZ); }) &&
        RunAprStep(&Out->Npl, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, EPI_SPACEWAR_MIC_CLK_HZ); });
    if (!ok) return STATUS_IO_DEVICE_ERROR;
    InterlockedExchange(&g_MicPowered, 1);
    return STATUS_SUCCESS;
}

// No register is mapped any more. Undoes whatever MicPowerOn() got done.
NTSTATUS MicPowerOff(EPIAP_MIC_VOTES* Out)
{
    EpiQ6Apr* apr = &g_Session.Apr;
    InterlockedExchange(&g_MicPowered, 0);
    BOOLEAN ok = TRUE;
    if (MayHaveRun(Out->Npl)) ok = RunAprStep(&Out->NplOff, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0); }) && ok;
    if (MayHaveRun(Out->Mclk)) ok = RunAprStep(&Out->MclkOff, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, 0); }) && ok;
    if (Out->HandleDcodec)
        ok = RunAprStep(&Out->DevoteDcodec, [&] { return EpiAfeDevoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, Out->HandleDcodec); }) && ok;
    if (Out->HandleMacro)
        ok = RunAprStep(&Out->DevoteMacro, [&] { return EpiAfeDevoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, Out->HandleMacro); }) && ok;
    const auto left = [](const EPIAP_STEP& vote, const EPIAP_STEP& devote) {
        return MayHaveRun(vote) && !(devote.Ran && devote.Code == EPI_APR_OK); };
    if (left(Out->VoteMacro, Out->DevoteMacro)) Out->VotesLeft |= EPIAP_VOTE_MACRO;
    if (left(Out->VoteDcodec, Out->DevoteDcodec)) Out->VotesLeft |= EPIAP_VOTE_DCODEC;
    if (Out->VotesLeft) ProbeLog("the ADSP may still hold LPASS votes 0x%X", Out->VotesLeft);
    return ok && !Out->VotesLeft ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

// Runs Body() with the LPASS powered, and leaves nothing behind. Result has Header, Glink and Votes.
template <class Result, class Body> void WithMicPower(Result* Out, Body&& Run)
{
    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st))
    {
        const LONGLONG begin = Now();
        st = MicPowerOn(&Out->Votes);
        if (NT_SUCCESS(st)) st = Run();
        const NTSTATUS off = MicPowerOff(&Out->Votes);
        if (NT_SUCCESS(st)) st = off;
        Out->Votes.HeldUs = Since(begin);
    }
    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);
}

void MicVote(EPIAP_MIC_VOTE_RESULT* Out)
{
    WithMicPower(Out, []() -> NTSTATUS {
        SleepMs(kVoteHoldMs);
        return MicGate(nullptr) ? STATUS_SUCCESS : STATUS_DEVICE_NOT_CONNECTED;
    });
}

// ---------------------------------------------------------------------------------------------------------------
// The log on the disk
// ---------------------------------------------------------------------------------------------------------------
class MicLog
{
public:
    MicLog(EPIAP_MIC_LOG* Out, const char* Command) : m_Out(Out), m_Begin(Now())
    {
        UNICODE_STRING name = RTL_CONSTANT_STRING(L"\\SystemRoot\\Temp\\EpiAudioProbe.log");
        OBJECT_ATTRIBUTES attributes;
        InitializeObjectAttributes(&attributes, &name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, nullptr, nullptr);
        IO_STATUS_BLOCK iosb = {};
        m_Out->Status = ZwCreateFile(&m_File, FILE_APPEND_DATA | SYNCHRONIZE, &attributes, &iosb, nullptr, FILE_ATTRIBUTE_NORMAL,
                                     FILE_SHARE_READ, FILE_OPEN_IF,
                                     FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH, nullptr, 0);
        if (!NT_SUCCESS(m_Out->Status)) m_File = nullptr;
        Line(Command);
    }
    ~MicLog()
    {
        Line("end");
        if (m_File) (void)ZwClose(m_File);
    }
    MicLog(const MicLog&) = delete;
    MicLog& operator=(const MicLog&) = delete;

    // "    12 ms  Text", on the disk when this returns.
    void Line(const char* Text)
    {
        ProbeLog("mic: %s", Text);
        if (!m_File) return;
        char line[96];
        UINT32 length = 0;
        char digits[10];
        UINT32 count = 0;
        for (UINT32 ms = Since(m_Begin) / 1000; count == 0 || ms; ms /= 10) digits[count++] = (char)('0' + ms % 10);
        for (UINT32 i = count; i < 6; i++) line[length++] = ' ';
        while (count) line[length++] = digits[--count];
        for (const char* p = " ms  "; *p; p++) line[length++] = *p;
        for (const char* p = Text; *p && length < sizeof(line) - 2; p++) line[length++] = *p;
        line[length++] = '\r';
        line[length++] = '\n';

        IO_STATUS_BLOCK iosb = {};
        LARGE_INTEGER end;
        end.HighPart = -1;
        end.LowPart = FILE_WRITE_TO_END_OF_FILE;
        NTSTATUS st = ZwWriteFile(m_File, nullptr, nullptr, nullptr, &iosb, line, length, &end, nullptr);
        if (NT_SUCCESS(st)) st = ZwFlushBuffersFile(m_File, &iosb);
        if (NT_SUCCESS(st)) m_Out->Lines++;
        else if (NT_SUCCESS(m_Out->Status)) m_Out->Status = st;
    }

private:
    EPIAP_MIC_LOG* m_Out;
    LONGLONG       m_Begin;
    HANDLE         m_File = nullptr;
};

// ---------------------------------------------------------------------------------------------------------------
// Level 2: first reads
// ---------------------------------------------------------------------------------------------------------------
NTSTATUS LpassToNt(LpassStatus Status)
{
    switch (Status)
    {
    case LpassStatus::Ok:               return STATUS_SUCCESS;
    case LpassStatus::Blocked:          return STATUS_DEVICE_NOT_READY;
    case LpassStatus::BadVersion:
    case LpassStatus::WrongChip:        return STATUS_REVISION_MISMATCH;
    case LpassStatus::InUse:            return STATUS_SHARING_VIOLATION;
    case LpassStatus::NotEnumerated:    return STATUS_NO_SUCH_DEVICE;
    case LpassStatus::LinkTimeout:
    case LpassStatus::FifoTimeout:
    case LpassStatus::NoResponse:
    case LpassStatus::BankTimeout:      return STATUS_IO_TIMEOUT;
    case LpassStatus::InvalidParameter: return STATUS_INVALID_PARAMETER;
    default:                            return STATUS_IO_DEVICE_ERROR;
    }
}

struct MIC_REG { UINT32 Address, Mask, Expected; const char* Log; };    // Log: a new block starts here
constexpr MIC_REG kMicRegs[EPIAP_MIC_REG_COUNT] = {
    { kLpassVaBase + 0x0C0, 0xFF, 0x01, "read VA macro 0x033700C0" },   // the first LPASS access of all
    { kLpassVaBase + 0x0C4, 0xFF, 0x0F, nullptr },
    { LpiCtl(0), 0xFFFFFC00, 0, "read LPI pins 0x033C0000" },
    { LpiCtl(1), 0xFFFFFC00, 0, nullptr },
    { LpiCtl(2), 0xFFFFFC00, 0, nullptr },
    { LpiCtl(14), 0xFFFFFC00, 0, nullptr },
    { kLpassSlew, 0, 0, "read LPI slew 0x0355A000" },
    { kLpassTxBase + 0x000, 0xFFFFFFFF, 0, "read TX macro 0x03220000" },
    { kLpassTxBase + 0x004, 0xFFFFFFFF, 0, nullptr },
    { kLpassTxBase + 0x008, 0xFFFFFFFF, 0, nullptr },
    { kLpassTxBase + 0x090, 0xFFFFFFFF, 0, nullptr },
    { kLpassTxBase + 0x480, 0xFF, 0x04, nullptr },                      // reset values: prove the decoding
    { kLpassTxBase + 0x484, 0xFF, 0x10, nullptr },
    { kLpassTxBase + 0x498, 0xFF, 0x01, nullptr },
};
constexpr UINT32 kMicVersionRegs = 2;

LpassStatus ReadMicRegs(LpassKernelMmio& Mmio, MicLog& Log, EPIAP_MIC_REGS_RESULT* Out)
{
    for (UINT32 i = 0; i < EPIAP_MIC_REG_COUNT; i++)
    {
        EPIAP_MIC_REG* r = &Out->Regs[i];
        if (kMicRegs[i].Log) Log.Line(kMicRegs[i].Log);
        r->Value = Mmio.Read32(kMicRegs[i].Address);
        if (!Mmio.Ok()) return LpassStatus::Blocked;
        r->Read = 1;
        if ((r->Value ^ r->Expected) & r->Mask) Out->Unexpected |= 1u << i;
        if (LpassLooksBlocked(r->Value)) return LpassStatus::Blocked;
        if (i < kMicVersionRegs && (Out->Unexpected >> i)) return LpassStatus::BadVersion;
    }
    return LpassStatus::Ok;
}

void MicRegs(EPIAP_MIC_REGS_RESULT* Out)
{
    for (UINT32 i = 0; i < EPIAP_MIC_REG_COUNT; i++)
    {
        Out->Regs[i].Address = kMicRegs[i].Address;
        Out->Regs[i].Mask = kMicRegs[i].Mask;
        Out->Regs[i].Expected = kMicRegs[i].Expected;
    }
    WithMicPower(Out, [&]() -> NTSTATUS {
        MicLog log(&Out->Log, "=== micregs: votes and clocks are on");
        LpassKernelMmio mmio(MicGate, nullptr);
        const NTSTATUS st = RunStep(&Out->Map, [&] { return mmio.Open(LpassAccess::ReadOnly); });
        if (!NT_SUCCESS(st)) return st;
        return LpassToNt((LpassStatus)RunStep(&Out->Read, [&] { return ReadMicRegs(mmio, log, Out); }));
    });
}

// ---------------------------------------------------------------------------------------------------------------
// The hardware of levels 3 to 5
// ---------------------------------------------------------------------------------------------------------------
constexpr UINT32 kMicIdReads = 10;

// Everything between the votes and the ADSP port. Call Stop() after Start(), whatever that returned.
class MicHw
{
public:
    MicHw(EPIAP_MIC_HW* Out, MicLog& Log, UINT32 Flags)
        : m_Out(Out), m_Log(Log), m_Mmio(MicGate, nullptr), m_Reset(m_ResetMmio), m_Tx(m_Mmio, m_Delay),
          m_Swr(m_Mmio, m_Delay, kLpassSwrTxBase, (Flags & EPIAP_MIC_FIFO_CPU0) ? kSwrFifoCpu0 : kSwrFifoCpu1), m_Codec(m_Swr, m_Delay) {}
    MicHw(const MicHw&) = delete;
    MicHw& operator=(const MicHw&) = delete;

    // Up to the enumeration of the codec.
    NTSTATUS Start()
    {
        EPIAP_MIC_HW* o = m_Out;
        NTSTATUS st = RunStep(&o->MapRegs, [&] { return m_Mmio.Open(LpassAccess::Full); });
        if (!NT_SUCCESS(st)) return st;
        LpassTxVersion version = {};
        st = Step(&o->Version, "read VA macro 0x033700C0", [&] { return m_Tx.CheckVersion(&version); });
        o->VaId0 = version.Id0;
        o->VaId1 = version.Id1;
        if (!NT_SUCCESS(st)) return st;
        st = Step(&o->Pins, "write LPI pins 0x033C0000, slew 0x0355A000", [&] { return m_Tx.EnablePins(); });
        if (NT_SUCCESS(st)) st = Step(&o->Clocks, "write VA macro 0x03370000, TX macro 0x03220000", [&] { return m_Tx.EnableClocks(); });
        if (NT_SUCCESS(st)) st = Step(&o->Identify, "read SoundWire master 0x03230000", [&] { return m_Swr.Identify(); });
        if (!NT_SUCCESS(st)) return st;

        m_Log.Line("write GPIO83 0x0F153000");
        st = RunStep(&o->MapReset, [&] { return m_ResetMmio.Map(true); });
        if (!NT_SUCCESS(st)) return st;
        ReadResetPin(m_ResetMmio, &o->ResetBefore);
        st = Step(&o->ResetLow, nullptr, [&] { return SetRunning(false); });
        if (NT_SUCCESS(st)) st = Step(&o->Gate, "write SoundWire clock gate 0x032A90A8", [&] { return m_Tx.DisableSwrGate(); });
        if (NT_SUCCESS(st)) st = Step(&o->SwrStart, "write SoundWire master 0x03230000", [&] { return m_Swr.Start(); });
        if (NT_SUCCESS(st)) st = Step(&o->ResetHigh, nullptr, [&] { return SetRunning(true); });
        ReadResetPin(m_ResetMmio, &o->ResetActive);
        if (!NT_SUCCESS(st)) return st;
        m_Delay.SleepMs(kWcdEnumerationMs);
        st = Step(&o->Enumerate, "enumerate the codec", [&] { return m_Codec.Attach(); });
        o->Device = m_Codec.Device();
        return st;
    }

    // Identification, setup and bias.
    NTSTATUS StartCodec(UINT32 Mics, UINT32 IdReads)
    {
        EPIAP_MIC_HW* o = m_Out;
        NTSTATUS st = Step(&o->ReadId, "read codec registers", [&] { return ReadId(IdReads); });
        if (NT_SUCCESS(st)) st = Step(&o->CodecInit, "write codec registers", [&] { return m_Codec.Init(); });
        if (NT_SUCCESS(st)) st = Step(&o->Bias, "microphone bias on", [&] { return m_Codec.EnableBias(Mics); });
        if (!o->Bias.Ran) return st;
        uint8_t value = 0;
        if (LpassOk(m_Codec.ReadByte(0x3022, &value))) o->Bias1 = value;
        if (LpassOk(m_Codec.ReadByte(0x3025, &value))) o->Bias3 = value;
        if (LpassOk(m_Codec.ReadByte(0x3026, &value))) o->Bias4 = value;
        return st;
    }
    // For the comparison of a microphone that hears with one that does not.
    void ReadPath()
    {
        static constexpr UINT16 regs[] = EPIAP_MIC_PATH_REG_LIST;
        static_assert(ARRAYSIZE(regs) == EPIAP_MIC_PATH_REGS, "codec registers");
        for (UINT32& i = m_Out->PathRegsRead; i < EPIAP_MIC_PATH_REGS; i++)
        {
            uint8_t value = 0;
            if (!LpassOk(m_Codec.ReadByte(regs[i], &value))) break;
            m_Out->PathRegs[i] = value;
        }
    }
    NTSTATUS StartConverters(UINT32 Mics, UINT32 Gain)
    {
        return Step(&m_Out->Converters, "converters on", [&] { return m_Codec.EnableConverters(Mics, Gain); });
    }

    // Decimators (muted) and SoundWire ports. Unmute() and SettleHighPass() follow by the clock.
    NTSTATUS StartInput(UINT32 Mics, const UINT32 (&Input)[2], UINT32 Channels)
    {
        const uint32_t swrMics[2] = { WcdSwrMic(Input[0]), WcdSwrMic(Input[1]) };
        const NTSTATUS st = Step(&m_Out->Decimators, "decimators on", [&] { return m_Tx.EnableDecimators(swrMics, Channels); });
        m_InputTime = Now();
        return NT_SUCCESS(st) ? Step(&m_Out->Ports, "SoundWire ports on", [&] { return m_Codec.EnablePorts(Mics); }) : st;
    }
    UINT32 InputMs() const { return Since(m_InputTime) / 1000; }
    NTSTATUS Unmute() { return Step(&m_Out->Unmute, nullptr, [&] { return m_Tx.Unmute(); }); }
    NTSTATUS SettleHighPass() { return Step(&m_Out->HighPass, nullptr, [&] { return m_Tx.SettleHighPass(); }); }
    NTSTATUS CheckBus() { return Step(&m_Out->BusCheck, nullptr, [&] { return m_Swr.CheckErrors(); }); }

    // Undoes everything, in the order of section 6. When the ADSP is gone the registers are
    // left alone; the codec still goes through its reset, which needs no LPASS.
    NTSTATUS Stop()
    {
        EPIAP_MIC_HW* o = m_Out;
        m_Log.Line("undo");
        m_Tx.DisableDecimators();
        NTSTATUS st = STATUS_SUCCESS;
        const auto keep = [&st](NTSTATUS next) { if (NT_SUCCESS(st)) st = next; };
        if (o->Ports.Ran) keep(Step(&o->PortsOff, nullptr, [&] { return m_Codec.DisablePorts(); }));
        if (o->CodecInit.Ran) keep(Step(&o->AnalogOff, nullptr, [&] { return m_Codec.DisableAnalog(); }));
        if (o->ResetLow.Ran) keep(Step(&o->ResetHeld, nullptr, [&] { return SetRunning(false); }));
        CopySwrInfo();
        if (o->SwrStart.Ran) m_Swr.Stop();
        if (o->MapRegs.Ran && NT_SUCCESS(o->MapRegs.Code)) keep(Step(&o->LpassOff, nullptr, [&] { return m_Tx.Teardown(); }));
        m_Reset.Restore();
        if (o->MapReset.Ran) ReadResetPin(m_ResetMmio, &o->ResetAfter);
        m_ResetMmio.Unmap();
        m_Mmio.Close();
        return st;
    }

private:
    template <class Call> NTSTATUS Step(EPIAP_STEP* S, const char* Log, Call&& Function)
    {
        if (Log) m_Log.Line(Log);
        return LpassToNt((LpassStatus)RunStep(S, Function));
    }
    LpassStatus SetRunning(bool Running)
    {
        const bool ok = m_Reset.SetRunning(Running);
        m_Delay.StallUs(m_Reset.kResetHoldUs);
        return ok ? LpassStatus::Ok : LpassStatus::VerifyFailed;
    }
    LpassStatus ReadId(UINT32 Times)
    {
        EPIAP_MIC_HW* o = m_Out;
        for (UINT32 n = 0; n < Times; n++)
        {
            WcdId id;
            const LpassStatus st = m_Codec.ReadId(&id);
            if (!LpassOk(st)) return st;
            const UINT32 values[5] = { id.Bytes[0], id.Bytes[1], id.Bytes[2], id.Bytes[3], id.Efuse0 };
            if (n == 0)
            {
                RtlCopyMemory(o->Id, values, sizeof(values));
                if (!WcdIsKnown(id)) return LpassStatus::WrongChip;
            }
            BOOLEAN same = TRUE;
            for (UINT32 i = 0; i < 5; i++) same = same && o->Id[i] == values[i];
            if (!same) o->IdMismatches++;
            o->IdReads++;
        }
        return o->IdMismatches ? LpassStatus::VerifyFailed : LpassStatus::Ok;
    }
    void CopySwrInfo()
    {
        const SwrInfo& info = m_Swr.Info();
        EPIAP_MIC_HW* o = m_Out;
        o->SwrVersion = info.Version;
        o->SwrParams = info.Params;
        o->SwrLink = info.LinkStatus;
        o->SwrInterrupts = info.InterruptStatus;
        o->SwrSlaves = info.SlaveStatus;
        static_assert(sizeof(o->SwrIdLow) == sizeof(info.DeviceIdLow), "device table");
        RtlCopyMemory(o->SwrIdLow, info.DeviceIdLow, sizeof(o->SwrIdLow));
        RtlCopyMemory(o->SwrIdHigh, info.DeviceIdHigh, sizeof(o->SwrIdHigh));
        o->SwrCommands = info.Commands;
        o->SwrReadRetries = info.ReadRetries;
    }

    EPIAP_MIC_HW*   m_Out;
    MicLog&         m_Log;
    LONGLONG        m_InputTime = 0;
    KernelDelay     m_Delay;
    LpassKernelMmio m_Mmio;
    WcdResetMmio    m_ResetMmio;
    WcdResetPin<WcdResetMmio>                m_Reset;
    LpassTx<LpassKernelMmio, KernelDelay>    m_Tx;
    SwrMaster<LpassKernelMmio, KernelDelay>  m_Swr;
    Wcd938x<SwrMaster<LpassKernelMmio, KernelDelay>, KernelDelay> m_Codec;
};

// Levels 3 and 4.
void MicBus(BOOLEAN Codec, UINT32 Flags, EPIAP_MIC_BUS_RESULT* Out)
{
    Out->Flags = Flags;
    WithMicPower(Out, [&]() -> NTSTATUS {
        MicLog log(&Out->Log, Codec ? "=== miccodec: votes and clocks are on" : "=== micswr: votes and clocks are on");
        MicHw hw(&Out->Hw, log, Flags);
        NTSTATUS st = hw.Start();
        if (NT_SUCCESS(st) && Codec) st = hw.StartCodec(kMicAll, kMicIdReads);
        const NTSTATUS stop = hw.Stop();
        return NT_SUCCESS(st) ? stop : st;
    });
}

// ---------------------------------------------------------------------------------------------------------------
// Level 5: recording
// ---------------------------------------------------------------------------------------------------------------

// 10 ms periods in a ring of 4 KiB slots, with a guard page on either side of the ring that
// is never mapped for the ADSP.
constexpr UINT32 kMicPeriodFrames = 480;
constexpr UINT32 kMicSlotBytes = 0x1000;
constexpr UINT32 kMicSlots = 16;
constexpr UINT32 kMicRingBytes = kMicSlotBytes * kMicSlots;
constexpr UINT32 kMicGuardBytes = 0x1000;
constexpr UINT32 kMicAllocBytes = kMicRingBytes + 2 * kMicGuardBytes;
constexpr LONG   kMicInFlight = 8;
constexpr UINT32 kMicRecordMs = kMicSettleMs + 100;     // the recording starts here, after StartInput()
constexpr UINT8  kMicSessionId = 2;                     // 1 belongs to the speaker
constexpr UINT8  kMicFill = 0xA5;
static_assert(kMicPeriodFrames * 4 <= kMicSlotBytes && kMicRingBytes == 0x10000 && kMicInFlight < (LONG)kMicSlots, "ring");

// Written by OnReadDone(), at IRQL <= DISPATCH_LEVEL. It wakes the recording through g_Stream.Wake.
struct MIC_STREAM
{
    volatile LONG Active;
    volatile LONG Done;                 // periods returned, in order
    volatile LONG Errors;
    volatile LONG LastStatus;
    UINT64        DspAddress;
    UINT32        MapHandle;
    UINT32        PeriodBytes;
    UINT32        FrameBytes;
    LONGLONG      RunTime;
    struct { UINT32 Offset, Bytes, TimeValid; UINT64 Time; LONGLONG Arrived; } Period[kMicSlots];
};
MIC_STREAM g_Mic;

void OnReadDone(void*, UINT8 Session, UINT32 Token, const EPI_ASM_EVENT_READ_DONE_V2* Event)
{
    MIC_STREAM* m = &g_Mic;
    if (Session != kMicSessionId || !InterlockedCompareExchange(&m->Active, 0, 0)) return;     // closing returns buffers too
    const UINT32 done = (UINT32)InterlockedCompareExchange(&m->Done, 0, 0);
    const UINT32 slot = Token % kMicSlots;
    const UINT64 address = (UINT64)Event->AddrMsw << 32 | Event->AddrLsw;
    if (Event->Status == 0 && Token == done && address == m->DspAddress + slot * kMicSlotBytes && Event->MemMapHandle == m->MapHandle &&
        Event->Offset <= m->PeriodBytes && Event->EncodedBytes <= m->PeriodBytes - Event->Offset && Event->EncodedBytes != 0 &&
        Event->Offset % m->FrameBytes == 0 && Event->EncodedBytes % m->FrameBytes == 0)
    {
        auto* p = &m->Period[slot];
        p->Offset = Event->Offset;
        p->Bytes = Event->EncodedBytes;
        p->TimeValid = Event->Flags >> 31;
        p->Time = (UINT64)Event->TimeMsw << 32 | Event->TimeLsw;
        p->Arrived = Now();
        InterlockedIncrement(&m->Done);
    }
    else
    {
        InterlockedExchange(&m->LastStatus, (LONG)Event->Status);
        InterlockedIncrement(&m->Errors);
    }
    KeSetEvent(&g_Stream.Wake, IO_NO_INCREMENT, FALSE);
}

// Whether the memory still holds nothing but the fill pattern. Both aligned to 4 bytes or better.
BOOLEAN StillFilled(const UINT8* Data, UINT32 Bytes)
{
    UINT32 i = 0;
    for (; i + sizeof(UINT32) <= Bytes; i += sizeof(UINT32))
        if (*(const volatile UINT32*)(Data + i) != 0xA5A5A5A5u) return FALSE;
    for (; i < Bytes; i++)
        if (Data[i] != kMicFill) return FALSE;
    return TRUE;
}

// The AFE port. Call StopMicPort() afterwards, whatever this returns.
NTSTATUS StartMicPort(const EPI_PCM_FORMAT& Format, EPIAP_MIC_RECORD_RESULT* Out)
{
    EpiQ6Apr* apr = &g_Session.Apr;
    const UINT16 mask = Out->Channels == 2 ? EPI_SPACEWAR_MIC_MASK_STEREO : EPI_SPACEWAR_MIC_MASK_MONO;
    return RunAprStep(&Out->PortConfig, [&] { return EpiAfeConfigCodecDma(apr, EPI_SPACEWAR_MIC_PORT, &Format, mask); }) &&
                   RunAprStep(&Out->PortStart, [&] { return EpiAfePortStart(apr, EPI_SPACEWAR_MIC_PORT); })
               ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

NTSTATUS StopMicPort(EPIAP_MIC_RECORD_RESULT* Out)
{
    if (!MayHaveRun(Out->PortStart)) return STATUS_SUCCESS;
    return RunAprStep(&Out->PortStop, [] { return EpiAfePortStop(&g_Session.Apr, EPI_SPACEWAR_MIC_PORT); }) ? STATUS_SUCCESS
                                                                                                         : STATUS_IO_DEVICE_ERROR;
}

EPI_APR_STATUS QueueMicPeriod(LONG Period)
{
    const UINT32 slot = (UINT32)Period % kMicSlots;
    _DataSynchronizationBarrier();              // the fill pattern reaches memory before the ADSP is told
    return EpiAsmRead(&g_Session.Apr, kMicSessionId, kStreamId, g_Mic.MapHandle, g_Mic.DspAddress + slot * kMicSlotBytes,
                      g_Mic.PeriodBytes, (UINT32)Period);
}

// Everything up to RUN. Call CloseCapture() afterwards, whatever this returns.
NTSTATUS OpenCapture(const EPI_PCM_FORMAT& Format, EPIAP_MIC_RECORD_RESULT* Out)
{
    EpiQ6Apr* apr = &g_Session.Apr;
    if (!RunAprStep(&Out->AsmOpen, [&] { return EpiAsmOpenRead(apr, kMicSessionId, kStreamId, Format.BitsPerSample); }) ||
        !RunAprStep(&Out->AsmEncoder, [&] { return EpiAsmSetPcmEncoder(apr, kMicSessionId, kStreamId, &Format); }))
        return STATUS_IO_DEVICE_ERROR;

    // Another driver may have activated the bank since the first check.
    ReadSmmu(&Out->SmmuAtMap);
    if (!SmmuUnchanged(Out->SmmuBefore, Out->SmmuAtMap)) return STATUS_ACCESS_DENIED;
    const EPI_ASM_MAP_REGION region = { (UINT32)Out->DspAddress, (UINT32)(Out->DspAddress >> 32), kMicRingBytes };
    if (region.AddrMsw != 1) return STATUS_INVALID_ADDRESS;
    const BOOLEAN mapped = RunAprStep(&Out->AsmMap, [&] { return EpiAsmMapRegions(apr, &region, 1, &Out->MapHandle); });
    ReadSmmu(&Out->SmmuMapped);
    if (!mapped || !SmmuUnchanged(Out->SmmuAtMap, Out->SmmuMapped)) return STATUS_IO_DEVICE_ERROR;

    UINT16 copp = EPI_ADM_INVALID_COPP_ID;
    BOOLEAN routed = RunAprStep(&Out->AdmOpenV5, [&] {
        return EpiAdmOpen(apr, EPI_SPACEWAR_MIC_PORT, &Format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp, EPI_ADM_PATH_LIVE_REC); });
    // Only after a definite refusal: after a timeout the first device may be open.
    if (!routed && Out->AdmOpenV5.Code == EPI_APR_DSP_ERROR)
        routed = RunAprStep(&Out->AdmOpenV8, [&] {
            return EpiAdmOpenV8(apr, EPI_SPACEWAR_MIC_PORT, &Format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp, EPI_ADM_PATH_LIVE_REC); });
    Out->CoppId = copp;
    if (!routed) return STATUS_IO_DEVICE_ERROR;
    if (!RunAprStep(&Out->AdmMatrix, [&] { return EpiAdmMatrixMap(apr, kMicSessionId, &copp, 1, EPI_ADM_MATRIX_ID_AUDIO_TX); }))
        return STATUS_IO_DEVICE_ERROR;

    g_Mic.DspAddress = Out->DspAddress;
    g_Mic.MapHandle = Out->MapHandle;
    g_Mic.PeriodBytes = Out->PeriodBytes;
    g_Mic.FrameBytes = 2 * Out->Channels;
    g_Mic.Done = g_Mic.Errors = g_Mic.LastStatus = 0;
    KeClearEvent(&g_Stream.Wake);
    InterlockedExchange(&g_Mic.Active, 1);
    apr->SetReadDone(OnReadDone, nullptr);
    for (; Out->PeriodsQueued < (UINT32)kMicInFlight; Out->PeriodsQueued++)
        if (QueueMicPeriod((LONG)Out->PeriodsQueued) != EPI_APR_OK) return STATUS_IO_DEVICE_ERROR;
    g_Mic.RunTime = Now();                      // the first period may be back before the answer to RUN is
    return RunAprStep(&Out->AsmRun, [&] { return EpiAsmRun(apr, kMicSessionId, kStreamId); }) ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

NTSTATUS CloseCapture(EPIAP_MIC_RECORD_RESULT* Out)
{
    EpiQ6Apr* apr = &g_Session.Apr;
    InterlockedExchange(&g_Mic.Active, 0);
    BOOLEAN ok = TRUE;
    if (MayHaveRun(Out->AsmOpen)) ok = RunAprStep(&Out->AsmClose, [&] { return EpiAsmClose(apr, kMicSessionId, kStreamId); });
    if (Out->MapHandle) ok = RunAprStep(&Out->AsmUnmap, [&] { return EpiAsmUnmapRegions(apr, Out->MapHandle); }) && ok;
    if (Out->CoppId != EPI_ADM_INVALID_COPP_ID)
        ok = RunAprStep(&Out->AdmClose, [&] { return EpiAdmClose(apr, EPI_SPACEWAR_MIC_PORT, (UINT16)Out->CoppId); }) && ok;
    return ok ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

// Takes one returned period: checks it, appends it to the samples and fills it again.
void TakeMicPeriod(UINT8* Slot, UINT32 Index, BOOLEAN Record, UINT32 PcmTotal, UINT8* Pcm, EPIAP_MIC_RECORD_RESULT* Out)
{
    const auto& p = g_Mic.Period[Index];
    _DataSynchronizationBarrier();              // READ_DONE was seen before the samples are read
    const BOOLEAN lost = StillFilled(Slot + p.Offset, p.Bytes);
    if (lost) Out->Untouched++;
    if (!StillFilled(Slot + Out->PeriodBytes, kMicSlotBytes - Out->PeriodBytes)) Out->SlackDamaged++;
    if (p.Bytes != Out->PeriodBytes) Out->PeriodsShort++;
    if (!Record) Out->PeriodsSkipped++;
    else
    {
        const UINT32 space = PcmTotal - Out->PcmBytes;
        const UINT32 bytes = p.Bytes < space ? p.Bytes : space;
        if (lost) RtlZeroMemory(Pcm + Out->PcmBytes, bytes);    // the fill pattern is no sound
        else RtlCopyMemory(Pcm + Out->PcmBytes, Slot + p.Offset, bytes);
        Out->PcmBytes += bytes;
    }
    RtlFillMemory(Slot, kMicSlotBytes, kMicFill);
}

// Keeps the ADSP supplied with empty periods until PcmTotal bytes are recorded. Every wait ends after kPeriodTimeoutMs.
NTSTATUS Capture(MicHw& Hw, UINT8* Ring, UINT8* Pcm, UINT32 PcmTotal, EPIAP_MIC_RECORD_RESULT* Out)
{
    const LONGLONG begin = Now();
    LONGLONG lastArrival = g_Mic.RunTime;
    UINT64 lastTime = 0;
    UINT32 lastFrames = 0;
    LONG seen = 0;
    NTSTATUS st = STATUS_SUCCESS;
    while (Out->PcmBytes < PcmTotal)
    {
        if (InterlockedCompareExchange(&g_Session.Disconnects, 0, 0)) { st = STATUS_DEVICE_NOT_CONNECTED; break; }
        if (InterlockedCompareExchange(&g_Mic.Errors, 0, 0)) { st = STATUS_IO_DEVICE_ERROR; break; }
        const LONG done = InterlockedCompareExchange(&g_Mic.Done, 0, 0);

        // The first READ_DONE proves the first memory access of the ADSP.
        if (done >= 1 && !Out->SmmuFirstWrite.Ran)
        {
            ReadSmmu(&Out->SmmuFirstWrite);
            if (!SmmuUnchanged(Out->SmmuAtMap, Out->SmmuFirstWrite)) { st = STATUS_IO_DEVICE_ERROR; break; }
        }
        const UINT32 inputMs = Hw.InputMs();
        if (inputMs >= kMicUnmuteMs && !Out->Hw.Unmute.Ran) st = Hw.Unmute();
        if (NT_SUCCESS(st) && inputMs >= kMicSettleMs && !Out->Hw.HighPass.Ran) st = Hw.SettleHighPass();
        if (!NT_SUCCESS(st)) break;

        const BOOLEAN record = inputMs >= kMicRecordMs && Out->Hw.HighPass.Ran;
        while (seen < done && Out->PcmBytes < PcmTotal)
        {
            const UINT32 index = (UINT32)seen % kMicSlots;
            const auto& p = g_Mic.Period[index];
            const UINT32 gap = (UINT32)(p.Arrived - lastArrival);
            if (seen == 0) Out->FirstDoneUs = gap;
            else
            {
                if (gap > Out->LongestGapUs) Out->LongestGapUs = gap;
                if (seen == 1 || gap < Out->ShortestGapUs) Out->ShortestGapUs = gap;
                // Time stamps are in microseconds and may be rounded.
                const INT64 drift = (INT64)(p.Time - lastTime) - (INT64)lastFrames * 1000000 / (INT64)EPIAP_MIC_RATE;
                if (p.TimeValid && (drift > 500 || drift < -500)) Out->TimeJumps++;
            }
            lastArrival = p.Arrived;
            lastTime = p.Time;
            lastFrames = p.Bytes / g_Mic.FrameBytes;
            TakeMicPeriod(Ring + index * kMicSlotBytes, index, record, PcmTotal, Pcm, Out);
            seen++;
            if (Out->SlackDamaged) { st = STATUS_DATA_ERROR; break; }       // it writes where it must not: stop at once
            if (QueueMicPeriod((LONG)Out->PeriodsQueued) != EPI_APR_OK) { st = STATUS_IO_DEVICE_ERROR; break; }
            Out->PeriodsQueued++;
        }
        if (!NT_SUCCESS(st) || Out->PcmBytes >= PcmTotal) break;

        LARGE_INTEGER due;
        due.QuadPart = -(LONGLONG)kPeriodTimeoutMs * 10000;
        if (KeWaitForSingleObject(&g_Stream.Wake, Executive, KernelMode, FALSE, &due) == STATUS_TIMEOUT &&
            InterlockedCompareExchange(&g_Mic.Done, 0, 0) == done)
        {
            st = STATUS_IO_TIMEOUT;
            break;
        }
    }
    Out->StreamUs = Since(begin);
    Out->PeriodsDone = (UINT32)InterlockedCompareExchange(&g_Mic.Done, 0, 0);
    Out->ReadErrors = (UINT32)InterlockedCompareExchange(&g_Mic.Errors, 0, 0);
    Out->LastReadStatus = (UINT32)InterlockedCompareExchange(&g_Mic.LastStatus, 0, 0);
    if (NT_SUCCESS(st) && Out->Untouched) st = STATUS_DATA_ERROR;
    return st;
}

// The LPASS is powered. Undoes everything it did, whatever fails on the way.
NTSTATUS RecordThroughCodec(UINT8* Ring, UINT8* Pcm, UINT32 PcmTotal, EPIAP_MIC_RECORD_RESULT* Out)
{
    const EPI_PCM_FORMAT format = { EPIAP_MIC_RATE, (UINT16)Out->Channels, 16 };
    const UINT32 mics = WcdMicBit(Out->Input[0]) | (Out->Channels == 2 ? WcdMicBit(Out->Input[1]) : 0);

    MicLog log(&Out->Log, "=== rec: votes and clocks are on");
    MicHw hw(&Out->Hw, log, Out->Flags);
    NTSTATUS st = hw.Start();
    if (NT_SUCCESS(st)) st = hw.StartCodec(mics, 1);
    if (NT_SUCCESS(st)) st = hw.StartConverters(mics, Out->Gain);
    if (NT_SUCCESS(st))
    {
        log.Line("ADSP port on");
        st = StartMicPort(format, Out);
    }
    if (NT_SUCCESS(st)) st = hw.StartInput(mics, Out->Input, Out->Channels);
    if (NT_SUCCESS(st))
    {
        log.Line("ADSP stream, writes to memory");
        st = OpenCapture(format, Out);
        if (NT_SUCCESS(st))
        {
            const KPRIORITY priority = KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
            st = RunStep(&Out->Stream, [&] { return Capture(hw, Ring, Pcm, PcmTotal, Out); });
            (void)KeSetPriorityThread(KeGetCurrentThread(), priority);
            const NTSTATUS bus = hw.CheckBus();
            if (NT_SUCCESS(bus) && NT_SUCCESS(st)) hw.ReadPath();
            if (NT_SUCCESS(st)) st = bus;
        }
        const NTSTATUS close = CloseCapture(Out);
        if (NT_SUCCESS(st)) st = close;
    }
    const NTSTATUS port = StopMicPort(Out);
    if (NT_SUCCESS(st)) st = port;
    const NTSTATUS stop = hw.Stop();
    return NT_SUCCESS(st) ? stop : st;
}

// Pcm has room for EPIAP_MIC_PCM_BYTES() of the values in Out.
void MicRecord(UINT8* Pcm, EPIAP_MIC_RECORD_RESULT* Out)
{
    Out->CoppId = EPI_ADM_INVALID_COPP_ID;
    Out->PeriodFrames = kMicPeriodFrames;
    Out->PeriodBytes = kMicPeriodFrames * 2 * Out->Channels;
    Out->PcmOffset = sizeof(*Out);

    ReadSmmu(&Out->SmmuBefore);
    if (!Out->SmmuBefore.SafeToMap)
    {
        ProbeLog("recording refused: SMMU blockers 0x%X", Out->SmmuBefore.Blockers);
        SetOverall(&Out->Header, STATUS_ACCESS_DENIED);
        return;
    }
    UINT64 pa = 0;
    UINT8* memory = (UINT8*)AllocateShared(kMicAllocBytes, &Out->Alloc, &pa);
    if (!memory)
    {
        SetOverall(&Out->Header, (NTSTATUS)Out->Alloc.Code);
        return;
    }
    RtlFillMemory(memory, kMicAllocBytes, kMicFill);
    Out->BufferPa = pa + kMicGuardBytes;
    Out->BufferBytes = kMicRingBytes;
    Out->DspAddress = Out->BufferPa | kDspSidBit;

    WithMicPower(Out, [&] {
        return RecordThroughCodec(memory + kMicGuardBytes, Pcm, EPIAP_MIC_PCM_BYTES(Out->DurationMs, Out->Channels), Out); });

    ReadSmmu(&Out->SmmuAfter);
    _DataSynchronizationBarrier();
    Out->GuardDamaged = !StillFilled(memory, kMicGuardBytes) || !StillFilled(memory + kMicGuardBytes + kMicRingBytes, kMicGuardBytes);
    const BOOLEAN clean = SmmuUnchanged(Out->SmmuBefore, Out->SmmuAfter) && !Out->GuardDamaged;
    if (!clean) SetOverall(&Out->Header, STATUS_IO_DEVICE_ERROR);
    // Free the buffer only when the ADSP has confirmed that it let go of it.
    const BOOLEAN closed = Out->AsmClose.Ran && Out->AsmClose.Code == EPI_APR_OK;
    const BOOLEAN unmapped = Out->AsmUnmap.Ran && Out->AsmUnmap.Code == EPI_APR_OK;
    if (!MayHaveRun(Out->AsmMap) || (unmapped && closed && clean))
        MmFreeContiguousMemorySpecifyCache(memory, kMicAllocBytes, MmWriteCombined);
    else
    {
        Out->BufferKept = 1;
        ProbeLog("the ADSP may still use the buffer at 0x%llX: not freed", Out->BufferPa);
    }
    Out->Header.Size += Out->PcmBytes;
}

// ---------------------------------------------------------------------------------------------------------------
// Requests with input
// ---------------------------------------------------------------------------------------------------------------
NTSTATUS RunMicBus(PIRP Irp, ULONG InputLength, ULONG OutputLength, BOOLEAN Codec)
{
    if (!Irp->AssociatedIrp.SystemBuffer || InputLength != sizeof(EPIAP_MIC_BUS_INPUT)) return STATUS_INVALID_PARAMETER;
    const EPIAP_MIC_BUS_INPUT in = *(const EPIAP_MIC_BUS_INPUT*)Irp->AssociatedIrp.SystemBuffer;
    if (in.Flags & ~EPIAP_MIC_FIFO_CPU0) return STATUS_INVALID_PARAMETER;
    return RunRequest<EPIAP_MIC_BUS_RESULT>(Irp, OutputLength, [&](EPIAP_MIC_BUS_RESULT* Out) { MicBus(Codec, in.Flags, Out); });
}

NTSTATUS RunMicRecord(PIRP Irp, ULONG InputLength, ULONG OutputLength)
{
    if (!Irp->AssociatedIrp.SystemBuffer || InputLength != sizeof(EPIAP_MIC_RECORD_INPUT)) return STATUS_INVALID_PARAMETER;
    EPIAP_MIC_RECORD_INPUT in = *(const EPIAP_MIC_RECORD_INPUT*)Irp->AssociatedIrp.SystemBuffer;
    if (in.Channels < 1 || in.Channels > 2 || in.Gain > kWcdMaxGain || (in.Flags & ~EPIAP_MIC_FIFO_CPU0)) return STATUS_INVALID_PARAMETER;
    if (in.Channels == 1) in.Input[1] = 0;
    if (!WcdMicBit(in.Input[0]) || (in.Channels == 2 && (!WcdMicBit(in.Input[1]) || in.Input[0] == in.Input[1]))) return STATUS_INVALID_PARAMETER;
    if (in.DurationMs == 0) in.DurationMs = EPIAP_MIC_DEFAULT_MS;
    if (in.DurationMs < EPIAP_MIC_MIN_MS) in.DurationMs = EPIAP_MIC_MIN_MS;
    if (in.DurationMs > EPIAP_MIC_MAX_MS) in.DurationMs = EPIAP_MIC_MAX_MS;
    // The samples go straight into the buffer of the request, behind the result.
    if (OutputLength < sizeof(EPIAP_MIC_RECORD_RESULT) + EPIAP_MIC_PCM_BYTES(in.DurationMs, in.Channels)) return STATUS_BUFFER_TOO_SMALL;
    return RunRequest<EPIAP_MIC_RECORD_RESULT>(Irp, OutputLength, [&](EPIAP_MIC_RECORD_RESULT* Out) {
        Out->DurationMs = in.DurationMs;
        Out->Channels = in.Channels;
        Out->Gain = in.Gain;
        Out->Flags = in.Flags;
        Out->Input[0] = in.Input[0];
        Out->Input[1] = in.Input[1];
        MicRecord((UINT8*)(Out + 1), Out);
    });
}
