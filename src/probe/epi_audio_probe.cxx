// SPDX-License-Identifier: MIT
//
// EpiAudioProbe.sys (Akatsuki Project): bring-up probe for the speakers and microphones
// of the Nothing Phone (1). A plain WDM service driver with one control device. It checks
//   - the APR channel to the ADSP over GLINK,
//   - the PRIMARY_MI2S_RX port and its bit clock,
//   - the two TFA9873 amplifiers on a bit-banged I2C bus,
//   - whether the amplifiers lock to the bit clock,
//   - and the APPS SMMU state of the audio stream (read only).
// PlayTone() then plays a short stereo tone. It is the only request that turns an amplifier
// output stage on. The microphone tests are in epi_mic_probe.hxx. PlayTone() and MicRecord()
// are the only ones that share memory with the ADSP.
//
// Everything happens inside a request: between requests no GLINK channel is open,
// no register is mapped and all pins are back in the state they were found in. The
// one exception is a GLINK close that is never confirmed; see ReleaseGlink().

#ifndef EPIAP_HOST_TEST                 // probe_flow_test.cxx supplies its own kernel
#include <ntddk.h>
#include <wdmsec.h>
extern "C" NTSYSAPI NTSTATUS NTAPI ZwFlushBuffersFile(HANDLE FileHandle, PIO_STATUS_BLOCK IoStatusBlock);   // ntifs.h only
#endif
#include "../epi_glink.hxx"
#include "../epi_q6apr.hxx"
#include "../epi_smmu.hxx"
#include "../epi_tfa9873.hxx"
#include "../epi_tlmm_audio.hxx"
#include "../epi_tlmm_i2c.hxx"
#include "../epi_tone.hxx"
#include "../epi_lpass_tx.hxx"
#include "../epi_lpass_rx.hxx"
#include "../epi_fsa4480.hxx"
#include "../epi_i2c_tfa.hxx"
#include "../epi_usbc_audio.hxx"
#include "../epi_wcd938x.hxx"
#include "epi_audio_probe_ioctl.h"

using namespace epi::audio;

#define ProbeLog(fmt, ...) DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_WARNING_LEVEL, "EpiAudioProbe: " fmt "\n", __VA_ARGS__)

extern "C" DRIVER_INITIALIZE DriverEntry;
static DRIVER_UNLOAD DriverUnload;
_Dispatch_type_(IRP_MJ_CREATE) _Dispatch_type_(IRP_MJ_CLOSE) static DRIVER_DISPATCH DispatchOpenClose;
_Dispatch_type_(IRP_MJ_DEVICE_CONTROL) static DRIVER_DISPATCH DispatchControl;

static_assert(EPIAP_TFA_DUMP_COUNT == kTfaDumpCount, "register dump size");
static_assert(EPIAP_SERVICES_MAX == EPI_Q6CORE_MAX_SERVICES, "service table size");

namespace
{
constexpr UINT32 kConnectTimeoutMs = 5000;
constexpr UINT32 kPortRunMs = 100;
constexpr UINT32 kClockSettleMs = 20;
constexpr UINT32 kUnloadRetryMs = 1000;

// The tone: 20 ms periods in a ring of 8 KiB slots. The ADSP holds at most four of them,
// so a slot is always free again before its next use.
constexpr UINT32 kPeriodFrames = 960;
constexpr UINT32 kPeriodBytes = kPeriodFrames * 2 * sizeof(INT32);
constexpr UINT32 kSlotBytes = 0x2000;
constexpr UINT32 kSlots = 8;
constexpr UINT32 kRingBytes = kSlotBytes * kSlots;
constexpr LONG   kInFlight = 4;
constexpr LONG   kLeadPeriods = kInFlight;      // silent; the first tone period waits for the first WRITE_DONE
constexpr LONG   kTrailPeriods = 2;             // 40 ms
constexpr UINT32 kDrainMs = 40;                 // what the ADSP still holds after the last WRITE_DONE
constexpr UINT32 kPeriodTimeoutMs = 2000;
constexpr UINT8  kSessionId = 1;
constexpr UINT8  kStreamId = 1;
constexpr UINT32 kTracedDataPackets = 6;
static_assert(kPeriodBytes <= kSlotBytes && kRingBytes == 0x10000 && kInFlight < (LONG)kSlots, "ring");

using ProbePins = TlmmAudioPins<TlmmProbeMmio>;
using ProbeI2c = TlmmI2cBus<TlmmProbeMmio, KernelDelay>;
using ProbeTfaBus = TlmmTfaBus<TlmmProbeMmio, KernelDelay>;

// GLINK may call back into this until ReleaseGlink() has succeeded. The driver
// image is non-paged and zero-initialized, as EpiGlinkClient requires.
struct APR_SESSION
{
    EpiGlinkClient    Client;
    EpiQ6Apr          Apr;
    BOOLEAN           AprReady;
    GLINK_INTERFACE   If;               // this driver's own reference, for the link state
    void*             Target;
    GLINK_LINK_HANDLE Link;
    volatile LONG     LinkSeen;
    volatile LONG     LinkUp;
    volatile LONG     Connected;
    volatile LONG     Disconnects;
    volatile LONG     LastDspStatus;
    volatile LONG     TraceNext;
    volatile LONG     DataPackets;
    LONGLONG          StartTime;
    EPIAP_TRACE       Trace[EPIAP_TRACE_MAX];
};

PDRIVER_OBJECT g_Driver;
PDEVICE_OBJECT g_Device;
KMUTEX         g_Lock;                  // one request at a time; guards everything below
BOOLEAN        g_Pinned;
APR_SESSION    g_Session;
volatile LONG  g_MicPowered;            // LPASS votes and clocks are on. Cleared for good when the ADSP goes away

// Written by OnWriteDone(), at IRQL <= DISPATCH_LEVEL.
struct TONE_STREAM
{
    KEVENT        Wake;                 // progress, an error or a lost connection
    UINT64        DspAddress;
    volatile LONG Done;                 // periods confirmed, in order
    volatile LONG Errors;
    volatile LONG LastStatus;
};
TONE_STREAM    g_Stream;

LONGLONG Now()                          // microseconds
{
    LARGE_INTEGER frequency;
    const LARGE_INTEGER counter = KeQueryPerformanceCounter(&frequency);
    return (counter.QuadPart / frequency.QuadPart) * 1000000 +
           (counter.QuadPart % frequency.QuadPart) * 1000000 / frequency.QuadPart;
}

UINT32 Since(LONGLONG Begin) { return (UINT32)(Now() - Begin); }

template <class Call> LONG RunStep(EPIAP_STEP* Step, Call&& Function)
{
    const LONGLONG begin = Now();
    Step->Ran = 1;
    Step->Code = (INT32)Function();
    Step->ElapsedUs = Since(begin);
    return Step->Code;
}

template <class Call> BOOLEAN RunAprStep(EPIAP_STEP* Step, Call&& Function)
{
    InterlockedExchange(&g_Session.LastDspStatus, 0);
    const LONG code = RunStep(Step, Function);
    Step->DspStatus = (UINT32)InterlockedCompareExchange(&g_Session.LastDspStatus, 0, 0);
    return code == EPI_APR_OK;
}

void SleepMs(UINT32 Ms) { KernelDelay().SleepMs(Ms); }

void SetOverall(EPIAP_HEADER* Header, NTSTATUS Status)
{
    if (NT_SUCCESS((NTSTATUS)Header->Overall)) Header->Overall = Status;
}

// ---------------------------------------------------------------------------------------------------------------
// APR session
// ---------------------------------------------------------------------------------------------------------------

// IRQL <= DISPATCH_LEVEL.
void TracePacket(const void* Data, size_t Size, UINT8 Rx)
{
    if (Size < sizeof(EPI_APR_HDR)) return;
    const auto* h = (const EPI_APR_HDR*)Data;
    UINT32 resultOpcode = 0;
    UINT32 resultStatus = 0;
    EPI_APR_MSG msg;
    if (Rx && EpiAprParse(Data, Size, &msg) && h->Opcode == EPI_APR_BASIC_RSP_RESULT &&
        msg.PayloadSize >= sizeof(EPI_APR_BASIC_RESULT))
    {
        const auto* basic = (const EPI_APR_BASIC_RESULT*)msg.Payload;
        resultOpcode = basic->Opcode;
        resultStatus = basic->Status;
        InterlockedExchange(&g_Session.LastDspStatus, (LONG)resultStatus);
    }
    else if (Rx && (h->Opcode == EPI_ADM_CMDRSP_DEVICE_OPEN_V5 || h->Opcode == EPI_ADM_CMDRSP_DEVICE_OPEN_V8) &&
             EpiAprParse(Data, Size, &msg) && msg.PayloadSize >= sizeof(UINT32))
    {
        resultOpcode = h->Opcode == EPI_ADM_CMDRSP_DEVICE_OPEN_V5 ? EPI_ADM_CMD_DEVICE_OPEN_V5 : EPI_ADM_CMD_DEVICE_OPEN_V8;
        resultStatus = *(const UINT32*)msg.Payload;
        InterlockedExchange(&g_Session.LastDspStatus, (LONG)resultStatus);
    }
    // Keep room for the commands after a long stream.
    if ((h->Opcode == EPI_ASM_DATA_CMD_WRITE_V2 || h->Opcode == EPI_ASM_DATA_EVENT_WRITE_DONE_V2 ||
         h->Opcode == EPI_ASM_DATA_CMD_READ_V2 || h->Opcode == EPI_ASM_DATA_EVENT_READ_DONE_V2) &&
        InterlockedIncrement(&g_Session.DataPackets) > (LONG)kTracedDataPackets) return;
    const LONG index = InterlockedIncrement(&g_Session.TraceNext) - 1;
    if (index < 0 || index >= EPIAP_TRACE_MAX) return;
    EPIAP_TRACE* t = &g_Session.Trace[index];
    t->TimeUs = Since(g_Session.StartTime);
    t->Opcode = h->Opcode;
    t->Token = h->Token;
    t->ResultOpcode = resultOpcode;
    t->ResultStatus = resultStatus;
    t->Size = h->PktSize;
    t->Rx = Rx;
    t->Service = Rx ? h->SrcSvc : h->DstSvc;
}

void OnLinkState(GLINK_LINK_INFO* Info, void*)  // with a GLINK spin lock held
{
    if (Info->LinkState != GLINK_LINK_UP) InterlockedExchange(&g_MicPowered, 0);
    InterlockedExchange(&g_Session.LinkUp, Info->LinkState == GLINK_LINK_UP);
    InterlockedExchange(&g_Session.LinkSeen, 1);
}

void OnReceive(void*, const void* Data, size_t Size)
{
    TracePacket(Data, Size, 1);
    g_Session.Apr.OnReceive(Data, Size);
}

void OnState(void*, BOOLEAN Connected)
{
    if (!Connected) InterlockedExchange(&g_MicPowered, 0);
    if (!Connected) InterlockedIncrement(&g_Session.Disconnects);
    InterlockedExchange(&g_Session.Connected, Connected);
    g_Session.Apr.SetOnline(Connected);
    if (!Connected) KeSetEvent(&g_Stream.Wake, IO_NO_INCREMENT, FALSE);
}

BOOLEAN SendPacket(void*, const void* Data, UINT32 Size)
{
    TracePacket(Data, Size, 0);
    return NT_SUCCESS(g_Session.Client.Send(Data, Size));
}

// STATUS_SUCCESS: GLINK holds no pointer into this driver any more. STATUS_DEVICE_BUSY:
// it still does, so the image must stay loaded; call again later.
NTSTATUS ReleaseGlink()
{
    if (g_Session.Link)
    {
        // Takes the lock under which GLINK runs the notifier: no OnLinkState after it returns.
        const GLINK_STATUS rc = g_Session.If.DeregisterLinkStateCb(g_Session.Link);
        if (rc != GLINK_STATUS_SUCCESS) ProbeLog("deregister link callback returned %d", rc);
        g_Session.Link = nullptr;
    }
    if (g_Session.Target)
    {
        if (g_Session.If.InterfaceDereference) g_Session.If.InterfaceDereference(g_Session.If.Context);
        EpiGlinkReleaseTarget(g_Session.Target);
        g_Session.Target = nullptr;
    }
    const NTSTATUS st = g_Session.Client.Stop();
    if (!NT_SUCCESS(st)) return st;
    if (g_Session.AprReady) g_Session.Apr.Uninit();
    g_Session.AprReady = FALSE;
    return STATUS_SUCCESS;
}

// While GLINK holds pointers into the image, "sc stop" has to fail rather than block
// the service manager. The I/O manager refuses to unload a driver without an unload
// routine. A stop that was accepted before that waits for the last handle and then
// calls the routine, so in that case it has to stay in place: it waits by itself.
void UpdatePin(BOOLEAN Pin)
{
    if (Pin == g_Pinned) return;
    g_Pinned = Pin;
    if (!Pin)
    {
        g_Driver->DriverUnload = DriverUnload;
        ProbeLog("%s", "GLINK confirmed the close, the driver can be stopped again");
        return;
    }
    g_Driver->DriverUnload = nullptr;
    UNICODE_STRING name = RTL_CONSTANT_STRING(EPIAP_DEVICE_NAME);
    PFILE_OBJECT file = nullptr;
    PDEVICE_OBJECT device = nullptr;
    // An open fails when an unload is already pending.
    if (NT_SUCCESS(IoGetDeviceObjectPointer(&name, FILE_READ_DATA, &file, &device))) ObDereferenceObject(file);
    else g_Driver->DriverUnload = DriverUnload;
    ProbeLog("%s", "GLINK did not confirm the close: refusing to unload. Run any adsp/afe/pll test to retry.");
}

NTSTATUS OpenSession(EPIAP_GLINK* Out)
{
    // A close left over from an earlier request.
    NTSTATUS st = ReleaseGlink();
    UpdatePin(!NT_SUCCESS(st));
    if (!NT_SUCCESS(st)) return st;

    APR_SESSION* s = &g_Session;
    s->LinkSeen = s->LinkUp = s->Connected = s->Disconnects = s->LastDspStatus = s->TraceNext = s->DataPackets = 0;
    RtlZeroMemory(s->Trace, sizeof(s->Trace));
    s->StartTime = Now();

    st = RunStep(&Out->Acquire, [&] { return EpiGlinkAcquireInterface(&s->If, &s->Target); });
    if (!NT_SUCCESS(st)) return st;
    Out->InterfaceSize = s->If.Size;
    Out->InterfaceVersion = s->If.Version;

    // The client keeps its link state to itself, so register a second callback. It is
    // diagnostic only: the test goes on without it.
    GLINK_LINK_ID link = {};
    link.Version = EPI_GLINK_LINK_ID_VERSION;
    link.Xport = EPI_GLINK_XPORT_SMEM;
    link.RemoteSs = EPI_GLINK_EDGE_LPASS;
    link.LinkNotifier = OnLinkState;
    if (RunStep(&Out->LinkRegister, [&] { return s->If.RegisterLinkStateCb(&link, nullptr); }) == GLINK_STATUS_SUCCESS)
        s->Link = link.Handle;

    if (!s->Apr.Init(SendPacket, nullptr)) return STATUS_INSUFFICIENT_RESOURCES;
    s->AprReady = TRUE;

    EPI_GLINK_CLIENT_CONFIG cfg = {};
    cfg.Edge = EPI_GLINK_EDGE_LPASS;
    cfg.Channel = EPI_GLINK_CHANNEL_APR;
    cfg.IntentCount = 16;
    cfg.IntentSize = 4096;
    cfg.OnReceive = OnReceive;
    cfg.OnState = OnState;
    st = RunStep(&Out->Start, [&] { return s->Client.Start(&cfg); });
    if (!NT_SUCCESS(st)) return st;
    st = RunStep(&Out->Connect, [&] { return s->Client.WaitConnected(kConnectTimeoutMs); });
    Out->ChannelConnected = NT_SUCCESS(st);
    return st;
}

// Call after every OpenSession(), also a failed one.
void CloseSession(EPIAP_HEADER* Header, EPIAP_GLINK* Out)
{
    APR_SESSION* s = &g_Session;
    Out->Disconnects = (UINT32)s->Disconnects;  // the close below adds one of its own
    Out->LinkSeen = (UINT32)s->LinkSeen;
    Out->LinkUp = (UINT32)s->LinkUp;
    if (s->AprReady)
    {
        Out->RxPackets = s->Apr.Stats.RxPackets;
        Out->RxMalformed = s->Apr.Stats.RxMalformed;
        Out->RxUnmatched = s->Apr.Stats.RxUnmatched;
        Out->Timeouts = s->Apr.Stats.Timeouts;
    }
    const NTSTATUS st = RunStep(&Out->Stop, [] { return ReleaseGlink(); });
    UpdatePin(!NT_SUCCESS(st));
    SetOverall(Header, st);
    Out->TraceTotal = (UINT32)s->TraceNext;
    RtlCopyMemory(Out->Trace, s->Trace, sizeof(Out->Trace));
}

// ---------------------------------------------------------------------------------------------------------------
// Pins and the AFE port
// ---------------------------------------------------------------------------------------------------------------
void ReadPins(TlmmProbeMmio& Mmio, EPIAP_PINREG (&Out)[EPIAP_PIN_COUNT])
{
    static const UINT32 pins[EPIAP_PIN_COUNT] = EPIAP_PINS;
    for (UINT32 i = 0; i < EPIAP_PIN_COUNT; i++)
    {
        Out[i].Ctl = Mmio.Read32(TlmmCtlOffset(pins[i]));
        Out[i].Io = Mmio.Read32(TlmmIoOffset(pins[i]));
    }
}

NTSTATUS MapPins(TlmmProbeMmio& Mmio, ProbePins& Pins, EPIAP_PINSET* Out)
{
    return RunStep(&Out->Map, [&]() -> NTSTATUS {
        const NTSTATUS st = Mmio.Map();
        if (!NT_SUCCESS(st)) return st;
        ReadPins(Mmio, Out->Before);
        return Pins.Save() ? STATUS_SUCCESS : STATUS_DEVICE_NOT_READY;
    });
}

// Safe after a failed MapPins() too.
void UnmapPins(TlmmProbeMmio& Mmio, ProbePins& Pins, EPIAP_PINSET* Out)
{
    Pins.Restore();
    ReadPins(Mmio, Out->After);
    Mmio.Unmap();
}

void SamplePads(TlmmProbeMmio& Mmio, EPIAP_PAD (&Out)[4])
{
    for (UINT32 i = 0; i < 4; i++)
    {
        const UINT32 offset = TlmmIoOffset(kPinMi2sSck + i);
        UINT32 last = Mmio.Read32(offset) & 1;
        for (UINT32 n = 0; n < EPIAP_PAD_SAMPLES; n++)
        {
            const UINT32 level = Mmio.Read32(offset) & 1;
            Out[i].High += level;
            Out[i].Edges += level ^ last;
            last = level;
        }
    }
}

// Pins first, then the port. Call StopPort() afterwards, whatever this returns.
NTSTATUS StartPort(ProbePins& Pins, EPIAP_AFE* Out)
{
    Out->Mi2sPinsEnabled = Pins.EnableMi2s();
    if (!Out->Mi2sPinsEnabled) return STATUS_DEVICE_NOT_READY;
    if (!RunAprStep(&Out->Config, [] { return EpiAfeConfigSpacewarSpeaker(&g_Session.Apr); })) return STATUS_IO_DEVICE_ERROR;
    if (!RunAprStep(&Out->PortStart, [] { return EpiAfePortStart(&g_Session.Apr, EPI_SPACEWAR_SPK_PORT); }))
        return STATUS_IO_DEVICE_ERROR;
    return STATUS_SUCCESS;
}

// Also undoes commands that failed: one that timed out may still have been executed.
NTSTATUS StopPort(EPIAP_AFE* Out)
{
    BOOLEAN ok = TRUE;
    if (Out->PortStart.Ran)
        ok = RunAprStep(&Out->PortStop, [] { return EpiAfePortStop(&g_Session.Apr, EPI_SPACEWAR_SPK_PORT); });
    if (Out->Config.Ran)
        ok = RunAprStep(&Out->ClockOff, [] { return EpiAfeSetClock(&g_Session.Apr, EPI_AFE_CLK_PRI_MI2S_IBIT, 0); }) && ok;
    return ok ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

// ---------------------------------------------------------------------------------------------------------------
// Amplifiers
// ---------------------------------------------------------------------------------------------------------------
void ResetAmps(ProbePins& Pins)
{
    (void)Pins.SetReset(true);
    SleepMs(kTfaResetHoldMs);
    (void)Pins.SetReset(false);
    SleepMs(kTfaResetSettleMs);
}

// Take the bus, reset both amplifiers and see who answers.
NTSTATUS StartBus(ProbeI2c& I2c, ProbePins& Pins, EPIAP_I2C* Out)
{
    if (RunStep(&Out->Begin, [&] { return I2c.Begin(); }) != (LONG)I2cStatus::Ok) return STATUS_DEVICE_NOT_READY;
    ResetAmps(Pins);
    Out->ResetPulsed = 1;
    for (UINT32 i = 0; i < 16; i++)
        if (I2cOk(I2c.ProbeAddress((uint8_t)(0x30 + i)))) Out->AckMask |= 1u << i;
    return STATUS_SUCCESS;
}

void StopBus(ProbeI2c& I2c, EPIAP_I2C* Out)
{
    Out->LastStatus = (INT32)I2c.LastStatus();
    Out->SdaHigh = I2c.SdaHigh();
    Out->SclHigh = I2c.SclHigh();
    Out->Transfers = I2c.Stats().Transfers;
    Out->Failures = I2c.Stats().Failures;
    Out->Recoveries = I2c.Stats().Recoveries;
    Out->MaxStretchPolls = I2c.Stats().MaxStretchPolls;
    I2c.End();
}

void Snapshot(TfaAmp& Amp, EPIAP_TFA_SNAPSHOT* Out)
{
    static const UINT8 regs[EPIAP_TFA_REG_COUNT] = EPIAP_TFA_REGS;
    Out->Ran = 1;
    for (UINT32 i = 0; i < EPIAP_TFA_REG_COUNT; i++)
        if (TfaOk(Amp.ReadReg(regs[i], &Out->Regs[i]))) Out->ValidMask |= 1u << i;

    TfaDiagnostics d;
    Out->DiagStatus = (INT32)Amp.ReadDiagnostics(&d);
    Out->ClocksStable = d.ClocksStable;
    Out->PllLocked = d.PllLocked;
    Out->AmpEngaged = d.AmpEngaged;
    Out->RefsEnabled = d.RefsEnabled;
    Out->ManagerState = d.ManagerState;
    Out->Faults = d.Faults;
    Out->TemperatureC = d.TemperatureC;
    Out->VddpMillivolts = d.VddpMillivolts;
    Out->BatteryRaw = d.BatteryRaw;
    static_assert(sizeof(Out->DumpRegs) == sizeof(d.Registers) && sizeof(Out->DumpValues) == sizeof(d.Values), "dump");
    RtlCopyMemory(Out->DumpRegs, d.Registers, sizeof(d.Registers));
    RtlCopyMemory(Out->DumpValues, d.Values, sizeof(d.Values));
}

TfaStatus ProbeAmp(TfaAmp& Amp, UINT32* Address, UINT32* Revision, EPIAP_STEP* Step)
{
    uint16_t revision = 0;
    *Address = Amp.Address();
    const TfaStatus st = (TfaStatus)RunStep(Step, [&] { return Amp.Probe(&revision); });
    *Revision = revision;
    return st;
}

// Bit clock and word select are running. Both chips go through configure, clocks on and
// power down with AMPE = 0; EnableOutput() is never called.
NTSTATUS LockAmps(ProbeI2c& I2c, ProbePins& Pins, EPIAP_PLL_RESULT* Out)
{
    KernelDelay delay;
    ProbeTfaBus bus(I2c, Pins, delay);
    TfaPair pair;
    pair.Attach(&bus);
    TfaAmp* amps[2] = { &pair.Top(), &pair.Bottom() };
    NTSTATUS result = STATUS_SUCCESS;

    for (UINT32 i = 0; i < 2; i++)
    {
        EPIAP_PLL_AMP* a = &Out->Amp[i];
        const TfaStatus probe = ProbeAmp(*amps[i], &a->Address, &a->Revision, &a->Probe);
        if (TfaOk(probe)) (void)RunStep(&a->Configure, [&] { return amps[i]->ColdConfigure(TfaProfile::Receiver); });
        if (probe != TfaStatus::BusError) Snapshot(*amps[i], &a->Before);
        if (!amps[i]->Configured()) result = STATUS_IO_DEVICE_ERROR;
    }
    for (UINT32 i = 0; i < 2; i++)
    {
        EPIAP_PLL_AMP* a = &Out->Amp[i];
        if (!amps[i]->Configured()) continue;
        const TfaStatus up = (TfaStatus)RunStep(&a->PowerUpClocks, [&] { return amps[i]->PowerUpClocks(); });
        if (!TfaOk(up)) result = STATUS_IO_DEVICE_ERROR;
        if (up == TfaStatus::ClockTimeout)
        {
            // The module has powered the chip down again, which hides why it did not lock.
            a->DuringForced = 1;
            (void)amps[i]->TfaWriteBf(tfabf::PowerDown, 0);
            SleepMs(kClockSettleMs);
        }
        Snapshot(*amps[i], &a->During);
    }
    for (UINT32 i = 0; i < 2; i++)
    {
        EPIAP_PLL_AMP* a = &Out->Amp[i];
        if (!a->Configure.Ran) continue;
        // A chip whose configuration broke off may be in any state: only the reset is certain.
        if (!amps[i]->Configured()) { Out->SafetyReset = 1; continue; }
        const TfaStatus down = (TfaStatus)RunStep(&a->PowerDown, [&] { return amps[i]->PowerDown(); });
        if (!TfaOk(down)) { Out->SafetyReset = 1; result = STATUS_IO_DEVICE_ERROR; }
        Snapshot(*amps[i], &a->After);
    }
    if (Out->SafetyReset) ResetAmps(Pins);      // while the bit clock still runs
    return result;
}

// ---------------------------------------------------------------------------------------------------------------
// Requests. PASSIVE_LEVEL, g_Lock held, Out zeroed.
// ---------------------------------------------------------------------------------------------------------------
void ProbeAdsp(EPIAP_ADSP_RESULT* Out)
{
    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st))
    {
        EPI_Q6CORE_VERSION v = {};
        if (RunAprStep(&Out->Query, [&] { return EpiCoreQueryVersion(&g_Session.Apr, &v); }))
        {
            Out->Major = v.Major;
            Out->Minor = v.Minor;
            Out->Branch = v.Branch;
            Out->SubBranch = v.SubBranch;
            Out->BuildId = v.BuildId;
            Out->NumServices = v.NumServices;
            for (UINT32 i = 0; i < v.NumServices && i < EPIAP_SERVICES_MAX; i++)
            {
                Out->Services[i].Id = v.Services[i].ServiceId;
                Out->Services[i].Major = v.Services[i].ApiVersion;
                Out->Services[i].Minor = v.Services[i].ApiBranchVersion;
            }
        }
        else st = STATUS_IO_DEVICE_ERROR;
    }
    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);
}

void TestAfe(EPIAP_AFE_RESULT* Out)
{
    TlmmProbeMmio mmio;
    ProbePins pins(mmio);
    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st))
    {
        st = MapPins(mmio, pins, &Out->Pins);
        if (NT_SUCCESS(st)) st = StartPort(pins, &Out->Afe);
        if (NT_SUCCESS(st))
        {
            const LONGLONG begin = Now();
            SleepMs(kPortRunMs);
            SamplePads(mmio, Out->Afe.Pads);
            Out->Afe.RunUs = Since(begin);
        }
        ReadPins(mmio, Out->Pins.Active);
        const NTSTATUS stop = StopPort(&Out->Afe);
        if (NT_SUCCESS(st)) st = stop;
        UnmapPins(mmio, pins, &Out->Pins);
    }
    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);
}

void ProbeTfa(EPIAP_TFA_RESULT* Out)
{
    KernelDelay delay;
    TlmmProbeMmio mmio;
    ProbePins pins(mmio);
    ProbeI2c i2c(mmio, delay);
    ProbeTfaBus bus(i2c, pins, delay);
    TfaPair pair;
    pair.Attach(&bus);
    TfaAmp* amps[2] = { &pair.Top(), &pair.Bottom() };

    NTSTATUS st = MapPins(mmio, pins, &Out->Pins);
    if (NT_SUCCESS(st))
    {
        st = StartBus(i2c, pins, &Out->I2c);
        ReadPins(mmio, Out->Pins.Active);
        for (UINT32 i = 0; i < 2 && NT_SUCCESS((NTSTATUS)st); i++)
        {
            EPIAP_TFA_AMP* a = &Out->Amp[i];
            const TfaStatus probe = ProbeAmp(*amps[i], &a->Address, &a->Revision, &a->Probe);
            if (probe != TfaStatus::BusError) Snapshot(*amps[i], &a->Por);
            if (!TfaOk(probe)) SetOverall(&Out->Header, STATUS_NO_SUCH_DEVICE);
        }
        StopBus(i2c, &Out->I2c);
    }
    UnmapPins(mmio, pins, &Out->Pins);
    SetOverall(&Out->Header, st);
}

void TestPllLock(EPIAP_PLL_RESULT* Out)
{
    KernelDelay delay;
    TlmmProbeMmio mmio;
    ProbePins pins(mmio);
    ProbeI2c i2c(mmio, delay);
    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st))
    {
        st = MapPins(mmio, pins, &Out->Pins);
        if (NT_SUCCESS(st)) st = StartPort(pins, &Out->Afe);
        if (NT_SUCCESS(st))
        {
            const LONGLONG begin = Now();
            SleepMs(kClockSettleMs);
            SamplePads(mmio, Out->Afe.Pads);
            st = StartBus(i2c, pins, &Out->I2c);
            ReadPins(mmio, Out->Pins.Active);
            if (NT_SUCCESS(st)) st = LockAmps(i2c, pins, Out);
            StopBus(i2c, &Out->I2c);
            Out->Afe.RunUs = Since(begin);
        }
        const NTSTATUS stop = StopPort(&Out->Afe);
        if (NT_SUCCESS(st)) st = stop;
        UnmapPins(mmio, pins, &Out->Pins);
    }
    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);
}

// ---------------------------------------------------------------------------------------------------------------
// APPS SMMU, read only. ADSP_SHMEM_SPEC.md, section 4.
// ---------------------------------------------------------------------------------------------------------------
static_assert(EPIAP_SMMU_MAP == kSmmuBlockMap && EPIAP_SMMU_BYPASS == kSmmuBlockBypass && EPIAP_SMMU_LAYOUT == kSmmuBlockLayout &&
              EPIAP_SMMU_MATCH == kSmmuBlockMatch && EPIAP_SMMU_SMR == kSmmuBlockSmr && EPIAP_SMMU_TYPE == kSmmuBlockType &&
              EPIAP_SMMU_BANK == kSmmuBlockBank && EPIAP_SMMU_STAGE1_ON == kSmmuBlockStage1On &&
              EPIAP_SMMU_CB_FAULT == kSmmuBlockBankFault && EPIAP_SMMU_GLOBAL_FAULT == kSmmuBlockGlobalFault, "blocker bits");
void ReadSmmu(EPIAP_SMMU* Out) { SmmuRead(Out); }

void CheckSmmu(EPIAP_SMMU_RESULT* Out)
{
    ReadSmmu(&Out->Smmu);
    if (!Out->Smmu.SafeToMap) SetOverall(&Out->Header, STATUS_ACCESS_DENIED);
}

// ---------------------------------------------------------------------------------------------------------------
// The tone
// ---------------------------------------------------------------------------------------------------------------

// IRQL <= DISPATCH_LEVEL. The ADSP returns the periods in the order they were written.
void OnWriteDone(void*, UINT8, UINT32 Token, UINT64 DspAddress, UINT32 Status)
{
    const LONG done = InterlockedCompareExchange(&g_Stream.Done, 0, 0);
    if (Status == 0 && Token == (UINT32)done && DspAddress == g_Stream.DspAddress + (Token % kSlots) * kSlotBytes)
        InterlockedIncrement(&g_Stream.Done);
    else
    {
        InterlockedExchange(&g_Stream.LastStatus, (LONG)Status);
        InterlockedIncrement(&g_Stream.Errors);
    }
    KeSetEvent(&g_Stream.Wake, IO_NO_INCREMENT, FALSE);
}

// Contiguous, write-combined and below 4 GiB: bits 32..35 of an ADSP address select the stream.
void* AllocateShared(UINT32 Bytes, EPIAP_STEP* Step, UINT64* Pa)
{
    void* memory = nullptr;
    (void)RunStep(Step, [&]() -> NTSTATUS {
        PHYSICAL_ADDRESS low, high, boundary;
        low.QuadPart = 0;
        high.QuadPart = 0xFFFFFFFF;
        boundary.QuadPart = 0;
        memory = MmAllocateContiguousMemorySpecifyCache(Bytes, low, high, boundary, MmWriteCombined);
        if (!memory) return STATUS_INSUFFICIENT_RESOURCES;
        const UINT64 pa = (UINT64)MmGetPhysicalAddress(memory).QuadPart;
        *Pa = pa;
        if (pa == 0 || (pa & 0xFFF) != 0 || pa + Bytes > 0x100000000ull)
        {
            MmFreeContiguousMemorySpecifyCache(memory, Bytes, MmWriteCombined);
            memory = nullptr;
            return STATUS_INVALID_ADDRESS;
        }
        return STATUS_SUCCESS;
    });
    return memory;
}

void* AllocateRing(EPIAP_TONE_RESULT* Out)
{
    void* ring = AllocateShared(kRingBytes, &Out->Alloc, &Out->BufferPa);
    if (!ring) return nullptr;
    RtlZeroMemory(ring, kRingBytes);
    Out->BufferBytes = kRingBytes;
    Out->DspAddress = Out->BufferPa | kDspSidBit;
    return ring;
}

// Both amplifiers get the same profile, unlike TfaPair, which leaves the bottom one off
// in receiver mode. Call StopToneAmps() afterwards, whatever this returns.
NTSTATUS StartToneAmps(TfaAmp* (&Amps)[2], EPIAP_TONE_RESULT* Out)
{
    const TfaProfile profile = Out->Profile == EPIAP_TONE_SPEAKER ? TfaProfile::Speaker : TfaProfile::Receiver;
    for (UINT32 i = 0; i < 2; i++)
    {
        EPIAP_TONE_AMP* a = &Out->Amp[i];
        if (!TfaOk(ProbeAmp(*Amps[i], &a->Address, &a->Revision, &a->Probe))) return STATUS_NO_SUCH_DEVICE;
    }
    for (UINT32 i = 0; i < 2; i++)
        if (RunStep(&Out->Amp[i].Configure, [&] { return Amps[i]->ColdConfigure(profile); })) return STATUS_IO_DEVICE_ERROR;
    for (UINT32 i = 0; i < 2; i++)
        if (RunStep(&Out->Amp[i].PowerUpClocks, [&] { return Amps[i]->PowerUpClocks(); })) return STATUS_IO_DEVICE_ERROR;
    // The port sends zeros until the stream runs.
    for (UINT32 i = 0; i < 2; i++)
        if (RunStep(&Out->Amp[i].EnableOutput, [&] { return Amps[i]->EnableOutput(); })) return STATUS_IO_DEVICE_ERROR;
    return STATUS_SUCCESS;
}

NTSTATUS StopToneAmps(TfaAmp* (&Amps)[2], ProbePins& Pins, EPIAP_TONE_RESULT* Out)
{
    // Silence both before the slower diagnostics.
    for (UINT32 i = 0; i < 2; i++)
    {
        EPIAP_TONE_AMP* a = &Out->Amp[i];
        if (!a->Configure.Ran) continue;
        if (!Amps[i]->Configured() || RunStep(&a->PowerDown, [&] { return Amps[i]->PowerDown(); })) Out->SafetyReset = 1;
    }
    for (UINT32 i = 0; i < 2; i++)
        if (Out->Amp[i].PowerDown.Ran) Snapshot(*Amps[i], &Out->Amp[i].After);
    if (!Out->SafetyReset) return STATUS_SUCCESS;
    ResetAmps(Pins);                            // while the bit clock still runs
    return STATUS_IO_DEVICE_ERROR;
}

// The ADSP may have executed the command: anything but a definite refusal.
BOOLEAN MayHaveRun(const EPIAP_STEP& Step)
{
    return Step.Ran && (Step.Code == EPI_APR_OK || Step.Code == EPI_APR_TIMEOUT || Step.Code == EPI_APR_DISCONNECTED ||
                        Step.Code == EPI_APR_BAD_RESPONSE);
}

// Call CloseStream() afterwards, whatever this returns.
NTSTATUS OpenStream(EPIAP_TONE_RESULT* Out)
{
    static const EPI_PCM_FORMAT format = EPI_SPACEWAR_SPK_FORMAT;     // the same S32_LE from the buffer to the port
    EpiQ6Apr* apr = &g_Session.Apr;
    if (!RunAprStep(&Out->AsmOpen, [&] { return EpiAsmOpenWrite(apr, kSessionId, kStreamId, format.BitsPerSample, TRUE); }))
        return STATUS_IO_DEVICE_ERROR;

    // Another driver may have activated the bank since the first check.
    ReadSmmu(&Out->SmmuAtMap);
    if (!SmmuUnchanged(Out->SmmuBefore, Out->SmmuAtMap)) return STATUS_ACCESS_DENIED;
    const EPI_ASM_MAP_REGION region = { (UINT32)Out->DspAddress, (UINT32)(Out->DspAddress >> 32), kRingBytes };
    if (region.AddrMsw != 1) return STATUS_INVALID_ADDRESS;
    const BOOLEAN mapped = RunAprStep(&Out->AsmMap, [&] { return EpiAsmMapRegions(apr, &region, 1, &Out->MapHandle); });
    ReadSmmu(&Out->SmmuMapped);
    if (!mapped || !SmmuUnchanged(Out->SmmuAtMap, Out->SmmuMapped)) return STATUS_IO_DEVICE_ERROR;

    if (!RunAprStep(&Out->AsmFormat, [&] { return EpiAsmSetPcmFormat(apr, kSessionId, kStreamId, &format, TRUE); }))
        return STATUS_IO_DEVICE_ERROR;
    UINT16 copp = EPI_ADM_INVALID_COPP_ID;
    BOOLEAN routed = RunAprStep(&Out->AdmOpenV5, [&] {
        return EpiAdmOpen(apr, EPI_SPACEWAR_SPK_PORT, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp); });
    // Only after a definite refusal: after a timeout the first device may be open.
    if (!routed && Out->AdmOpenV5.Code == EPI_APR_DSP_ERROR)
        routed = RunAprStep(&Out->AdmOpenV8, [&] {
            return EpiAdmOpenV8(apr, EPI_SPACEWAR_SPK_PORT, &format, EPI_ADM_TOPOLOGY_NULL_COPP, &copp); });
    Out->CoppId = copp;
    if (!routed) return STATUS_IO_DEVICE_ERROR;
    if (!RunAprStep(&Out->AdmMatrix, [&] { return EpiAdmMatrixMap(apr, kSessionId, &copp, 1); })) return STATUS_IO_DEVICE_ERROR;
    if (!RunAprStep(&Out->AsmRun, [&] { return EpiAsmRun(apr, kSessionId, kStreamId); })) return STATUS_IO_DEVICE_ERROR;
    return STATUS_SUCCESS;
}

NTSTATUS CloseStream(EPIAP_TONE_RESULT* Out)
{
    EpiQ6Apr* apr = &g_Session.Apr;
    BOOLEAN ok = TRUE;
    if (MayHaveRun(Out->AsmOpen))
        ok = RunAprStep(&Out->AsmClose, [&] { return EpiAsmClose(apr, kSessionId, kStreamId); });
    if (Out->MapHandle)
        ok = RunAprStep(&Out->AsmUnmap, [&] { return EpiAsmUnmapRegions(apr, Out->MapHandle); }) && ok;
    if (Out->CoppId != EPI_ADM_INVALID_COPP_ID)
        ok = RunAprStep(&Out->AdmClose, [&] { return EpiAdmClose(apr, EPI_SPACEWAR_SPK_PORT, (UINT16)Out->CoppId); }) && ok;
    return ok ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

// Streams silence, the tone and silence again. Every wait ends after kPeriodTimeoutMs.
NTSTATUS StreamTone(TlmmProbeMmio& Mmio, TfaAmp* (&Amps)[2], UINT8* Ring, EPIAP_TONE_RESULT* Out)
{
    const StereoTone tone(Out->DurationMs, Out->AmplitudeDb);
    const LONG tonePeriods = (LONG)((tone.Frames() + kPeriodFrames - 1) / kPeriodFrames);
    const LONG total = kLeadPeriods + tonePeriods + kTrailPeriods;
    const LONG middle = kLeadPeriods + tonePeriods / 2;
    Out->PeriodFrames = kPeriodFrames;
    Out->PeriodsTotal = (UINT32)total;

    const LONGLONG begin = Now();
    LONGLONG lastProgress = begin;
    LONG next = 0;
    LONG seen = 0;
    BOOLEAN sampled = FALSE;
    NTSTATUS st = STATUS_SUCCESS;
    for (;;)
    {
        const LONG done = InterlockedCompareExchange(&g_Stream.Done, 0, 0);
        if (done != seen)
        {
            const UINT32 gap = Since(lastProgress);
            if (gap > Out->LongestGapUs) Out->LongestGapUs = gap;
            lastProgress += gap;
            seen = done;
        }
        if (InterlockedCompareExchange(&g_Session.Disconnects, 0, 0)) { st = STATUS_DEVICE_NOT_CONNECTED; break; }
        if (InterlockedCompareExchange(&g_Stream.Errors, 0, 0)) { st = STATUS_IO_DEVICE_ERROR; break; }

        // The first WRITE_DONE proves the first memory access of the ADSP. No tone before
        // the SMMU agrees that it went well.
        if (done >= 1 && !Out->SmmuFirstRead.Ran)
        {
            ReadSmmu(&Out->SmmuFirstRead);
            if (!SmmuUnchanged(Out->SmmuAtMap, Out->SmmuFirstRead)) { st = STATUS_IO_DEVICE_ERROR; break; }
        }
        while (next < total && next < done + kInFlight && (next < kLeadPeriods || Out->SmmuFirstRead.Ran))
        {
            const UINT32 slot = ((UINT32)next % kSlots) * kSlotBytes;
            const LONG period = next - kLeadPeriods;
            // The lead-in and everything after the last tone frame are zeros.
            if (period < 0) RtlZeroMemory(Ring + slot, kPeriodBytes);
            else tone.Fill((int32_t*)(Ring + slot), (UINT32)period * kPeriodFrames, kPeriodFrames);
            _DataSynchronizationBarrier();      // the samples reach memory before the ADSP is told
            const EPI_APR_STATUS sent = EpiAsmWrite(&g_Session.Apr, kSessionId, kStreamId, Out->MapHandle,
                                                    Out->DspAddress + slot, kPeriodBytes, (UINT32)next);
            if (sent != EPI_APR_OK) { st = STATUS_IO_DEVICE_ERROR; break; }
            next++;
        }
        if (!NT_SUCCESS(st)) break;

        // One measurement at a time, so that the queue is topped up in between: reading an
        // amplifier takes about one period.
        if (done >= middle)
        {
            if (!sampled) SamplePads(Mmio, Out->TonePads);
            sampled = TRUE;
            if (!Out->Amp[0].During.Ran) { Snapshot(*Amps[0], &Out->Amp[0].During); continue; }
            if (!Out->Amp[1].During.Ran) { Snapshot(*Amps[1], &Out->Amp[1].During); continue; }
        }
        if (done >= total) break;

        LARGE_INTEGER due;
        due.QuadPart = -(LONGLONG)kPeriodTimeoutMs * 10000;
        if (KeWaitForSingleObject(&g_Stream.Wake, Executive, KernelMode, FALSE, &due) == STATUS_TIMEOUT &&
            InterlockedCompareExchange(&g_Stream.Done, 0, 0) == done)
        {
            st = STATUS_IO_TIMEOUT;
            break;
        }
    }
    Out->StreamUs = Since(begin);
    Out->Sd1Edges = Out->TonePads[kPinMi2sSd1 - kPinMi2sSck].Edges;
    Out->PeriodsWritten = (UINT32)next;
    Out->PeriodsDone = (UINT32)InterlockedCompareExchange(&g_Stream.Done, 0, 0);
    Out->WriteErrors = (UINT32)InterlockedCompareExchange(&g_Stream.Errors, 0, 0);
    Out->LastWriteStatus = (UINT32)InterlockedCompareExchange(&g_Stream.LastStatus, 0, 0);
    return st;
}

// GLINK is connected. Undoes everything it did, whatever fails on the way.
NTSTATUS PlayThroughAmps(UINT8* Ring, EPIAP_TONE_RESULT* Out)
{
    KernelDelay delay;
    TlmmProbeMmio mmio;
    ProbePins pins(mmio);
    ProbeI2c i2c(mmio, delay);
    ProbeTfaBus bus(i2c, pins, delay);
    TfaPair pair;
    pair.Attach(&bus);
    TfaAmp* amps[2] = { &pair.Top(), &pair.Bottom() };

    NTSTATUS st = MapPins(mmio, pins, &Out->Pins);
    if (NT_SUCCESS(st)) st = StartPort(pins, &Out->Afe);
    if (NT_SUCCESS(st))
    {
        const LONGLONG begin = Now();
        SleepMs(kClockSettleMs);
        SamplePads(mmio, Out->Afe.Pads);
        st = StartBus(i2c, pins, &Out->I2c);
        ReadPins(mmio, Out->Pins.Active);
        if (NT_SUCCESS(st)) st = StartToneAmps(amps, Out);
        if (NT_SUCCESS(st)) st = OpenStream(Out);
        if (NT_SUCCESS(st))
        {
            // A late refill would be audible.
            const KPRIORITY priority = KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
            st = RunStep(&Out->Stream, [&] { return StreamTone(mmio, amps, Ring, Out); });
            (void)KeSetPriorityThread(KeGetCurrentThread(), priority);
            if (NT_SUCCESS(st)) SleepMs(kDrainMs);
        }
        const NTSTATUS ampStop = StopToneAmps(amps, pins, Out);
        if (NT_SUCCESS(st)) st = ampStop;
        const NTSTATUS close = CloseStream(Out);
        if (NT_SUCCESS(st)) st = close;
        StopBus(i2c, &Out->I2c);
        Out->Afe.RunUs = Since(begin);
    }
    const NTSTATUS stop = StopPort(&Out->Afe);
    if (NT_SUCCESS(st)) st = stop;
    UnmapPins(mmio, pins, &Out->Pins);
    return st;
}

void PlayTone(const EPIAP_TONE_INPUT& In, EPIAP_TONE_RESULT* Out)
{
    Out->Profile = In.Profile;
    Out->DurationMs = In.DurationMs ? ToneClampMs(In.DurationMs) : kToneDefaultMs;
    Out->AmplitudeDb = In.AmplitudeDb ? ToneClampDb(In.AmplitudeDb) : kToneDefaultDb;
    Out->CoppId = EPI_ADM_INVALID_COPP_ID;

    ReadSmmu(&Out->SmmuBefore);
    if (!Out->SmmuBefore.SafeToMap)
    {
        ProbeLog("tone refused: SMMU blockers 0x%X", Out->SmmuBefore.Blockers);
        SetOverall(&Out->Header, STATUS_ACCESS_DENIED);
        return;
    }
    UINT8* ring = (UINT8*)AllocateRing(Out);
    if (!ring)
    {
        SetOverall(&Out->Header, (NTSTATUS)Out->Alloc.Code);
        return;
    }

    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st))
    {
        g_Stream.DspAddress = Out->DspAddress;
        g_Stream.Done = g_Stream.Errors = g_Stream.LastStatus = 0;
        KeClearEvent(&g_Stream.Wake);
        g_Session.Apr.SetWriteDone(OnWriteDone, nullptr);

        EPI_Q6CORE_VERSION v = {};
        if (RunAprStep(&Out->Query, [&] { return EpiCoreQueryVersion(&g_Session.Apr, &v); }))
        {
            Out->Major = v.Major;
            Out->Minor = v.Minor;
            Out->AsmVersion = EpiCoreServiceVersion(&v, EPI_APR_SVC_ASM);
            Out->AdmVersion = EpiCoreServiceVersion(&v, EPI_APR_SVC_ADM);
            // The address format and the packets below were read from this firmware only.
            if (Out->AsmVersion != 2 || Out->AdmVersion != 4) st = STATUS_REVISION_MISMATCH;
        }
        else st = STATUS_IO_DEVICE_ERROR;
        if (NT_SUCCESS(st)) st = PlayThroughAmps(ring, Out);
    }
    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);

    ReadSmmu(&Out->SmmuAfter);
    const BOOLEAN clean = SmmuUnchanged(Out->SmmuBefore, Out->SmmuAfter);
    if (!clean) SetOverall(&Out->Header, STATUS_IO_DEVICE_ERROR);
    // Free the ring only when the ADSP has confirmed that it let go of it.
    const BOOLEAN closed = Out->AsmClose.Ran && Out->AsmClose.Code == EPI_APR_OK;
    const BOOLEAN unmapped = Out->AsmUnmap.Ran && Out->AsmUnmap.Code == EPI_APR_OK;
    if (!MayHaveRun(Out->AsmMap) || (unmapped && closed && clean))
        MmFreeContiguousMemorySpecifyCache(ring, kRingBytes, MmWriteCombined);
    else
    {
        Out->BufferKept = 1;
        ProbeLog("the ADSP may still use the buffer at 0x%llX: not freed", Out->BufferPa);
    }
}

template <class Result, class Test> NTSTATUS RunRequest(PIRP Irp, ULONG OutputLength, Test&& Run)
{
    auto* out = (Result*)Irp->AssociatedIrp.SystemBuffer;
    if (!out || OutputLength < sizeof(Result)) return STATUS_BUFFER_TOO_SMALL;

    const NTSTATUS wait = KeWaitForSingleObject(&g_Lock, Executive, KernelMode, FALSE, nullptr);
    if (wait != STATUS_SUCCESS) return STATUS_UNSUCCESSFUL;
    const LONGLONG begin = Now();
    RtlZeroMemory(out, sizeof(*out));
    out->Header.Magic = EPIAP_MAGIC;
    out->Header.Version = EPIAP_VERSION;
    out->Header.Size = sizeof(*out);
    Run(out);
    out->Header.Pinned = g_Pinned;
    out->Header.ElapsedUs = Since(begin);
    KeReleaseMutex(&g_Lock, FALSE);
    Irp->IoStatus.Information = out->Header.Size;
    return STATUS_SUCCESS;
}

NTSTATUS RunTone(PIRP Irp, ULONG InputLength, ULONG OutputLength)
{
    if (!Irp->AssociatedIrp.SystemBuffer || InputLength != sizeof(EPIAP_TONE_INPUT)) return STATUS_INVALID_PARAMETER;
    // Input and output share the buffer.
    const EPIAP_TONE_INPUT in = *(const EPIAP_TONE_INPUT*)Irp->AssociatedIrp.SystemBuffer;
    if (in.Profile != EPIAP_TONE_RECEIVER && in.Profile != EPIAP_TONE_SPEAKER) return STATUS_INVALID_PARAMETER;
    return RunRequest<EPIAP_TONE_RESULT>(Irp, OutputLength, [&in](EPIAP_TONE_RESULT* Out) { PlayTone(in, Out); });
}

#include "epi_mic_probe.hxx"
#include "epi_headset_probe.hxx"

NTSTATUS Complete(PIRP Irp, NTSTATUS Status)
{
    Irp->IoStatus.Status = Status;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return Status;
}
} // namespace

// ---------------------------------------------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------------------------------------------
static NTSTATUS DispatchOpenClose(PDEVICE_OBJECT, PIRP Irp)
{
    Irp->IoStatus.Information = 0;
    return Complete(Irp, STATUS_SUCCESS);
}

static NTSTATUS DispatchControl(PDEVICE_OBJECT, PIRP Irp)
{
    const PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    const ULONG length = sp->Parameters.DeviceIoControl.OutputBufferLength;
    const ULONG input = sp->Parameters.DeviceIoControl.InputBufferLength;
    Irp->IoStatus.Information = 0;
    // Another driver could send this at a raised IRQL; the tests sleep.
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return Complete(Irp, STATUS_INVALID_DEVICE_STATE);
    switch (sp->Parameters.DeviceIoControl.IoControlCode)
    {
    case IOCTL_EPIAUDIO_PROBE_ADSP:    return Complete(Irp, RunRequest<EPIAP_ADSP_RESULT>(Irp, length, ProbeAdsp));
    case IOCTL_EPIAUDIO_TEST_AFE:      return Complete(Irp, RunRequest<EPIAP_AFE_RESULT>(Irp, length, TestAfe));
    case IOCTL_EPIAUDIO_PROBE_TFA:     return Complete(Irp, RunRequest<EPIAP_TFA_RESULT>(Irp, length, ProbeTfa));
    case IOCTL_EPIAUDIO_TEST_PLL_LOCK: return Complete(Irp, RunRequest<EPIAP_PLL_RESULT>(Irp, length, TestPllLock));
    case IOCTL_EPIAUDIO_CHECK_SMMU:    return Complete(Irp, RunRequest<EPIAP_SMMU_RESULT>(Irp, length, CheckSmmu));
    case IOCTL_EPIAUDIO_PLAY_TONE:     return Complete(Irp, RunTone(Irp, input, length));
    case IOCTL_EPIAUDIO_MIC_POWER:     return Complete(Irp, RunRequest<EPIAP_MIC_POWER_RESULT>(Irp, length, MicPower));
    case IOCTL_EPIAUDIO_MIC_VOTE:      return Complete(Irp, RunRequest<EPIAP_MIC_VOTE_RESULT>(Irp, length, MicVote));
    case IOCTL_EPIAUDIO_MIC_REGS:      return Complete(Irp, RunRequest<EPIAP_MIC_REGS_RESULT>(Irp, length, MicRegs));
    case IOCTL_EPIAUDIO_MIC_SWR:       return Complete(Irp, RunMicBus(Irp, input, length, FALSE));
    case IOCTL_EPIAUDIO_MIC_CODEC:     return Complete(Irp, RunMicBus(Irp, input, length, TRUE));
    case IOCTL_EPIAUDIO_MIC_RECORD:    return Complete(Irp, RunMicRecord(Irp, input, length));
    case IOCTL_EPIAUDIO_HEADSET_PROBE: return Complete(Irp, RunRequest<EPIAP_HEADSET_PROBE_RESULT>(Irp, length, HeadsetProbe));
    case IOCTL_EPIAUDIO_FSA_SWITCH:    return Complete(Irp, RunFsaSwitch(Irp, input, length));
    case IOCTL_EPIAUDIO_HPH_TONE:      return Complete(Irp, RunHphTone(Irp, input, length));
    default:                           return Complete(Irp, STATUS_INVALID_DEVICE_REQUEST);
    }
}

// Runs after the last handle is closed, so no request is active.
static void DriverUnload(PDRIVER_OBJECT)
{
    UNICODE_STRING link = RTL_CONSTANT_STRING(EPIAP_SYMLINK_NAME);
    (void)IoDeleteSymbolicLink(&link);
    // Normally done already. If GLINK still holds pointers, waiting is the only safe choice.
    while (!NT_SUCCESS(ReleaseGlink()))
    {
        ProbeLog("%s", "unload is waiting for GLINK to confirm the close");
        SleepMs(kUnloadRetryMs);
    }
    IoDeleteDevice(g_Device);
    ProbeLog("%s", "unloaded");
}

extern "C" NTSTATUS DriverEntry(PDRIVER_OBJECT Driver, PUNICODE_STRING)
{
    UNICODE_STRING name = RTL_CONSTANT_STRING(EPIAP_DEVICE_NAME);
    UNICODE_STRING link = RTL_CONSTANT_STRING(EPIAP_SYMLINK_NAME);
    g_Driver = Driver;
    KeInitializeMutex(&g_Lock, 0);
    KeInitializeEvent(&g_Stream.Wake, SynchronizationEvent, FALSE);

    // The device drives hardware pins: SYSTEM and administrators only.
    NTSTATUS st = IoCreateDeviceSecure(Driver, 0, &name, EPIAP_DEVICE_TYPE, FILE_DEVICE_SECURE_OPEN, FALSE,
                                       &SDDL_DEVOBJ_SYS_ALL_ADM_ALL, nullptr, &g_Device);
    if (!NT_SUCCESS(st)) return st;
    st = IoCreateSymbolicLink(&link, &name);
    if (!NT_SUCCESS(st))
    {
        IoDeleteDevice(g_Device);
        return st;
    }
    Driver->MajorFunction[IRP_MJ_CREATE] = DispatchOpenClose;
    Driver->MajorFunction[IRP_MJ_CLOSE] = DispatchOpenClose;
    Driver->MajorFunction[IRP_MJ_DEVICE_CONTROL] = DispatchControl;
    Driver->DriverUnload = DriverUnload;
    ProbeLog("%s", "loaded");
    return STATUS_SUCCESS;              // the I/O manager clears DO_DEVICE_INITIALIZING
}
