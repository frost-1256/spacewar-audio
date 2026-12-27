// SPDX-License-Identifier: MIT
//
// Host test of the whole probe driver (epi_audio_probe.cxx). No device access.
// Build and run it with build_host_tests.cmd.
//
// The real driver, GLINK client, APR engine and amplifier module run on the mock
// GLINK provider and mock ADSP of q6apr_test.cxx and on the mock I2C bus of
// tlmm_i2c_test.cxx. This file adds the rest of the kernel and connects the parts:
// the amplifiers see the bit clock of the mock ADSP and the reset line on GPIO101.
#define main q6apr_main
#define EpiGlinkAcquireInterface MockAcquireInterface   // what the GLINK client calls; the driver's own is below
#include "../../tests/q6apr_test.cxx"
#undef EpiGlinkAcquireInterface
#undef main
#undef CHECK

// mic_probe_test.cxx runs on its own clock: delays and busy waits of the probe advance g_skippedUs instead of sleeping.
// The GLINK client above keeps the real one, because its polls wait for other threads.
static bool g_fastClock = false;
static std::atomic<LONGLONG> g_skippedUs{0};
static std::atomic<LONGLONG> g_stallUs{0};      // busy waits without that clock
static void ProbeDelay(int mode, BOOLEAN alertable, LARGE_INTEGER* t)
{
    CheckPassive();
    if (g_fastClock) g_skippedUs += (LONGLONG)ToMs(t) * 1000;
    else KeDelayExecutionThread(mode, alertable, t);
}
#define KeDelayExecutionThread ProbeDelay

// Declared first: the kernel part of epi_tlmm_i2c.hxx uses them.
#define _WDMDDK_
typedef LARGE_INTEGER PHYSICAL_ADDRESS;
static void* MmMapIoSpaceEx(PHYSICAL_ADDRESS address, size_t size, ULONG protect);
static void MmUnmapIoSpace(void* base, size_t size);
static ULONG READ_REGISTER_ULONG(volatile ULONG* reg);
static void WRITE_REGISTER_ULONG(volatile ULONG* reg, ULONG value);
static void KeStallExecutionProcessor(ULONG us);

#define g_checks g_i2cChecks
#define main tlmm_i2c_main
#include "../../tests/tlmm_i2c_test.cxx"
#undef main
#undef g_checks

// ---------------------------------------------------------------------------------------------------------------
// The rest of the kernel
// ---------------------------------------------------------------------------------------------------------------
#include <winioctl.h>
#include <cmath>
#define PASSIVE_LEVEL 0
#define FILE_DEVICE_SECURE_OPEN 0x100
#define IRP_MJ_CREATE 0
#define IRP_MJ_CLOSE 2
#define IRP_MJ_DEVICE_CONTROL 14

struct UNICODE_STRING { const wchar_t* Buffer; };
typedef UNICODE_STRING* PUNICODE_STRING;
#define RTL_CONSTANT_STRING(s) { s }
typedef KEVENT FILE_OBJECT, *PFILE_OBJECT;      // ObDereferenceObject() of the shim deletes a KEVENT
struct DEVICE_OBJECT { int unused; };
typedef DEVICE_OBJECT* PDEVICE_OBJECT;
struct IO_STACK_LOCATION { struct { struct { ULONG OutputBufferLength; ULONG InputBufferLength; ULONG IoControlCode; } DeviceIoControl; } Parameters; };
typedef IO_STACK_LOCATION* PIO_STACK_LOCATION;
struct IRP
{
    struct { NTSTATUS Status; ULONG_PTR Information; } IoStatus;
    struct { void* SystemBuffer; } AssociatedIrp;
    IO_STACK_LOCATION Stack;
    bool Completed;
};
typedef IRP* PIRP;
struct DRIVER_OBJECT;
typedef DRIVER_OBJECT* PDRIVER_OBJECT;
typedef NTSTATUS DRIVER_INITIALIZE(PDRIVER_OBJECT, PUNICODE_STRING);
typedef void DRIVER_UNLOAD(PDRIVER_OBJECT);
typedef NTSTATUS DRIVER_DISPATCH(PDEVICE_OBJECT, PIRP);
struct DRIVER_OBJECT { DRIVER_DISPATCH* MajorFunction[28]; DRIVER_UNLOAD* DriverUnload; };

static DEVICE_OBJECT g_mockDevice;
static bool g_deviceExists = false, g_linkExists = false, g_unloadPending = false;
static const UNICODE_STRING SDDL_DEVOBJ_SYS_ALL_ADM_ALL = {L""};
static NTSTATUS IoCreateDeviceSecure(PDRIVER_OBJECT, ULONG, PUNICODE_STRING, ULONG, ULONG, BOOLEAN, const UNICODE_STRING*,
                                     const GUID*, PDEVICE_OBJECT* device)
{
    *device = &g_mockDevice;
    g_deviceExists = true;
    return STATUS_SUCCESS;
}
static void IoDeleteDevice(PDEVICE_OBJECT) { g_deviceExists = false; }
static NTSTATUS IoCreateSymbolicLink(PUNICODE_STRING, PUNICODE_STRING) { g_linkExists = true; return STATUS_SUCCESS; }
static NTSTATUS IoDeleteSymbolicLink(PUNICODE_STRING) { g_linkExists = false; return STATUS_SUCCESS; }
static NTSTATUS IoGetDeviceObjectPointer(PUNICODE_STRING, ULONG, PFILE_OBJECT* file, PDEVICE_OBJECT* device)
{
    if (g_unloadPending) return STATUS_NO_SUCH_DEVICE;
    *file = new KEVENT;
    *device = &g_mockDevice;
    return STATUS_SUCCESS;
}
static PIO_STACK_LOCATION IoGetCurrentIrpStackLocation(PIRP irp) { return &irp->Stack; }
static void IoCompleteRequest(PIRP irp, int) { irp->Completed = true; }

struct KMUTEX { HANDLE h; };                    // same first member as KEVENT, so the shim can wait on it
static void KeInitializeMutex(KMUTEX* m, ULONG) { m->h = CreateMutexW(nullptr, FALSE, nullptr); }
static void KeReleaseMutex(KMUTEX* m, BOOLEAN) { ReleaseMutex(m->h); }
static LARGE_INTEGER KeQueryPerformanceCounter(LARGE_INTEGER* frequency)
{
    LARGE_INTEGER now;
    QueryPerformanceFrequency(frequency);
    QueryPerformanceCounter(&now);
    now.QuadPart += g_skippedUs * frequency->QuadPart / 1000000;
    return now;
}

typedef LONG KPRIORITY;
#define LOW_REALTIME_PRIORITY 16
#define _DataSynchronizationBarrier() MemoryBarrier()
static LONG g_priority = 8;
static void* KeGetCurrentThread() { return nullptr; }
static KPRIORITY KeSetPriorityThread(void*, KPRIORITY priority) { return InterlockedExchange(&g_priority, priority); }

// Files and other drivers. mic_probe_test.cxx fills these in; nothing else opens any.
#ifndef FILE_OPEN
#define FILE_OPEN 1
#define FILE_OPEN_IF 3
#define FILE_NON_DIRECTORY_FILE 0x40
#define FILE_SYNCHRONOUS_IO_NONALERT 0x20
#define FILE_WRITE_THROUGH 0x02
#endif
#ifndef OBJ_CASE_INSENSITIVE
#define OBJ_CASE_INSENSITIVE 0x40
#endif
#ifndef FILE_WRITE_TO_END_OF_FILE
#define FILE_WRITE_TO_END_OF_FILE 0xFFFFFFFF
#endif
struct IO_STATUS_BLOCK { NTSTATUS Status; ULONG_PTR Information; };
struct FileSystem
{
    virtual ~FileSystem() {}
    virtual NTSTATUS Create(HANDLE*, const wchar_t*, ULONG, ULONG, ULONG, ULONG) { return STATUS_OBJECT_NAME_NOT_FOUND; }
    virtual NTSTATUS Write(HANDLE, const char*, ULONG, const LARGE_INTEGER&) { return STATUS_UNSUCCESSFUL; }
    virtual NTSTATUS Flush(HANDLE) { return STATUS_UNSUCCESSFUL; }
    virtual NTSTATUS Control(HANDLE, IO_STATUS_BLOCK*, ULONG, const void*, ULONG, void*, ULONG) { return STATUS_UNSUCCESSFUL; }
};
static FileSystem* g_files = nullptr;
static NTSTATUS ZwCreateFile(HANDLE* file, ULONG access, OBJECT_ATTRIBUTES* attributes, IO_STATUS_BLOCK*, LARGE_INTEGER*, ULONG, ULONG share,
                             ULONG disposition, ULONG options, void*, ULONG)
{
    CheckPassive();
    *file = nullptr;
    if ((attributes->flags & OBJ_KERNEL_HANDLE) == 0) g_failures++;
    return g_files ? g_files->Create(file, ((const UNICODE_STRING*)attributes->name)->Buffer, access, share, disposition, options) : STATUS_OBJECT_NAME_NOT_FOUND;
}
static NTSTATUS ZwWriteFile(HANDLE file, HANDLE, void*, void*, IO_STATUS_BLOCK*, const void* data, ULONG size, LARGE_INTEGER* at, ULONG*)
{
    CheckPassive();
    return g_files->Write(file, (const char*)data, size, *at);
}
static NTSTATUS ZwFlushBuffersFile(HANDLE file, IO_STATUS_BLOCK*) { CheckPassive(); return g_files->Flush(file); }
static NTSTATUS ZwDeviceIoControlFile(HANDLE file, HANDLE, void*, void*, IO_STATUS_BLOCK* iosb, ULONG code, const void* in, ULONG inSize, void* out,
                                      ULONG outSize)
{
    CheckPassive();
    return g_files->Control(file, iosb, code, in, inSize, out, outSize);
}

// Contiguous memory: one block at a physical address that the test chooses.
enum MEMORY_CACHING_TYPE { MmWriteCombined = 2 };
static const UINT64 kGoodPa = 0x9ABC0000;
static UINT64 g_contigPa = kGoodPa;
static UINT8* g_contig = nullptr;
static size_t g_contigSize = 0;
// duplex_capture_test.cxx needs the buffer of the speaker (64 KiB) and of the microphones (72 KiB) at the same time.
static bool g_contigDual = false;
static const UINT64 kMicPa = 0x9BCD0000;
static UINT64 g_contigMicPa = kMicPa;
static UINT8* g_contigMic = nullptr;
static void* MmAllocateContiguousMemorySpecifyCache(size_t size, PHYSICAL_ADDRESS low, PHYSICAL_ADDRESS high,
                                                    PHYSICAL_ADDRESS boundary, MEMORY_CACHING_TYPE)
{
    if (g_contigDual && size == 0x12000)
    {
        if (g_contigMic || low.QuadPart || high.QuadPart != 0xFFFFFFFF || boundary.QuadPart) g_failures++;
        if (!g_contigMicPa) return nullptr;
        return g_contigMic = (UINT8*)memset(malloc(size), 0x5A, size);
    }
    if (g_contig || (size != 0x10000 && size != 0x12000) || low.QuadPart || high.QuadPart != 0xFFFFFFFF || boundary.QuadPart) g_failures++;
    if (!g_contigPa) return nullptr;
    g_contigSize = size;
    g_contig = (UINT8*)malloc(size);
    memset(g_contig, 0x5A, size);
    return g_contig;
}
static PHYSICAL_ADDRESS MmGetPhysicalAddress(void* p)
{
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = !p ? 0 : p == g_contig ? (LONGLONG)g_contigPa : p == g_contigMic ? (LONGLONG)g_contigMicPa : 0;
    return pa;
}
static void MmFreeContiguousMemorySpecifyCache(void* p, size_t size, MEMORY_CACHING_TYPE)
{
    if (p && p == g_contigMic)
    {
        if (size != 0x12000) g_failures++;
        free(g_contigMic);
        g_contigMic = nullptr;
        return;
    }
    if (p != g_contig || size != g_contigSize) g_failures++;
    free(g_contig);
    g_contig = nullptr;
}

// ---------------------------------------------------------------------------------------------------------------
// The phone: TLMM pins, two amplifiers, the bit clock of the mock ADSP and the APPS SMMU
// ---------------------------------------------------------------------------------------------------------------
static int g_flowFailures = 0, g_flowChecks = 0;
#undef CHECK
#define CHECK(c) do { g_flowChecks++; if (!(c)) { g_flowFailures++; printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

struct Phone
{
    Rig I2c{0x001, 0};                          // GPIO8/9
    std::map<UINT32, UINT32> Pins;              // GPIO97..101
    std::atomic<int> Mapped{0};
    bool PllWorks = true;
    bool TopFitted = true, BottomFitted = true;
    int Resets = 0;
    UINT32 Toggle = 0;
    bool AmpAllowed = false;                    // only the tone may set AMPE
    int AmpSeen = 0, AmpOn = 0;                 // bit 0: top, bit 1: bottom
    bool AmpStoppedLate = false;                // AMPE cleared after the stream was closed
    size_t AmpOnAt = 0, AmpOffAt = 0;           // ADSP commands before the last change of AMPE
    std::map<UINT32, UINT32> Smmu;
    std::atomic<int> SmmuPages{0}, SmmuChecks{0};       // both pump threads check
    std::function<void(int)> OnSmmuCheck;       // before the n-th check, from 1

    std::vector<int32_t> Pcm;                   // what the ADSP read, interleaved
    bool PcmLoud = false;

    Phone()
    {
        I2c.B.CheckTiming = false;              // checked in tlmm_i2c_test.cxx
        for (UINT32 pin = 97; pin <= 101; pin++) Pins[pin * 0x1000] = pin == 101 ? 0x0C1 : 0x001, Pins[pin * 0x1000 + 4] = 0;
        // The snapshot of v147/v148 on the phone.
        Smmu[0x000] = 0x00200402;
        Smmu[0x020] = 0x4C017E4B;
        Smmu[0x024] = 0x6000003D;
        Smmu[0x048] = 0;
        for (UINT32 i = 0; i < 75; i++) Smmu[0x800 + 4 * i] = 0, Smmu[0xC00 + 4 * i] = 0x000200FF;
        Smmu[0x800] = 0x80000800;
        Smmu[0xC00] = 0;
        Smmu[0x85C] = 0x80001801;
        Smmu[0xC5C] = 0x00000016;
        for (UINT32 reg : {0x00u, 0x20u, 0x24u, 0x30u, 0x58u, 0x60u, 0x64u, 0x68u}) Smmu[0x96000 + reg] = 0;
        Smmu[0x96000] = 0x000000E0;
        Smmu[0x96058] = 0x00000400;
        PowerOnReset();
    }
    void AdspReads(UINT64 address, UINT32 size)
    {
        CHECK(address >> 32 == 1 && g_contig);
        const UINT64 offset = (address & 0xFFFFFFFF) - g_contigPa;
        if (!g_contig || offset + size > 0x10000) { CHECK(!"ADSP read outside the buffer"); return; }
        const int32_t* p = (const int32_t*)(g_contig + offset);
        for (UINT32 i = 0; i < size / 4; i++) { Pcm.push_back(p[i]); PcmLoud = PcmLoud || p[i]; }
    }
    static bool Clock() { return MockGlink::s && MockGlink::s->dsp.started && MockGlink::s->dsp.bclk == 3072000; }
    bool ResetHigh() { return (Pins[101 * 0x1000] & 0x200) && (Pins[101 * 0x1000 + 4] & 2); }
    void PowerOnReset()
    {
        for (Slave* s : {&I2c.Top, &I2c.Bottom})
        {
            for (uint16_t& r : s->Regs) r = 0;
            s->Regs[0x00] = 0x0001;
            s->Regs[0x03] = 0x0B73;
            s->Regs[0x20] = 0x2890;
            s->Regs[0x13] = 0x0100;             // no overvoltage
            s->Regs[0x16] = 31;
            s->Regs[0x17] = 315;
        }
    }
    void Refresh()
    {
        const bool high = ResetHigh();
        I2c.Top.Alive = TopFitted && !high;
        I2c.Bottom.Alive = BottomFitted && !high;
        const bool wired = (Pins[97 * 0x1000] & 0x3FF) == 0x2C4 && (Pins[100 * 0x1000] & 0x3FF) == 0x2C4;
        for (Slave* s : {&I2c.Top, &I2c.Bottom})
        {
            const int bit = s == &I2c.Top ? 1 : 2;
            const bool amp = (s->Regs[0] & 8) != 0;
            if (amp && !(AmpOn & bit))
            {
                CHECK(AmpAllowed && wired && Clock());
                AmpOn |= bit;
                std::lock_guard<std::recursive_mutex> l(MockGlink::s->lock);
                AmpOnAt = MockGlink::s->dsp.log.size();
                AmpSeen |= bit;
            }
            else if (!amp && (AmpOn & bit))
            {
                AmpOn &= ~bit;
                std::lock_guard<std::recursive_mutex> l(MockGlink::s->lock);
                AmpOffAt = MockGlink::s->dsp.log.size();
                for (UINT32 op : MockGlink::s->dsp.log) if (op == 0x10BCD) AmpStoppedLate = true;
            }
            const bool on = !(s->Regs[0] & 1);
            const bool clock = wired && Clock() && PllWorks && (s->Regs[1] & 4);        // MANSCONF
            const bool locked = on && clock;
            // CLKS follows the external clock and stays 1 after PWDN = 1, as on the phone.
            const bool clks = clock && (on || (s->Regs[0x10] & 0x40));
            s->Regs[0x10] = clks ? 0x0056 : 0x0016;
            s->Regs[0x11] = (uint16_t)(locked ? (amp ? 0xE040 : 0x8040) : on ? 0x8000 : 0);
            s->Regs[0x14] = locked ? 0x004F : 0x0007;
        }
    }
    UINT32 Read(UINT32 offset)
    {
        const UINT32 pin = offset / 0x1000;
        if (pin == 8 || pin == 9) return I2c.B.Read32(offset);
        CHECK(Pins.count(offset) == 1);
        UINT32 value = Pins[offset];
        if (offset % 0x1000 == 4 && (pin == 97 || pin == 100 || (pin == 99 && PcmLoud)) && Clock()) value ^= (++Toggle / 3) & 1;
        return value;
    }
    void Write(UINT32 offset, UINT32 value)
    {
        const UINT32 pin = offset / 0x1000;
        if (pin == 8 || pin == 9) { I2c.B.Write32(offset, value); Refresh(); return; }
        CHECK(Pins.count(offset) == 1);
        const bool before = ResetHigh();
        Pins[offset] = value;
        if (!before && ResetHigh()) { PowerOnReset(); Resets++; }
        Refresh();
    }
    bool PinsRestored()
    {
        for (UINT32 pin : {97u, 98u, 99u, 100u, 101u})
            if (Pins[pin * 0x1000] != (pin == 101 ? 0x0C1u : 0x001u) || Pins[pin * 0x1000 + 4] != 0) return false;
        for (UINT32 pin : {8u, 9u})
            if (I2c.B.Regs[pin * 0x1000] != 0x001 || (I2c.B.Regs[pin * 0x1000 + 4] & 2)) return false;
        return Mapped == 0 && SmmuPages == 0;
    }
    bool AmpsOff() { return (I2c.Top.Regs[0] & 9) == 1 && (I2c.Bottom.Regs[0] & 9) == 1; }
};
static Phone* g_phone = nullptr;

// More registers, for mic_probe_test.cxx.
struct ExtraMmio
{
    virtual ~ExtraMmio() {}
    virtual bool Owns(UINT64 address) = 0;
    virtual bool Map(UINT64 address, size_t size, ULONG protect) = 0;
    virtual void Unmap(UINT64 address, size_t size) = 0;
    virtual UINT32 Read(UINT64 address) = 0;
    virtual void Write(UINT64 address, UINT32 value) = 0;
};
static ExtraMmio* g_extra = nullptr;

static const ULONG_PTR kFakeBase = (ULONG_PTR)0x700000000000ull;
static bool IsSmmu(UINT64 address) { return address >= 0x15000000 && address < 0x15100000; }
static void* MmMapIoSpaceEx(PHYSICAL_ADDRESS address, size_t size, ULONG protect)
{
    if (g_extra && g_extra->Owns((UINT64)address.QuadPart))
        return g_extra->Map((UINT64)address.QuadPart, size, protect) ? (void*)(kFakeBase + (ULONG_PTR)address.QuadPart) : nullptr;
    if (IsSmmu((UINT64)address.QuadPart))
    {
        CHECK(protect == (PAGE_READONLY | PAGE_NOCACHE) && size == 0x1000);
        CHECK(address.QuadPart == 0x15000000 || address.QuadPart == 0x15096000);
        if (address.QuadPart == 0x15000000)
        {
            g_phone->SmmuChecks++;
            if (g_phone->OnSmmuCheck) g_phone->OnSmmuCheck(g_phone->SmmuChecks);
        }
        g_phone->SmmuPages++;
        return (void*)(kFakeBase + (ULONG_PTR)address.QuadPart);
    }
    CHECK(protect == (PAGE_READWRITE | PAGE_NOCACHE));
    CHECK((address.QuadPart == 0x0F108000 && size == 0x2000) || (address.QuadPart == 0x0F161000 && size == 0x5000));
    g_phone->Mapped++;
    return (void*)(kFakeBase + (ULONG_PTR)address.QuadPart);
}
static void MmUnmapIoSpace(void* base, size_t size)
{
    if (g_extra && g_extra->Owns((ULONG_PTR)base - kFakeBase)) { g_extra->Unmap((ULONG_PTR)base - kFakeBase, size); return; }
    if (IsSmmu((ULONG_PTR)base - kFakeBase)) { CHECK(size == 0x1000); g_phone->SmmuPages--; return; }
    CHECK(((ULONG_PTR)base == kFakeBase + 0x0F108000 && size == 0x2000) || ((ULONG_PTR)base == kFakeBase + 0x0F161000 && size == 0x5000));
    g_phone->Mapped--;
}
static ULONG READ_REGISTER_ULONG(volatile ULONG* reg)
{
    if (g_extra && g_extra->Owns((ULONG_PTR)reg - kFakeBase)) return g_extra->Read((ULONG_PTR)reg - kFakeBase);
    if (IsSmmu((ULONG_PTR)reg - kFakeBase))
    {
        const UINT32 offset = (UINT32)((ULONG_PTR)reg - kFakeBase - 0x15000000);
        CHECK(g_phone->SmmuPages > 0 && g_phone->Smmu.count(offset) == 1);     // nothing beyond the known registers
        return g_phone->Smmu[offset];
    }
    CHECK(g_phone->Mapped == 2);
    return g_phone->Read((UINT32)((ULONG_PTR)reg - kFakeBase - 0x0F100000));
}
static void WRITE_REGISTER_ULONG(volatile ULONG* reg, ULONG value)
{
    if (g_extra && g_extra->Owns((ULONG_PTR)reg - kFakeBase)) { g_extra->Write((ULONG_PTR)reg - kFakeBase, value); return; }
    CHECK(g_phone->Mapped == 2);
    g_phone->Write((UINT32)((ULONG_PTR)reg - kFakeBase - 0x0F100000), value);
}
static void KeStallExecutionProcessor(ULONG us) { (g_fastClock ? g_skippedUs : g_stallUs) += us; g_phone->I2c.D.StallUs(us); }

// The driver's own interface reference. The mock provider only knows one link callback, the
// one of the client, so keep the driver's apart.
static GLINK_LINK_STATE_CB g_probeLink = nullptr;
static GLINK_STATUS ProbeRegister(GLINK_LINK_ID* id, void* priv)
{
    std::lock_guard<std::recursive_mutex> l(MockGlink::s->lock);
    CHECK(!g_probeLink && id->Version == 1 && !strcmp(id->Xport, "SMEM") && !strcmp(id->RemoteSs, "lpass"));
    g_probeLink = id->LinkNotifier;
    id->Handle = (GLINK_LINK_HANDLE)&g_probeLink;
    GLINK_LINK_INFO info = {"SMEM", "lpass", GLINK_LINK_UP};
    if (MockGlink::s->linkUp) g_probeLink(&info, priv);
    return GLINK_STATUS_SUCCESS;
}
static GLINK_STATUS ProbeDeregister(GLINK_LINK_HANDLE handle)
{
    CHECK(handle == (GLINK_LINK_HANDLE)&g_probeLink && g_probeLink);
    g_probeLink = nullptr;
    return GLINK_STATUS_SUCCESS;
}
static NTSTATUS EpiGlinkAcquireInterface(GLINK_INTERFACE* If, void** Target)
{
    const NTSTATUS st = MockAcquireInterface(If, Target);
    If->RegisterLinkStateCb = ProbeRegister;
    If->DeregisterLinkStateCb = ProbeDeregister;
    return st;
}

#define EPIAP_HOST_TEST
#include "epi_audio_probe.cxx"

// ---------------------------------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------------------------------
static DRIVER_OBJECT g_driver;

template <class Result> static NTSTATUS Request(ULONG code, Result* result, ULONG length = sizeof(Result))
{
    IRP irp = {};
    memset(result, 0xCC, sizeof(*result));      // the driver has to clear it
    irp.AssociatedIrp.SystemBuffer = result;
    irp.Stack.Parameters.DeviceIoControl.OutputBufferLength = length;
    irp.Stack.Parameters.DeviceIoControl.IoControlCode = code;
    const NTSTATUS st = g_driver.MajorFunction[IRP_MJ_DEVICE_CONTROL](&g_mockDevice, &irp);
    CHECK(irp.Completed && irp.IoStatus.Status == st);
    CHECK(irp.IoStatus.Information == (NT_SUCCESS(st) ? sizeof(Result) : 0));
    if (NT_SUCCESS(st)) CHECK(result->Header.Magic == EPIAP_MAGIC && result->Header.Size == sizeof(Result));
    return st;
}

struct Fixture
{
    Phone P;
    MockGlink M;
    Fixture()
    {
        g_phone = &P;
        MockGlink::s = &M;
        g_deviceMissing = false;
        g_unloadPending = false;
        g_driver = {};
        CHECK(DriverEntry(&g_driver, nullptr) == STATUS_SUCCESS);
        CHECK(g_deviceExists && g_linkExists && g_driver.DriverUnload);
        g_contigPa = kGoodPa;
        M.dsp.onRead = [this](UINT64 address, UINT32 size) { P.AdspReads(address, size); };
        M.LinkUp();
        M.Sync();
    }
    ~Fixture()
    {
        CHECK(g_driver.DriverUnload != nullptr);
        if (g_driver.DriverUnload) g_driver.DriverUnload(&g_driver);
        CHECK(!g_deviceExists && !g_linkExists);
        CHECK(g_targets == 0 && g_poolCount == 0 && g_irqlViolations == 0);
        CHECK(P.PinsRestored() && P.AmpsOff());
        CHECK(!g_contig && g_priority == 8);
        M.Sync();
        MockGlink::s = nullptr;
    }
    bool Quiet() { M.Sync(); return !M.ch && !M.link && !g_probeLink && g_targets == 0 && M.dsp.Clean() && P.PinsRestored() && P.AmpsOff(); }
};

static EPIAP_ADSP_RESULT adsp;
static EPIAP_AFE_RESULT  afe;
static EPIAP_TFA_RESULT  tfa;
static EPIAP_PLL_RESULT  pll;

static void TestGood()
{
    Fixture f;
    for (int round = 0; round < 2; round++)     // every request can be repeated
    {
        CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp) == STATUS_SUCCESS && adsp.Header.Overall == 0);
        CHECK(adsp.Glink.ChannelConnected && adsp.Glink.LinkUp && !adsp.Glink.Disconnects && !adsp.Header.Pinned);
        CHECK(adsp.Major == 2 && adsp.Minor == 9 && adsp.NumServices == 3 && adsp.Services[1].Id == 7 && adsp.Services[1].Major == 2);
        CHECK(adsp.Glink.TraceTotal == 2 && !adsp.Glink.Trace[0].Rx && adsp.Glink.Trace[0].Opcode == 0x1292C &&
              adsp.Glink.Trace[1].Rx && adsp.Glink.Trace[1].Opcode == 0x1292D);
        CHECK(f.Quiet() && f.P.Resets == round * 2);

        CHECK(Request(IOCTL_EPIAUDIO_TEST_AFE, &afe) == STATUS_SUCCESS && afe.Header.Overall == 0);
        CHECK(afe.Afe.Mi2sPinsEnabled && afe.Afe.PortStart.Ran && afe.Afe.PortStop.Ran && afe.Afe.ClockOff.Ran);
        CHECK(afe.Afe.Pads[0].Edges && !afe.Afe.Pads[1].Edges && afe.Afe.Pads[3].Edges && afe.Afe.RunUs >= 100000);
        CHECK(afe.Glink.TraceTotal == 10 && afe.Glink.Trace[1].ResultOpcode == 0x100F3);
        CHECK(afe.Pins.Before[2].Ctl == 0x001 && afe.Pins.Active[2].Ctl == 0x2C4 && afe.Pins.After[2].Ctl == 0x001);
        CHECK(f.Quiet() && f.P.Resets == round * 2);        // the amplifiers were not touched

        CHECK(Request(IOCTL_EPIAUDIO_PROBE_TFA, &tfa) == STATUS_SUCCESS && tfa.Header.Overall == 0);
        CHECK(tfa.I2c.AckMask == 0x30 && tfa.I2c.ResetPulsed && tfa.I2c.SdaHigh && tfa.I2c.SclHigh);
        CHECK(tfa.Amp[0].Address == 0x34 && tfa.Amp[1].Address == 0x35);
        for (auto& a : tfa.Amp)
            CHECK(a.Revision == 0x0B73 && a.Por.ValidMask == 0xFFF && a.Por.Regs[1] == 0x0B73 && a.Por.Regs[4] == 0x2890 && !a.Por.DiagStatus);
        CHECK(f.Quiet() && f.P.Resets == round * 2 + 1);

        CHECK(Request(IOCTL_EPIAUDIO_TEST_PLL_LOCK, &pll) == STATUS_SUCCESS && pll.Header.Overall == 0 && !pll.SafetyReset);
        for (auto& a : pll.Amp)
        {
            CHECK(a.Configure.Ran && !a.Configure.Code && a.PowerUpClocks.Ran && !a.PowerUpClocks.Code && a.PowerDown.Ran && !a.PowerDown.Code);
            CHECK(!a.Before.ClocksStable && !a.Before.PllLocked && a.During.ClocksStable && a.During.PllLocked && a.During.RefsEnabled);
            CHECK(!a.During.AmpEngaged && !a.DuringForced && (a.During.Regs[0] & 9) == 0 && a.During.ManagerState == 9);
            // CLKS is still 1 because the bit clock runs; the chip itself is off.
            CHECK(a.After.ClocksStable && !a.After.RefsEnabled && a.After.ManagerState == 0 && (a.After.Regs[0] & 9) == 1);
        }
        CHECK((pll.Amp[0].Before.Regs[10] & 0xF) == 0 && (pll.Amp[1].Before.Regs[10] & 0xF) == 1);      // TDMSPKS slots
        CHECK(f.Quiet() && f.P.Resets == round * 2 + 2);
    }
    CHECK(Request(0x1234, &adsp) == STATUS_INVALID_DEVICE_REQUEST);
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp, sizeof(adsp) - 1) == STATUS_BUFFER_TOO_SMALL);
}

static void TestTransportFailures()
{
    Fixture f;
    g_deviceMissing = true;
    CHECK(Request(IOCTL_EPIAUDIO_TEST_PLL_LOCK, &pll) == STATUS_SUCCESS && !NT_SUCCESS(pll.Header.Overall));
    CHECK(!pll.Glink.Start.Ran && !pll.Pins.Map.Ran && !pll.I2c.Begin.Ran && f.Quiet());
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_TFA, &tfa) == STATUS_SUCCESS && tfa.Header.Overall == 0);        // needs no GLINK
    g_deviceMissing = false;

    f.M.LinkDown();
    f.M.Sync();
    CHECK(Request(IOCTL_EPIAUDIO_TEST_AFE, &afe) == STATUS_SUCCESS && afe.Header.Overall == STATUS_IO_TIMEOUT);
    CHECK(afe.Glink.Connect.ElapsedUs >= 4900000 && !afe.Glink.LinkUp && !afe.Pins.Map.Ran && f.Quiet());
    f.M.LinkUp();
    f.M.Sync();
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp) == STATUS_SUCCESS && adsp.Header.Overall == 0);
}

static void TestDspFailures()
{
    Fixture f;
    f.M.dsp.fwkSupported = false;               // falls back to AVCS_GET_VERSIONS
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp) == STATUS_SUCCESS && adsp.Header.Overall == 0 && adsp.BuildId == 7 && adsp.NumServices == 2);

    f.M.dsp.failOpcode[0x100E5] = 9;
    CHECK(Request(IOCTL_EPIAUDIO_TEST_PLL_LOCK, &pll) == STATUS_SUCCESS && pll.Header.Overall == STATUS_IO_DEVICE_ERROR);
    CHECK(pll.Afe.PortStart.Code == EPI_APR_DSP_ERROR && pll.Afe.PortStart.DspStatus == 9);
    CHECK(pll.Afe.PortStop.Ran && pll.Afe.ClockOff.Ran && !pll.I2c.Begin.Ran && f.Quiet() && f.P.Resets == 0);
    f.M.dsp.failOpcode.clear();

    f.M.dsp.failOpcode[0x100F3] = 2;            // no clock at all
    CHECK(Request(IOCTL_EPIAUDIO_TEST_AFE, &afe) == STATUS_SUCCESS && afe.Header.Overall == STATUS_IO_DEVICE_ERROR);
    CHECK(afe.Afe.Config.DspStatus == 2 && !afe.Afe.PortStart.Ran && !afe.Afe.PortStop.Ran && afe.Afe.ClockOff.Ran && f.Quiet());
    f.M.dsp.failOpcode.clear();

    f.M.dsp.mute[0x100E5] = 1;                  // no answer: 3 s
    CHECK(Request(IOCTL_EPIAUDIO_TEST_AFE, &afe) == STATUS_SUCCESS && afe.Header.Overall == STATUS_IO_DEVICE_ERROR);
    CHECK(afe.Afe.PortStart.Code == EPI_APR_TIMEOUT && afe.Afe.PortStop.Ran && afe.Glink.Timeouts == 1 && f.Quiet());

    std::thread crash([&] { Sleep(60); f.M.LinkDown(); });     // the ADSP dies while the port runs
    CHECK(Request(IOCTL_EPIAUDIO_TEST_AFE, &afe) == STATUS_SUCCESS && !NT_SUCCESS(afe.Header.Overall));
    crash.join();
    CHECK(afe.Glink.Disconnects == 1 && afe.Header.ElapsedUs < 3000000 && f.Quiet());
}

static void TestAmpFailures()
{
    Fixture f;
    f.P.BottomFitted = false;
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_TFA, &tfa) == STATUS_SUCCESS && tfa.Header.Overall == STATUS_NO_SUCH_DEVICE);
    CHECK(tfa.I2c.AckMask == 0x10 && tfa.Amp[0].Por.Ran && tfa.Amp[1].Probe.Code == (INT32)TfaStatus::BusError && !tfa.Amp[1].Por.Ran);
    CHECK(f.Quiet());
    CHECK(Request(IOCTL_EPIAUDIO_TEST_PLL_LOCK, &pll) == STATUS_SUCCESS && pll.Header.Overall == STATUS_IO_DEVICE_ERROR);
    CHECK(pll.Amp[0].During.PllLocked && !pll.Amp[1].Configure.Ran && !pll.SafetyReset && f.Quiet());   // the other one is still tested
    f.P.BottomFitted = true;

    f.P.PllWorks = false;
    CHECK(Request(IOCTL_EPIAUDIO_TEST_PLL_LOCK, &pll) == STATUS_SUCCESS && pll.Header.Overall == STATUS_IO_DEVICE_ERROR);
    for (auto& a : pll.Amp)
        CHECK(a.PowerUpClocks.Code == (INT32)TfaStatus::ClockTimeout && a.DuringForced && !(a.During.Regs[0] & 9) && a.During.RefsEnabled &&
              !a.During.PllLocked && (a.After.Regs[0] & 9) == 1);
    CHECK(f.Quiet());
    f.P.PllWorks = true;

    f.P.I2c.B.SdaStuck = true;
    f.P.I2c.B.Update();
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_TFA, &tfa) == STATUS_SUCCESS && tfa.Header.Overall == STATUS_DEVICE_NOT_READY);
    CHECK(tfa.I2c.Begin.Code == (INT32)I2cStatus::SdaStuck && !tfa.I2c.ResetPulsed && !tfa.Amp[0].Probe.Ran && f.P.PinsRestored());
    f.P.I2c.B.SdaStuck = false;
    f.P.I2c.B.Update();
    f.P.I2c.B.Blocked = true;
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_TFA, &tfa) == STATUS_SUCCESS && tfa.Header.Overall == STATUS_DEVICE_NOT_READY);
    CHECK(tfa.I2c.Begin.Code == (INT32)I2cStatus::PinsBlocked && f.P.PinsRestored());
    f.P.I2c.B.Blocked = false;
}

static void TestUnconfirmedClose()
{
    Fixture f;
    f.M.holdCloseAck = true;
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp) == STATUS_SUCCESS && adsp.NumServices == 3);
    CHECK(adsp.Header.Overall == STATUS_DEVICE_BUSY && adsp.Header.Pinned && adsp.Glink.Stop.Code == STATUS_DEVICE_BUSY);
    CHECK(g_driver.DriverUnload == nullptr);    // "sc stop" is refused
    CHECK(Request(IOCTL_EPIAUDIO_TEST_AFE, &afe) == STATUS_SUCCESS && afe.Header.Overall == STATUS_DEVICE_BUSY && afe.Header.Pinned);
    CHECK(!afe.Glink.Acquire.Ran && !afe.Pins.Map.Ran);
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_TFA, &tfa) == STATUS_SUCCESS && tfa.Header.Overall == 0);
    f.M.ReleaseCloseAck();
    f.M.Sync();
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp) == STATUS_SUCCESS && adsp.Header.Overall == 0 && !adsp.Header.Pinned);
    CHECK(g_driver.DriverUnload != nullptr && f.Quiet());

    // The same, but "sc stop" was accepted during the request: the unload routine has to
    // stay and wait for the confirmation.
    f.M.holdCloseAck = true;
    g_unloadPending = true;
    CHECK(Request(IOCTL_EPIAUDIO_PROBE_ADSP, &adsp) == STATUS_SUCCESS && adsp.Header.Pinned);
    CHECK(g_driver.DriverUnload != nullptr);
    std::thread release([&] { Sleep(1500); f.M.ReleaseCloseAck(); });
    const ULONGLONG begin = GetTickCount64();
    g_driver.DriverUnload(&g_driver);
    CHECK(GetTickCount64() - begin >= 1400 && !g_deviceExists && f.Quiet());
    release.join();
    g_unloadPending = false;                    // load it again for the common teardown
    g_Pinned = FALSE;                           // a real load starts with a fresh image
    CHECK(DriverEntry(&g_driver, nullptr) == STATUS_SUCCESS);
}

// ---------------------------------------------------------------------------------------------------------------
// SMMU check and tone
// ---------------------------------------------------------------------------------------------------------------
static EPIAP_SMMU_RESULT smmu;
static EPIAP_TONE_RESULT tone;

static NTSTATUS Tone(UINT32 profile = EPIAP_TONE_RECEIVER, UINT32 ms = 100, INT32 db = -24, ULONG inputLength = sizeof(EPIAP_TONE_INPUT),
                     ULONG outputLength = sizeof(tone))
{
    IRP irp = {};
    memset(&tone, 0xCC, sizeof(tone));
    const EPIAP_TONE_INPUT in = {profile, ms, db};
    memcpy(&tone, &in, sizeof(in));             // METHOD_BUFFERED: one buffer for both directions
    irp.AssociatedIrp.SystemBuffer = &tone;
    irp.Stack.Parameters.DeviceIoControl.InputBufferLength = inputLength;
    irp.Stack.Parameters.DeviceIoControl.OutputBufferLength = outputLength;
    irp.Stack.Parameters.DeviceIoControl.IoControlCode = IOCTL_EPIAUDIO_PLAY_TONE;
    g_phone->AmpAllowed = true;
    g_phone->AmpSeen = 0;
    g_phone->Pcm.clear();
    g_phone->PcmLoud = false;
    g_phone->SmmuChecks = 0;
    {
        std::lock_guard<std::recursive_mutex> l(MockGlink::s->lock);
        MockGlink::s->dsp.log.clear();
    }
    const NTSTATUS st = g_driver.MajorFunction[IRP_MJ_DEVICE_CONTROL](&g_mockDevice, &irp);
    g_phone->AmpAllowed = false;
    CHECK(irp.Completed && irp.IoStatus.Status == st && irp.IoStatus.Information == (NT_SUCCESS(st) ? sizeof(tone) : 0));
    return st;
}
static bool Sent(UINT32 opcode)
{
    std::lock_guard<std::recursive_mutex> l(MockGlink::s->lock);
    for (UINT32 op : MockGlink::s->dsp.log) if (op == opcode) return true;
    return false;
}
// The ADSP still owns the buffer: the driver must not have freed it.
static bool TakeKept()
{
    const bool kept = tone.BufferKept && g_contig;
    free(g_contig);
    g_contig = nullptr;
    return kept;
}

// Against a floating-point model that shares no code with the driver.
static void CheckPcm(const std::vector<int32_t>& pcm, UINT32 skip, UINT32 ms, double db)
{
    const size_t frames = pcm.size() / 2, n = ms * 48;
    const double peak = std::pow(10.0, db / 20.0) * 2147483648.0, pi = 3.14159265358979323846;
    double worst = 0, top = 0;
    size_t noise = 0;
    for (size_t f = 0; f < frames; f++)
        for (int c = 0; c < 2; c++)
        {
            const double got = pcm[2 * f + c];
            if (f < skip || f >= skip + n) { noise += got != 0; continue; }
            const double k = (double)(f - skip), left = n - 1 - k;
            const double fade = std::min(1.0, std::min(k, left) / 960.0);
            worst = std::max(worst, std::fabs(got - peak * fade * std::sin(2 * pi * (c ? 554.37 : 440.0) * k / 48000.0)));
            top = std::max(top, std::fabs(got));
        }
    CHECK(noise == 0);
    CHECK(worst < peak * 2e-4);                 // includes the rounded frequency over the whole length
    CHECK(top > peak * 0.99 && top <= peak + 1);
}

static void TestToneGenerator()
{
    for (INT32 db : {-12, -13, -24, -60})
        for (UINT32 ms : {100u, 1510u, 5000u})
        {
            const StereoTone t(ms, db);
            std::vector<int32_t> pcm((t.Frames() + 1920) * 2);
            t.Fill(pcm.data(), 0, t.Frames() + 1920);
            CheckPcm(pcm, 0, ms, db);
            std::vector<int32_t> part(960 * 2);     // any chunk gives the same samples
            t.Fill(part.data(), 960, 960);
            CHECK(!memcmp(part.data(), pcm.data() + 960 * 2, 960 * 8));
        }
    CHECK(StereoTone(100, 0).Peak() == StereoTone(100, -12).Peak() && StereoTone(100, 1000).Peak() < 0.2512 * 2147483648.0);
    CHECK(StereoTone(100, -2147483647 - 1).Peak() == StereoTone(100, -60).Peak());
    CHECK(StereoTone(1, -24).Frames() == 4800 && StereoTone(0xFFFFFFFF, -24).Frames() == 240000);
}

struct SmmuCase { UINT32 Offset, Value, Blocker; };
static const SmmuCase kSmmuCases[] = {
    {0x96000, 0x000000E1, EPIAP_SMMU_STAGE1_ON},  {0x96058, 0x00000402, EPIAP_SMMU_CB_FAULT}, {0x00048, 2, EPIAP_SMMU_GLOBAL_FAULT},
    {0x00000, 0x00200403, EPIAP_SMMU_BYPASS},     {0x00C5C, 0x00010016, EPIAP_SMMU_TYPE},     {0x00C5C, 0x00020016, EPIAP_SMMU_TYPE},
    {0x00C5C, 0x00000017, EPIAP_SMMU_BANK},       {0x0085C, 0x00001801, EPIAP_SMMU_SMR | EPIAP_SMMU_MATCH},
    {0x0085C, 0x80011801, EPIAP_SMMU_SMR},        {0x00800, 0x800F1800, EPIAP_SMMU_MATCH},    // a second entry covers the SID
    {0x00024, 0x5000003D, EPIAP_SMMU_LAYOUT},     {0x00024, 0x60000016, EPIAP_SMMU_LAYOUT},   {0x00020, 0x4C017E17, EPIAP_SMMU_LAYOUT},
};

static void TestSmmu()
{
    Fixture f;
    CHECK(Request(IOCTL_EPIAUDIO_CHECK_SMMU, &smmu) == STATUS_SUCCESS && smmu.Header.Overall == 0);
    CHECK(smmu.Smmu.SafeToMap && !smmu.Smmu.Blockers && smmu.Smmu.Matches == 1 && smmu.Smmu.Smr23 == 0x80001801 &&
          smmu.Smmu.S2cr23 == 0x16 && smmu.Smmu.Cb22Read && smmu.Smmu.Cb22Sctlr == 0xE0 && smmu.Smmu.Cb22Fsr == 0x400);
    for (const SmmuCase& c : kSmmuCases)
    {
        const auto saved = f.P.Smmu;
        f.P.Smmu[c.Offset] = c.Value;
        CHECK(Request(IOCTL_EPIAUDIO_CHECK_SMMU, &smmu) == STATUS_SUCCESS && smmu.Header.Overall == STATUS_ACCESS_DENIED);
        CHECK(!smmu.Smmu.SafeToMap && smmu.Smmu.Blockers == c.Blocker);
        CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_ACCESS_DENIED && tone.SmmuBefore.Blockers == c.Blocker);
        CHECK(!tone.Alloc.Ran && !tone.Glink.Acquire.Ran && !tone.Pins.Map.Ran && f.M.dsp.log.empty() && f.M.opens == 0);
        f.P.Smmu = saved;
    }
    CHECK(f.Quiet() && f.P.Resets == 0);
}

static void CheckGoodTone(Fixture& f, UINT32 profile, UINT32 ms, INT32 db)
{
    const UINT32 periods = 4 + (ms + 19) / 20 + 2;
    CHECK(tone.Header.Overall == 0 && tone.Profile == profile && tone.DurationMs == ms && tone.AmplitudeDb == db);
    CHECK(tone.PeriodsTotal == periods && tone.PeriodsWritten == periods && tone.PeriodsDone == periods && !tone.WriteErrors);
    CHECK(tone.BufferPa == kGoodPa && tone.DspAddress == (kGoodPa | 1ull << 32) && !tone.BufferKept && !g_contig);
    CHECK(f.M.dsp.mapBase == (kGoodPa | 1ull << 32) && f.M.dsp.mapSize == 0x10000 && f.M.dsp.maxPending <= 4);
    CHECK(tone.Sd1Edges && !tone.Afe.Pads[2].Edges && tone.Afe.Pads[0].Edges && !tone.SafetyReset);
    CHECK(tone.SmmuAtMap.SafeToMap && tone.SmmuMapped.SafeToMap && tone.SmmuFirstRead.SafeToMap && tone.SmmuAfter.SafeToMap);
    CHECK(f.P.AmpSeen == 3 && !f.P.AmpStoppedLate);
    for (auto& a : tone.Amp)
    {
        CHECK(a.EnableOutput.Ran && a.PowerDown.Ran && !a.PowerDown.Code);
        CHECK(a.During.AmpEngaged && (a.During.Regs[0] & 9) == 8 && !a.During.Faults && a.During.TemperatureC == 31);
        CHECK(((a.During.Regs[0] & 0x10) != 0) == (profile == EPIAP_TONE_SPEAKER));       // DCA, the boost converter
        CHECK((a.After.Regs[0] & 9) == 1 && !a.After.RefsEnabled && !a.After.Faults && a.After.VddpMillivolts > 3000);
    }
    CheckPcm(f.P.Pcm, 4 * 960, ms, db);
    CHECK(f.P.Pcm.size() == periods * 960 * 2);

    std::vector<UINT32> log;                    // without the buffers
    for (UINT32 op : f.M.dsp.log) if (op != 0x10DAB) log.push_back(op);
    const std::vector<UINT32> expected = {0x1292C, 0x100F3, 0x100EF, 0x100E5, 0x10DB3, 0x10D92, 0x10D98, tone.AdmOpenV8.Ran ? 0x1036Au : 0x10326u,
                                          0x10325, 0x10DAA, 0x10BCD, 0x10D94, 0x10327, 0x100E6, 0x100F3};
    CHECK(log == expected);
    CHECK(tone.Glink.TraceTotal <= EPIAP_TRACE_MAX && tone.Glink.Trace[tone.Glink.TraceTotal - 1].ResultOpcode == 0x100F3);
    CHECK(f.Quiet());
}

// Completes one buffer per millisecond, so that the queue fills up.
struct Pacer
{
    MockGlink& M;
    std::atomic<bool> Stop{false};
    std::atomic<int> Limit{1 << 30};
    std::thread T;
    explicit Pacer(MockGlink& m) : M(m)
    {
        M.dsp.paced = true;
        T = std::thread([this] {
            while (!Stop)
            {
                Sleep(1);
                M.Post([this] {
                    if (Limit <= 0) return;
                    for (auto& b : M.dsp.NextDone()) { Limit--; M.DeliverToHost(b); }
                });
            }
        });
    }
    ~Pacer() { Stop = true; T.join(); M.Sync(); M.dsp.paced = false; }
};

static void TestToneGood()
{
    Fixture f;
    CHECK(Tone(EPIAP_TONE_RECEIVER, 0, 0) == STATUS_SUCCESS);          // the defaults
    CheckGoodTone(f, EPIAP_TONE_RECEIVER, 1500, -24);
    CHECK(Tone(EPIAP_TONE_SPEAKER, 1, 100) == STATUS_SUCCESS);         // too short, far too loud
    CheckGoodTone(f, EPIAP_TONE_SPEAKER, 100, -12);
    CHECK(Tone(EPIAP_TONE_RECEIVER, 0xFFFFFFFF, -1000) == STATUS_SUCCESS);
    CheckGoodTone(f, EPIAP_TONE_RECEIVER, 5000, -60);
    {
        Pacer pacer(f.M);
        CHECK(Tone(EPIAP_TONE_RECEIVER, 1010, -20) == STATUS_SUCCESS);  // not a multiple of 20 ms
        CheckGoodTone(f, EPIAP_TONE_RECEIVER, 1010, -20);
        CHECK(f.M.dsp.maxPending == 4);
    }
    f.M.dsp.failOpcode[0x10326] = 3;            // V5 refused: V8
    CHECK(Tone() == STATUS_SUCCESS && tone.AdmOpenV5.Code == EPI_APR_DSP_ERROR && tone.AdmOpenV5.DspStatus == 3);
    CHECK(tone.AdmOpenV8.Ran && !tone.AdmOpenV8.Code && tone.CoppId == 6);
    CheckGoodTone(f, EPIAP_TONE_RECEIVER, 100, -24);
    f.M.dsp.failOpcode.clear();
}

static void TestToneRefused()
{
    Fixture f;
    CHECK(Tone(2) == STATUS_INVALID_PARAMETER && Tone(0, 100, -24, 8) == STATUS_INVALID_PARAMETER && Tone(0, 100, -24, 0) == STATUS_INVALID_PARAMETER);
    CHECK(Tone(0, 100, -24, sizeof(EPIAP_TONE_INPUT), sizeof(tone) - 1) == STATUS_BUFFER_TOO_SMALL);
    // At or across 4 GiB, unaligned, no memory.
    for (UINT64 pa : {0x100000000ull, 0xFFFF1000ull, 0x9ABC0800ull, 0ull})
    {
        g_contigPa = pa;
        CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == (NTSTATUS)(pa ? STATUS_INVALID_ADDRESS : STATUS_INSUFFICIENT_RESOURCES));
        CHECK(!g_contig && !tone.Glink.Acquire.Ran && !tone.Pins.Map.Ran);
    }
    g_contigPa = 0xFFFF0000;                    // the last block that fits
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == 0 && tone.DspAddress == 0x1FFFF0000ull);
    g_contigPa = kGoodPa;
    f.M.dsp.admVersion = 3;                     // another firmware
    const int resets = f.P.Resets;
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_REVISION_MISMATCH && !tone.Pins.Map.Ran && f.P.Resets == resets);
    f.M.dsp.admVersion = 4;
    CHECK(f.Quiet() && !g_contig);
}

static void TestToneSetupFailures()
{
    Fixture f;
    f.P.BottomFitted = false;
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_NO_SUCH_DEVICE && !tone.AsmOpen.Ran && !f.P.AmpSeen && f.Quiet());
    f.P.BottomFitted = true;
    f.P.PllWorks = false;
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_DEVICE_ERROR && !tone.AsmOpen.Ran && !f.P.AmpSeen && f.Quiet());
    f.P.PllWorks = true;

    f.P.OnSmmuCheck = [&](int n) { if (n == 2) f.P.Smmu[0x96000] |= 1; };      // the bank is activated in between
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_ACCESS_DENIED && tone.SmmuBefore.SafeToMap && !tone.SmmuAtMap.SafeToMap);
    CHECK(!tone.AsmMap.Ran && !Sent(0x10D92) && tone.AsmClose.Ran && !tone.AsmClose.Code && !g_contig && f.Quiet());
    f.P.OnSmmuCheck = nullptr;
    f.P.Smmu[0x96000] &= ~1u;

    // Each command refused in turn: the rest is undone and the buffer comes back.
    for (UINT32 op : {0x10DB3u, 0x10D92u, 0x10D98u, 0x10325u, 0x10DAAu})
    {
        f.M.dsp.failOpcode[op] = 7;
        CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_DEVICE_ERROR && !tone.Stream.Ran && !g_contig && f.Quiet());
        CHECK((tone.AsmClose.Ran != 0) == (op != 0x10DB3) && (tone.AsmUnmap.Ran != 0) == (op != 0x10DB3 && op != 0x10D92));
        f.M.dsp.failOpcode.clear();
    }
    f.M.dsp.failOpcode[0x10326] = f.M.dsp.failOpcode[0x1036A] = 7;
    CHECK(Tone() == STATUS_SUCCESS && tone.AdmOpenV8.DspStatus == 7 && !tone.AdmClose.Ran && !tone.Stream.Ran && !g_contig && f.Quiet());
    f.M.dsp.failOpcode.clear();

    f.M.dsp.mute[0x10D92] = 1;                  // no answer: the ADSP may have mapped the buffer
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_DEVICE_ERROR && tone.AsmMap.Code == EPI_APR_TIMEOUT);
    CHECK(!tone.Stream.Ran && TakeKept() && f.Quiet());
}

static void TestToneStreamFailures()
{
    Fixture f;
    // The ADSP faults on its first read: no tone sample may follow, and the buffer is not reused.
    f.P.OnSmmuCheck = [&](int n) { if (n == 4) f.P.Smmu[0x96058] = 0x402, f.P.Smmu[0x96060] = (UINT32)kGoodPa; };
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_DEVICE_ERROR && tone.SmmuFirstRead.Blockers == EPIAP_SMMU_CB_FAULT);
    CHECK(tone.PeriodsWritten == 4 && !f.P.PcmLoud && tone.AsmUnmap.Ran && TakeKept() && f.Quiet());
    f.P.OnSmmuCheck = nullptr;
    f.P.Smmu[0x96058] = 0x400;
    f.P.Smmu[0x96060] = 0;

    f.M.dsp.failOpcode[0x10DAB] = 2;            // buffers refused
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_DEVICE_ERROR && tone.WriteErrors && tone.LastWriteStatus == 2);
    CHECK(!g_contig && f.Quiet());
    f.M.dsp.failOpcode.clear();

    {
        Pacer pacer(f.M);
        pacer.Limit = 7;                        // stops in the middle of the tone
        CHECK(Tone(EPIAP_TONE_RECEIVER, 400) == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_TIMEOUT && tone.PeriodsDone == 7 && tone.PeriodsWritten == 11);
        CHECK(tone.Stream.ElapsedUs >= 1900000 && tone.Stream.ElapsedUs < 2500000 && !tone.SafetyReset && !g_contig && f.Quiet());

        pacer.Limit = 7;                        // the ADSP dies there
        std::thread crash([&] { while (pacer.Limit > 0) Sleep(1); f.M.LinkDown(); });
        CHECK(Tone(EPIAP_TONE_RECEIVER, 400) == STATUS_SUCCESS && !NT_SUCCESS(tone.Header.Overall) && tone.Glink.Disconnects == 1);
        crash.join();
        // The second code: the connection broke while the driver was sending the next buffer.
        CHECK(tone.Stream.Code == STATUS_DEVICE_NOT_CONNECTED || (tone.Stream.Code == STATUS_IO_DEVICE_ERROR && tone.PeriodsWritten < 11));
        CHECK(tone.Stream.ElapsedUs < 1000000 && TakeKept() && f.Quiet());
        f.M.LinkUp();
        f.M.Sync();
    }
    f.M.dsp.failOpcode[0x10D94] = 1;            // unmap refused
    CHECK(Tone() == STATUS_SUCCESS && tone.Header.Overall == STATUS_IO_DEVICE_ERROR && tone.PeriodsDone == tone.PeriodsTotal && TakeKept());
    f.M.dsp.failOpcode.clear();
    f.M.LinkDown();                             // clears the mapping of the mock
    f.M.LinkUp();
    f.M.Sync();
    CHECK(Tone() == STATUS_SUCCESS);            // everything still works
    CheckGoodTone(f, EPIAP_TONE_RECEIVER, 100, -24);
}

// With an argument only the tests whose name contains it run, so that slow ones can run side by side.
#ifndef EPIAP_FLOW_MAIN                  // wavert_engine_test.cxx includes this file for its mocks
#define EPIAP_FLOW_MAIN main
#endif
int EPIAP_FLOW_MAIN(int argc, char** argv)
{
    struct { const char* name; void (*run)(); } tests[] = {
        {"all four requests, twice", TestGood},
        {"GLINK device missing, link down", TestTransportFailures},
        {"ADSP errors, silence and crash", TestDspFailures},
        {"amplifier and bus failures", TestAmpFailures},
        {"channel close never confirmed", TestUnconfirmedClose},
        {"tone generator", TestToneGenerator},
        {"SMMU check", TestSmmu},
        {"tone: both profiles, limits, paced ADSP", TestToneGood},
        {"tone: refused before anything is sent", TestToneRefused},
        {"tone: failures on the way in", TestToneSetupFailures},
        {"tone: failures while playing", TestToneStreamFailures},
    };
    int ran = 0;
    for (auto& t : tests)
    {
        if (argc > 1 && !strstr(t.name, argv[1])) continue;
        printf("%s\n", t.name);
        fflush(stdout);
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
