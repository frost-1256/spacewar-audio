// SPDX-License-Identifier: MIT
// Host tests for src/epi_q6apr.* and epi_glink.* (Akatsuki Project). Never touches device hardware.
//
// The real sources are compiled into this file: the APR engine, and the GLINK client on top of a small shim of the
// kernel primitives it uses. Below them sit a mock GLINK provider, which follows the behaviour read from
// qcglink7325.sys, and a mock ADSP, which decodes raw bytes at literal offsets (not through the structs under test).
//
// Build (x64 developer prompt, or after H:\BuildEnv\SetupBuildEnv.cmd amd64 with the um/ucrt paths added):
//   clang-cl /nologo /EHsc /W4 /WX /std:c++17 q6apr_test.cxx /Fe:q6apr_test.exe

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define WIN32_NO_STATUS
#include <windows.h>
#undef WIN32_NO_STATUS
#include <ntstatus.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ---------------------------------------------------------------------------------------------------------------
// Shim: user-mode versions of the kernel primitives used by epi_glink.cxx
// ---------------------------------------------------------------------------------------------------------------
#define EPI_GLINK_HOST_SHIM
typedef LONG NTSTATUS;
typedef UCHAR KIRQL;
#define NT_SUCCESS(s)               ((NTSTATUS)(s) >= 0)
#define NT_ASSERT(x)                ((void)(x))
#define APC_LEVEL                   1
#define DISPATCH_LEVEL              2
#define IO_NO_INCREMENT             0
#define DPFLTR_IHVDRIVER_ID         0
#define DPFLTR_WARNING_LEVEL        0
#define POOL_FLAG_NON_PAGED         0x40
#define OBJ_KERNEL_HANDLE           0x200
enum { Executive, KernelMode, NotificationEvent, SynchronizationEvent, WaitAny };

static thread_local KIRQL t_irql = 0;       // the mock provider raises it around callbacks that run at DISPATCH_LEVEL
static KIRQL KeGetCurrentIrql() { return t_irql; }
static std::atomic<long> g_poolCount{0};
static std::atomic<int>  g_irqlViolations{0};
static bool g_verbose = false;

struct KEVENT { HANDLE h = nullptr; ~KEVENT() { if (h) CloseHandle(h); } };
static void KeInitializeEvent(KEVENT* e, int type, BOOLEAN state)
{
    if (e->h) CloseHandle(e->h);
    e->h = CreateEventW(nullptr, type == NotificationEvent, state, nullptr);
}
static LONG KeSetEvent(KEVENT* e, int, BOOLEAN) { SetEvent(e->h); return 0; }
static void KeClearEvent(KEVENT* e) { ResetEvent(e->h); }
static LONG KeReadStateEvent(KEVENT* e) { return WaitForSingleObject(e->h, 0) == WAIT_OBJECT_0; }   // notification events only
static DWORD ToMs(const LARGE_INTEGER* t) { return t ? (DWORD)(-t->QuadPart / 10000) : INFINITE; }
static void CheckPassive() { if (t_irql > APC_LEVEL) g_irqlViolations++; }
static NTSTATUS KeWaitForSingleObject(void* o, int, int, BOOLEAN, LARGE_INTEGER* t)
{
    CheckPassive();
    return WaitForSingleObject(((KEVENT*)o)->h, ToMs(t)) == WAIT_OBJECT_0 ? STATUS_SUCCESS : STATUS_TIMEOUT;
}
static NTSTATUS KeWaitForMultipleObjects(ULONG n, void** o, int, int, int, BOOLEAN, LARGE_INTEGER* t, void*)
{
    CheckPassive();
    HANDLE h[4];
    for (ULONG i = 0; i < n; i++) h[i] = ((KEVENT*)o[i])->h;
    DWORD r = WaitForMultipleObjects(n, h, FALSE, ToMs(t));
    return r < WAIT_OBJECT_0 + n ? (NTSTATUS)(STATUS_WAIT_0 + (r - WAIT_OBJECT_0)) : STATUS_TIMEOUT;
}
static void KeDelayExecutionThread(int, BOOLEAN, LARGE_INTEGER* t) { CheckPassive(); Sleep(ToMs(t)); }

struct EX_RUNDOWN_REF { std::mutex* m; std::condition_variable* cv; long refs; bool down; };
static void ExInitializeRundownProtection(EX_RUNDOWN_REF* r)
{
    if (!r->m) { r->m = new std::mutex; r->cv = new std::condition_variable; }
    r->refs = 0;
    r->down = false;
}
static void ExReInitializeRundownProtection(EX_RUNDOWN_REF* r) { std::lock_guard<std::mutex> l(*r->m); r->refs = 0; r->down = false; }
static BOOLEAN ExAcquireRundownProtection(EX_RUNDOWN_REF* r)
{
    std::lock_guard<std::mutex> l(*r->m);
    if (r->down) return FALSE;
    r->refs++;
    return TRUE;
}
static void ExReleaseRundownProtection(EX_RUNDOWN_REF* r) { std::lock_guard<std::mutex> l(*r->m); r->refs--; r->cv->notify_all(); }
static void ExWaitForRundownProtectionRelease(EX_RUNDOWN_REF* r)
{
    CheckPassive();
    std::unique_lock<std::mutex> l(*r->m);
    r->down = true;
    r->cv->wait(l, [&] { return r->refs == 0; });
}

static void* ExAllocatePool2(ULONGLONG, size_t n, ULONG) { g_poolCount++; return calloc(1, n); }
static void ExFreePoolWithTag(void* p, ULONG) { g_poolCount--; free(p); }

struct OBJECT_ATTRIBUTES { const void* name; ULONG flags; };
#define InitializeObjectAttributes(a, b, c, d, e) ((a)->name = (b), (a)->flags = (c))
struct ThreadStart { void (*fn)(void*); void* ctx; };
static DWORD WINAPI ThreadTramp(void* p) { ThreadStart s = *(ThreadStart*)p; delete (ThreadStart*)p; s.fn(s.ctx); return 0; }
static int g_threadTypeStorage;
static int* PsThreadType = &g_threadTypeStorage;
static NTSTATUS PsCreateSystemThread(HANDLE* h, ULONG, OBJECT_ATTRIBUTES*, void*, void*, void (*fn)(void*), void* ctx)
{
    *h = CreateThread(nullptr, 0, ThreadTramp, new ThreadStart{fn, ctx}, 0, nullptr);
    return *h ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
}
static void PsTerminateSystemThread(NTSTATUS) {}
static NTSTATUS ObReferenceObjectByHandle(HANDLE h, ULONG, int, int, void** o, void*)
{
    KEVENT* t = new KEVENT;                 // a thread object is only waited on, like an event
    DuplicateHandle(GetCurrentProcess(), h, GetCurrentProcess(), &t->h, 0, FALSE, DUPLICATE_SAME_ACCESS);
    *o = t;
    return STATUS_SUCCESS;
}
static void ObDereferenceObject(void* o) { delete (KEVENT*)o; }
static void ZwClose(HANDLE h) { CloseHandle(h); }
template <class... A> static void DbgPrintEx(int, int, const char* fmt, A... a) { if (g_verbose) printf(fmt, a...); }

#include "../src/epi_q6apr.cxx"
#include "../src/epi_glink.cxx"

// ---------------------------------------------------------------------------------------------------------------
// Check helpers
// ---------------------------------------------------------------------------------------------------------------
static std::atomic<int> g_checks{0}, g_failures{0};
#define CHECK(c) do { g_checks++; if (!(c)) { g_failures++; printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static UINT16 U16(const UINT8* p) { return (UINT16)(p[0] | (p[1] << 8)); }
static UINT32 U32(const UINT8* p) { return (UINT32)p[0] | ((UINT32)p[1] << 8) | ((UINT32)p[2] << 16) | ((UINT32)p[3] << 24); }

typedef std::vector<UINT8> Bytes;
struct W                                    // little-endian byte writer
{
    Bytes b;
    W& u8(UINT32 v) { b.push_back((UINT8)v); return *this; }
    W& u16(UINT32 v) { return u8(v).u8(v >> 8); }
    W& u32(UINT32 v) { return u16(v).u16(v >> 16); }
    W& zero(size_t n) { b.insert(b.end(), n, (UINT8)0); return *this; }
};
// Expected host command header, written without the structs under test.
static W Cmd(UINT32 svc, UINT32 opcode, UINT32 size, UINT32 srcPort, UINT32 dstPort, UINT32 token = 0)
{
    W w;
    w.u16(0x0250).u16(size).u8(svc).u8(5).u16(srcPort).u8(svc).u8(4).u16(dstPort).u32(token).u32(opcode);
    return w;
}
static bool Same(const void* p, UINT32 n, const W& w)
{
    if (n == w.b.size() && !memcmp(p, w.b.data(), n)) return true;
    printf("    size %u, expected %zu\n", n, w.b.size());
    for (UINT32 i = 0; i < n && i < w.b.size(); i++)
        if (((const UINT8*)p)[i] != w.b[i]) { printf("    first difference at byte %u: %02X, expected %02X\n", i, ((const UINT8*)p)[i], w.b[i]); break; }
    return false;
}

// ---------------------------------------------------------------------------------------------------------------
// 1. Builders against literal bytes
// ---------------------------------------------------------------------------------------------------------------
static void TestBuilders()
{
    UINT8 b[256];
    const UINT32 cap = sizeof(b);
    const EPI_PCM_FORMAT s16 = {48000, 2, 16}, s32 = {48000, 2, 32}, mono = {48000, 1, 16};
    UINT32 n;

    n = EpiAprBuildSimple(b, cap, 3, 0, 0, EPI_AVCS_CMD_GET_FWK_VERSION);
    CHECK(Same(b, n, Cmd(3, 0x1292C, 20, 0, 0)));

    n = EpiAfeBuildClockSet(b, cap, EPI_AFE_CLK_PRI_MI2S_IBIT, 3072000);
    CHECK(Same(b, n, Cmd(4, 0x100F3, 68, 0, 0).u32(32).u32(0).u32(0).u32(0).u32(0x1028F).u32(0x10290).u16(20).u16(0)
                         .u32(1).u32(0x100).u32(3072000).u16(1).u16(0).u32(1)));
    n = EpiAfeBuildClockSet(b, cap, EPI_AFE_CLK_MCLK_1, 0);     // disable
    CHECK(n == 68 && U32(b + 52) == 0x300 && U32(b + 56) == 0 && U32(b + 64) == 0);

    n = EpiAfeBuildI2sConfig(b, cap, 0x1000, &s32, EPI_AFE_I2S_SD1, EPI_AFE_I2S_WS_SRC_INTERNAL);
    CHECK(Same(b, n, Cmd(4, 0x100EF, 68, 0, 0).u16(0x1000).u16(32).u32(0).u32(0).u32(0).u32(0x1020C).u32(0x1020D).u16(20).u16(0)
                         .u32(1).u16(32).u16(2).u16(1).u16(1).u32(48000).u16(0).u16(0)));
    n = EpiAfeBuildI2sConfig(b, cap, 0x1000, &s16, EPI_AFE_I2S_SD0, EPI_AFE_I2S_WS_SRC_EXTERNAL);
    CHECK(n == 68 && U16(b + 52) == 16 && U16(b + 54) == 1 && U16(b + 58) == 0);

    n = EpiAfeBuildPortCmd(b, cap, 0x1000, EPI_AFE_PORT_CMD_DEVICE_START);
    CHECK(Same(b, n, Cmd(4, 0x100E5, 24, 0, 0).u16(0x1000).u16(0)));
    n = EpiAfeBuildPortCmd(b, cap, 0x1000, EPI_AFE_PORT_CMD_DEVICE_STOP);
    CHECK(Same(b, n, Cmd(4, 0x100E6, 24, 0, 0).u16(0x1000).u16(0)));

    n = EpiAdmBuildOpen(b, cap, 0x1000, &s32, EPI_ADM_TOPOLOGY_NULL_COPP);
    CHECK(Same(b, n, Cmd(8, 0x10326, 48, 0x1000, 0x1000).u16(0).u16(1).u16(0x1000).u16(0xFFFF).u32(0x10312).u16(2).u16(32)
                         .u32(48000).u8(1).u8(2).zero(6)));
    n = EpiAdmBuildOpen(b, cap, 0x1000, &mono, EPI_ADM_TOPOLOGY_NULL_COPP);
    CHECK(n == 48 && U16(b + 32) == 1 && b[40] == 3 && b[41] == 0);
    n = EpiAdmBuildOpenV8(b, cap, 0x1000, &s32, EPI_ADM_TOPOLOGY_NULL_COPP);
    CHECK(Same(b, n, Cmd(8, 0x1036A, 48, 0x1000, 0x1000).u16(0).u16(1).u32(0x10312).u16(0x1000).u16(0xFFFF).u16(0xFFFF).u16(0)
                         .u16(2).u16(32).u32(48000).u8(1).u8(2).zero(2)));
    n = EpiAdmBuildOpenV8(b, cap, 0x1000, &mono, EPI_ADM_TOPOLOGY_NULL_COPP);
    CHECK(n == 48 && U16(b + 36) == 1 && b[44] == 3 && !EpiAdmBuildOpenV8(b, 47, 0x1000, &s32, 1));
    UINT16 copps[3] = {5, 6, 7};
    n = EpiAdmBuildMatrixMap(b, cap, 1, copps, 1);
    CHECK(Same(b, n, Cmd(8, 0x10325, 36, 0, 0).u32(0).u32(1).u16(1).u16(1).u16(5).u16(0)));
    n = EpiAdmBuildMatrixMap(b, cap, 2, copps, 3);
    CHECK(Same(b, n, Cmd(8, 0x10325, 40, 0, 0).u32(0).u32(1).u16(2).u16(3).u16(5).u16(6).u16(7).u16(0)));
    n = EpiAdmBuildClose(b, cap, 0x1000, 5);
    CHECK(Same(b, n, Cmd(8, 0x10327, 20, 0x1000, 5)));

    EPI_ASM_MAP_REGION rg[2] = {{0x80000000, 1, 0x4000}, {0x80010000, 1, 0x1000}};
    n = EpiAsmBuildMapRegions(b, cap, rg, 2);
    CHECK(Same(b, n, Cmd(7, 0x10D92, 52, 0, 0).u16(3).u16(2).u32(0).u32(0x80000000).u32(1).u32(0x4000).u32(0x80010000).u32(1).u32(0x1000)));
    n = EpiAsmBuildUnmapRegions(b, cap, 0xCAFE);
    CHECK(Same(b, n, Cmd(7, 0x10D94, 24, 0, 0).u32(0xCAFE)));
    n = EpiAsmBuildOpenWrite(b, cap, 1, 1, 32, TRUE);
    CHECK(Same(b, n, Cmd(7, 0x10DB3, 36, 0x101, 0x101).u32(0).u16(0).u16(32).u32(0x10C68).u32(0x13222)));
    n = EpiAsmBuildOpenWrite(b, cap, 1, 1, 16, FALSE);
    CHECK(n == 36 && U32(b + 32) == 0x1320C);
    n = EpiAsmBuildPcmFormat(b, cap, 1, 1, &s16, FALSE);
    CHECK(Same(b, n, Cmd(7, 0x10D98, 48, 0x101, 0x101).u32(24).u16(2).u16(16).u32(48000).u16(1).u16(16).u8(1).u8(2).zero(6).u16(0).u16(0)));
    n = EpiAsmBuildPcmFormat(b, cap, 1, 1, &s32, TRUE);
    CHECK(Same(b, n, Cmd(7, 0x10D98, 72, 0x101, 0x101).u32(48).u16(2).u16(32).u32(48000).u16(1).u16(32).u16(0).u16(0).u8(1).u8(2).zero(30)));
    n = EpiAsmBuildRun(b, cap, 1, 1);
    CHECK(Same(b, n, Cmd(7, 0x10DAA, 32, 0x101, 0x101).u32(0).u32(0).u32(0)));
    n = EpiAsmBuildWrite(b, cap, 1, 1, 0xCAFE, 0x180002000ull, 0x800, 9);
    CHECK(Same(b, n, Cmd(7, 0x10DAB, 52, 0x101, 0x101, 9).u32(0x80002000).u32(1).u32(0xCAFE).u32(0x800).u32(9).u32(0).u32(0).u32(0)));

    // The microphones: WCD938X_MIC_SPEC.md, sections 4.2 and 7
    n = EpiAfeBuildHwVote(b, cap, 3);
    CHECK(Same(b, n, Cmd(4, 0x100F4, 32, 0, 0).u32(3).u8('L').u8('P').u8('A').u8('S').u8('S').u8('_').u8('H').u8(0)));
    n = EpiAfeBuildHwVote(b, cap, 4);
    CHECK(Same(b, n, Cmd(4, 0x100F4, 32, 0, 0).u32(4).u8('L').u8('P').u8('A').u8('S').u8('S').u8('_').u8('H').u8(0)));
    n = EpiAfeBuildHwDevote(b, cap, 4, 0x12345678);
    CHECK(Same(b, n, Cmd(4, 0x100F6, 28, 0, 0).u32(4).u32(0x12345678)));
    for (UINT32 clock : {0x30Cu, 0x30Du})
    {
        n = EpiAfeBuildClockSet(b, cap, clock, EPI_SPACEWAR_MIC_CLK_HZ);
        CHECK(Same(b, n, Cmd(4, 0x100F3, 68, 0, 0).u32(32).u32(0).u32(0).u32(0).u32(0x1028F).u32(0x10290).u16(20).u16(0)
                             .u32(1).u32(clock).u32(19200000).u16(1).u16(0).u32(1)));
        n = EpiAfeBuildClockSet(b, cap, clock, 0);
        CHECK(Same(b, n, Cmd(4, 0x100F3, 68, 0, 0).u32(32).u32(0).u32(0).u32(0).u32(0x1028F).u32(0x10290).u16(20).u16(0)
                             .u32(1).u32(clock).u32(0).u16(1).u16(0).u32(0)));
    }
    n = EpiAfeBuildCodecDmaConfig(b, cap, EPI_SPACEWAR_MIC_PORT, &mono, EPI_SPACEWAR_MIC_MASK_MONO);
    CHECK(Same(b, n, Cmd(4, 0x100EF, 64, 0, 0).u16(0xB037).u16(28).u32(0).u32(0).u32(0).u32(0x1020C).u32(0x102B8).u16(16).u16(0)
                         .u32(1).u32(48000).u16(16).u16(0).u16(1).u16(0x0002)));
    n = EpiAfeBuildCodecDmaConfig(b, cap, EPI_SPACEWAR_MIC_PORT, &s16, EPI_SPACEWAR_MIC_MASK_STEREO);
    CHECK(Same(b, n, Cmd(4, 0x100EF, 64, 0, 0).u16(0xB037).u16(28).u32(0).u32(0).u32(0).u32(0x1020C).u32(0x102B8).u16(16).u16(0)
                         .u32(1).u32(48000).u16(16).u16(0).u16(2).u16(0x0006)));
    n = EpiAfeBuildPortCmd(b, cap, EPI_SPACEWAR_MIC_PORT, EPI_AFE_PORT_CMD_DEVICE_START);
    CHECK(Same(b, n, Cmd(4, 0x100E5, 24, 0, 0).u16(0xB037).u16(0)));
    n = EpiAfeBuildPortCmd(b, cap, EPI_SPACEWAR_MIC_PORT, EPI_AFE_PORT_CMD_DEVICE_STOP);
    CHECK(Same(b, n, Cmd(4, 0x100E6, 24, 0, 0).u16(0xB037).u16(0)));

    n = EpiAdmBuildOpen(b, cap, EPI_SPACEWAR_MIC_PORT, &mono, EPI_ADM_TOPOLOGY_NULL_COPP, EPI_ADM_PATH_LIVE_REC);
    CHECK(Same(b, n, Cmd(8, 0x10326, 48, 0xB037, 0xB037).u16(0).u16(2).u16(0xB037).u16(0xFFFF).u32(0x10312).u16(1).u16(16)
                         .u32(48000).u8(3).zero(7)));
    n = EpiAdmBuildOpen(b, cap, EPI_SPACEWAR_MIC_PORT, &s16, EPI_ADM_TOPOLOGY_NULL_COPP, EPI_ADM_PATH_LIVE_REC);
    CHECK(Same(b, n, Cmd(8, 0x10326, 48, 0xB037, 0xB037).u16(0).u16(2).u16(0xB037).u16(0xFFFF).u32(0x10312).u16(2).u16(16)
                         .u32(48000).u8(1).u8(2).zero(6)));
    n = EpiAdmBuildOpenV8(b, cap, EPI_SPACEWAR_MIC_PORT, &s16, EPI_ADM_TOPOLOGY_NULL_COPP, EPI_ADM_PATH_LIVE_REC);
    CHECK(Same(b, n, Cmd(8, 0x1036A, 48, 0xB037, 0xB037).u16(0).u16(2).u32(0x10312).u16(0xB037).u16(0xFFFF).u16(0xFFFF).u16(0)
                         .u16(2).u16(16).u32(48000).u8(1).u8(2).zero(2)));
    n = EpiAdmBuildMatrixMap(b, cap, 2, copps, 1, EPI_ADM_MATRIX_ID_AUDIO_TX);
    CHECK(Same(b, n, Cmd(8, 0x10325, 36, 0, 0).u32(1).u32(1).u16(2).u16(1).u16(5).u16(0)));
    n = EpiAdmBuildClose(b, cap, EPI_SPACEWAR_MIC_PORT, 5);
    CHECK(Same(b, n, Cmd(8, 0x10327, 20, 0xB037, 5)));

    n = EpiAsmBuildOpenRead(b, cap, 2, 1, 16);
    CHECK(Same(b, n, Cmd(7, 0x10DB4, 40, 0x201, 0x201).u32(0).u32(0).u32(0x10C68).u32(0x13222).u16(16).u16(0)));
    n = EpiAsmBuildPcmEncoder(b, cap, 2, 1, &mono);
    CHECK(Same(b, n, Cmd(7, 0x10C10, 84, 0x201, 0x201).u32(0x10DA3).u32(56).u32(0).u32(48).u16(1).u16(16).u32(48000).u16(1).u16(16)
                         .u16(0).u16(0).u8(3).zero(31)));
    n = EpiAsmBuildPcmEncoder(b, cap, 2, 1, &s16);
    CHECK(Same(b, n, Cmd(7, 0x10C10, 84, 0x201, 0x201).u32(0x10DA3).u32(56).u32(0).u32(48).u16(2).u16(16).u32(48000).u16(1).u16(16)
                         .u16(0).u16(0).u8(1).u8(2).zero(30)));
    n = EpiAsmBuildRead(b, cap, 2, 1, 0xCAFE, 0x19ABC1000ull, 1920, 9);
    CHECK(Same(b, n, Cmd(7, 0x10DAC, 40, 0x201, 0x201, 9).u32(0x9ABC1000).u32(1).u32(0xCAFE).u32(1920).u32(9)));

    CHECK(!EpiAfeBuildHwVote(b, 31, 3) && !EpiAfeBuildHwDevote(b, 27, 3, 1) && !EpiAfeBuildHwDevote(b, cap, 3, 0));
    CHECK(!EpiAfeBuildCodecDmaConfig(b, 63, 0xB037, &mono, 2) && !EpiAfeBuildCodecDmaConfig(b, cap, 0xB037, &mono, 6) &&
          !EpiAfeBuildCodecDmaConfig(b, cap, 0xB037, &s16, 2) && !EpiAfeBuildCodecDmaConfig(b, cap, 0xB037, &mono, 0));
    CHECK(!EpiAsmBuildOpenRead(b, 39, 2, 1, 16) && !EpiAsmBuildOpenRead(b, cap, 0, 1, 16) && !EpiAsmBuildOpenRead(b, cap, 2, 1, 24) &&
          !EpiAsmBuildPcmEncoder(b, 83, 2, 1, &mono));
    CHECK(!EpiAsmBuildRead(b, 39, 2, 1, 1, 0x1000, 960, 0) && !EpiAsmBuildRead(b, cap, 2, 1, 1, 0x1010, 960, 0) &&
          !EpiAsmBuildRead(b, cap, 2, 1, 1, 0x1000, 968, 0) && !EpiAsmBuildRead(b, cap, 2, 1, 1, 0x1000, 0, 0) &&
          !EpiAsmBuildRead(b, cap, 2, 1, 1, 0x1000, 960, 0x80000000u));

    // Rejected arguments
    EPI_PCM_FORMAT bad = {48000, 2, 24};
    CHECK(!EpiAfeBuildI2sConfig(b, cap, 0x1000, &bad, 2, 1) && !EpiAfeBuildI2sConfig(b, cap, 0x1000, &s32, 0, 1) &&
          !EpiAfeBuildI2sConfig(b, cap, 0x1000, &s32, 5, 1) && !EpiAfeBuildI2sConfig(b, 67, 0x1000, &s32, 2, 1));
    CHECK(!EpiAdmBuildMatrixMap(b, cap, 1, copps, 0) && !EpiAdmBuildMatrixMap(b, cap, 1, copps, 9));
    rg[1].SizeBytes = 0x800;
    CHECK(!EpiAsmBuildMapRegions(b, cap, rg, 2) && !EpiAsmBuildMapRegions(b, cap, rg, 9));
    CHECK(!EpiAsmBuildOpenWrite(b, cap, 0, 1, 16, TRUE) && !EpiAsmBuildOpenWrite(b, cap, 9, 1, 16, TRUE));
    CHECK(!EpiAsmBuildWrite(b, cap, 1, 1, 1, 0x1000, 0x100, 0x80000000u));

    // Spacewar speaker constants
    const EPI_PCM_FORMAT spk = EPI_SPACEWAR_SPK_FORMAT;
    CHECK(spk.SampleRate == 48000 && spk.Channels == 2 && spk.BitsPerSample == 32);
    CHECK(EPI_SPACEWAR_SPK_SD_LINE == 2 && EPI_SPACEWAR_SPK_PORT == 0x1000);
    CHECK(EpiAfeI2sBitClock(&spk) == EPI_SPACEWAR_SPK_BCLK_HZ && EpiAfeI2sBitClock(&spk) == 64 * 48000);
    CHECK(EpiAfeI2sBitClock(&s16) == 1536000);
}

// ---------------------------------------------------------------------------------------------------------------
// 2. Parsers against damaged input
// ---------------------------------------------------------------------------------------------------------------
static Bytes Rsp(UINT32 svc, UINT32 opcode, UINT32 token, const Bytes& payload, UINT32 dstPort = 0, UINT32 type = 1)
{
    W w;
    w.u16((type << 8) | 0x50).u16((UINT32)(20 + payload.size())).u8(svc).u8(4).u16(0).u8(svc).u8(5).u16(dstPort).u32(token).u32(opcode);
    w.b.insert(w.b.end(), payload.begin(), payload.end());
    return w.b;
}

static void TestParsers()
{
    EPI_APR_MSG m;
    Bytes ok = Rsp(4, EPI_APR_BASIC_RSP_RESULT, 1, W().u32(0x100E5).u32(0).b);
    CHECK(EpiAprParse(ok.data(), ok.size(), &m) && m.PayloadSize == 8 && m.Payload == ok.data() + 20);
    for (size_t n = 0; n < ok.size(); n++) CHECK(!EpiAprParse(ok.data(), n, &m));       // every truncation
    Bytes padded = ok;
    padded.resize(ok.size() + 4);
    CHECK(EpiAprParse(padded.data(), padded.size(), &m) && m.PayloadSize == 8);         // transport padding
    Bytes x = ok; x[0] = 0x40; CHECK(!EpiAprParse(x.data(), x.size(), &m));             // header too short
    x = ok; x[0] = 0x60; CHECK(EpiAprParse(x.data(), x.size(), &m) && m.PayloadSize == 4);  // extended header
    x = ok; x[0] = 0xF0; CHECK(!EpiAprParse(x.data(), x.size(), &m));                   // header longer than the packet
    x = ok; x[0] = 0x52; CHECK(!EpiAprParse(x.data(), x.size(), &m));                   // unknown version
    x = ok; x[2] = 19;   CHECK(!EpiAprParse(x.data(), x.size(), &m));
    x = ok; x[5] = 3;    CHECK(!EpiAprParse(x.data(), x.size(), &m));                   // not from the ADSP
    x = ok; x[9] = 4;    CHECK(!EpiAprParse(x.data(), x.size(), &m));                   // not for APPS
    x = ok; x[4] = 0x17; CHECK(!EpiAprParse(x.data(), x.size(), &m));

    EPI_Q6CORE_VERSION v;
    Bytes f = W().u32(2).u32(9).u32(0).u32(1).u32(2).u32(4).u32(6).u32(0).u32(7).u32(2).u32(5).b;
    CHECK(EpiCoreParseFwkVersion(f.data(), (UINT32)f.size(), &v) && v.Major == 2 && v.Minor == 9 && v.SubBranch == 1);
    CHECK(EpiCoreServiceVersion(&v, 7) == 2 && EpiCoreServiceVersion(&v, 4) == 6 && EpiCoreServiceVersion(&v, 8) == 0);
    for (UINT32 n = 0; n < f.size(); n++) CHECK(!EpiCoreParseFwkVersion(f.data(), n, &v));
    f[16] = 0xFF; f[19] = 0xFF;                                                         // absurd service count
    CHECK(!EpiCoreParseFwkVersion(f.data(), (UINT32)f.size(), &v));
    Bytes g = W().u32(0x1234).u32(1).u32(8).u32(3).b;
    CHECK(EpiCoreParseVersions(g.data(), (UINT32)g.size(), &v) && v.BuildId == 0x1234 && EpiCoreServiceVersion(&v, 8) == 3);
    for (UINT32 n = 0; n < g.size(); n++) CHECK(!EpiCoreParseVersions(g.data(), n, &v));
}

// ---------------------------------------------------------------------------------------------------------------
// Mock ADSP: a strict state machine over raw bytes
// ---------------------------------------------------------------------------------------------------------------
struct MockDsp
{
    enum { DSP_EFAILED = 1, DSP_EBADPARAM = 2, DSP_EUNSUPPORTED = 3, DSP_EALREADY = 9 };
    bool   fwkSupported = true;
    UINT32 asmVersion = 2, admVersion = 4;
    bool   paced = false;                   // the test completes each buffer with NextDone()
    std::function<void(UINT64, UINT32)> onRead;     // a buffer is read: at its completion, as late as possible
    std::map<UINT32, UINT32> failOpcode;    // opcode -> status
    std::map<UINT32, int>    mute;          // opcode -> number of requests to leave unanswered
    int    failCommand = 0, muteCommand = 0;    // the n-th command from now, whatever it is
    int    failMic = 0;                         // the n-th command of the microphones from now
    static bool OfMic(UINT32 op, const UINT8* p, const UINT8* d)    // buffers do not count
    {
        if (op == 0x100F4 || op == 0x100F6 || op == 0x10DB4 || op == 0x10C10) return true;
        if (op == 0x100F3) return U32(d + 32) == 0x30C || U32(d + 32) == 0x30D;
        if (op == 0x100EF || op == 0x100E5 || op == 0x100E6) return U16(d) == 0xB037;
        if (op == 0x10326 || op == 0x1036A || op == 0x10327) return U16(p + 6) == 0xB037;
        if (op == 0x10325) return U32(d) == 1;
        if (op == 0x10DAA || op == 0x10BCD) return U16(p + 10) == 0x201;
        return op == 0x10D92 && U32(d + 8) >> 16 == 0x9BCD;     // kMicPa of the duplex test
    }

    // Capture. onWrite may change the answer; it stores the samples itself.
    struct ReadReply { UINT32 token; UINT64 address; UINT32 size, status, handle, bytes, offset, flags; UINT64 time; bool drop; };
    std::function<void(ReadReply&)> onWrite;
    std::map<UINT32, UINT32> votes;         // block -> handle
    std::map<UINT32, UINT32> clocks;        // 0x30C, 0x30D -> Hz
    bool   micConfig = false, micStarted = false;
    UINT16 micMask = 0, micChannels = 0, readChannels = 0;
    UINT64 readTime = 5000000;
    // Session 2, beside the playback session below.
    bool   reading = false, readFmt = false, readRunning = false;
    int    readCopp = -1, readRouted = -1;
    std::vector<std::pair<UINT32, UINT32>> pendingReads;        // token, address lsw
    UINT32 lastReadSize = 0;
    size_t maxPendingReads = 0;
    int    missedReads = 0;
    std::vector<UINT32> rejected;           // opcodes that were answered with an error
    // Mapped memory of both. Handles are never used twice.
    struct Region { UINT64 base; UINT32 size; };
    std::map<UINT32, Region> maps;
    UINT32 nextHandle = 0xCAFE0001;
    const Region* Find(UINT32 handle, UINT64 a, UINT32 len) const
    {
        auto m = maps.find(handle);
        return m != maps.end() && len && a >= m->second.base && a + len <= m->second.base + m->second.size ? &m->second : nullptr;
    }
    bool   LpassOn() const { return votes.size() == 2 && clocks.size() == 2; }

    UINT32 bclk = 0;
    bool   i2s = false, started = false;
    UINT16 i2sBits = 0, i2sSdLine = 0;
    int    copp = -1, sessionRouted = -1, session = -1;
    UINT32 openFmt = 0;
    UINT64 mapBase = 0;                     // the last one mapped
    UINT32 mapSize = 0;
    bool   haveFmt = false, running = false;
    UINT64 pcmBytes = 0;
    std::vector<UINT32> log;                // accepted opcodes, in order
    std::vector<std::pair<UINT32, UINT32>> pendingWrites;       // token, address lsw: written before RUN, or paced
    UINT32 lastWriteSize = 0;
    size_t maxPending = 0;

    std::vector<Bytes> NextDone()           // paced mode
    {
        std::vector<Bytes> out;
        if (running && !pendingWrites.empty())
        {
            const auto w = pendingWrites.front();
            pendingWrites.erase(pendingWrites.begin());
            out.push_back(WriteDone(w.first, w.second));
        }
        if (readRunning && pendingReads.empty()) missedReads++;         // the samples are lost
        if (readRunning && !pendingReads.empty())
        {
            const auto r = pendingReads.front();
            pendingReads.erase(pendingReads.begin());
            for (auto& b : ReadDone(r.first, r.second)) out.push_back(b);
        }
        return out;
    }
    UINT32 readHandle = 0, writeHandle = 0;         // of the last buffer in each direction
    std::vector<Bytes> ReadDone(UINT32 token, UINT32 lsw)
    {
        ReadReply r = {token, 1ull << 32 | lsw, lastReadSize, 0, readHandle, lastReadSize, 0, 0x80000000u, readTime, false};
        if (onWrite) onWrite(r);
        if (r.drop) return {};
        const UINT32 frames = r.bytes / (2u * readChannels);
        readTime += (UINT64)frames * 1000000 / 48000;
        return {Rsp(7, 0x10D9A, r.token, W().u32(r.status).u32((UINT32)r.address).u32((UINT32)(r.address >> 32)).u32(r.handle).u32(r.bytes)
                    .u32(r.offset).u32((UINT32)r.time).u32((UINT32)(r.time >> 32)).u32(r.flags).u32(frames).u32(r.token).b,
                    0x201, 0)};
    }

    void Reset()
    {
        MockDsp fresh;
        fresh.fwkSupported = fwkSupported;
        fresh.asmVersion = asmVersion;
        fresh.admVersion = admVersion;
        fresh.paced = paced;
        fresh.onRead = onRead;
        fresh.onWrite = onWrite;
        *this = fresh;
    }

    static Bytes Basic(const UINT8* p, UINT32 status)
    {
        return Rsp(p[8], EPI_APR_BASIC_RSP_RESULT, U32(p + 12), W().u32(U32(p + 16)).u32(status).b, U16(p + 6));
    }
    Bytes WriteDone(UINT32 token, UINT32 lsw) const
    {
        const auto m = maps.find(writeHandle);
        const UINT32 msw = m == maps.end() ? 0 : (UINT32)(m->second.base >> 32);
        if (onRead) onRead((UINT64)msw << 32 | lsw, lastWriteSize);
        return Rsp(7, 0x10D99, token, W().u32(lsw).u32(msw).u32(writeHandle).u32(0).b, (UINT32)(session << 8) | 1, 0);
    }

    std::vector<Bytes> Handle(const Bytes& pkt)
    {
        const UINT8* p = pkt.data();
        const size_t n = pkt.size();
        CHECK(n >= 20 && U16(p) == 0x0250 && U16(p + 2) == n && p[4] == p[8] && p[5] == 5 && p[9] == 4);
        const UINT32 svc = p[8], op = U32(p + 16), token = U32(p + 12);
        const UINT8* d = p + 20;
        if (muteCommand && --muteCommand == 0) return {};
        if (failCommand && --failCommand == 0) return {Basic(p, DSP_EFAILED)};
        if (failMic && OfMic(op, p, d) && --failMic == 0) return {Basic(p, DSP_EFAILED)};
        auto muted = mute.find(op);
        if (muted != mute.end() && muted->second > 0) { muted->second--; return {}; }
        auto fail = failOpcode.find(op);
        if (fail != failOpcode.end()) return {Basic(p, fail->second)};

        UINT32 st = DSP_EBADPARAM;
        std::vector<Bytes> out;
        switch (op)
        {
        case 0x1292C:
            if (!fwkSupported) { st = DSP_EUNSUPPORTED; break; }
            log.push_back(op);
            return {Rsp(3, 0x1292D, token, W().u32(2).u32(9).u32(0).u32(0).u32(3).u32(4).u32(6).u32(0).u32(7).u32(asmVersion).u32(0).u32(8).u32(admVersion).u32(0).b)};
        case 0x12905:
            log.push_back(op);
            return {Rsp(3, 0x12906, token, W().u32(7).u32(2).u32(7).u32(asmVersion).u32(8).u32(2).b)};
        case 0x100F3:
            if (svc == 4 && n == 68 && U32(d) == 32 && U32(d + 16) == 0x1028F && U32(d + 20) == 0x10290 && U16(d + 24) == 20 &&
                U32(d + 28) == 1 && U32(d + 32) == 0x100)
            {
                bclk = U32(d + 44) ? U32(d + 36) : 0;
                st = (!bclk && started) ? (UINT32)DSP_EFAILED : 0;      // clock removed below a running port
            }
            // 0x30C before 0x30D, and the other way round when switching off.
            else if (svc == 4 && n == 68 && U32(d) == 32 && U32(d + 16) == 0x1028F && U32(d + 20) == 0x10290 && U16(d + 24) == 20 &&
                     U32(d + 28) == 1 && (U32(d + 32) == 0x30C || U32(d + 32) == 0x30D) && votes.size() == 2)
            {
                const UINT32 id = U32(d + 32);
                if (U32(d + 44)) { if (U32(d + 36) == 19200000 && (id == 0x30C || clocks.count(0x30C))) { clocks[id] = 19200000; st = 0; } }
                else if (id == 0x30D || !clocks.count(0x30D)) { clocks.erase(id); st = 0; }
            }
            break;
        case 0x100F4:
            if (svc == 4 && n == 32 && !memcmp(d + 4, "LPASS_H", 8) && (U32(d) == 3 || (U32(d) == 4 && votes.count(3))) && !votes.count(U32(d)))
            {
                votes[U32(d)] = 0x40000000u + U32(d);
                log.push_back(op);
                return {Rsp(4, 0x100F5, token, W().u32(votes[U32(d)]).b)};
            }
            break;
        case 0x100F6:
            if (svc == 4 && n == 28 && votes.count(U32(d)) && votes[U32(d)] == U32(d + 4) && clocks.empty() && !(U32(d) == 3 && votes.count(4)))
            {
                votes.erase(U32(d));
                st = 0;
            }
            break;
        case 0x100EF:
            if (svc == 4 && n == 68 && U16(d) == 0x1000 && U16(d + 2) == 32 && U32(d + 16) == 0x1020C && U32(d + 20) == 0x1020D &&
                U16(d + 24) == 20 && U32(d + 28) == 1 && U16(d + 36) == 1 && U16(d + 38) == 1 && U32(d + 40) == 48000)
            {
                i2sBits = U16(d + 32);
                i2sSdLine = U16(d + 34);
                i2s = true;
                st = 0;
            }
            else if (svc == 4 && n == 64 && U16(d) == 0xB037 && U16(d + 2) == 28 && !U32(d + 4) && !U32(d + 8) && !U32(d + 12) &&
                     U32(d + 16) == 0x1020C && U32(d + 20) == 0x102B8 && U16(d + 24) == 16 && U32(d + 28) == 1 && U32(d + 32) == 48000 &&
                     U16(d + 36) == 16 && !U16(d + 38) && !micStarted &&
                     ((U16(d + 40) == 1 && U16(d + 42) == 2) || (U16(d + 40) == 2 && U16(d + 42) == 6)))
            {
                micChannels = U16(d + 40);
                micMask = U16(d + 42);
                micConfig = true;
                st = 0;
            }
            break;
        case 0x100E5:
            if (svc == 4 && n == 24 && U16(d) == 0x1000)
            {
                st = (i2s && !started && bclk == 48000u * 2 * i2sBits) ? 0 : (UINT32)DSP_EFAILED;
                if (!st) started = true;
            }
            else if (svc == 4 && n == 24 && U16(d) == 0xB037)
            {
                st = micConfig && !micStarted && LpassOn() ? 0 : (UINT32)DSP_EFAILED;
                if (!st) micStarted = true;
            }
            break;
        case 0x100E6:
            if (svc == 4 && n == 24 && U16(d) == 0x1000) { st = started ? 0 : (UINT32)DSP_EALREADY; started = false; }
            else if (svc == 4 && n == 24 && U16(d) == 0xB037) { st = micStarted ? 0 : (UINT32)DSP_EALREADY; micStarted = micConfig = false; }
            break;
        case 0x10DB4:
            if (svc == 7 && n == 40 && !reading && U16(p + 6) == 0x201 && U16(p + 10) == 0x201 && !U32(d) && !U32(d + 4) &&
                U32(d + 8) == 0x10C68 && U32(d + 12) == 0x13222 && U16(d + 16) == 16 && !U16(d + 18))
            {
                reading = true;
                st = 0;
            }
            break;
        case 0x10C10:
            if (svc == 7 && n == 84 && reading && U16(p + 10) == 0x201 && U32(d) == 0x10DA3 && U32(d + 4) == 56 && !U32(d + 8) &&
                U32(d + 12) == 48 && U16(d + 16) >= 1 && U16(d + 16) <= 2 && U16(d + 18) == 16 && U32(d + 20) == 48000 && U16(d + 24) == 1 &&
                U16(d + 26) == 16 && !U32(d + 28) && (U16(d + 16) == 1 ? d[32] == 3 && !d[33] : d[32] == 1 && d[33] == 2))
            {
                readChannels = U16(d + 16);
                readFmt = true;
                st = 0;
            }
            break;
        case 0x10D92:
            if (svc == 7 && n == 40 && U16(d) == 3 && U16(d + 2) == 1 && !(U32(d + 8) & 0xFFF) && !(U32(d + 16) & 0xFFF))
            {
                mapBase = ((UINT64)U32(d + 12) << 32) | U32(d + 8);
                mapSize = U32(d + 16);
                const UINT32 handle = nextHandle++;
                maps[handle] = {mapBase, mapSize};
                log.push_back(op);
                return {Rsp(7, 0x10D93, token, W().u32(handle).b)};
            }
            break;
        case 0x10D94:
            if (svc == 7 && n == 24 && maps.erase(U32(d))) st = 0;
            break;
        case 0x10DB3:
            if (svc == 7 && n == 36 && session < 0 && U16(p + 6) == U16(p + 10))
            {
                session = U16(p + 10) >> 8;
                openFmt = U32(d + 12);
                st = openFmt == (asmVersion >= 2 ? 0x13222u : 0x1320Cu) ? 0 : (UINT32)DSP_EUNSUPPORTED;
            }
            break;
        case 0x10D98:
            if (svc == 7 && U16(p + 10) >> 8 == session && n == (openFmt == 0x13222 ? 72u : 48u) && U32(d) == n - 24 &&
                U16(d + 4) == 2 && U32(d + 8) == 48000 && U16(d + 12) == 1 && U16(d + 6) == U16(d + 14))
            {
                haveFmt = true;
                st = 0;
            }
            break;
        case 0x10326:
            if (svc == 8 && n == 48 && U16(d + 2) == 1 && U16(d + 4) == 0x1000 && U16(d + 6) == 0xFFFF && U16(d + 12) == 2)
            {
                copp = 5;
                log.push_back(op);
                // Acknowledge first: the engine must keep waiting for the real response.
                return {Basic(p, 0), Rsp(8, 0x10329, token, W().u32(0).u16((UINT32)copp).u16(0).b, U16(p + 6))};
            }
            if (svc == 8 && n == 48 && !U16(d) && U16(d + 2) == 2 && U16(d + 4) == 0xB037 && U16(d + 6) == 0xFFFF && U16(d + 12) == micChannels &&
                U16(d + 14) == 16 && U32(d + 16) == 48000)
            {
                readCopp = 7;
                log.push_back(op);
                return {Rsp(8, 0x10329, token, W().u32(0).u16((UINT32)readCopp).u16(0).b, U16(p + 6))};
            }
            break;
        case 0x1036A:
            if (svc == 8 && n == 48 && U16(d + 2) == 1 && U16(d + 8) == 0x1000 && U16(d + 10) == 0xFFFF && U16(d + 12) == 0xFFFF &&
                U16(d + 14) == 0 && U16(d + 16) == 2 && U32(d + 20) == 48000 && d[24] == 1 && d[25] == 2)
            {
                copp = 6;
                log.push_back(op);
                return {Rsp(8, 0x1036B, token, W().u32(0).u16((UINT32)copp).u16(0).b, U16(p + 6))};
            }
            if (svc == 8 && n == 48 && !U16(d) && U16(d + 2) == 2 && U16(d + 8) == 0xB037 && U16(d + 10) == 0xFFFF && U16(d + 12) == 0xFFFF &&
                !U16(d + 14) && U16(d + 16) == micChannels && U16(d + 18) == 16 && U32(d + 20) == 48000)
            {
                readCopp = 8;
                log.push_back(op);
                return {Rsp(8, 0x1036B, token, W().u32(0).u16((UINT32)readCopp).u16(0).b, U16(p + 6))};
            }
            break;
        case 0x10325:
            if (svc == 8 && n == 36 && U32(d) == 1 && U32(d + 4) == 1 && U16(d + 8) == 2 && reading && U16(d + 10) == 1 && U16(d + 12) == readCopp)
            {
                readRouted = 2;
                st = 0;
            }
            else if (svc == 8 && n == 36 && U32(d) == 0 && U32(d + 4) == 1 && U16(d + 10) == 1 && U16(d + 12) == copp && U16(d + 8) == session)
            {
                sessionRouted = session;
                st = 0;
            }
            break;
        case 0x10327:
            if (svc == 8 && n == 20 && U16(p + 6) == 0xB037) { if (U16(p + 10) == readCopp) { readCopp = readRouted = -1; st = 0; } }
            else if (svc == 8 && n == 20 && U16(p + 10) == copp) { copp = -1; sessionRouted = -1; st = 0; }
            break;
        case 0x10DAA:
            if (svc == 7 && n == 32 && U16(p + 10) == 0x201)
            {
                if (!reading || readRouted != 2 || !readFmt || !micStarted) { st = DSP_EFAILED; break; }
                readRunning = true;
                log.push_back(op);
                out.push_back(Basic(p, 0));
                if (paced) return out;
                for (auto& r : pendingReads) for (auto& b : ReadDone(r.first, r.second)) out.push_back(b);
                pendingReads.clear();
                return out;
            }
            if (svc == 7 && n == 32 && session >= 1 && sessionRouted == session && haveFmt && started)
            {
                running = true;
                log.push_back(op);
                out.push_back(Basic(p, 0));
                for (auto& w : pendingWrites) out.push_back(WriteDone(w.first, w.second));
                pendingWrites.clear();
                return out;
            }
            st = DSP_EFAILED;
            break;
        case 0x10DAB:
        {
            const UINT64 a = ((UINT64)U32(d + 4) << 32) | U32(d);
            const UINT32 len = U32(d + 12);
            CHECK(!(token & 0x80000000u) && token == U32(d + 16));
            if (svc != 7 || n != 52 || U16(p + 10) >> 8 != session || !Find(U32(d + 8), a, len)) break;
            log.push_back(op);
            writeHandle = U32(d + 8);
            pcmBytes += len;
            lastWriteSize = len;
            if (running && !paced) return {WriteDone(token, U32(d))};
            pendingWrites.push_back({token, U32(d)});
            maxPending = std::max(maxPending, pendingWrites.size());
            return {};
        }
        case 0x10DAC:
        {
            const UINT64 a = ((UINT64)U32(d + 4) << 32) | U32(d);
            const UINT32 len = U32(d + 12);
            CHECK(!(token & 0x80000000u) && token == U32(d + 16));
            if (svc != 7 || n != 40 || U16(p + 10) != 0x201 || !reading || (a & 31) || (len & 31) || a >> 32 != 1 || !Find(U32(d + 8), a, len)) break;
            log.push_back(op);
            readHandle = U32(d + 8);
            lastReadSize = len;
            if (readRunning && !paced) return ReadDone(token, U32(d));
            pendingReads.push_back({token, U32(d)});
            maxPendingReads = std::max(maxPendingReads, pendingReads.size());
            return {};
        }
        case 0x10BCD:
            if (svc == 7 && n == 20 && U16(p + 10) == 0x201 && reading)
            {
                out.push_back(Basic(p, 0));
                for (auto& r : pendingReads)    // buffers still queued come back empty
                    out.push_back(Rsp(7, 0x10D9A, r.first, W().u32(0).u32(r.second).u32(1).u32(readHandle).zero(24).u32(r.first).b, 0x201, 0));
                reading = readFmt = readRunning = false;
                pendingReads.clear();
                log.push_back(op);
                return out;
            }
            if (svc == 7 && n == 20 && U16(p + 10) >> 8 == session) { session = -1; running = haveFmt = false; pendingWrites.clear(); st = 0; }
            break;
        default:
            st = DSP_EUNSUPPORTED;
            break;
        }
        if (!st) log.push_back(op);
        else rejected.push_back(op);
        return {Basic(p, st)};
    }
    bool Clean() const { return !bclk && !started && copp < 0 && session < 0 && maps.empty() && !running &&
                                       votes.empty() && clocks.empty() && !micStarted && !reading && readCopp < 0; }
};

// ---------------------------------------------------------------------------------------------------------------
// Mock GLINK provider
// ---------------------------------------------------------------------------------------------------------------
struct _GLINK_LINK { GLINK_LINK_STATE_CB cb; void* priv; };
struct _GLINK_CHANNEL
{
    GLINK_OPEN_CONFIG cfg{};
    std::string name;
    bool localOpen = true, connected = false, closing = false;
    struct Intent { void* pktPriv; size_t size; UINT8* buf; bool busy; };
    std::vector<Intent> intents;
    std::deque<std::pair<void*, Bytes>> tx;       // given to glink_tx, not done yet
};

struct MockGlink
{
    std::recursive_mutex lock;
    std::condition_variable_any cv;
    std::deque<std::function<void()>> queue;
    std::thread worker;
    bool quit = false;
    MockDsp dsp;

    bool linkUp = false, dspOpen = true;
    bool holdCloseAck = false, holdTxDone = false, failOpen = false;
    std::atomic<bool> peerHasNoIntent{false};
    GLINK_LINK_HANDLE link = nullptr;
    GLINK_HANDLE ch = nullptr;
    int opens = 0, closes = 0, maxIntents = 0, intentReqs = 0, droppedRx = 0;

    MockGlink() { worker = std::thread([this] { Run(); }); }
    ~MockGlink()
    {
        { std::lock_guard<std::recursive_mutex> l(lock); quit = true; cv.notify_all(); }
        worker.join();
        CHECK(!link && !ch);
    }
    void Post(std::function<void()> f) { std::lock_guard<std::recursive_mutex> l(lock); queue.push_back(std::move(f)); cv.notify_all(); }
    void Run()
    {
        std::unique_lock<std::recursive_mutex> l(lock);
        for (;;)
        {
            cv.wait(l, [&] { return quit || !queue.empty(); });
            if (queue.empty()) return;
            auto f = std::move(queue.front());
            queue.pop_front();
            f();                            // under the lock: callbacks are serialized, like the ISR path
        }
    }
    void Sync()                             // wait until everything queued so far has run
    {
        HANDLE e = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        Post([e] { SetEvent(e); });
        WaitForSingleObject(e, INFINITE);
        CloseHandle(e);
    }
    template <class F> void AtDispatch(F f) { KIRQL old = t_irql; t_irql = DISPATCH_LEVEL; f(); t_irql = old; }

    void Notify(UINT32 state)
    {
        if (!link) return;
        GLINK_LINK_INFO info = {"SMEM", "lpass", state};
        AtDispatch([&] { link->cb(&info, link->priv); });
    }
    void LinkUp() { Post([this] { linkUp = true; dspOpen = true; Notify(GLINK_LINK_UP); }); }
    void LinkDown()                         // ADSP crash
    {
        Post([this]
        {
            linkUp = false;
            dsp.Reset();
            Notify(GLINK_LINK_DOWN);
            RemoteClose();
        });
    }
    void RemoteClose()
    {
        if (!ch) return;
        ch->connected = false;
        if (ch->closing) { FinishClose(); return; }
        AtDispatch([&] { ch->cfg.NotifyState(ch, ch->cfg.Priv, GLINK_EVENT_REMOTE_DISCONNECTED); });
    }
    void FinishClose()                      // order seen in qcglink7325: rx aborts, tx aborts, LOCAL_DISCONNECTED
    {
        GLINK_HANDLE c = ch;
        ch = nullptr;
        AtDispatch([&]
        {
            for (auto& i : c->intents) { c->cfg.NotifyRxAbort(c, c->cfg.Priv, i.pktPriv); free(i.buf); }
            for (auto& t : c->tx) c->cfg.NotifyTxAbort(c, c->cfg.Priv, t.first);
            c->cfg.NotifyState(c, c->cfg.Priv, GLINK_EVENT_LOCAL_DISCONNECTED);
        });
        delete c;
    }
    void ReleaseCloseAck() { Post([this] { holdCloseAck = false; if (ch && ch->closing) FinishClose(); }); }

    void DeliverToHost(const Bytes& b)
    {
        if (!ch || !ch->connected) { droppedRx++; return; }
        for (int attempt = 0; attempt < 2; attempt++)
        {
            for (size_t i = 0; i < ch->intents.size(); i++)
            {
                if (ch->intents[i].busy || ch->intents[i].size < b.size()) continue;
                ch->intents[i].busy = true;
                memcpy(ch->intents[i].buf, b.data(), b.size());
                auto in = ch->intents[i];
                AtDispatch([&] { ch->cfg.NotifyRx(ch, ch->cfg.Priv, in.pktPriv, in.buf, b.size(), in.size); });
                return;
            }
            intentReqs++;
            BOOLEAN granted = FALSE;
            AtDispatch([&] { granted = ch->cfg.NotifyRxIntentReq(ch, ch->cfg.Priv, b.size()); });
            if (!granted) break;
        }
        droppedRx++;
    }
    void PumpTx()
    {
        if (!ch || !ch->connected || ch->tx.empty() || holdTxDone) return;
        auto t = ch->tx.front();
        ch->tx.pop_front();
        std::vector<Bytes> replies = dsp.Handle(t.second);
        AtDispatch([&] { ch->cfg.NotifyTxDone(ch, ch->cfg.Priv, t.first, nullptr, t.second.size()); });
        for (auto& r : replies) DeliverToHost(r);
    }

    static MockGlink* s;
    static GLINK_STATUS Register(GLINK_LINK_ID* id, void* priv)
    {
        std::lock_guard<std::recursive_mutex> l(s->lock);
        if (id->Version != 1 || !id->LinkNotifier || strcmp(id->RemoteSs, "lpass")) return -1;
        s->link = new _GLINK_LINK{id->LinkNotifier, priv};
        id->Handle = s->link;
        if (s->linkUp) s->Notify(GLINK_LINK_UP);        // synchronous, before returning
        return 0;
    }
    static GLINK_STATUS Deregister(GLINK_LINK_HANDLE h)
    {
        std::lock_guard<std::recursive_mutex> l(s->lock);
        CHECK(h == s->link);
        delete s->link;
        s->link = nullptr;
        return 0;
    }
    static GLINK_STATUS Open(GLINK_OPEN_CONFIG* cfg, GLINK_HANDLE* h)
    {
        std::lock_guard<std::recursive_mutex> l(s->lock);
        *h = nullptr;
        if (!cfg->RemoteSs || !cfg->Name || !cfg->NotifyState || strlen(cfg->Name) > 31) return -1;
        if (!s->linkUp || s->failOpen) return -4;
        CHECK(!s->ch && !strcmp(cfg->Transport, "SMEM") && !strcmp(cfg->RemoteSs, "lpass") && !strcmp(cfg->Name, "apr_audio_svc"));
        CHECK(cfg->Options == 0 && cfg->NotifyRx && !cfg->NotifyRxv && cfg->NotifyTxAbort);
        s->ch = new _GLINK_CHANNEL;
        s->ch->cfg = *cfg;
        s->ch->name = cfg->Name;
        *h = s->ch;
        s->opens++;
        GLINK_HANDLE c = s->ch;
        s->Post([c]
        {
            if (s->ch != c || c->closing || !s->linkUp || !s->dspOpen) return;
            c->connected = true;
            s->AtDispatch([&] { c->cfg.NotifyState(c, c->cfg.Priv, GLINK_EVENT_CONNECTED); });
        });
        return 0;
    }
    static GLINK_STATUS Close(GLINK_HANDLE h)
    {
        std::lock_guard<std::recursive_mutex> l(s->lock);
        if (h != s->ch || h->closing) return -7;
        h->closing = true;
        s->closes++;
        if (!s->linkUp) s->FinishClose();                       // no peer: confirmed from inside glink_close
        else if (!s->holdCloseAck) s->Post([h] { if (s->ch == h) s->FinishClose(); });
        return 0;
    }
    static GLINK_STATUS Tx(GLINK_HANDLE h, const void* pktPriv, const void* data, size_t n, UINT32 opt)
    {
        CheckPassive();                                         // glink_txv takes a mutex
        if (s->peerHasNoIntent)                                 // blocks the caller; a zero timeout means for ever
        {
            const UINT32 ms = h->cfg.RxIntentReqTimeoutMs;
            Sleep(ms ? ms : INFINITE);
            return -12;
        }
        std::lock_guard<std::recursive_mutex> l(s->lock);
        CHECK(h == s->ch && h && !h->closing && (opt & GLINK_TX_REQ_INTENT));   // a use after close fails here
        if (!h->connected) return -6;
        h->tx.push_back({(void*)pktPriv, Bytes((const UINT8*)data, (const UINT8*)data + n)});
        s->Post([] { s->PumpTx(); });
        return 0;
    }
    static GLINK_STATUS QueueIntent(GLINK_HANDLE h, const void* pktPriv, size_t n)
    {
        std::lock_guard<std::recursive_mutex> l(s->lock);
        if (h != s->ch || !h->connected || h->closing) return -6;
        h->intents.push_back({(void*)pktPriv, n, (UINT8*)calloc(1, n), false});
        s->maxIntents = std::max(s->maxIntents, (int)h->intents.size());
        return 0;
    }
    static GLINK_STATUS RxDone(GLINK_HANDLE h, const void* ptr, BOOLEAN reuse)
    {
        std::lock_guard<std::recursive_mutex> l(s->lock);
        for (auto& i : h->intents)
            if (i.buf == ptr) { CHECK(i.busy && reuse); i.busy = false; return 0; }
        CHECK(!"rx_done for an unknown buffer");
        return -1;
    }
};
MockGlink* MockGlink::s = nullptr;
static bool g_deviceMissing = false;
static std::atomic<int> g_targets{0};

NTSTATUS EpiGlinkAcquireInterface(GLINK_INTERFACE* If, void** Target)
{
    memset(If, 0, sizeof(*If));
    if (g_deviceMissing) return STATUS_OBJECT_NAME_NOT_FOUND;
    If->Size = 0xC0;                        // Version, Context and the reference routines stay 0, as published
    If->RegisterLinkStateCb = MockGlink::Register;
    If->DeregisterLinkStateCb = MockGlink::Deregister;
    If->Open = MockGlink::Open;
    If->Close = MockGlink::Close;
    If->Tx = MockGlink::Tx;
    If->QueueRxIntent = MockGlink::QueueIntent;
    If->RxDone = MockGlink::RxDone;
    *Target = MockGlink::s;
    g_targets++;
    return STATUS_SUCCESS;
}
void EpiGlinkReleaseTarget(void*) { g_targets--; }

// Mock provider + client + APR engine, wired as a driver would do it.
struct Stack
{
    MockGlink glink;
    EpiGlinkClient client{};
    EpiQ6Apr apr{};
    std::atomic<int> ups{0}, downs{0};
    struct Done { UINT8 session; UINT32 token; UINT64 addr; UINT32 status; };
    std::mutex doneLock;
    std::condition_variable doneCv;
    std::vector<Done> done;

    Stack() { MockGlink::s = &glink; CHECK(apr.Init(EpiGlinkClient::SendThunk, &client)); apr.SetWriteDone(OnDone, this); }
    ~Stack() { CHECK(client.Stop() == STATUS_SUCCESS); apr.Uninit(); }
    static void OnReceive(void* c, const void* d, size_t n) { ((Stack*)c)->apr.OnReceive(d, n); }
    static void OnState(void* c, BOOLEAN up) { auto* s = (Stack*)c; (up ? s->ups : s->downs)++; s->apr.SetOnline(up); }
    static void OnDone(void* c, UINT8 session, UINT32 token, UINT64 addr, UINT32 status)
    {
        auto* s = (Stack*)c;
        std::lock_guard<std::mutex> l(s->doneLock);
        s->done.push_back({session, token, addr, status});
        s->doneCv.notify_all();
    }
    bool WaitDone(size_t n)
    {
        std::unique_lock<std::mutex> l(doneLock);
        return doneCv.wait_for(l, std::chrono::seconds(5), [&] { return done.size() >= n; });
    }
    EPI_GLINK_CLIENT_CONFIG Config()
    {
        return {EPI_GLINK_EDGE_LPASS, EPI_GLINK_CHANNEL_APR, 16, 4096, this, OnReceive, OnState};
    }
    bool Start(bool up = true)
    {
        if (up) glink.LinkUp();
        glink.Sync();
        auto cfg = Config();
        return client.Start(&cfg) == STATUS_SUCCESS && (!up || client.WaitConnected(5000) == STATUS_SUCCESS);
    }
};

// ---------------------------------------------------------------------------------------------------------------
// 3. Full playback sequence through client, provider and DSP
// ---------------------------------------------------------------------------------------------------------------
static void Playback(Stack& s, const EPI_PCM_FORMAT& fmt, bool speakerHelper, bool admV8 = false)
{
    const UINT16 port = EPI_AFE_PORT_PRIMARY_MI2S_RX;
    const UINT8 session = 1, stream = 1;
    static UINT64 dspBase = 0x180000000ull;             // above 4 GB: checks the MSW half of every address
    const UINT32 period = 0x1000, periods = 4;

    EPI_Q6CORE_VERSION ver;
    CHECK(EpiCoreQueryVersion(&s.apr, &ver) == EPI_APR_OK);
    const BOOLEAN v5 = EpiCoreServiceVersion(&ver, EPI_APR_SVC_ASM) >= EPI_ASM_API_VERSION_V2;
    CHECK((v5 != 0) == (s.glink.dsp.asmVersion >= 2));

    if (speakerHelper) CHECK(EpiAfeConfigSpacewarSpeaker(&s.apr) == EPI_APR_OK);
    else
    {
        CHECK(EpiAfeSetClock(&s.apr, EPI_AFE_CLK_PRI_MI2S_IBIT, EpiAfeI2sBitClock(&fmt)) == EPI_APR_OK);
        CHECK(EpiAfeConfigI2s(&s.apr, port, &fmt, EPI_AFE_I2S_SD1, EPI_AFE_I2S_WS_SRC_INTERNAL) == EPI_APR_OK);
    }
    CHECK(EpiAfePortStart(&s.apr, port) == EPI_APR_OK);

    CHECK(EpiAsmOpenWrite(&s.apr, session, stream, fmt.BitsPerSample, v5) == EPI_APR_OK);
    EPI_ASM_MAP_REGION region = {(UINT32)dspBase, (UINT32)(dspBase >> 32), period * periods};
    UINT32 handle = 0;
    CHECK(EpiAsmMapRegions(&s.apr, &region, 1, &handle) == EPI_APR_OK && handle >= 0xCAFE0001);
    CHECK(EpiAsmSetPcmFormat(&s.apr, session, stream, &fmt, v5) == EPI_APR_OK);

    UINT16 copp = 0;
    if (admV8) CHECK(EpiAdmOpenV8(&s.apr, port, &fmt, EPI_ADM_TOPOLOGY_NULL_COPP, &copp) == EPI_APR_OK && copp == 6);
    else CHECK(EpiAdmOpen(&s.apr, port, &fmt, EPI_ADM_TOPOLOGY_NULL_COPP, &copp) == EPI_APR_OK && copp == 5);
    CHECK(EpiAdmMatrixMap(&s.apr, session, &copp, 1) == EPI_APR_OK);

    s.done.clear();
    CHECK(EpiAsmWrite(&s.apr, session, stream, handle, dspBase, period, 0) == EPI_APR_OK);      // pre-fill before RUN
    CHECK(EpiAsmRun(&s.apr, session, stream) == EPI_APR_OK);
    const UINT32 total = 12;
    for (UINT32 i = 1; i < total; i++)
        CHECK(EpiAsmWrite(&s.apr, session, stream, handle, dspBase + (i % periods) * period, period, i) == EPI_APR_OK);
    CHECK(s.WaitDone(total));
    for (UINT32 i = 0; i < s.done.size(); i++)
        CHECK(s.done[i].token == i && s.done[i].session == session && !s.done[i].status && s.done[i].addr == dspBase + (i % periods) * period);
    CHECK(s.done.size() == total && s.glink.dsp.pcmBytes == (UINT64)total * period);
    CHECK(s.glink.dsp.i2sBits == fmt.BitsPerSample && s.glink.dsp.i2sSdLine == EPI_AFE_I2S_SD1);

    CHECK(EpiAsmClose(&s.apr, session, stream) == EPI_APR_OK);
    CHECK(EpiAsmUnmapRegions(&s.apr, handle) == EPI_APR_OK);
    CHECK(EpiAdmClose(&s.apr, port, copp) == EPI_APR_OK);
    CHECK(EpiAfePortStop(&s.apr, port) == EPI_APR_OK);
    CHECK(EpiAfeSetClock(&s.apr, EPI_AFE_CLK_PRI_MI2S_IBIT, 0) == EPI_APR_OK);
    CHECK(s.glink.dsp.Clean());
}

static void TestRoundTrip()
{
    {
        Stack s;                            // the spacewar speaker path: SD1, S32_LE, V5 PCM format
        CHECK(s.Start());
        Playback(s, EPI_SPACEWAR_SPK_FORMAT, true);
        static const UINT32 expected[] = {0x1292C, 0x100F3, 0x100EF, 0x100E5, 0x10DB3, 0x10D92, 0x10D98, 0x10326, 0x10325, 0x10DAB, 0x10DAA};
        CHECK(s.glink.dsp.log.size() > 11 && !memcmp(s.glink.dsp.log.data(), expected, sizeof(expected)));
        CHECK(s.glink.maxIntents == 16 && s.glink.intentReqs == 0 && s.glink.droppedRx == 0);
        CHECK(s.apr.Stats.RxMalformed == 0 && s.apr.Stats.RxUnmatched == 0 && s.apr.Stats.Timeouts == 0);
        printf("  S32_LE SD1: %zu DSP commands, %llu PCM bytes\n", s.glink.dsp.log.size(), (unsigned long long)s.glink.dsp.pcmBytes);
    }
    {
        Stack s;                            // ADM DEVICE_OPEN_V8
        CHECK(s.Start());
        Playback(s, EPI_SPACEWAR_SPK_FORMAT, true, true);
        CHECK(s.apr.Stats.RxUnmatched == 0);
    }
    {
        Stack s;                            // older firmware: no framework version, V4 PCM format
        s.glink.dsp.fwkSupported = false;
        s.glink.dsp.asmVersion = 1;
        CHECK(s.Start());
        Playback(s, {48000, 2, 16}, false);
        printf("  S16_LE SD1: %zu DSP commands, %llu PCM bytes\n", s.glink.dsp.log.size(), (unsigned long long)s.glink.dsp.pcmBytes);
    }
}

// The same for the microphones, without any register: votes, clocks, port, stream and back.
static void Capture(Stack& s, const EPI_PCM_FORMAT& fmt, bool admV8)
{
    static UINT64 dspBase = 0x19ABC1000ull;
    static std::mutex m;
    static std::condition_variable cv;
    static std::vector<EPI_ASM_EVENT_READ_DONE_V2> got;
    got.clear();
    const UINT16 port = EPI_SPACEWAR_MIC_PORT;
    const UINT32 bytes = 480 * 2 * fmt.Channels;
    UINT32 macro = 0, dcodec = 0, handle = 0;
    CHECK(EpiAfeVoteHw(&s.apr, EPI_AFE_HW_BLOCK_MACRO, &macro) == EPI_APR_OK && macro == 0x40000003);
    CHECK(EpiAfeVoteHw(&s.apr, EPI_AFE_HW_BLOCK_DCODEC, &dcodec) == EPI_APR_OK && dcodec == 0x40000004);
    CHECK(EpiAfeSetClock(&s.apr, EPI_AFE_CLK_TX_CORE_MCLK, EPI_SPACEWAR_MIC_CLK_HZ) == EPI_APR_OK);
    CHECK(EpiAfeSetClock(&s.apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, EPI_SPACEWAR_MIC_CLK_HZ) == EPI_APR_OK && s.glink.dsp.LpassOn());
    CHECK(EpiAfeConfigCodecDma(&s.apr, port, &fmt, fmt.Channels == 2 ? EPI_SPACEWAR_MIC_MASK_STEREO : EPI_SPACEWAR_MIC_MASK_MONO) == EPI_APR_OK);
    CHECK(EpiAfePortStart(&s.apr, port) == EPI_APR_OK);
    CHECK(EpiAsmOpenRead(&s.apr, 2, 1, 16) == EPI_APR_OK && EpiAsmSetPcmEncoder(&s.apr, 2, 1, &fmt) == EPI_APR_OK);
    EPI_ASM_MAP_REGION region = {(UINT32)dspBase, (UINT32)(dspBase >> 32), 0x10000};
    CHECK(EpiAsmMapRegions(&s.apr, &region, 1, &handle) == EPI_APR_OK && handle);
    UINT16 copp = 0;
    CHECK((admV8 ? EpiAdmOpenV8(&s.apr, port, &fmt, EPI_ADM_TOPOLOGY_NULL_COPP, &copp, EPI_ADM_PATH_LIVE_REC)
                 : EpiAdmOpen(&s.apr, port, &fmt, EPI_ADM_TOPOLOGY_NULL_COPP, &copp, EPI_ADM_PATH_LIVE_REC)) == EPI_APR_OK);
    CHECK(copp == (admV8 ? 8 : 7) && EpiAdmMatrixMap(&s.apr, 2, &copp, 1, EPI_ADM_MATRIX_ID_AUDIO_TX) == EPI_APR_OK);
    s.apr.SetReadDone([](void*, UINT8 session, UINT32 token, const EPI_ASM_EVENT_READ_DONE_V2* e)
    {
        std::lock_guard<std::mutex> l(m);
        CHECK(session == 2 && token == got.size() && e->SeqId == token);
        got.push_back(*e);
        cv.notify_all();
    }, nullptr);
    for (UINT32 i = 0; i < 4; i++) CHECK(EpiAsmRead(&s.apr, 2, 1, handle, dspBase + i * 0x1000, bytes, i) == EPI_APR_OK);
    CHECK(EpiAsmRun(&s.apr, 2, 1) == EPI_APR_OK);
    {
        std::unique_lock<std::mutex> l(m);
        CHECK(cv.wait_for(l, std::chrono::seconds(5), [&] { return got.size() == 4; }));
        for (UINT32 i = 0; i < got.size(); i++)
            CHECK(!got[i].Status && got[i].AddrLsw == (UINT32)dspBase + i * 0x1000 && got[i].AddrMsw == 1 && got[i].MemMapHandle == handle &&
                  got[i].EncodedBytes == bytes && !got[i].Offset && got[i].TimeLsw == got[0].TimeLsw + i * 10000 && got[i].Flags >> 31 && got[i].NumFrames == 480);
    }
    CHECK(EpiAsmClose(&s.apr, 2, 1) == EPI_APR_OK && EpiAsmUnmapRegions(&s.apr, handle) == EPI_APR_OK && EpiAdmClose(&s.apr, port, copp) == EPI_APR_OK);
    CHECK(EpiAfePortStop(&s.apr, port) == EPI_APR_OK);
    CHECK(EpiAfeSetClock(&s.apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0) == EPI_APR_OK && EpiAfeSetClock(&s.apr, EPI_AFE_CLK_TX_CORE_MCLK, 0) == EPI_APR_OK);
    CHECK(EpiAfeDevoteHw(&s.apr, EPI_AFE_HW_BLOCK_DCODEC, dcodec) == EPI_APR_OK && EpiAfeDevoteHw(&s.apr, EPI_AFE_HW_BLOCK_MACRO, macro) == EPI_APR_OK);
    CHECK(s.glink.dsp.Clean() && !s.apr.Stats.RxUnmatched && !s.apr.Stats.RxMalformed);
}

static void TestCapture()
{
    Stack s;
    CHECK(s.Start());
    Capture(s, {48000, 1, 16}, false);
    Capture(s, {48000, 2, 16}, true);
    Playback(s, EPI_SPACEWAR_SPK_FORMAT, true);         // the other direction is not affected
    printf("  %zu DSP commands\n", s.glink.dsp.log.size());
}

// ---------------------------------------------------------------------------------------------------------------
// 4. Transaction engine error paths
// ---------------------------------------------------------------------------------------------------------------
struct Loop                                 // engine alone; the test answers by hand
{
    EpiQ6Apr apr{};
    std::mutex m;
    std::vector<Bytes> sent;
    bool accept = true;
    std::function<void(const Bytes&)> onSend;
    static BOOLEAN Send(void* c, const void* d, UINT32 n)
    {
        auto* s = (Loop*)c;
        Bytes b((const UINT8*)d, (const UINT8*)d + n);
        { std::lock_guard<std::mutex> l(s->m); s->sent.push_back(b); }
        if (s->onSend) s->onSend(b);
        return s->accept;
    }
    Loop() { CHECK(apr.Init(Send, this)); apr.SetOnline(TRUE); }
    ~Loop() { apr.Uninit(); }
    void Reply(const Bytes& b) { apr.OnReceive(b.data(), b.size()); }
};

static void TestEngine()
{
    UINT8 pkt[64];
    const UINT32 n = EpiAfeBuildPortCmd(pkt, sizeof(pkt), 0x1000, EPI_AFE_PORT_CMD_DEVICE_START);
    EPI_APR_RESULT res;
    {
        Loop l;                             // offline, bad size, send failure
        l.apr.SetOnline(FALSE);
        CHECK(EpiAfePortStart(&l.apr, 0x1000) == EPI_APR_NOT_READY && l.sent.empty());
        l.apr.SetOnline(TRUE);
        CHECK(l.apr.Transact(pkt, n - 1, 0, nullptr, 0, &res) == EPI_APR_INVALID_PARAM);
        l.accept = false;
        CHECK(EpiAfePortStart(&l.apr, 0x1000) == EPI_APR_SEND_FAILED);
        CHECK(EpiAsmWrite(&l.apr, 1, 1, 1, 0x1000, 16, 0) == EPI_APR_SEND_FAILED);
    }
    {
        Loop l;                             // DSP error code is reported
        l.onSend = [&](const Bytes& b) { l.Reply(MockDsp::Basic(b.data(), 9)); };
        CHECK(l.apr.Transact(pkt, n, 0, nullptr, 0, &res) == EPI_APR_DSP_ERROR && res.DspStatus == 9);
    }
    {
        Loop l;                             // timeout, then the late answer must not complete the next command
        CHECK(l.apr.Transact(pkt, n, 0, nullptr, 0, &res, 30) == EPI_APR_TIMEOUT && l.apr.Stats.Timeouts == 1);
        const Bytes late = l.sent[0];
        l.onSend = [&](const Bytes&) { l.Reply(MockDsp::Basic(late.data(), 0)); };
        CHECK(l.apr.Transact(pkt, n, 0, nullptr, 0, &res, 30) == EPI_APR_TIMEOUT);
        CHECK(l.apr.Stats.RxUnmatched == 1 && U32(l.sent[0].data() + 12) != U32(l.sent[1].data() + 12));
        // Wrong opcode, wrong service, short payload, accepted notice: all ignored. Then the answer, twice.
        l.onSend = [&](const Bytes& b)
        {
            const UINT32 tok = U32(b.data() + 12);
            l.Reply(Rsp(4, EPI_APR_BASIC_RSP_RESULT, tok, W().u32(0x100E6).u32(7).b));
            l.Reply(Rsp(7, EPI_APR_BASIC_RSP_RESULT, tok, W().u32(0x100E5).u32(7).b));
            l.Reply(Rsp(4, EPI_APR_BASIC_RSP_RESULT, tok, W().u32(0x100E5).b));
            l.Reply(Rsp(4, EPI_APR_RSP_ACCEPTED, tok, W().u32(0x100E5).b));
            l.Reply(MockDsp::Basic(b.data(), 0));
            l.Reply(MockDsp::Basic(b.data(), 5));
        };
        CHECK(l.apr.Transact(pkt, n, 0, nullptr, 0, &res) == EPI_APR_OK && res.DspStatus == 0);
        CHECK(l.apr.Stats.RxMalformed == 1 && l.apr.Stats.RxUnmatched == 4);
    }
    {
        Loop l;                             // malformed or refused specific responses
        const EPI_PCM_FORMAT fmt = {48000, 2, 16};
        UINT16 copp = 0;
        UINT32 handle = 0;
        EPI_ASM_MAP_REGION rg = {0x1000, 0, 0x1000};
        Bytes payload;
        UINT32 op = 0;
        l.onSend = [&](const Bytes& b) { l.Reply(Rsp(b[8], op, U32(b.data() + 12), payload)); };
        op = 0x10329;
        payload = W().u32(0).b;                 CHECK(EpiAdmOpen(&l.apr, 0x1000, &fmt, 1, &copp) == EPI_APR_BAD_RESPONSE);
        payload = W().u32(0).u16(0xFF).u16(0).b; CHECK(EpiAdmOpen(&l.apr, 0x1000, &fmt, 1, &copp) == EPI_APR_DSP_ERROR);
        payload = W().u32(2).u16(3).u16(0).b;   CHECK(EpiAdmOpen(&l.apr, 0x1000, &fmt, 1, &copp) == EPI_APR_DSP_ERROR);
        op = 0x1036B;
        payload = W().u32(2).u16(3).u16(0).b;   CHECK(EpiAdmOpenV8(&l.apr, 0x1000, &fmt, 1, &copp) == EPI_APR_DSP_ERROR);
        payload = W().u32(0).u16(3).u16(0).b;   CHECK(EpiAdmOpenV8(&l.apr, 0x1000, &fmt, 1, &copp) == EPI_APR_OK && copp == 3);
        op = 0x10D93;
        payload = W().u16(1).b;                 CHECK(EpiAsmMapRegions(&l.apr, &rg, 1, &handle) == EPI_APR_BAD_RESPONSE);
        payload = W().u32(0).b;                 CHECK(EpiAsmMapRegions(&l.apr, &rg, 1, &handle) == EPI_APR_BAD_RESPONSE);
        payload = W().u32(7).zero(100).b;       CHECK(EpiAsmMapRegions(&l.apr, &rg, 1, &handle) == EPI_APR_OK && handle == 7);
    }
    {
        Loop l;                             // all slots busy; disconnect releases every waiter
        std::vector<std::thread> t;
        std::atomic<int> disconnected{0};
        for (int i = 0; i < EPI_APR_MAX_TRANSACTIONS; i++)
            t.emplace_back([&] { if (EpiAfePortStart(&l.apr, 0x1000) == EPI_APR_DISCONNECTED) disconnected++; });
        for (;;) { { std::lock_guard<std::mutex> g(l.m); if (l.sent.size() == EPI_APR_MAX_TRANSACTIONS) break; } Sleep(1); }
        CHECK(EpiAfePortStart(&l.apr, 0x1000) == EPI_APR_BUSY);
        l.apr.SetOnline(FALSE);
        for (auto& x : t) x.join();
        CHECK(disconnected == EPI_APR_MAX_TRANSACTIONS);
    }
    {
        Loop l;                             // write completions
        static std::vector<std::pair<UINT32, UINT32>> got;
        got.clear();
        l.apr.SetWriteDone([](void*, UINT8, UINT32 tok, UINT64, UINT32 st) { got.push_back({tok, st}); }, nullptr);
        l.Reply(Rsp(7, EPI_APR_BASIC_RSP_RESULT, 3, W().u32(0x10DAB).u32(0).b, 0x101));     // acknowledgement only
        l.Reply(Rsp(7, EPI_APR_BASIC_RSP_RESULT, 4, W().u32(0x10DAB).u32(2).b, 0x101));     // refused
        l.Reply(Rsp(7, 0x10D99, 5, W().u32(0).u32(0).b, 0x101, 0));                         // too short
        CHECK(got.size() == 1 && got[0].first == 4 && got[0].second == 2 && l.apr.Stats.RxMalformed == 1);
    }
    {
        Loop l;                             // read completions
        static std::vector<EPI_ASM_EVENT_READ_DONE_V2> got;
        static std::vector<UINT32> tokens;
        got.clear();
        tokens.clear();
        const Bytes event = W().u32(1).u32(2).u32(3).u32(4).u32(5).u32(6).u32(7).u32(8).u32(9).u32(10).u32(11).b;
        l.Reply(Rsp(7, 0x10D9A, 1, event, 0x201, 0));                                       // nobody listens yet
        l.apr.SetReadDone([](void*, UINT8 session, UINT32 tok, const EPI_ASM_EVENT_READ_DONE_V2* e) {
            CHECK(session == 2); tokens.push_back(tok); got.push_back(*e); }, nullptr);
        l.Reply(Rsp(7, EPI_APR_BASIC_RSP_RESULT, 3, W().u32(0x10DAC).u32(0).b, 0x201));     // acknowledgement only
        CHECK(got.empty());
        l.Reply(Rsp(7, EPI_APR_BASIC_RSP_RESULT, 4, W().u32(0x10DAC).u32(2).b, 0x201));     // refused
        CHECK(got.size() == 1 && tokens[0] == 4 && got[0].Status == 2 && !got[0].EncodedBytes);
        l.Reply(Rsp(7, 0x10D9A, 5, event, 0x201, 0));
        CHECK(got.size() == 2 && tokens[1] == 5 && !memcmp(&got[1], event.data(), 44) && got[1].EncodedBytes == 5 && got[1].Offset == 6 &&
              got[1].SeqId == 11 && !l.apr.Stats.RxMalformed);
        for (size_t size : {0u, 4u, 40u, 43u, 48u})                                           // any other size
        {
            Bytes x = event;
            x.resize(size);
            l.Reply(Rsp(7, 0x10D9A, 6, x, 0x201, 0));
        }
        CHECK(got.size() == 2 && l.apr.Stats.RxMalformed == 5);
    }
    {
        Loop l;                             // votes
        UINT32 handle = 77;
        Bytes payload;
        l.onSend = [&](const Bytes& b) { l.Reply(Rsp(4, 0x100F5, U32(b.data() + 12), payload)); };
        payload = W().u32(0).b;                 CHECK(EpiAfeVoteHw(&l.apr, 3, &handle) == EPI_APR_BAD_RESPONSE && handle == 0);
        payload = W().u16(1).b;                 CHECK(EpiAfeVoteHw(&l.apr, 3, &handle) == EPI_APR_BAD_RESPONSE && handle == 0);
        payload = W().u32(9).b;                 CHECK(EpiAfeVoteHw(&l.apr, 3, &handle) == EPI_APR_OK && handle == 9);
        const size_t before = l.sent.size();
        CHECK(EpiAfeDevoteHw(&l.apr, 3, 0) == EPI_APR_INVALID_PARAM && l.sent.size() == before);
        l.onSend = [&](const Bytes& b) { l.Reply(MockDsp::Basic(b.data(), 3)); };
        CHECK(EpiAfeVoteHw(&l.apr, 3, &handle) == EPI_APR_DSP_ERROR && handle == 0);
        CHECK(EpiAfeDevoteHw(&l.apr, 3, 9) == EPI_APR_DSP_ERROR);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// 5. GLINK client life cycle
// ---------------------------------------------------------------------------------------------------------------
template <class F> static bool Eventually(F f, int ms = 5000)
{
    for (int i = 0; i < ms; i++) { if (f()) return true; Sleep(1); }
    return f();
}

static void TestClient()
{
    {
        Stack s;                            // argument checks, missing device, no use before connect
        auto cfg = s.Config();
        cfg.Channel = "a_channel_name_of_32_characters_";
        CHECK(strlen(cfg.Channel) == 32 && s.client.Start(&cfg) == STATUS_INVALID_PARAMETER);
        g_deviceMissing = true;
        cfg = s.Config();
        CHECK(s.client.Start(&cfg) == STATUS_OBJECT_NAME_NOT_FOUND);
        g_deviceMissing = false;
        CHECK(s.Start(false));                                          // link still down
        CHECK(s.client.Start(&cfg) == STATUS_INVALID_DEVICE_STATE);
        CHECK(s.client.WaitConnected(20) == STATUS_IO_TIMEOUT && s.client.Send("x", 1) == STATUS_DEVICE_NOT_CONNECTED);
        CHECK(s.glink.opens == 0);
        s.glink.LinkUp();                                               // the ADSP boots later
        CHECK(s.client.WaitConnected(5000) == STATUS_SUCCESS && s.glink.opens == 1);
        t_irql = DISPATCH_LEVEL;
        CHECK(s.client.Send("x", 1) == STATUS_INVALID_DEVICE_STATE);
        t_irql = 0;
    }
    {
        Stack s;                            // stop with the link up but the ADSP side never opened
        s.glink.LinkUp();
        s.glink.Post([&] { s.glink.dspOpen = false; });
        s.glink.Sync();
        auto cfg = s.Config();
        CHECK(s.client.Start(&cfg) == STATUS_SUCCESS && s.client.WaitConnected(50) == STATUS_IO_TIMEOUT);
        CHECK(s.client.Stop() == STATUS_SUCCESS && s.glink.closes == 1 && s.ups == 0 && s.downs == 0);
    }
    {
        Stack s;                            // open fails once although the link is up: retried by the timer
        s.glink.failOpen = true;
        s.glink.LinkUp();
        s.glink.Sync();
        auto cfg = s.Config();
        CHECK(s.client.Start(&cfg) == STATUS_SUCCESS && s.client.WaitConnected(50) == STATUS_IO_TIMEOUT);
        s.glink.Post([&] { s.glink.failOpen = false; });
        CHECK(s.client.WaitConnected(5000) == STATUS_SUCCESS);
    }
    {
        Stack s;                            // ADSP restart while a command is waiting; playback works afterwards
        CHECK(s.Start());
        s.glink.dsp.mute[0x100E5] = 1;
        std::thread t([&] { CHECK(EpiAfePortStart(&s.apr, 0x1000) == EPI_APR_DISCONNECTED); });
        CHECK(Eventually([&] { std::lock_guard<std::recursive_mutex> l(s.glink.lock); return s.glink.dsp.mute[0x100E5] == 0; }));
        s.glink.LinkDown();
        t.join();
        CHECK(Eventually([&] { return s.downs == 1; }));
        CHECK(EpiAfePortStart(&s.apr, 0x1000) == EPI_APR_NOT_READY);
        s.glink.LinkUp();
        CHECK(Eventually([&] { return s.ups == 2; }) && s.client.WaitConnected(5000) == STATUS_SUCCESS);
        Playback(s, EPI_SPACEWAR_SPK_FORMAT, true);
        CHECK(s.glink.opens == s.glink.closes + 1);
    }
    {
        Stack s;                            // tx still pending at Stop: returned through tx_abort
        CHECK(s.Start());
        s.glink.holdTxDone = true;
        const long before = g_poolCount;
        CHECK(EpiAsmWrite(&s.apr, 1, 1, 1, 0x1000, 16, 0) == EPI_APR_OK && g_poolCount == before + 1);
        CHECK(s.client.Stop() == STATUS_SUCCESS && g_poolCount == before);
        CHECK(s.client.Stop() == STATUS_SUCCESS);                       // idempotent
    }
    {
        Stack s;                            // Stop while a sender is blocked because the ADSP queued no intent
        CHECK(s.Start());
        const long before = g_poolCount;
        s.glink.peerHasNoIntent = true;
        std::thread t([&] { CHECK(EpiAfePortStart(&s.apr, 0x1000) == EPI_APR_SEND_FAILED); });
        CHECK(Eventually([&] { return g_poolCount == before + 1; }));
        CHECK(s.client.Stop() == STATUS_SUCCESS && g_poolCount == before);
        t.join();
    }
    {
        Stack s;                            // restart the same object
        CHECK(s.Start() && s.client.Stop() == STATUS_SUCCESS && s.Start());
        EPI_Q6CORE_VERSION v;
        CHECK(EpiCoreQueryVersion(&s.apr, &v) == EPI_APR_OK && v.Major == 2);
    }
    {
        Stack s;                            // more unread answers than intents: the peer asks, the client grants up to a limit
        CHECK(s.Start());
        s.glink.Post([&]
        {
            for (auto& i : s.glink.ch->intents) i.busy = true;
            for (int i = 0; i < 40; i++)
            {
                s.glink.DeliverToHost(Rsp(4, 0x1234, 0, {}));
                for (auto& x : s.glink.ch->intents) x.busy = true;
            }
            for (auto& i : s.glink.ch->intents) i.busy = false;
        });
        s.glink.Sync();
        CHECK(s.glink.maxIntents == 16 + 32 && s.glink.droppedRx == 8);
    }
    {
        Stack s;                            // close never confirmed: Stop must refuse to let go
        CHECK(s.Start());
        s.glink.holdCloseAck = true;
        CHECK(s.client.Stop() == STATUS_DEVICE_BUSY);
        CHECK(g_targets == 1);
        s.glink.ReleaseCloseAck();
        s.glink.Sync();
        CHECK(s.client.Stop() == STATUS_SUCCESS && g_targets == 0);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// 6. Commands from several threads while the ADSP keeps restarting
// ---------------------------------------------------------------------------------------------------------------
static void TestStress()
{
    Stack s;
    CHECK(s.Start());
    std::atomic<bool> stop{false};
    std::atomic<int> ok{0}, lost{0}, other{0};
    std::vector<std::thread> t;
    for (int i = 0; i < 6; i++)
        t.emplace_back([&]
        {
            while (!stop)
            {
                EPI_Q6CORE_VERSION v;
                EPI_APR_STATUS st = EpiCoreQueryVersion(&s.apr, &v);
                if (st == EPI_APR_OK && v.NumServices == 3) ok++;
                else if (st == EPI_APR_DISCONNECTED || st == EPI_APR_NOT_READY || st == EPI_APR_SEND_FAILED) { lost++; Sleep(1); }
                else other++;
            }
        });
    for (int i = 0; i < 60; i++) { Sleep(15); s.glink.LinkDown(); Sleep(5); s.glink.LinkUp(); }
    CHECK(Eventually([&] { return s.ups >= 2 && s.client.WaitConnected(0) == STATUS_SUCCESS; }));
    Sleep(50);
    stop = true;
    for (auto& x : t) x.join();
    CHECK(ok > 0 && lost > 0 && other == 0 && s.ups > 10);
    printf("  %d commands completed, %d refused or cut off, %d reconnects\n", ok.load(), lost.load(), s.ups.load() - 1);
}

int main(int argc, char** argv)
{
    g_verbose = argc > 1 && !strcmp(argv[1], "-v");
    setvbuf(stdout, nullptr, _IONBF, 0);
    static const struct { const char* name; void (*fn)(); } tests[] = {
        {"packet builders", TestBuilders},  {"parsers", TestParsers},     {"playback round trip", TestRoundTrip},
        {"capture round trip", TestCapture},
        {"transaction engine", TestEngine}, {"GLINK client", TestClient}, {"restart stress", TestStress},
    };
    for (auto& t : tests)
    {
        const int before = g_failures;
        printf("%s\n", t.name);
        t.fn();
        printf("  %s\n", g_failures == before ? "ok" : "FAILED");
    }
    CHECK(g_poolCount == 0);
    CHECK(g_targets == 0);
    CHECK(g_irqlViolations == 0);
    printf("%d checks, %d failures\n", g_checks.load(), g_failures.load());
    return g_failures ? 1 : 0;
}
