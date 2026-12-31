// SPDX-License-Identifier: MIT
//
// Kernel and PortCls functions for portcls_glue_test.cxx. This file must not see a
// kernel header: it defines what those headers import. Threads are created but never
// run, and no device, register or GLINK interface exists.
#include <cstdio>
#include <cstdlib>
#include <cstring>

typedef long NTSTATUS;
int g_pool = 0, g_threads = 0, g_objects = 0, g_timers = 0, g_setEvents = 0, g_sleeps = 0;
void (*g_onWait)() = nullptr;
void (*g_threadStart)(void*) = nullptr;
void* g_threadContext = nullptr;

// A registry with one key: values set by the test can be read, values written by the driver are kept.
struct RegValue { wchar_t Name[40]; unsigned Data; };
static RegValue g_read[8], g_written[64];
static int g_readCount = 0, g_writtenCount = 0;
void RegClear() { g_readCount = g_writtenCount = 0; }
void RegSet(const wchar_t* name, unsigned data) { wcscpy_s(g_read[g_readCount].Name, name); g_read[g_readCount++].Data = data; }
bool RegWritten(const wchar_t* name, unsigned* data)
{
    for (int i = 0; i < g_writtenCount; i++) if (!wcscmp(g_written[i].Name, name)) { *data = g_written[i].Data; return true; }
    return false;
}
// No C++ containers here: operator delete is the one of the driver in this image.
struct Block { size_t Magic, Size; };
static const size_t kMagic = 0x4B434F4C424C4F50;

extern "C" {
void* ExAllocatePool2(unsigned __int64, size_t size, unsigned long)
{
    auto* block = (Block*)calloc(1, sizeof(Block) + size);
    *block = {kMagic, size};
    g_pool++;
    return block + 1;
}
void ExFreePool(void* p)
{
    Block* block = (Block*)p - 1;
    if (block->Magic != kMagic) { printf("  FAILED: a block that was not allocated is freed\n"); exit(1); }
    memset(block, 0xDD, sizeof(Block) + block->Size);
    g_pool--;
    free(block);
}
void ExFreePoolWithTag(void* p, unsigned long) { ExFreePool(p); }
void* ExAllocateTimer(void*, void*, unsigned long) { g_timers++; return &g_timers; }
unsigned char ExSetTimer(void*, __int64, __int64, void*) { return 0; }
unsigned char ExCancelTimer(void*, void*) { return 0; }
unsigned char ExDeleteTimer(void*, unsigned char, unsigned char, void*) { g_timers--; return 1; }
void ExInitializeRundownProtection(void*) {}
void ExReInitializeRundownProtection(void*) {}
unsigned char ExAcquireRundownProtection(void*) { return 0; }
void ExReleaseRundownProtection(void*) {}
void ExWaitForRundownProtectionRelease(void*) {}

void KeInitializeEvent(void*, int, unsigned char) {}
void KeClearEvent(void*) {}
long KeSetEvent(void*, long, unsigned char) { g_setEvents++; return 0; }
long KeReadStateEvent(void*) { return 0; }
NTSTATUS KeWaitForSingleObject(void*, int, char, unsigned char, void*) { if (g_onWait) g_onWait(); return 0; }
NTSTATUS KeWaitForMultipleObjects(unsigned long, void**, int, int, char, unsigned char, void*, void*) { return 0; }
NTSTATUS KeDelayExecutionThread(char, unsigned char, void*) { g_sleeps++; return 0; }
void KeInitializeSpinLock(unsigned __int64* l) { *l = 0; }
unsigned char KeAcquireSpinLockRaiseToDpc(unsigned __int64* l) { if (*l) { printf("  FAILED: spin lock taken twice\n"); exit(1); } *l = 1; return 0; }
void KeReleaseSpinLock(unsigned __int64* l, unsigned char) { *l = 0; }
__int64 KeQueryPerformanceCounter(__int64* f) { if (f) *f = 10000000; static __int64 t = 1000000000; return t += 10; }
unsigned char KeGetCurrentIrql() { return 0; }
void KeStallExecutionProcessor(unsigned long) {}
long KeSetPriorityThread(void*, long) { return 0; }

NTSTATUS PsCreateSystemThread(void** h, unsigned long, void*, void*, void*, void (*start)(void*), void* context)
{
    *h = &g_threads;
    g_threads++;
    g_threadStart = start;
    g_threadContext = context;
    return 0;
}
NTSTATUS PsTerminateSystemThread(NTSTATUS) { return 0; }
static void* g_threadType = nullptr;
void** PsThreadType = &g_threadType;
NTSTATUS ObReferenceObjectByHandle(void*, unsigned long, void*, char, void** o, void*) { *o = &g_objects; g_objects++; return 0; }
long long ObfDereferenceObject(void*) { g_objects--; return 0; }
NTSTATUS ZwClose(void*) { return 0; }

void* MmMapIoSpaceEx(__int64, size_t, unsigned long) { return nullptr; }
void MmUnmapIoSpace(void*, size_t) {}
void* MmAllocateContiguousMemorySpecifyCache(size_t, __int64, __int64, __int64, int) { return nullptr; }
void MmFreeContiguousMemorySpecifyCache(void*, size_t, int) {}
__int64 MmGetPhysicalAddress(void*) { return 0; }

struct USTR { unsigned short Length, Max; wchar_t* Buffer; };
void RtlInitUnicodeString(USTR* s, const wchar_t* p) { s->Buffer = (wchar_t*)p; s->Length = (unsigned short)(wcslen(p) * 2); s->Max = s->Length + 2; }
void RtlCopyUnicodeString(USTR* d, const USTR* s) { memcpy(d->Buffer, s->Buffer, s->Length); d->Length = s->Length; }
NTSTATUS ZwOpenKey(void** k, unsigned long, void*) { *k = &g_pool; return 0; }
NTSTATUS ZwCreateKey(void** k, unsigned long, void*, unsigned long, void*, unsigned long, void*) { *k = &g_pool; return 0; }
NTSTATUS ZwQueryValueKey(void*, USTR* name, int kind, unsigned long* out, unsigned long size, unsigned long* length)
{
    for (int i = 0; i < g_readCount; i++) {
        if (wcscmp(g_read[i].Name, name->Buffer) || kind != 2 || size < 16) continue;
        out[0] = 0, out[1] = 4, out[2] = 4, out[3] = g_read[i].Data;       // KEY_VALUE_PARTIAL_INFORMATION, REG_DWORD
        *length = 16;
        return 0;
    }
    return (NTSTATUS)0xC0000034;
}
NTSTATUS ZwSetValueKey(void*, USTR* name, unsigned long, unsigned long type, void* data, unsigned long size)
{
    if (type != 4 || size != 4 || g_writtenCount == 64) return (NTSTATUS)0xC000000D;
    wcscpy_s(g_written[g_writtenCount].Name, name->Buffer);
    g_written[g_writtenCount++].Data = *(unsigned*)data;
    return 0;
}
unsigned long DbgPrintEx(unsigned long, unsigned long, const char*, ...) { return 0; }
NTSTATUS IoGetDeviceObjectPointer(void*, unsigned long, void**, void**) { return (NTSTATUS)0xC0000034; }
NTSTATUS IoGetDeviceInterfaces(const void*, void*, unsigned long, wchar_t**) { return (NTSTATUS)0xC0000034; }
void* IoBuildSynchronousFsdRequest(unsigned long, void*, void*, unsigned long, void*, void*, void*) { return nullptr; }
NTSTATUS IofCallDriver(void*, void*) { return (NTSTATUS)0xC0000001; }
void IofCompleteRequest(void*, char) {}
static unsigned char g_fakeVoiceDev[512];
NTSTATUS WdmlibIoCreateDeviceSecure(void*, unsigned long, void*, unsigned long, unsigned long, unsigned char, const void*, const void*, void** out)
{
    memset(g_fakeVoiceDev, 0, sizeof(g_fakeVoiceDev));
    *out = g_fakeVoiceDev;
    return 0;
}
NTSTATUS IoCreateSymbolicLink(void*, void*) { return 0; }
NTSTATUS IoDeleteSymbolicLink(void*) { return 0; }
void IoDeleteDevice(void*) {}
void KeInitializeMutex(void*, unsigned long) {}
long KeReleaseMutex(void*, unsigned char) { return 0; }
extern const struct { unsigned short Length, Max; const wchar_t* Buffer; } SDDL_DEVOBJ_SYS_ALL_ADM_ALL = { 0, 0, L"" };
}

void TestPrint(const char* text) { fputs(text, stdout); fflush(stdout); }
void TestPrintNumber(unsigned long long n) { printf("%llu", n); }
void* TestAlloc(size_t n) { return calloc(1, n); }
void TestFree(void* p) { free(p); }
