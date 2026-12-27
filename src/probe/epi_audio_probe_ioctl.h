/* SPDX-License-Identifier: MIT
 *
 * Interface between EpiAudioProbe.sys and epiaudioprobe.exe (Akatsuki Project).
 *
 * Every request is METHOD_BUFFERED and fills one fixed structure. Only
 * IOCTL_EPIAUDIO_PLAY_TONE takes input.
 * The request itself succeeds whenever the test ran; Header.Overall holds the
 * result of the test, because a failed request would not return its data.
 *
 * Include <windows.h> and <winioctl.h>, or <ntddk.h>, first.
 */
#pragma once

#define EPIAP_DEVICE_NAME       L"\\Device\\EpiAudioProbe"
#define EPIAP_SYMLINK_NAME      L"\\DosDevices\\EpiAudioProbe"
#define EPIAP_WIN32_NAME        L"\\\\.\\EpiAudioProbe"

#define EPIAP_DEVICE_TYPE       0x8A70u
#define EPIAP_CTL(n)            CTL_CODE(EPIAP_DEVICE_TYPE, 0x900 + (n), METHOD_BUFFERED, FILE_READ_DATA | FILE_WRITE_DATA)
#define IOCTL_EPIAUDIO_PROBE_ADSP       EPIAP_CTL(0)    /* out: EPIAP_ADSP_RESULT */
#define IOCTL_EPIAUDIO_TEST_AFE         EPIAP_CTL(1)    /* out: EPIAP_AFE_RESULT  */
#define IOCTL_EPIAUDIO_PROBE_TFA        EPIAP_CTL(2)    /* out: EPIAP_TFA_RESULT  */
#define IOCTL_EPIAUDIO_TEST_PLL_LOCK    EPIAP_CTL(3)    /* out: EPIAP_PLL_RESULT  */

#define IOCTL_EPIAUDIO_CHECK_SMMU       EPIAP_CTL(4)    /* out: EPIAP_SMMU_RESULT; reads only */
#define IOCTL_EPIAUDIO_PLAY_TONE        EPIAP_CTL(5)    /* in: EPIAP_TONE_INPUT, out: EPIAP_TONE_RESULT */

#define EPIAP_MAGIC             0x50414550u     /* 'PEAP' */
#define EPIAP_VERSION           2u

typedef struct _EPIAP_HEADER
{
    UINT32 Magic;
    UINT32 Version;
    UINT32 Size;                /* of the whole result structure */
    INT32  Overall;             /* NTSTATUS: the first thing that went wrong, or 0 */
    UINT32 Pinned;              /* GLINK has not confirmed a close: the driver refuses to unload */
    UINT32 ElapsedUs;
} EPIAP_HEADER;

typedef struct _EPIAP_STEP
{
    UINT32 Ran;                 /* 0: the step was not reached and the rest is void */
    INT32  Code;                /* NTSTATUS, EPI_APR_STATUS, TfaStatus or I2cStatus, as noted at the field */
    UINT32 DspStatus;           /* APR steps: status in the last basic result of the ADSP */
    UINT32 ElapsedUs;
} EPIAP_STEP;

/* One APR packet. While a tone plays, only the first few buffer packets are stored. */
#define EPIAP_TRACE_MAX         64
typedef struct _EPIAP_TRACE
{
    UINT32 TimeUs;              /* since the start of the GLINK client */
    UINT32 Opcode;
    UINT32 Token;
    UINT32 ResultOpcode;        /* basic results and ADM open: the command it answers */
    UINT32 ResultStatus;
    UINT16 Size;
    UINT8  Rx;                  /* 0: to the ADSP, 1: from the ADSP */
    UINT8  Service;
} EPIAP_TRACE;

typedef struct _EPIAP_GLINK
{
    EPIAP_STEP Acquire;         /* NTSTATUS: GLINK_INTERFACE query */
    EPIAP_STEP LinkRegister;    /* GLINK status of the link state registration */
    EPIAP_STEP Start;           /* NTSTATUS */
    EPIAP_STEP Connect;         /* NTSTATUS: wait for CONNECTED on apr_audio_svc */
    EPIAP_STEP Stop;            /* NTSTATUS */
    UINT32 InterfaceSize;
    UINT32 InterfaceVersion;
    UINT32 LinkSeen;            /* GLINK reported a state for SMEM/lpass */
    UINT32 LinkUp;              /* the last reported state */
    UINT32 ChannelConnected;
    UINT32 Disconnects;         /* before this side closed the channel */
    UINT32 RxPackets;
    UINT32 RxMalformed;
    UINT32 RxUnmatched;
    UINT32 Timeouts;
    UINT32 TraceTotal;          /* may exceed EPIAP_TRACE_MAX; later packets are not stored */
    EPIAP_TRACE Trace[EPIAP_TRACE_MAX];
} EPIAP_GLINK;

#define EPIAP_SERVICES_MAX      24
typedef struct _EPIAP_SERVICE { UINT32 Id; UINT32 Major; UINT32 Minor; } EPIAP_SERVICE;

typedef struct _EPIAP_ADSP_RESULT
{
    EPIAP_HEADER Header;
    EPIAP_GLINK  Glink;
    EPIAP_STEP   Query;         /* EPI_APR_STATUS */
    UINT32 Major, Minor, Branch, SubBranch;     /* 0 when only AVCS_GET_VERSIONS answered */
    UINT32 BuildId;                             /* AVCS_GET_VERSIONS only */
    UINT32 NumServices;
    EPIAP_SERVICE Services[EPIAP_SERVICES_MAX];
} EPIAP_ADSP_RESULT;

/* Pin registers: GPIO8, 9, 97, 98, 99, 100, 101 in this order. */
#define EPIAP_PIN_COUNT         7
#define EPIAP_PINS              { 8, 9, 97, 98, 99, 100, 101 }
typedef struct _EPIAP_PINREG { UINT32 Ctl; UINT32 Io; } EPIAP_PINREG;
typedef struct _EPIAP_PINSET
{
    EPIAP_STEP   Map;           /* NTSTATUS */
    EPIAP_PINREG Before[EPIAP_PIN_COUNT];
    EPIAP_PINREG Active[EPIAP_PIN_COUNT];
    EPIAP_PINREG After[EPIAP_PIN_COUNT];
} EPIAP_PINSET;

/* Input level of GPIO97..100, read back to back while the port runs. A running
 * clock shows both levels. The reads are much slower than the bit clock, so the
 * counts say "toggles" or "does not toggle" and nothing about the frequency. */
#define EPIAP_PAD_SAMPLES       1000
typedef struct _EPIAP_PAD { UINT32 High; UINT32 Edges; } EPIAP_PAD;

typedef struct _EPIAP_AFE
{
    UINT32     Mi2sPinsEnabled; /* the pin setup read back correctly */
    EPIAP_STEP Config;          /* EPI_APR_STATUS: bit clock 3.072 MHz + I2S configuration */
    EPIAP_STEP PortStart;       /* EPI_APR_STATUS */
    EPIAP_STEP PortStop;        /* EPI_APR_STATUS */
    EPIAP_STEP ClockOff;        /* EPI_APR_STATUS */
    UINT32     RunUs;           /* from the end of PortStart to the start of PortStop */
    EPIAP_PAD  Pads[4];         /* GPIO97 SCK, 98 SD0, 99 SD1, 100 WS */
} EPIAP_AFE;

typedef struct _EPIAP_AFE_RESULT
{
    EPIAP_HEADER Header;
    EPIAP_GLINK  Glink;
    EPIAP_PINSET Pins;
    EPIAP_AFE    Afe;
} EPIAP_AFE_RESULT;

typedef struct _EPIAP_I2C
{
    EPIAP_STEP Begin;           /* I2cStatus */
    UINT32 ResetPulsed;
    UINT32 AckMask;             /* bit n: 0x30 + n acknowledged its address */
    INT32  LastStatus;          /* I2cStatus of the last transfer */
    UINT32 SdaHigh;             /* released line levels at the end */
    UINT32 SclHigh;
    UINT32 Transfers;
    UINT32 Failures;
    UINT32 Recoveries;
    UINT32 MaxStretchPolls;
} EPIAP_I2C;

#define EPIAP_TFA_REG_COUNT     12
#define EPIAP_TFA_REGS          { 0x00, 0x03, 0x10, 0x11, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27 }
#define EPIAP_TFA_DUMP_COUNT    32
typedef struct _EPIAP_TFA_SNAPSHOT
{
    UINT32 Ran;
    UINT32 ValidMask;           /* bit n: Regs[n] was read */
    UINT16 Regs[EPIAP_TFA_REG_COUNT];           /* EPIAP_TFA_REGS order; read before the dump below */
    INT32  DiagStatus;          /* TfaStatus of ReadDiagnostics(); the fields below come from it */
    UINT8  ClocksStable;        /* CLKS  0x10[6]  */
    UINT8  PllLocked;           /* PLLS  0x11[6]  */
    UINT8  AmpEngaged;          /* SWS   0x11[13] */
    UINT8  RefsEnabled;         /* AREFS 0x11[15] */
    UINT32 ManagerState;
    UINT32 Faults;              /* TfaFault bits; only collected while the chip runs */
    INT32  TemperatureC;
    UINT32 VddpMillivolts;
    UINT32 BatteryRaw;
    UINT8  DumpRegs[EPIAP_TFA_DUMP_COUNT];
    UINT16 DumpValues[EPIAP_TFA_DUMP_COUNT];
} EPIAP_TFA_SNAPSHOT;

/* Index 0: 0x34, top speaker. Index 1: 0x35, bottom speaker. */
typedef struct _EPIAP_TFA_AMP
{
    UINT32     Address;
    UINT32     Revision;        /* register 0x03; 0x0B73 expected */
    EPIAP_STEP Probe;           /* TfaStatus */
    EPIAP_TFA_SNAPSHOT Por;     /* after the hardware reset */
} EPIAP_TFA_AMP;

typedef struct _EPIAP_TFA_RESULT
{
    EPIAP_HEADER  Header;
    EPIAP_PINSET  Pins;
    EPIAP_I2C     I2c;
    EPIAP_TFA_AMP Amp[2];
} EPIAP_TFA_RESULT;

/* The output stage stays off (AMPE = 0) for the whole test, so SWS and AMPS stay 0. */
typedef struct _EPIAP_PLL_AMP
{
    UINT32     Address;
    UINT32     Revision;
    EPIAP_STEP Probe;           /* TfaStatus */
    EPIAP_STEP Configure;       /* TfaStatus: ColdConfigure(Receiver) */
    EPIAP_STEP PowerUpClocks;   /* TfaStatus: PWDN = 0 and wait for CLKS */
    EPIAP_STEP PowerDown;       /* TfaStatus */
    UINT32     DuringForced;    /* CLKS timed out; During was read with PWDN held at 0 again */
    EPIAP_TFA_SNAPSHOT Before;  /* configured, powered down, bit clock running */
    EPIAP_TFA_SNAPSHOT During;  /* clocks on */
    EPIAP_TFA_SNAPSHOT After;   /* powered down again, bit clock still running */
} EPIAP_PLL_AMP;

typedef struct _EPIAP_PLL_RESULT
{
    EPIAP_HEADER  Header;
    EPIAP_GLINK   Glink;
    EPIAP_PINSET  Pins;
    EPIAP_AFE     Afe;
    EPIAP_I2C     I2c;
    UINT32        SafetyReset;  /* a power-down failed, so GPIO101 was pulsed instead */
    EPIAP_PLL_AMP Amp[2];
} EPIAP_PLL_RESULT;

/* APPS SMMU state of the audio stream, SID 0x1801. ADSP_SHMEM_SPEC.md, sections 4 and 7. */
#define EPIAP_SMMU_MAP          0x0001u     /* a register page could not be mapped */
#define EPIAP_SMMU_BYPASS       0x0002u     /* sCR0.CLIENTPD = 1 */
#define EPIAP_SMMU_LAYOUT       0x0004u     /* IDR0/IDR1 do not place CB22 at 0x15096000 */
#define EPIAP_SMMU_MATCH        0x0008u     /* not exactly one valid SMR for the stream */
#define EPIAP_SMMU_SMR          0x0010u     /* SMR[23] is not 0x80001801 */
#define EPIAP_SMMU_TYPE         0x0020u     /* S2CR[23] type is not 0 (translation) */
#define EPIAP_SMMU_BANK         0x0040u     /* S2CR[23] does not select CB22 */
#define EPIAP_SMMU_STAGE1_ON    0x0080u     /* CB22 SCTLR.M = 1: another driver owns the bank */
#define EPIAP_SMMU_CB_FAULT     0x0100u     /* CB22 FSR reports a fault */
#define EPIAP_SMMU_GLOBAL_FAULT 0x0200u     /* sGFSR is not 0 */
typedef struct _EPIAP_SMMU
{
    UINT32 Ran;
    UINT32 SafeToMap;           /* 1: PA | 1 << 32 is a valid ADSP address. Same as Blockers == 0 */
    UINT32 Blockers;            /* EPIAP_SMMU_* */
    UINT32 Matches;             /* valid SMRs that match SID 0x1801 */
    UINT32 Scr0, Idr0, Idr1, Sgfsr;
    UINT32 Smr23, S2cr23;
    UINT32 Cb22Read;            /* the fields below are valid */
    UINT32 Cb22Sctlr, Cb22Ttbr0Lo, Cb22Ttbr0Hi, Cb22Tcr;
    UINT32 Cb22Fsr, Cb22FarLo, Cb22FarHi, Cb22Fsynr0;
} EPIAP_SMMU;

typedef struct _EPIAP_SMMU_RESULT
{
    EPIAP_HEADER Header;        /* Overall: STATUS_ACCESS_DENIED when SafeToMap is 0 */
    EPIAP_SMMU   Smmu;
} EPIAP_SMMU_RESULT;

#define EPIAP_TONE_RECEIVER     0u          /* no boost converter */
#define EPIAP_TONE_SPEAKER      1u
typedef struct _EPIAP_TONE_INPUT
{
    UINT32 Profile;             /* EPIAP_TONE_* */
    UINT32 DurationMs;          /* 0: 1500; otherwise limited to 100..5000 */
    INT32  AmplitudeDb;         /* peak in dBFS. 0: -24; otherwise limited to -60..-12 */
} EPIAP_TONE_INPUT;

typedef struct _EPIAP_TONE_AMP
{
    UINT32     Address;
    UINT32     Revision;
    EPIAP_STEP Probe;           /* TfaStatus, like the next four */
    EPIAP_STEP Configure;
    EPIAP_STEP PowerUpClocks;
    EPIAP_STEP EnableOutput;    /* AMPE = 1 */
    EPIAP_STEP PowerDown;
    EPIAP_TFA_SNAPSHOT During;  /* in the middle of the tone */
    EPIAP_TFA_SNAPSHOT After;   /* powered down; Faults covers the whole run */
} EPIAP_TONE_AMP;

typedef struct _EPIAP_TONE_RESULT
{
    EPIAP_HEADER Header;
    UINT32 Profile;             /* the values that were used */
    UINT32 DurationMs;
    INT32  AmplitudeDb;

    EPIAP_SMMU SmmuBefore;      /* before anything else; not safe: nothing was sent or switched on */
    EPIAP_SMMU SmmuAtMap;       /* right before the map command */
    EPIAP_SMMU SmmuMapped;      /* right after it */
    EPIAP_SMMU SmmuFirstRead;   /* the ADSP has read the first (silent) buffer */
    EPIAP_SMMU SmmuAfter;       /* after the teardown */

    EPIAP_STEP Alloc;           /* NTSTATUS */
    UINT32 BufferBytes;
    UINT32 BufferKept;          /* the ADSP may still use the buffer, so it is never freed */
    UINT64 BufferPa;
    UINT64 DspAddress;          /* BufferPa | 1 << 32 */

    EPIAP_GLINK Glink;
    EPIAP_STEP  Query;          /* EPI_APR_STATUS */
    UINT32 Major, Minor, AsmVersion, AdmVersion;
    EPIAP_PINSET Pins;
    EPIAP_AFE    Afe;           /* Pads: before the stream, the data line should be constant */
    EPIAP_I2C    I2c;
    UINT32       SafetyReset;   /* an amplifier did not stop cleanly, so GPIO101 was pulsed */
    EPIAP_TONE_AMP Amp[2];

    EPIAP_STEP AsmOpen;         /* EPI_APR_STATUS, like the rest except Stream */
    EPIAP_STEP AsmMap;
    EPIAP_STEP AsmFormat;
    EPIAP_STEP AdmOpenV5;
    EPIAP_STEP AdmOpenV8;       /* only when the ADSP refuses V5 */
    EPIAP_STEP AdmMatrix;
    EPIAP_STEP AsmRun;
    EPIAP_STEP Stream;          /* NTSTATUS */
    EPIAP_STEP AsmClose;
    EPIAP_STEP AsmUnmap;
    EPIAP_STEP AdmClose;
    UINT32 MapHandle;
    UINT32 CoppId;

    UINT32 PeriodFrames;        /* 960: 20 ms */
    UINT32 PeriodsTotal;        /* lead-in silence + tone + trailing silence */
    UINT32 PeriodsWritten;
    UINT32 PeriodsDone;         /* confirmed by ASM_DATA_EVENT_WRITE_DONE_V2 */
    UINT32 WriteErrors;
    UINT32 LastWriteStatus;
    UINT32 LongestGapUs;        /* longest time between two confirmations */
    UINT32 StreamUs;            /* close to PeriodsTotal * 20 ms when the clock is right */
    UINT32 Sd1Edges;            /* level changes of GPIO99 in the middle of the tone */
    EPIAP_PAD TonePads[4];
} EPIAP_TONE_RESULT;

/* Same layout in the ARM64 driver and the ARM64 program. */
static_assert(sizeof(EPIAP_HEADER) == 24, "EPIAP_HEADER");
static_assert(sizeof(EPIAP_STEP) == 16, "EPIAP_STEP");
static_assert(sizeof(EPIAP_TRACE) == 24, "EPIAP_TRACE");
static_assert(sizeof(EPIAP_TFA_SNAPSHOT) == 156, "EPIAP_TFA_SNAPSHOT");
static_assert(sizeof(EPIAP_SMMU) == 76, "EPIAP_SMMU");
static_assert(sizeof(EPIAP_TONE_INPUT) == 12, "EPIAP_TONE_INPUT");
