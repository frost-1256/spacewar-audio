/* SPDX-License-Identifier: MIT
 *
 * Interface between EpiAudioProbe.sys and epiaudioprobe.exe (Akatsuki Project).
 *
 * Every request is METHOD_BUFFERED and fills one fixed structure, which the samples
 * follow for IOCTL_EPIAUDIO_MIC_RECORD. Requests that take input say so below.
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

/* The microphones, in the order of WCD938X_MIC_SPEC.md, section 8. Each one needs a clean run of the one before. */
#define IOCTL_EPIAUDIO_MIC_POWER        EPIAP_CTL(6)    /* out: EPIAP_MIC_POWER_RESULT; no ADSP, no LPASS, reads only */
#define IOCTL_EPIAUDIO_MIC_VOTE         EPIAP_CTL(7)    /* out: EPIAP_MIC_VOTE_RESULT; ADSP commands only */
#define IOCTL_EPIAUDIO_MIC_REGS         EPIAP_CTL(8)    /* out: EPIAP_MIC_REGS_RESULT; LPASS reads */
#define IOCTL_EPIAUDIO_MIC_SWR          EPIAP_CTL(9)    /* in: EPIAP_MIC_BUS_INPUT, out: EPIAP_MIC_BUS_RESULT */
#define IOCTL_EPIAUDIO_MIC_CODEC        EPIAP_CTL(10)   /* the same */
#define IOCTL_EPIAUDIO_MIC_RECORD       EPIAP_CTL(11)   /* in: EPIAP_MIC_RECORD_INPUT, out: EPIAP_MIC_RECORD_RESULT + samples */

/* USB-C analog headset (Part A Stage 0/1). */
#define IOCTL_EPIAUDIO_HEADSET_PROBE    EPIAP_CTL(12)   /* out: EPIAP_HEADSET_PROBE_RESULT; read-only */
#define IOCTL_EPIAUDIO_FSA_SWITCH       EPIAP_CTL(13)   /* in: EPIAP_FSA_SWITCH_INPUT, out: EPIAP_FSA_SWITCH_RESULT */
#define IOCTL_EPIAUDIO_HPH_TONE         EPIAP_CTL(14)   /* in: EPIAP_HPH_TONE_INPUT, out: EPIAP_HPH_TONE_RESULT */

#define EPIAP_MAGIC             0x50414550u     /* 'PEAP' */
#define EPIAP_VERSION           4u

typedef struct _EPIAP_HEADER
{
    UINT32 Magic;
    UINT32 Version;
    UINT32 Size;                /* of the whole result, with the samples of a recording */
    INT32  Overall;             /* NTSTATUS: the first thing that went wrong, or 0 */
    UINT32 Pinned;              /* GLINK has not confirmed a close: the driver refuses to unload */
    UINT32 ElapsedUs;
} EPIAP_HEADER;

typedef struct _EPIAP_STEP
{
    UINT32 Ran;                 /* 0: the step was not reached and the rest is void */
    INT32  Code;                /* NTSTATUS, EPI_APR_STATUS, TfaStatus, I2cStatus or LpassStatus, as noted at the field */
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

/* ---------------------------------------------------------------------------------------------
 * Microphones
 * --------------------------------------------------------------------------------------------- */

/* One LDO of PM7325 (SPMI slave 1), read only. */
#define EPIAP_RAIL_UNKNOWN      0u          /* no answer, or not an LDO page: says nothing about the rail */
#define EPIAP_RAIL_OFF          1u
#define EPIAP_RAIL_ON           2u
typedef struct _EPIAP_RAIL
{
    UINT32     Page;            /* 0xD100: L17, 0xD200: L18 */
    EPIAP_STEP Read;            /* NTSTATUS of the first read that failed */
    UINT32     Type, Subtype;   /* the rest is valid only with Type 0x04 */
    UINT32     Status1;
    UINT32     Millivolts;
    UINT32     EnCtl;           /* bit 7: on */
    UINT32     State;           /* EPIAP_RAIL_* */
} EPIAP_RAIL;

typedef struct _EPIAP_MIC_POWER_RESULT
{
    EPIAP_HEADER Header;        /* Overall: STATUS_DEVICE_POWER_FAILURE when L18 is off; an unknown rail is no failure */
    EPIAP_STEP   MapPin;        /* NTSTATUS */
    EPIAP_PINREG ResetPin;      /* GPIO83; IO bit 1 = 1: the codec runs */
    EPIAP_STEP   OpenSpmi;      /* NTSTATUS */
    EPIAP_RAIL   Rail[2];       /* L17 (not needed here), L18 (needed) */
} EPIAP_MIC_POWER_RESULT;

/* Votes and clocks. All steps EPI_APR_STATUS. */
#define EPIAP_VOTE_MACRO        1u
#define EPIAP_VOTE_DCODEC       2u
typedef struct _EPIAP_MIC_VOTES
{
    EPIAP_STEP Query;
    UINT32 Major, Minor, AsmVersion, AdmVersion;
    EPIAP_STEP VoteMacro;       /* block 3 */
    EPIAP_STEP VoteDcodec;      /* block 4 */
    EPIAP_STEP Mclk;            /* 0x30C, 19.2 MHz */
    EPIAP_STEP Npl;             /* 0x30D, 19.2 MHz */
    EPIAP_STEP NplOff;
    EPIAP_STEP MclkOff;
    EPIAP_STEP DevoteDcodec;
    EPIAP_STEP DevoteMacro;
    UINT32 HandleMacro, HandleDcodec;
    UINT32 HeldUs;
    UINT32 VotesLeft;           /* EPIAP_VOTE_*: the ADSP may still hold it, because the release did not succeed */
} EPIAP_MIC_VOTES;

typedef struct _EPIAP_MIC_VOTE_RESULT
{
    EPIAP_HEADER    Header;
    EPIAP_GLINK     Glink;
    EPIAP_MIC_VOTES Votes;
} EPIAP_MIC_VOTE_RESULT;

/* %SystemRoot%\Temp\EpiAudioProbe.log: one line, written through to the disk, before each
 * new register block. After a crash its last line names the block. */
typedef struct _EPIAP_MIC_LOG
{
    INT32  Status;              /* NTSTATUS of the first problem; the test runs without the log then */
    UINT32 Lines;
} EPIAP_MIC_LOG;

#define EPIAP_MIC_REG_COUNT     14
typedef struct _EPIAP_MIC_REG
{
    UINT32 Address;
    UINT32 Mask, Expected;      /* the bits that the specification predicts */
    UINT32 Value;
    UINT32 Read;                /* 0: not reached */
} EPIAP_MIC_REG;

typedef struct _EPIAP_MIC_REGS_RESULT
{
    EPIAP_HEADER    Header;
    EPIAP_GLINK     Glink;
    EPIAP_MIC_VOTES Votes;
    EPIAP_MIC_LOG   Log;
    EPIAP_STEP      Map;        /* NTSTATUS */
    EPIAP_STEP      Read;       /* LpassStatus: blocked values and a wrong version end the test */
    UINT32          Unexpected; /* bit n: Regs[n] differs from Expected */
    EPIAP_MIC_REG   Regs[EPIAP_MIC_REG_COUNT];
} EPIAP_MIC_REGS_RESULT;

#define EPIAP_MIC_FIFO_CPU0     0x1u        /* the other SoundWire command FIFO: only if the codec enumerates but never answers */
typedef struct _EPIAP_MIC_BUS_INPUT { UINT32 Flags; } EPIAP_MIC_BUS_INPUT;

/* Codec registers between the microphone pins and the SoundWire ports. */
#define EPIAP_MIC_PATH_REGS     16u
#define EPIAP_MIC_PATH_REG_LIST { 0x3001, 0x300E, 0x300F, 0x3011, 0x3022, 0x3025, 0x3026, 0x3103, \
                                  0x3127, 0x3408, 0x3409, 0x3410, 0x3411, 0x3457, 0x345A, 0x345B }

/* SoundWire master, codec and TX macro. Steps are LpassStatus unless noted. */
typedef struct _EPIAP_MIC_HW
{
    EPIAP_STEP MapRegs;         /* NTSTATUS */
    EPIAP_STEP Version;         /* VA macro */
    EPIAP_STEP Pins;            /* LPI pins 0, 1, 2, 14 and slew */
    EPIAP_STEP Clocks;          /* TX macro */
    EPIAP_STEP Identify;        /* SoundWire master, reads only */
    EPIAP_STEP MapReset;        /* NTSTATUS: GPIO83 */
    EPIAP_STEP ResetLow;
    EPIAP_STEP Gate;            /* clock gating of the SoundWire master off */
    EPIAP_STEP SwrStart;
    EPIAP_STEP ResetHigh;
    EPIAP_STEP Enumerate;
    EPIAP_STEP ReadId;
    EPIAP_STEP CodecInit;
    EPIAP_STEP Bias;
    EPIAP_STEP Converters;
    EPIAP_STEP Decimators;
    EPIAP_STEP Ports;
    EPIAP_STEP Unmute;
    EPIAP_STEP HighPass;
    EPIAP_STEP BusCheck;        /* SoundWire error bits since Ports */

    EPIAP_STEP PortsOff;        /* the way back; every step runs whatever happened to the others */
    EPIAP_STEP AnalogOff;
    EPIAP_STEP ResetHeld;
    EPIAP_STEP LpassOff;        /* macro clocks, pins and all other registers as before */

    UINT32 VaId0, VaId1;        /* 01, 0F */
    UINT32 SwrVersion, SwrParams, SwrLink, SwrInterrupts, SwrSlaves;
    UINT32 SwrIdLow[6], SwrIdHigh[6];
    UINT32 SwrCommands, SwrReadRetries;
    UINT32 Device;              /* number of the codec on the bus, 0: not found */
    UINT32 IdReads, IdMismatches;
    UINT32 Id[5];               /* 0x3401..0x3404, 0x34B0 */
    UINT32 Bias1, Bias3, Bias4; /* 0x3022, 0x3025, 0x3026: 0x63 when on */
    UINT32 PathRegs[EPIAP_MIC_PATH_REGS];   /* rec: codec registers read while recording, in the order of EPIAP_MIC_PATH_REG_LIST */
    UINT32 PathRegsRead;        /* how many of them are valid */
    EPIAP_PINREG ResetBefore, ResetActive, ResetAfter;
} EPIAP_MIC_HW;

typedef struct _EPIAP_MIC_BUS_RESULT        /* micswr and miccodec */
{
    EPIAP_HEADER    Header;
    UINT32          Flags;
    EPIAP_GLINK     Glink;
    EPIAP_MIC_VOTES Votes;
    EPIAP_MIC_LOG   Log;
    EPIAP_MIC_HW    Hw;
} EPIAP_MIC_BUS_RESULT;

#define EPIAP_MIC_RATE          48000u
#define EPIAP_MIC_MIN_MS        100u
#define EPIAP_MIC_MAX_MS        5000u
#define EPIAP_MIC_DEFAULT_MS    3000u
#define EPIAP_MIC_MAX_GAIN      20u         /* 1.5 dB per step */
#define EPIAP_MIC_DEFAULT_GAIN  6u
typedef struct _EPIAP_MIC_RECORD_INPUT
{
    UINT32 DurationMs;          /* 0: default; otherwise limited to EPIAP_MIC_MIN_MS..EPIAP_MIC_MAX_MS */
    UINT32 Channels;            /* 1 or 2 */
    UINT32 Gain;                /* converter gain, 0..EPIAP_MIC_MAX_GAIN */
    UINT32 Flags;               /* EPIAP_MIC_FIFO_CPU0 */
    UINT32 Input[2];            /* AMIC number for left (or mono) and right: 1, 3 or 5, not the same twice */
} EPIAP_MIC_RECORD_INPUT;

typedef struct _EPIAP_MIC_RECORD_RESULT
{
    EPIAP_HEADER Header;
    UINT32 DurationMs, Channels, Gain, Flags;   /* the values that were used */
    UINT32 Input[2];                            /* Input[1] is 0 for one channel */

    EPIAP_SMMU SmmuBefore;      /* before anything else; not safe: nothing was sent or switched on */
    EPIAP_SMMU SmmuAtMap;       /* right before the map command */
    EPIAP_SMMU SmmuMapped;      /* right after it */
    EPIAP_SMMU SmmuFirstWrite;  /* the ADSP has returned the first buffer */
    EPIAP_SMMU SmmuAfter;       /* after the teardown */

    EPIAP_STEP Alloc;           /* NTSTATUS */
    UINT32 BufferBytes;         /* what the ADSP may write to, without the guard pages */
    UINT32 BufferKept;          /* the ADSP may still use the buffer, so it is never freed */
    UINT64 BufferPa;
    UINT64 DspAddress;          /* BufferPa | 1 << 32 */

    EPIAP_GLINK     Glink;
    EPIAP_MIC_VOTES Votes;
    EPIAP_MIC_LOG   Log;
    EPIAP_MIC_HW    Hw;

    EPIAP_STEP PortConfig;      /* EPI_APR_STATUS, like the rest except Stream */
    EPIAP_STEP PortStart;
    EPIAP_STEP AsmOpen;
    EPIAP_STEP AsmEncoder;
    EPIAP_STEP AsmMap;
    EPIAP_STEP AdmOpenV5;
    EPIAP_STEP AdmOpenV8;       /* only when the ADSP refuses V5 */
    EPIAP_STEP AdmMatrix;
    EPIAP_STEP AsmRun;
    EPIAP_STEP Stream;          /* NTSTATUS */
    EPIAP_STEP AsmClose;
    EPIAP_STEP AsmUnmap;
    EPIAP_STEP AdmClose;
    EPIAP_STEP PortStop;
    UINT32 MapHandle;
    UINT32 CoppId;

    /* The buffer is filled with 0xA5 before the ADSP gets it, and again before each reuse. */
    UINT32 Untouched;           /* periods returned as done that still held only the fill pattern: the write was lost */
    UINT32 SlackDamaged;        /* periods with changes behind their end */
    UINT32 GuardDamaged;        /* the pages around the buffer were changed */

    UINT32 PeriodFrames;        /* 480: 10 ms */
    UINT32 PeriodBytes;
    UINT32 PeriodsQueued;       /* ASM_DATA_CMD_READ_V2 */
    UINT32 PeriodsDone;         /* ASM_DATA_EVENT_READ_DONE_V2, in order and valid */
    UINT32 PeriodsSkipped;      /* before the filters had settled; not part of the samples */
    UINT32 PeriodsShort;        /* less than PeriodBytes */
    UINT32 ReadErrors;
    UINT32 LastReadStatus;
    UINT32 FirstDoneUs;         /* from RUN to the first READ_DONE */
    UINT32 ShortestGapUs;       /* between two READ_DONE */
    UINT32 LongestGapUs;
    UINT32 TimeJumps;           /* the ADSP time stamps do not advance by one period: samples were lost */
    UINT32 StreamUs;

    UINT32 PcmOffset;           /* sizeof(EPIAP_MIC_RECORD_RESULT) */
    UINT32 PcmBytes;            /* 48 kHz, S16_LE, interleaved */
} EPIAP_MIC_RECORD_RESULT;
#define EPIAP_MIC_PCM_BYTES(ms, channels)   ((ms) * (EPIAP_MIC_RATE / 1000u) * 2u * (channels))

/* ---------------------------------------------------------------------------------------------
 * USB-C Analog Headset (Stage 0/1)
 * --------------------------------------------------------------------------------------------- */

#define EPIAP_FSA_REG_COUNT     32u
#define EPIAP_FSA_MODE_USB      0u
#define EPIAP_FSA_MODE_CTIA     1u
#define EPIAP_FSA_MODE_OMTP     2u

#define EPIAP_HPH_REG_COUNT     11u
typedef struct _EPIAP_FSA_SNAPSHOT
{
    UINT8 DeviceId;
    UINT8 Settings;             /* 0x04 */
    UINT8 Control;              /* 0x05 */
    UINT8 Status0;              /* 0x06 */
    UINT8 Status1;              /* 0x07 */
    UINT8 FuncEnable;           /* 0x12 */
    UINT8 JackStatus;           /* 0x17 */
    UINT8 Reserved;
} EPIAP_FSA_SNAPSHOT;

typedef struct _EPIAP_HEADSET_PROBE_RESULT
{
    EPIAP_HEADER    Header;
    EPIAP_STEP      FsaOpen;            /* NTSTATUS / FsaStatus */
    EPIAP_STEP      FsaDump;            /* FsaStatus */
    UINT8           FsaRegs[EPIAP_FSA_REG_COUNT];
    EPIAP_STEP      UcsiQuery;          /* NTSTATUS */
    UINT32          UcsiAvailable;
    UINT32          UcsiConnected;
    UINT32          UcsiPartnerType;    /* 6 == Audio Accessory */
    UINT32          UcsiAudioAccessory;
    UINT32          UcsiVersion;
    UINT32          UcsiCci;
    UINT32          UcsiMessageIn0;
    EPIAP_STEP      OpenSpmi;           /* NTSTATUS */
    EPIAP_RAIL      Rail[2];            /* L17 (0xD100), L18 (0xD200) */
    EPIAP_GLINK     Glink;
    EPIAP_STEP      Query;              /* EPI_APR_STATUS */
    EPIAP_STEP      VoteMacro;          /* block 3 */
    EPIAP_STEP      VoteDcodec;         /* block 4 */
    EPIAP_STEP      RxMclk;             /* 0x30E, 22.5792 MHz */
    EPIAP_STEP      RxNpl;              /* 0x30F, 22.5792 MHz */
    EPIAP_STEP      RxNplOff;
    EPIAP_STEP      RxMclkOff;
    EPIAP_STEP      DevoteDcodec;
    EPIAP_STEP      DevoteMacro;
    UINT32          HandleMacro, HandleDcodec;
    UINT32          VotesLeft;
    EPIAP_STEP      Map;                /* NTSTATUS */
    EPIAP_STEP      Read;               /* LpassStatus */
    UINT32          Unexpected;
    EPIAP_MIC_REG   Regs[EPIAP_HPH_REG_COUNT];
} EPIAP_HEADSET_PROBE_RESULT;

typedef struct _EPIAP_FSA_SWITCH_INPUT
{
    UINT32 Mode;                        /* EPIAP_FSA_MODE_* (0=usb, 1=ctia, 2=omtp) */
} EPIAP_FSA_SWITCH_INPUT;

typedef struct _EPIAP_FSA_SWITCH_RESULT
{
    EPIAP_HEADER       Header;
    UINT32             Mode;
    EPIAP_STEP         Open;            /* NTSTATUS */
    EPIAP_STEP         Probe;           /* FsaStatus */
    EPIAP_STEP         Switch;          /* FsaStatus */
    EPIAP_FSA_SNAPSHOT Before;
    EPIAP_FSA_SNAPSHOT After;
} EPIAP_FSA_SWITCH_RESULT;

typedef struct _EPIAP_HPH_TONE_INPUT
{
    UINT32 DurationMs;                  /* 0: 1500; clamped 100..5000 */
    INT32  AmplitudeDb;                 /* 0: -24; clamped -60..-12 */
    UINT32 Mode;                        /* EPIAP_FSA_MODE_CTIA (1) or _OMTP (2); 0 defaults to CTIA */
    UINT32 Gain;                        /* WCD9385 HPH analog gain 0..20; 0xFFFFFFFF = default 16 */
} EPIAP_HPH_TONE_INPUT;

typedef struct _EPIAP_HPH_TONE_RESULT
{
    EPIAP_HEADER       Header;
    UINT32             DurationMs;
    INT32              AmplitudeDb;
    UINT32             Mode;
    UINT32             Gain;
    EPIAP_SMMU         SmmuBefore;
    EPIAP_SMMU         SmmuAtMap;
    EPIAP_SMMU         SmmuMapped;
    EPIAP_SMMU         SmmuFirstRead;
    EPIAP_SMMU         SmmuAfter;
    EPIAP_STEP         Alloc;
    UINT32             BufferBytes;
    UINT32             BufferKept;
    UINT64             BufferPa;
    UINT64             DspAddress;
    EPIAP_GLINK        Glink;
    EPIAP_STEP         FsaSwitch;       /* FsaStatus */
    EPIAP_STEP         FsaRestore;      /* FsaStatus */
    EPIAP_STEP         VoteMacro;
    EPIAP_STEP         VoteDcodec;
    EPIAP_STEP         TxMclk;
    EPIAP_STEP         TxNpl;
    EPIAP_STEP         RxMclk;
    EPIAP_STEP         RxNpl;
    EPIAP_STEP         RxPins;
    EPIAP_STEP         RxClocks;
    EPIAP_STEP         RxSwrStart;
    EPIAP_STEP         RxEnumerate;
    EPIAP_STEP         HphEnable;
    EPIAP_STEP         RxInterp;
    EPIAP_STEP         RxPorts;
    EPIAP_STEP         PortConfig;      /* 0xB030 */
    EPIAP_STEP         PortStart;
    EPIAP_STEP         AsmOpen;         /* session 3 */
    EPIAP_STEP         AsmMap;
    EPIAP_STEP         AsmFormat;
    EPIAP_STEP         AdmOpen;
    EPIAP_STEP         AdmMatrix;
    EPIAP_STEP         AsmRun;
    EPIAP_STEP         Stream;
    EPIAP_STEP         AsmClose;
    EPIAP_STEP         AsmUnmap;
    EPIAP_STEP         AdmClose;
    EPIAP_STEP         PortStop;
    UINT32             TxSwrDevice;
    UINT32             RxSwrDevice;
    UINT32             HandleMacro;
    UINT32             HandleDcodec;
    UINT32             MapHandle;
    UINT32             CoppId;
    UINT32             PeriodsTotal;
    UINT32             PeriodsWritten;
    UINT32             PeriodsDone;
    UINT32             WriteErrors;
    UINT32             VotesLeft;
} EPIAP_HPH_TONE_RESULT;

/* Same layout in the ARM64 driver and the ARM64 program. */
static_assert(sizeof(EPIAP_HEADER) == 24, "EPIAP_HEADER");
static_assert(sizeof(EPIAP_STEP) == 16, "EPIAP_STEP");
static_assert(sizeof(EPIAP_TRACE) == 24, "EPIAP_TRACE");
static_assert(sizeof(EPIAP_TFA_SNAPSHOT) == 156, "EPIAP_TFA_SNAPSHOT");
static_assert(sizeof(EPIAP_SMMU) == 76, "EPIAP_SMMU");
static_assert(sizeof(EPIAP_TONE_INPUT) == 12, "EPIAP_TONE_INPUT");
static_assert(sizeof(EPIAP_FSA_SNAPSHOT) == 8, "EPIAP_FSA_SNAPSHOT");
static_assert(sizeof(EPIAP_FSA_SWITCH_INPUT) == 4, "EPIAP_FSA_SWITCH_INPUT");
static_assert(sizeof(EPIAP_HPH_TONE_INPUT) == 16, "EPIAP_HPH_TONE_INPUT");
