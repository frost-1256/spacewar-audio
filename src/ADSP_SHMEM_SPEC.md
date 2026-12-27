# ADSP shared memory address, SMMU SID 0x1801 and ADM V5/V8 (Stage A-2)

Follow-up to `GLINK_APR_SPEC.md` section 8, points 1 and 2. All results are from static disassembly, the stock device tree
and register dumps already in the repository. Nothing was run on the phone for this document.

## 1. Answer

1. **Address to pass**: `DspAddr = PA | (1ULL << 32)`, so `shm_addr_lsw = PA[31:0]` and `shm_addr_msw = 1`.
   The buffer must be physically contiguous, 4 KiB aligned, a multiple of 4 KiB, and **entirely below 4 GiB**.
   This holds only while stage 1 of context bank 22 is off (`SCTLR.M = 0`), which must be read first (section 4).
2. **Never pass a plain PA (`msw = 0`)**. Bits 32..35 select the stream ID. `msw = 0` means SID `0x1800`, which has no
   entry in the live stream table, and unmatched streams fault on this phone.
3. **SID `0x1801` is already routed under Windows**: live `SMR[23] = 0x80001801`, `S2CR[23] = 0x00000016` (context bank 22,
   type translation). No driver of ours has to program an SMR or S2CR.
4. **ADM V8 is not required, but should be the default.** The stock firmware accepts V5 and V8 and reports ADM API version
   **4**. The stock kernel uses V8 from version 3 on, so V8 is the path that was used with this firmware.

**Not proven:** the live value of `CB22.SCTLR` was never read, and stage 2 (hypervisor) permission for SID `0x1801` on HLOS
memory is inferred from the stock drivers. The checklist in section 7 tests the first and limits the exposure to the second.
It lowers the risk; it cannot promise zero risk.

## 2. Sources

| Prefix | File | SHA-256 (first 16) |
|---|---|---|
| `S:` | `woa-kodiak/Drivers/SOC/System/SMMU/qcsmmu7325.sys` (+ `.inf`) | `52c04baa7fc36a6e` |
| `A:` | `woa-kodiak/Drivers/Audio/ADCM/qcadcm7325.sys` | `fe9d86b2acc3a149` |
| `R:` | `woa-kodiak/Drivers/Audio/RPC/ADSPRPC/qcadsprpc7325.sys` | `af36a1d2c2e903e3` |
| `K:` | `stock-rom/vx/lib/modules/q6_dlkm.ko` (`.text` offsets) | `fcd15a40aa3f8e3a` |
| `D:` | `image/adsp.mdt` + `adsp.b00..b36` in `stock-rom/parts/modem.img`, `ADSP.HT.5.5-00961-LAHAINA-1` (virtual addresses) | mdt `3366371d178dd748` |

`S:`, `A:` and `R:` are RVAs. `D:` was disassembled with a Hexagon `llvm-objdump`. Live data: `akatsuki/build/v147/w4b0`,
`v148/w4b_live` and `v148/w4b_stop`, file `AppsSmmuGr0.bin` (2026-12-25; the four values used here are the same in all three).

`qcaucd7325.sys` and `qcaudminiport7325.sys` contain no SMMU, VCM or contiguous-memory code. `qcsubsys7325.sys` allocates
contiguous memory but contains no SMMU or VCM strings; it was not analysed further.

## 3. SMMU facts

### 3.1 Device tree (`spacewar.dts`)

- `qcom,msm-audio-ion` (line 20918): `iommus = <0x1a 0x1801 0x00>`, `qcom,smmu-sid-mask = <0x00 0x0f>`, `qcom,smmu-version = 2`,
  IOVA pool `0x10000000..0x1FFFFFFF`. Phandle `0x1a` is `apps-smmu@15000000`: **SID `0x1801` is on the APPS SMMU**.
  There is no separate LPASS SMMU node for it.
- `adsp_tbu@151f5000` covers streams `0x1800..0x1BFF`.
- Neighbours: `0x1803..0x1805` FastRPC, `0x180F` USB audio, `0x1826` SLIMbus. `0x1821` does not occur in this device tree.
- `audio_cma_region` and `adsp_region` are restricted to addresses below 4 GiB (`alloc-ranges = <0 0 0 0xffffffff>`).

### 3.2 ACPI

- `DSDT.dsl`: `MMU0` (`QCOM0A09`, `0x15000000`, 1 MiB) is the APPS SMMU, `IMM0` (`QCOM068F`) the IOMMU wrapper.
  `\_SB.ADSP.ADCM` has only `_DEP {MMU0, IMM0}`. It has no `_DMA` and no address resources. The DSDT does not mention
  `ADCMResources.bin` or `RADS.bin`.
- `IORT` (Kodiak): SMMU node `0x15000000`, named component `\_SB.ADSP.ADCM` maps input `0x07030000` to **SID `0x1801`**. The same
  `0x07030000` is `AudioAridBase` in `qcadcm7325.inf`.
- `qcsmmu7325.inf`: client 7 (`LPASS_Q6`): `0x1801` -> CB `0x16` (`S1_AUDIO_1`), `0x1826` -> CB `0x17`, `0x180F` -> CB `0x18`.
  The comments say stage 1 stays disabled until `VcmActivate`, and that SLIMbus, UART and QDSS use physical addresses that way.

### 3.3 Live registers (APPS SMMU, read-only snapshot of v147/v148)

| Register | Value | Meaning |
|---|---|---|
| `sCR0` | `0x00200402` | `CLIENTPD = 0` (SMMU active), **`USFCFG = 1`: unmatched streams fault** |
| `IDR0` / `IDR1` | `0x4C017E4B` / `0x6000003D` | 75 SMRs / 61 context banks, 4 KiB pages, bank 0 at `+0x80000` |
| `sGFSR` | `0` | no global fault |
| `SMR[23]` / `S2CR[23]` | `0x80001801` / `0x00000016` | SID `0x1801`, mask 0 -> CB 22, type 0 (translation) |
| unused entries | `S2CR = 0x000200FF` | type 2 (fault) |

No valid SMR matches `0x1800`. Apart from banks inherited from XBL (CB 0..6), the table follows the order and bank numbers of
`qcsmmu7325.inf`, so `qcsmmu7325.sys` owns it.
The hypervisor may hide entries of its own, so "not visible" does not say what secure software does with `0x1800`.
It is not usable for our buffers in any case.

### 3.4 What `qcsmmu7325.sys` does

- `SmmuInitHardware` (`S:25328`) writes `sCR0` with bit 10 (`USFCFG`) set and bit 0 (`CLIENTPD`) clear (`S:26640`..`266b4`).
  So SM7325 under Windows does **not** bypass unmatched streams.
- For each bank it writes `CBAR` with type 1 (stage 1, stage 2 bypass) and invalidates the TLB (`S:26398`..`267e4`).
- `CBn.SCTLR` is written by one helper only (`S:13178`), with two callers: activate (`S:b2a0`, sets bit 0) and deactivate
  (`S:b6b8`, clears bit 0). Hardware init does not touch it. With no `VcmActivate` on CB 22, stage 1 is expected to be off.
- Precedent on this phone: MDP bank CB 4 was read with `SCTLR = 0xE0` (`M = 0`) while the display scanned out physical addresses.

If `qcadcm7325.sys` gets as far as `AdcmSmmuInit`, it activates CB 22 with its own page table. A plain PA would then fault.

## 4. Read-only check of SID 0x1801

All reads are 32-bit. `B = 0x15000000`. The GR0 page and a context-bank page (CB 4) have been read safely this way by
`epi_hw.cxx` (`EpiAppsSmmuSnap`). CB 22 itself has not been read yet.

```text
sCR0  = R32(B + 0x000)          IDR0 = R32(B + 0x020)     IDR1 = R32(B + 0x024)     sGFSR = R32(B + 0x048)
NSMR  = IDR0 & 0xFF
for i in 0..NSMR-1:
    SMR  = R32(B + 0x800 + 4*i)      S2CR = R32(B + 0xC00 + 4*i)
    hit  = (SMR >> 31) && (((0x1801 ^ SMR) & ~(SMR >> 16)) & 0x7FFF) == 0
exactly one hit is required
TYPE  = (S2CR >> 16) & 3             # 0 translation, 1 bypass, 2 fault
CB    = S2CR & 0xFF

SHIFT = (IDR1 >> 31) ? 16 : 12       NPAGE = 1 << (((IDR1 >> 28) & 7) + 1)
CBx   = B + ((NPAGE + CB) << SHIFT)  # CB 22 -> 0x15096000
SCTLR = R32(CBx + 0x000)     TTBR0 = R32(CBx + 0x020), R32(CBx + 0x024)     TCR = R32(CBx + 0x030)
FSR   = R32(CBx + 0x058)     FAR   = R32(CBx + 0x060), R32(CBx + 0x064)     FSYNR0 = R32(CBx + 0x068)
```

Never read past `NSMR` or `IDR1[7:0]`. Do not write any of these registers. `FSR & 0x1FE` are the fault bits; other bits can be
set without a fault (CB 4 reads `0x400`).

| Result | Address to use |
|---|---|
| one hit, `TYPE = 0`, **`SCTLR & 1 = 0`** | `PA \| 1<<32` (section 5) |
| one hit, `TYPE = 1` | `PA \| 1<<32`. Not the expected state; find out who changed it first |
| `TYPE = 0`, `SCTLR & 1 = 1` | **stop**: another driver owns the bank. Only an IOVA from that owner's domain works |
| no hit, more than one hit, or `TYPE = 2` | **stop** |

## 5. Address and buffer format

### 5.1 Why `msw = 1`

Three independent implementations agree:

- **Stock kernel**: `msm_audio_ion_probe` computes `(sid & mask) << 32` (`K:54d9c`..`54da8`) and `msm_audio_ion_map_buf` ORs it into every
  address (`K:540e4`..`540ec`). For `0x1801 & 0xF` this is bit 32.
- **`qcadcm7325.sys`**: `AdcmSmmuMapMemory` gets the device address, and if its upper half is 0 builds `ipa_msw` from the low SID
  bits, which gives 1, then stores `addr | ipa_msw << 32` (`A:8693c`..`869a4`). `ar_shmem_alloc` hands out this value (`A:4f8c0`..`4f8d0`).
- **`qcadsprpc7325.sys`** also ORs a per-session value shifted by 32 into its device addresses (`R:242f0`..`242fc`).

The firmware does not add the bit. Its map handler passes `{msw, lsw} >> 12` to QuRT unchanged (`D:b057f758`..`b057f764`).

Why the PA must be below 4 GiB: bits 32..35 carry the SID, so a higher PA would change the stream or be cut off. The page tables
of Linux and ADCM hold IOVAs without bit 32, so the SMMU sees only the lower part.

### 5.2 How Windows drivers allocate

- **ADCM**: `MmAllocatePagesForMdlEx` with flags `0x14` (fully required, prefer contiguous) in `0x80000000..0x400000000`, then maps
  the MDL with `MemoryCacheType = 2` (`MmWriteCombined`) (`A:84c68`). The pages can be scattered, so it always maps them through
  the SMMU driver: `VcmReserveAligned`, `VcmBack`, `VcmGetDevAddr`, IOVA range `0..0x1FFFFFFF`. It uses neither `IoGetDmaAdapter`
  nor `AllocateCommonBuffer`. This path has no hypervisor memory-assign call.
- **ADSPRPC**: `MmAllocateContiguousMemorySpecifyCache` plus its own VCM domain (other SIDs).

### 5.3 What we do

- `MmAllocateContiguousMemorySpecifyCache`, highest address `0xFFFFFFFF`, `MmWriteCombined` or `MmNonCached`. Do not rely on cache
  coherency: IORT gives ADCM `Cache Coherency = 0`. Issue a full barrier after filling and before `WRITE_V2`.
- Check `PA + Size <= 0x100000000` and both 4 KiB alignments in code. Refuse otherwise.
- Use the **same 64-bit `DspAddr`** (with bit 32) in the map command and in every `ASM_DATA_CMD_WRITE_V2`.
- Free the buffer only after a successful unmap, and after the last `WRITE_DONE`. If the ADSP restarts or the unmap fails, keep
  the buffer allocated for good.

Fallback, only if section 4 shows that a page table is needed: query the interface `{c178bd17-15dc-4145-a907-61327ec6284d}` from
the SMMU device class `{36079ae4-78e8-452d-af50-0cff78b2f1ca}` (`A:85d68`) and follow `AdcmSmmuInit` (`A:86138`, client ID 7). It takes over
CB 22 and is a separate piece of work.

## 6. Commands

### 6.1 `ASM_CMD_SHARED_MEM_MAP_REGIONS` (`0x10D92`)

Stock kernel, `q6asm_memory_map_regions` (`K:20fa0`..`21034`):

| Offset | Field | Value |
|---|---|---|
| 0x00 | APR header, 20 bytes | `hdr_field = 0x0250`, size `0x1C + 12*n` |
| 0x14 | `mem_pool_id` u16 | **3** |
| 0x16 | `num_regions` u16 | n |
| 0x18 | `property_flag` u32 | **0** (physical), also with the SMMU enabled |
| 0x1C + 12*i | `shm_addr_lsw`, `shm_addr_msw`, `mem_size_bytes` | u32 each |

Firmware checks (`D:b05819b4`, `D:b057f2c8`): pool 3 or 4; `property_flag` 0 (physical) or 1 (virtual), anything else fails; at least one
region; `lsw` and size multiples of 4 KiB. `epi_q6apr.cxx` already builds this layout and checks the 4 KiB rules.
**It does not check `msw`**; the caller must.

### 6.2 ADM version

The firmware answers `AVCS_CMD_GET_FWK_VERSION` from eight small functions (table `D:b06e5c58`). Expected from A-0:

| Service ID | 3 core | 4 AFE | 7 ASM | **8 ADM** | 9 | 10 | 11 | 13 |
|---|---|---|---|---|---|---|---|---|
| API version | 5 | 10 | 2 | **4** (`D:b022315c`) | 2 | 1 | 2 | 3 |

- The stock kernel picks V8 when the ADM version is 3 or more (`K:9e4c`..`9e58`), otherwise V5/V6.
- The firmware dispatcher (`D:b02266d4`, table `D:b06da790`) handles `0x10326` (V5), `0x10356` (V6) and `0x1036A` (V8).
- **V5 is accepted**: the payload must be exactly `0x1C` bytes (`D:b0226984`, `D:b0227038`), at most 8 channels. This is what
  `EPI_PKT_ADM_OPEN_V5` sends (48 bytes with header).

Use V8 if the reported version is 3 or more, V5 otherwise. The rest of the ADM sequence (`0x10325`, `0x10327`) is unchanged.

### 6.3 `ADM_CMD_DEVICE_OPEN_V8` (`0x1036A`) layout

Built at `K:9e8c`..`9f54` and `K:a240`..`a2a0`, parsed at `D:b0224c58`..`b0224ce4`; both agree. Offsets include the 20-byte header.

| Offset | V5 (`0x10326`) | V8 (`0x1036A`) |
|---|---|---|
| 0x14 | `flags` u16 | `flags` u16 |
| 0x16 | `mode_of_operation` u16 | `mode_of_operation` u16 |
| 0x18 | `endpoint_id_1` u16, `endpoint_id_2` u16 | **`topology_id` u32** |
| 0x1C | `topology_id` u32 | `endpoint_id_1` u16, `endpoint_id_2` u16 |
| 0x20 | `dev_num_channel` u16, `bit_width` u16 | `endpoint_id_3` u16, `compressed_data_type` u16 |
| 0x24 | `sample_rate` u32 | `dev_num_channel` u16, `bit_width` u16 |
| 0x28 | `dev_channel_mapping[8]` u8 | `sample_rate` u32 |
| 0x2C | (end at 0x30) | `dev_channel_mapping[n]` u8, n rounded up to a multiple of 4, at most 32 |

```c
typedef struct _EPI_PKT_ADM_OPEN_V8
{
    EPI_APR_HDR Hdr;            // src/dst port = AFE port ID, as in V5
    UINT16 Flags;               // 0 = legacy session
    UINT16 Mode;                // 1 = playback
    UINT32 TopologyId;
    UINT16 Endpoint1;           // AFE port ID; 0xFFFF is rejected
    UINT16 Endpoint2;           // 0xFFFF = unused
    UINT16 Endpoint3;           // 0xFFFF = unused
    UINT16 CompressedDataType;  // 0 for PCM
    UINT16 Channels;            // endpoint 1 block starts here
    UINT16 BitWidth;            // 16, 24 or 32
    UINT32 SampleRate;
    UINT8  ChannelMap[32];      // wire: ((Channels + 3) & ~3) bytes
} EPI_PKT_ADM_OPEN_V8;          // wire size = 0x2C + ((Channels + 3) & ~3); stereo = 0x30
```

- Set `pkt_size` to the wire size, not to `sizeof`. The firmware rejects a payload shorter than `0x18 + roundup4(channels)` (`D:b0227bb0`).
- If `Endpoint2` is not `0xFFFF`, the firmware expects a second endpoint block. Leave it at `0xFFFF`.
- Response: **`0x1036B`**. The kernel handles it in the same case as `0x10329` (`K:8488`), so the payload is `{status u32, copp_id u16, reserved u16}`.

## 7. Go/no-go checklist for Stage A-2

Run after A-0 and A-1 pass. Every "no" means stop and send nothing further.

**Gate 1: read only**

1. A-0 reported ADM 4 and ASM 2 (section 6.2). Another set of numbers means another firmware: read section 6 again before going on.
2. Run the check of section 4. Go only if `sCR0 & 1 = 0`, exactly one SMR hit for `0x1801`, `TYPE = 0`, `CB = 22`, **`SCTLR & 1 = 0`**,
   `FSR & 0x1FE = 0`, `sGFSR = 0`. Save all values.
3. `qcadcm7325.sys` is not running, so nobody activates CB 22 later.

**Gate 2: map only, no audio**

4. Allocate one 64 KiB buffer as in section 5.3, filled with zeros. Assert `PA + Size <= 4 GiB`, alignment, and `DspAddr >> 32 == 1`.
   Make these hard checks in the driver, not log lines.
5. Repeat step 2 right before sending, then send one map command with one region, with a timeout.
6. Go if `0x10D93` returns a non-zero handle. Read `FSR`, `FAR`, `FSYNR0` and `sGFSR` again; all must be unchanged.
7. Unmap, check the status, check that the APR channel is still connected. Mapping success only proves that the ADSP made a TLB
   entry, not that it can read the memory.

**Gate 3: first real access, silent**

8. Map again and run the sequence of `GLINK_APR_SPEC.md` section 7 with **one buffer of zeros** and the amplifier muted.
   This is the first DMA read and the first test of stage 2 permission. Save all logs first: a fault here can restart the ADSP.
9. Go if `WRITE_DONE` (`0x10D99`) returns status 0 with the same address, and the fault registers are still unchanged.

**Gate 4: sound**

10. Send the 440 Hz sine at low level, then stop, close, unmap and free in that order.

**On a fault or ADSP restart**: send nothing more, record `FSR`/`FAR`/`FSYNR0` of CB 22 and `sGFSR`, keep the buffer allocated, and do not
retry with another address format. A `FAR` equal to `PA` in CB 22 means that stage 1 is on. A fault in `sGFSR` with nothing in CB 22 points
to a wrong SID (`msw`). No fault visible to HLOS points to stage 2.
