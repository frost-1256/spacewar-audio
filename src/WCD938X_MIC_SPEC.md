# Internal microphones: WCD938x, SoundWire TX, Bolero TX macro and Q6APR capture (Stage A-4)

Hardware and protocol reference for recording on the Nothing Phone (1) (`spacewar`, SM7325, stock ADSP
`ADSP.HT.5.5-00961-LAHAINA-1`). **Everything here is static analysis. Nothing in this document has run on the phone yet**,
except where an earlier phone log is cited.

| Tag | Meaning |
|---|---|
| **[VERIFIED]** | read directly from the cited file or binary. It says what stock does, not that our code works |
| **[INFERRED]** | conclusion from verified facts, not read anywhere directly |
| **[NEEDS PHONE PROBE]** | cannot be settled from the files on this PC |

## 1. Results

1. **The LPASS registers can be used from Windows, but only after two ADSP votes.** Send
   `AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST` (`0x000100F4`) for block **3** (`LPASS_HW_MACRO`) and block **4**
   (`LPASS_HW_DCODEC`). `CLOCK_SET` alone is not enough. Both go through the existing GLINK/APR path (§4.2).
2. **They are not reserved for the ADSP.** Qualcomm's own Windows driver for this SoC, `qcaucd7325.sys`, maps `0x03230000`,
   `0x03220000`, `0x032A90A8` and `0x0355A000` with `MmMapIoSpaceEx`, after a vote for block 3 (§4.3).
3. **PM7325 L17 is not needed for the microphones**, only for the headphone output. The microphones need L18 and BOB, and both
   are very probably on already (§4.1). A read-only SPMI query can check L18.
4. **Bring-up target:** AMIC1 -> ADC1 -> SoundWire TX1_CH1 -> `SWR_MIC0` -> DEC1 -> `TX_CDC_DMA_TX_3` (AFE port **`0xB037`**),
   48 kHz, 16 bit, mono.
5. **The same SMMU address works for capture**: SID `0x1801`, `PA | 1 << 32`. The write direction itself is
   [NEEDS PHONE PROBE] (§7.6).
6. **For speaker and microphone at the same time, both must share one APR session** (§7.7). This is the largest design change
   for `EpiAudio.sys`.

No read sequence can be promised to have zero crash risk. An access to an unclocked LPASS register ends in WHEA `0x124`, which
`__try` cannot catch. §8 puts the risk into one identified read, after all checks that are possible without it.

### 1.1 Corrections to the task brief and to older notes

| Item | Earlier value | Correct | Source |
|---|---|---|---|
| Bolero TX macro | `0x03340000` | **`0x03220000`** | DTS 22950 |
| Mixer files | `sku_lahaina` | **`sku_yupik/mixer_paths_yupikqrd.xml`** | card name `lahaina-yupikqrd-snd-card`, DTS 23251 |
| AFE port of `TX_CDC_DMA_TX_3` | `0x9007` | **`0xB037`** (`0x9007` is `PRIMARY_TDM_TX_3`) | Q6 `150b0`; DTS `msm-dai-cdc-dma-dev.45111` |
| `AFE_PARAM_ID_CODEC_DMA_CONFIG` | `0x10288` | **`0x000102B8`** | Q6 `151e4` (`0x1020E + 0xAA`) |
| `ASM_DATA_EVENT_READ_DONE_V2` | `0x10DAD` | **`0x00010D9A`** | VK and ML headers agree |
| `DIGITAL_CDC_CORE_CLK` (`0x303`) | needed | not used on this phone; the IDs are `0x30C` and `0x30D` | DTS 26116..26131 |
| Chip ID `0x010D` separates WCD9380 and WCD9385 | yes | no, it is the family. The variant is in `EFUSE_REG_0` | WCD `294c`..`2b28` |
| VA macro in the microphone path | in the data path | not in the data path, but three of its registers must be written (§5.2) | DTS 22929, CDC `3b44` |
| PMIC LDO pages (`review-pep-d/xbl_ldo3_scan.md`) | `0x4000 + 0x100 * (n - 1)` | **`0xC100 + 0x100 * (n - 1)`** | phone log `harvest/pep_inject9.log`, §4.1 |

Values of the brief that were confirmed: SWR TX `0x03230000`, LPI TLMM `0x033C0000`, SWR RX `0x03210000`,
`OPEN_READ_V3` `0x10DB4`, `READ_V2` `0x10DAC`, TX `matrix_id` 1, reset on GPIO83.

## 2. Sources

| Tag | File | SHA-256 (first 16) |
|---|---|---|
| DTS | `silicium/Mu-Silicium/Resources/DTBs/spacewar.dts` (number = line) | `90aa5fc24601f8eb` |
| MIX | `stock-rom/vx/etc/audio/sku_yupik/mixer_paths_yupikqrd.xml` (line) | `e6523bc810a267e4` |
| PLT | `stock-rom/vx/etc/audio/sku_yupik/audio_platform_info_yupikqrd.xml` (line) | `b92ac601ce2ee631` |
| SWR | `stock-rom/vx/lib/modules/swr_ctrl_dlkm.ko` (`.text` offset) | `3d6641c18bc20a4e` |
| TXM | `.../tx_macro_dlkm.ko` | `255065693daa4dac` |
| CDC | `.../bolero_cdc_dlkm.ko` | `eec75f4709fb862e` |
| WCD | `.../wcd938x_dlkm.ko` | `63d8d5370c59382c` |
| MCH | `.../machine_dlkm.ko` | `68e724cfd93f887d` |
| Q6 | `.../q6_dlkm.ko` | `fcd15a40aa3f8e3a` |
| AUCD | `silicium/woa-kodiak/Drivers/Audio/Device/qcaucd7325.sys` (RVA) | `af7ae7ae0080828a` |
| ADSP | `adsp.mdt` + `adsp.b00..b36` in `stock-rom/parts/modem.img` (virtual address) | `adsp.mdt` `3366371d178dd748` |
| VK | `LineageOS/android_kernel_nothing_sm7325`, `lineage-20` at `a98c4ebe6f1a`, `techpack/audio` | |
| ML | `torvalds/linux` master at `a79543c10b20` | |

The modules are the ones directly in `lib/modules` (vermagic `5.4.274-qgki-g4670d6bdb795`), not the `5.4-gki` variants.
`silicium/los-kernel-full` contains no audio sources, so VK and ML were read from GitHub.

**Provenance.** This is an independent open-source implementation based on reverse engineering and on public hardware
descriptions. The GPL-2.0 driver sources in VK and ML **were opened** for this document, to obtain register names, bit fields
and the order of operations. This document contains numbers, layouts and sequences, no copied code. Write the implementation
from this document. The constants and sequences that matter were then compared with the stock binaries; where a binary address is
given, the value was read there.

ADSP evidence comes from a search for constants in Hexagon code (no Hexagon disassembler was available), so it only shows that
the firmware compares with or builds a value. The method found the known `0x1036A` comparisons of `ADSP_SHMEM_SPEC.md`.

## 3. Capture path

### 3.1 Microphones [VERIFIED: MIX 2254..2269, 2346..2364; DTS 23148..23165, 23255]

`handset-mic` and `speaker-mic` use the same two microphones. `voice-rec-mic` and `camcorder-mic` are `handset-mic`.

| | AMIC1 (first target) | AMIC5 (second channel) |
|---|---|---|
| Codec converter | ADC1 (TX0), no input mux | ADC4 (TX3), `ADC4 MUX` = `INP5` |
| Bias | MIC BIAS1, 2.75 V | MIC BIAS4, 2.75 V |
| Codec data port | DP1, channel mask `0x1` | DP2, channel mask `0x2` |
| Master port | 1, mask `0x1` = `SWRM_TX1_CH1` (`0x22`) | 2, mask `0x2` = `SWRM_TX2_CH2` (`0x27`) |
| TX macro input | `SWR_MIC0` (mux value 1) | `SWR_MIC5` (mux value 6) |
| Decimator | DEC1 | DEC2 |
| AFE port, channel mask bit | `0xB037`, bit 1 | `0xB037`, bit 2 |
| Gain code, handset / speaker | 6 / 8 (9 / 12 dB) | 6 / 8 (9 / 12 dB) |
| Converter mode | `ADC_LP` (MIX 385) | `ADC_LP` (MIX 388) |
| Digital volume | 84 = 0 dB, register `0x00` | same |

- The ports come from `qcom,tx_swr_ch_map` (DTS 23144) and `qcom,swr-port-mapping` (DTS 22974).
- Gain: 21 steps for 0..30 dB, so 1.5 dB per step [VERIFIED: ML `wcd938x.c`]. VK declares 0.25 dB per step for the same field;
  the ML value is more plausible for a 0..30 dB amplifier [INFERRED].
- Position: **unknown.** An earlier version of this document called AMIC1 the bottom and AMIC5 the upper rear microphone, from the
  microphone table of PLT (307 and following). That table starts with the comment "below values are for ref purpose to OEM, doesn't contain
  actual hardware info on MTP", so it proves nothing.
- **There is a third microphone: AMIC3.** The factory test of Nothing has the devices `SND_DEVICE_IN_AT_AMIC1`, `AT_AMIC3`, `AT_AMIC5` and
  `AT_AMIC3_5` (PLT 294..297) with the paths `amic1`, `amic3`, `amic5` and `at-amic3_5` (MIX 2033, 2053, 2071, 3715). See section 3.1a.
- **On the phone AMIC1 records only noise, AMIC5 records sound** (EpiAudio 1.1.0.0, 880 Hz from the speakers). The noise on AMIC1 follows the
  converter gain, so everything behind the input of ADC1 works. Section 11, item 12.
- The `speaker-mic` and `handset-mic` paths do not enable the digital microphones or the VA macro inputs.

```text
            AMIC1 -> ADC1 -> DP1.ch1 == SoundWire TX, data line 1 ==> master port 1.ch1 -> SWR_MIC0 -> DEC1 --+
            AMIC5 -> ADC4 -> DP2.ch2 == SoundWire TX, data line 0 ==> master port 2.ch2 -> SWR_MIC5 -> DEC2 --+
   TX_CDC_DMA_TX_3 (AFE 0xB037) -> ADM COPP (live record) -> TX matrix (1) -> ASM read stream -> DDR <----------+
```

### 3.1a AMIC3 [VERIFIED: MIX 2053, 3715; WCD `3854`..`3af4`; DTS 23144, 23255; not tried on the phone]

| | AMIC3 |
|---|---|
| Codec converter | ADC2 (TX1), `ADC2 MUX` = `INP3`: `0x3127` bit 7 = 1 (0 is AMIC2, the headset), bit 4 = 0 (`NO_HDR12`) |
| Bias | MIC BIAS3, `0x3025`, 2.75 V |
| Codec data port, master port | DP1 and port 1 like AMIC1, channel mask `0x2` = `SWRM_TX1_CH2` (`0x23`). With AMIC1 at the same time: mask `0x3` |
| TX macro input | `SWR_MIC1` (mux value 2), CFG0 bit 7 = 0 |
| Gain, high-pass hold, mode, clock | `300F [1F]`, `300F [20]`, `3410 [F0]=50`, `3409 [20]` |
| Off | `3410 [F0]=00`, `3409 [20]=00`, `3025 [C0]=00` |

### 3.2 Register blocks

| Block | Base | Size | Source |
|---|---|---|---|
| RX macro / SWR RX (headset only) | `0x03200000` / `0x03210000` | `0x1000` / `0x2000` | DTS 22996, 23017; ML |
| **TX macro** | **`0x03220000`** | `0x1000` | DTS 22950; ML; AUCD `1a088` |
| **SWR TX master** | **`0x03230000`** | `0x2000` | DTS 22970; ML; AUCD `359d0` |
| SWR TX clock-gate control | `0x032A90A8` | 4 | DTS 22968; AUCD `31db8` |
| **VA macro** (version, frame-sync generator) | `0x03370000` | `0x1000` | DTS 22937; ML; AUCD `1a070` |
| **LPI TLMM** | `0x033C0000`, `0x1000` per pin | `0x20000` | DTS 20953; ML |
| LPI slew register | `0x0355A000` | 4 | DTS 20956; AUCD `31590` |

The DTS gives size 0 for these nodes; the sizes are from ML `kodiak.dtsi`. All accesses are **32-bit aligned**. TX and VA macro
registers carry 8-bit values (VK `bolero_ahb_write_device`).

**Do not touch** `0x03000000`, `0x03380000` and `0x03900000`: ML marks these clock controllers "Owned by ADSP firmware".
Of the block at `0x03300000` nothing is needed either.

### 3.3 LPI pins [VERIFIED: DTS 22506..22632, 23192; VK `pinctrl-lpi.c`; ML `pinctrl-sc7280-lpass-lpi.c`]

Control register at `0x033C0000 + 0x1000 * n`: pull `[1:0]` (0 none, 1 down, 2 keeper, 3 up), function `[5:2]`, drive `[8:6]`
(mA / 2 - 1), output enable `[9]`. Offset `+4`: bit 0 input, bit 1 output.

| LPI pin | Signal | Address | Active | Sleep | Slew bits |
|---:|---|---|---|---|---|
| 0 | TX clock | `0x033C0000` | `0x004` | `0x005` | `[1:0]` |
| 1 | TX data 0 | `0x033C1000` | `0x006` | `0x006` | `[3:2]` |
| 2 | TX data 1 | `0x033C2000` | `0x006` | `0x005` | `[5:4]` |
| 14 | TX data 2 | `0x033CE000` | `0x006` | `0x005` | `[7:6]` |

Slew is 1 for all four, so bits `[7:0]` of `0x0355A000` become `0x55`. The Windows driver ORs exactly `0x55` for its TX bus
(AUCD `314e4`). The register is shared with the RX pins: always read, modify, write.

**AMIC1 needs data line 1 (LPI pin 2).** Its port has lane control 1 (§5.4). Set up all four pins.

### 3.4 Codec reset, GPIO83

- **Active low**: High = running, Low = reset. `wcd93xx_reset_active` is `output-high`, `wcd93xx_reset_sleep` is `output-low`
  [VERIFIED: DTS 14490..14518, 26072]. There is no level inversion in between.
- Timing: Low for at least 20 us, High for at least 20 us (WCD `2270`..`2298`), then 5 ms (WCD `2320`) or 10 ms (VK, after an ADSP
  restart) for the enumeration. Use 10 ms.
- Main TLMM: control `0x0F153000`, I/O `0x0F153004`. Function 0, 16 mA, no pull, output: control value `0x3C0`. I/O bit 1 is the
  level. Latch the level before enabling the output, as `TlmmAudioPins::SetReset()` does for GPIO101.
- This is the **opposite polarity of the TFA9873 reset** (GPIO101, active high).
- The spacewar DSDT also lists GPIO83 (`0x0053`) in `\_SB.ADSP.ADCM.AUCD`, a node taken over from a52sxq. No driver binds there. The present level under Windows
  is [NEEDS PHONE PROBE]; reading it needs no ADSP.

## 4. Power, clocks and access from Windows

### 4.1 Rails

| Rail | Codec supply | Needed for microphones | State under Windows |
|---|---|---|---|
| PM7325 **L18**, 1.8 V | `cdc-vdd-rxtx`, `cdc-vddpx` (static) | **yes** | very probably on [INFERRED] |
| PM8350C **BOB**, 3.296 V | `cdc-vdd-mic-bias` (static) | **yes** | very probably on [INFERRED] |
| PM7325 **L17**, 1.8 V | `cdc-vdd-buck` (on demand) | **no** | unknown, does not matter here |

- [VERIFIED: DTS 23148..23165] supplies, voltages, static or on-demand.
- L17: only `IN1_HPHL`, `IN2_HPHR` and `IN3_AUX` depend on the `VDD_BUCK` widget; no ADC route does (VK `wcd938x.c`, audio map).
- L18: ML `sm7325-nothing-spacewar.dts` also labels this rail `vdd_px0`, `vdd_px3` and `vdd_px7`, that is, SoC pad supplies. A
  running SoC with working 1.8 V GPIOs needs them.
- BOB: the same ML file lists BOB as the input of PM8350C L3, L4, L5, L7 and L13. L3 supplies the touch controller, which works
  under Windows.
- Nothing found in the Windows pack votes for them on behalf of audio. `LDO17_B` and `LDO18_B` occur only in the resource name table
  of `qcpep7325.sys` and in a DSDT name list. Who switched them on (boot loader, AOP default or PEP) is [NEEDS PHONE PROBE].

**Read-only check of L17 and L18.** `qcspmi7325.sys` accepts a read IOCTL. The contract is in
`silicium/review-pep-d/report_spmi_read.md`, and `PepInject8` and `PepInject9` have used it on this phone.

```text
ZwCreateFile  \Device\Spmi\SUPERUSER            (at most 3 opens system-wide, 2 taken: open, read, close)
ZwDeviceIoControlFile  0x85B5240C  in { ULONG 0; ULONG (SID << 16) | Address; ULONG Count }  out Count bytes
```

| Rail | SID | Page | TYPE `+0x04` | STATUS1 `+0x08` | VSET `+0x40`, 2 bytes | EN_CTL `+0x46` |
|---|---:|---|---|---|---|---|
| L17 | 1 | `0xD100` | must be `0x04` | ready bit | mV, little endian | bit 7 = on |
| L18 | 1 | `0xD200` | must be `0x04` | ready bit | mV, little endian | bit 7 = on |

- The page formula is [INFERRED] from the phone log `pep_inject9.log`: on PM8350C (SID 2), which has 13 LDOs, pages `0xC1`..`0xCD` answer
  with TYPE `0x04`. The older assumption `0x4000 + ...` points at pages of TYPE `0x09` with an impossible voltage code
  (`0x0F3F`), so it is wrong. **If TYPE is not `0x04`, ignore the rest of the page.**
- The meaning of the other offsets is [INFERRED] from the usual PMIC5 layout. `STATUS_UNSUCCESSFUL` means that the page is not
  readable from here. It does not mean "off".
- The BOB page is unknown. Indirect check: MIC BIAS works, or the codec answers but the recording is silent.
- **Never send `0x85B52410`, `0x85B52414` or `0x85B52418`** (write, read-modify-write, table update).
- If L18 is really off, stop. Switching it needs an RPMh vote, which is a separate task; do not write EN_CTL over SPMI.

### 4.2 Votes and clocks: all through Q6AFE

Three layers. The order is fixed.

| # | What | Command | Gives |
|---|---|---|---|
| 1 | vote block **3** (`LPASS_HW_MACRO`) | `0x000100F4` | LPASS core domain and register bus |
| 2 | vote block **4** (`LPASS_HW_DCODEC`) | `0x000100F4` | digital codec domain (macros, SWR masters) |
| 3 | `TX_CORE_MCLK` **`0x30C`**, 19 200 000 Hz | `0x000100F3` / `0x10290` | TX macro clock |
| 4 | `TX_CORE_NPL_MCLK` **`0x30D`**, 19 200 000 Hz | `0x000100F3` / `0x10290` | 2x clock for SoundWire |

[VERIFIED]:

- The stock names are `LPASS_HW_MACRO` and `LPASS_HW_DCODEC`; the 8-byte field cuts both to `"LPASS_H"` plus NUL (`strlcpy`, Q6 `1dfd0`).
  The Windows driver uses `HWMB` for block 3 (AUCD `3ed88`). The text is only a label.
- DTS 20939..20951 has two vote clocks with sources 9 and `0x0B`; VK `audio-ext-clk-up.c` maps them to blocks 3 and 4.
- Packet: Q6 `1dfa0`..`1dfe0`. Release: Q6 `1e334`..`1e36c`.
- Clock IDs and rates: DTS 26116..26131. The Windows driver has the same IDs (AUCD `46a18`, `46a20`).
- Stock turns `0x30C` on before `0x30D` and releases them in reverse order (VK `bolero-clk-rsc.c`).
- ADSP: code that builds the response opcode `0x100F5` at `b0151e20`; clock names `lpass_aon_cc_tx_mclk_clk` and
  `lpass_aon_cc_tx_mclk_2x_clk` at `b06662a8` and `b0666334`.

**Why the votes are the gate.** For Bolero version 2.0 and later the stock register access checks the two votes and nothing else;
only older versions request a macro clock around each access (CDC `28d0`..`2904`, version compare at `2900`). The DTS says version
`0x04` = 2.0 (DTS 22923). ML gives the LPI pin controller the same two votes as its clocks.

```c
#pragma pack(push, 1)
typedef struct { EPI_APR_HDR Hdr; UINT32 BlockId; char Client[8]; } EPI_PKT_AFE_HW_VOTE;      // 32 bytes, 0x000100F4
typedef struct { UINT32 ClientHandle; } EPI_AFE_RSP_HW_VOTE;                                  // 0x000100F5
typedef struct { EPI_APR_HDR Hdr; UINT32 BlockId; UINT32 ClientHandle; } EPI_PKT_AFE_HW_DEVOTE; // 28 bytes, 0x000100F6
#pragma pack(pop)
```

- Service AFE, ports 0. `Transact(&vote, 32, 0x000100F5, &handle, 4)` fits the existing engine. The release is answered by a basic
  result.
- **A handle of 0 is a failure.** Stock treats it as "no vote" and refuses to release it.
- Existing `EpiAfeSetClock(Apr, 0x30C, 19200000)` and `(…, 0x30D, …)` already build the right packets; frequency 0 switches off.
- Closing GLINK is not known to release votes. Always release explicitly, block 4 first, before the channel closes [INFERRED].

### 4.3 Can APPS access these registers?

Yes on this SoC and firmware, as far as static evidence goes:

1. [VERIFIED] **Stock Linux on this phone** (EL1, not secure) maps and writes all these blocks itself, under the same TrustZone and
   hypervisor images that Windows boots with.
2. [VERIFIED] **Qualcomm's Windows driver** does the same. AUCD `1a250` is its register function: physical address, `MmMapIoSpaceEx`
   with 4 bytes and protection `0x204` (read/write, no cache), one 32-bit access. AUCD `35970` and `35a90` add `0x03230000` for the
   TX bus. AUCD `261a8` votes first, for block 3, through an interface of `qcadcm7325.sys`, which logs
   `AUDIO_HW_RSC_ENABLE_HW_CORE`; AUCD `26350` releases it afterwards.
3. [NEEDS PHONE PROBE] That our boot chain leaves the hypervisor mapping unchanged. The first read in §8 tests this.

`qcaucd7325.sys` itself cannot be used: it needs `qcadcm7325.sys`, which does not speak APR (`GLINK_APR_SPEC.md` §2).

### 4.4 Rules for register access

1. Both vote handles are non-zero, and the APR session is online, checked before **every** burst of accesses.
2. Map only after the votes, device memory (`MmNonCached` or `PAGE_NOCACHE`). Unmap before the votes are released.
3. SWR master (`0x03230000`): only after §5.2, step 4. Stock also reads its version register only with the clock running
   (SWR `2804`..`2838`).
4. End every write burst with a read-back of the same block before releasing a clock or vote.
5. An ADSP restart removes votes and clocks at any time. On a disconnect set a flag at once, stop all access, and do not run the
   register part of the teardown. A small race remains and cannot be closed.
6. One owner thread, PASSIVE_LEVEL. No access from an ISR or from GLINK callbacks.

## 5. Register sequences

Notation: `reg [mask] = value` is a read-modify-write of the masked bits. TX = `0x03220000`, VA = `0x03370000`,
S = `0x03230000`.

### 5.1 Version check (read only)

| Register | Expected | Meaning |
|---|---|---|
| VA`+0x0C0`, VA`+0x0C4` | `0x01`, `0x0F` | Bolero 2.0 [VERIFIED: CDC `1cc8`..`1d28`] |
| same | `0x02`, `0x0E` | Bolero 2.1: **stop**, §5.6 has to be changed |

The DTS value is replaced by this result in stock, so the hardware decides.

### 5.2 TX macro clocks [VERIFIED: TXM `1044`..`1128`, `140c`..`144c`; DTS 22929]

| # | Write | Purpose |
|---:|---|---|
| 1 | VA`+0x000 [01]=01`, VA`+0x004 [03]=03`, VA`+0x004 [03]=01`, VA`+0x080 [02]=02` | frame-sync generator (`qcom,fs-gen-sequence`) |
| 2 | TX`+0x090 [01]=01` | codec runs from 9.6 MHz |
| 3 | TX`+0x000 [01]=01`, TX`+0x004 [01]=01` | macro clock, frame-sync counter |
| 4 | TX`+0x008 [02]=02`, TX`+0x008 [01]=01`, TX`+0x008 [02]=00` | SoundWire: reset, clock on, release |

Off: TX`+0x008 [01]=00`, TX`+0x004 [01]=00`, TX`+0x000 [01]=00`, then step 1 in reverse with value 0.

### 5.3 SoundWire master [VERIFIED: SWR `4c88`..`4e80`, `5418`..`54d4`, `5770`..`58d8`, `1a7c`..`1ba4`]

The driver default is version `0x01060000` (1.6). `S+0x000` must read this.

**Command FIFO: there are two register sets.**

| | Stock Android on this phone ("CPU1") | `qcaucd7325.sys` and ML ("CPU0") |
|---|---|---|
| write command | **`0x31C`** (SWR `1b48`) | `0x300` (AUCD `316a0`) |
| read command | **`0x320`** (SWR `5814`) | `0x304` (AUCD `3183c`) |
| status | **`0x328`** (SWR `1e40`) | `0x30C` (AUCD `318bc`) |
| read data | **`0x334`** (SWR `5864`) | `0x318` (AUCD `31950`) |
| interrupt enable | **`0x210`** | `0x204` and `0x210` |

Use the CPU1 set: it is the pairing that ships with this ADSP firmware, which may use the other set itself [INFERRED]. Try the CPU0 set
only if the slave enumerates and commands on CPU1 never complete. Do not mix them.

**Initialisation**

| # | Write | Note |
|---:|---|---|
| 1 | `0x032A90A8 &= ~0x2`, wait 500 us | hardware clock gating off |
| 2 | `S+0x0008 = 1`, twice | soft reset |
| 3 | `S+0x1044 = 1` | bus reset |
| 4 | `S+0x101C = 0x002F0008` | bank 0 frame: 50 rows, 2 columns, sync period 48 |
| 5 | `S+0x0500 = 1` | automatic enumeration |
| 6 | `S+0x1048 [3E0000] = 1F << 17` | commands between pings |
| 7 | `S+0x0314 = 3` | command retries |
| 8 | `S+0x1044 = 2` | bus clock start |
| 9 | `S+0x0004 = 2` | component off, pulse interrupts |
| 10 | `S+0x0208 = 0xFFFFFFFF` | clear interrupts |
| 11 | `S+0x0210 = 0` | **we poll.** Stock writes `0x1FFDFD` |
| 12 | `S+0x0004 = 3` | component on |
| 13 | wait for `S+0x0014` bit 0, 500 us steps, at most 100 | frame generator runs |
| 14 | `S+0x0314 \|= 0x80000000` | go on after an ignored command |

FIFO depths from `S+0x100`: write `[14:10]`, read `[19:15]`.

Error bits in `S+0x0200`: bus clash `0x8`, write FIFO overflow `0x40`, command error `0x80`, port collision `0x100`, read enable mismatch
`0x200`; read FIFO overflow and underflow `0x40000`, `0x80000` (CPU1 set) or `0x10`, `0x20` (CPU0 set) [VERIFIED: VK]. Writing a bit to
`S+0x0208` clears it.

**Frame register** `S+0x101C + 0x40 * bank`: columns `[2:0]` (0 = 2, 7 = 16), rows `[7:3]` (1 = 50), clock divider exponent
`[10:8]`, sync period minus 1 `[23:16]`. Period = `2 * bus clock / (rows * columns * 4000)`.

| Bus | Value | Use |
|---|---|---|
| 9.6 MHz, 50 x 2 | `0x002F0008` | idle |
| **4.8 MHz, 50 x 16** | **`0x0002010F`** | one microphone in `ADC_LP` |
| 9.6 MHz, 50 x 16 | `0x0005000F` | two microphones |

**Commands**: word = `data << 24 | device << 20 | id << 16 | register`.

- `id` counts 0..14. Device `0xF` is broadcast. A bank switch uses `id = 0xF`.
- Write: wait until status `[12:8]` is below the write depth, write the word, then wait 150 us. After a broadcast with `id = 0xF` stock
  waits for the "special command finished" interrupt, at most 200 ms. When polling: `S+0x0200` bit 20 [VERIFIED: VK, CPU1 set], or
  simply 10 ms.
- Read: `data` is the length 1. Wait 100 us, write the word, wait 250 us, wait until status `[20:16]` is not 0, then read the data
  register. Bits `[7:0]` are the value, `[11:8]` must equal the `id`. On a mismatch retry 3 times with 500 us; before the last try
  write `S+0x0308 = 1` (flush) and repeat the command.
- Codec registers `0x3000..0x34FF` are plain 16-bit addresses in this word. No paging. **All codec registers go over the TX bus**
  (WCD `2364`).

**Enumeration.** Release GPIO83 when the bus is running, wait 10 ms, then for `m` = 1..6:

- `S+0x530 + 8 * m` must be `0x01170223` and `S+0x534 + 8 * m`, bits `[15:0]`, must be `0x000D`. This is the codec TX slave (DTS 22980).
  `m` is its device number, expected 1. In MIPI terms: manufacturer `0x0217`, part `0x010D`, unique ID 3.
- `S+0x1090 >> (2 * m) & 3` must be 1 (attached) or 2 (alert).
- Then broadcast register `0x41 = 0x04`, `id` 0.

### 5.4 SoundWire data ports [VERIFIED: tables in SWR `.data` `0x308`, `0x6c8` and MCH `.data` `0x8d98`, `0x8df8`; choice MCH `47a8`..`47f4`]

Fields: sample interval minus 1, offset 1, offset 2, lane. All other fields are `0xFF` = not written.

| Bus clock | Port | Codec side | Master side |
|---|---|---|---|
| **4.8 MHz** | 1 (AMIC1) | 3, 0, 0, **lane 1** | 3, 0, 0, **lane 1** |
| 9.6 MHz | 1 (AMIC1) | 3, 0, 0, lane 1 | 3, 0, 0, lane 1 |
| 9.6 MHz | 2 (AMIC5) | 7, 5, 0, lane 0 | 7, 5, 0, lane 0 |

Bus clock: `ADC_LP` needs 4.8 MHz per converter, so one gives 4.8 MHz and two give 9.6 MHz in stock. At 4.8 MHz port 2 needs other
parameters (3, 2, 0, lane 0: MCH `.data` `0x8df8`). The driver runs every combination at 9.6 MHz, the only setup in which AMIC5 has been heard.

`b` = inactive bank = `S+0x104C` bit 0 inverted. One microphone at 4.8 MHz:

| # | Target | Write |
|---:|---|---|
| 1 | codec | `0x3405`: nibble of bank `b` (`[3:0]` bank 0, `[7:4]` bank 1) = 1 for 4.8 MHz, 0 for 9.6 MHz |
| 2 | broadcast | `0xE0 + 0x10 * b = 0x01` |
| 3 | codec DP1 | `0x122 + 0x10 * b = 0x03`, `0x124 + … = 0x00`, `0x125 + … = 0x00`, `0x128 + … = 0x01` (lane), `0x120 + … = 0x01` (channel) |
| 4 | master port 1 | `S+0x1124 + 0x40 * b = 0x01000003`, `S+0x113C + … = 0`, `S+0x1128 + … = 1` (lane), `S+0x1134 + … = 0xF0` |
| 5 | master | `S+0x101C + 0x40 * b = 0x0002010F` |
| 6 | broadcast, `id` 0xF | `0x60 + 0x10 * b = 0x0F`: **bank switch** |
| 7 | both | check that `S+0x104C` bit 0 is now `b`; then repeat steps 3 and 4 for the other bank |
| 8 | codec | the other nibble of `0x3405` |

Stock writes the channel enable first in step 3. On an inactive bank the order has no effect [INFERRED].

Second microphone (9.6 MHz, step 5 = `0x0005000F`): codec DP2 `0x222 = 07`, `0x224 = 05`, `0x225 = 00`, `0x228 = 00`, `0x220 = 02`
(each `+ 0x10 * b`); master port 2 `S+0x1224 = 0x02000507`, `S+0x123C = 0`, `S+0x1228 = 0`, `S+0x1234 = 0xF0` (each `+ 0x40 * b`).

Both ports are 1-bit streams. The PCM port registers (`S+0x1054 + 0x100 * n`) are not used.

### 5.5 Codec [VERIFIED: WCD, addresses below]

**Identification** (reads): `0x3401`..`0x3404` = `00 00 0D 01`, that is `0x010D`. `0x34B0` bits `[4:1]`: 0 = WCD9380, 5 = WCD9385 (WCD
`2950`, `2b1c`, `2b24`).

**Initialisation** (WCD `6594`..`67cc`)

| # | Writes |
|---:|---|
| 1 | `3103 [0E]=0E`, `3103 [80]=80`, wait 1 ms, `3103 [40]=40`, wait 1 ms |
| 2 | `312A [10]=00`, `3029 [F0]=80`, `3001 [80]=80`, `3001 [40]=40`, wait 10 ms, `3001 [40]=00` |
| 3 | `345B [02]=02`, `31E1 [FF]=14`, `31DF [1F]=08` |
| 4 | `34D0=55`, `34D1=44`, `34D2=11`, `34D3=00`, `34D4=00` |
| 5 | `306B [E0]=E0`, `306E [E0]=E0`, `3071 [E0]=E0`, `3074 [E0]=E0`, `308F [01]=00` |
| 6 | `3103 [0E] = (reg 34CE & 7) << 1` |

Left out, headphone only: `3132`, `3140`, `3141`, `30DD`, `30E2`.

**Microphone bias** (WCD `24cc`..`252c`, `dd8`..`e64`). Code = `(mV - 1000) / 50`, so 2.75 V = `0x23`.

| # | Writes |
|---:|---|
| 1 | `3022 [3F]=23` (BIAS1), for AMIC5 also `3026 [3F]=23` (BIAS4) |
| 2 | `3409 [F0]=F0`, `3408 [10]=10`, `3417 [01]=01` |
| 3 | `306C [01]=01`, `306F [01]=01`, `3072 [01]=01`, `3075 [01]=01` |
| 4 | `3022 [C0]=40`, for AMIC5 also `3026 [C0]=40`; wait 1 ms |

**Converters** (WCD `3854`..`3af4`)

| # | ADC1 | ADC4 |
|---:|---|---|
| 1 | `300E [1F]=06` (gain) | `3011 [1F]=06`, `3127 [20]=00` (`INP5`) |
| 2 | `3408 [08]=08`, `3408 [10]=10`, `3457 [02]=02`, `3457 [01]=00` | same |
| 3 | `300F [40]=40` (hold high-pass) | `3011 [20]=20` |
| 4 | `3410 [0F]=05` (`ADC_LP`) | `3411 [F0]=50` |
| 5 | `3409 [10]=10` | `3409 [80]=80` |
| 6 | `300F [40]=00` | `3011 [20]=00` |

Stock writes whole bytes from its register cache, so `300E` really gets `0x20 | gain`: the cache default has bit 5 set. `345A [0F]=0F` (inputs are
analog microphones) is a cache default, too, and never written for these paths. The driver writes both explicitly.

The analog part then starts by itself when the SoundWire channel is enabled [INFERRED: stock writes no other enable bit].

Off: `3410 [0F]=00` / `3411 [F0]=00`, `3409 [10]=00` / `[80]=00`, `3408 [10]=00`, `3408 [08]=00`, `3022 [C0]=00` / `3026 [C0]=00`.

### 5.6 TX macro decimators [VERIFIED: TXM `2334`..`2a54`, `2df0`..`2e78`, `3cb4`]

DECn registers are at TX`+0x400 + 0x80 * n`: `+0x00` control, `+0x04` CFG0, `+0x0C` volume, `+0x18` SEC2.

| # | DEC1 (AMIC1) | DEC2 (AMIC5) | Purpose |
|---:|---|---|---|
| 1 | `+0x108 [0F]=1`, `+0x10C [03]=1` | `+0x110 [0F]=6`, `+0x114 [03]=1` | input `SWR_MIC0` / `SWR_MIC5`, source SoundWire |
| 2 | `+0x484 [80]=00` | `+0x504 [80]=80`, VA`+0x094 [80]=00` (see below) | analog / digital input type |
| 3 | `+0x480 [0F]=4` | `+0x500 [0F]=4` | 48 kHz |
| 4 | `+0x484 [06]=0`, `+0x480 [10]=10` | `+0x504 [06]=0`, `+0x500 [10]=10` | default mode, mute |
| 5 | `+0x480 [20]=20` | `+0x500 [20]=20` | clock on |
| 6 | `+0x484 [60]=40` | `+0x504 [60]=40` | high-pass 150 Hz for a fast start |
| 7 | `+0x498 [03]=2`, then `=1`, wait 6 ms | `+0x518`, same | high-pass gate |
| 8 | `+0x48C = 0x00` | `+0x50C = 0x00` | 0 dB, signed, 1 dB per step |
| 9 | `+0x088 [01]=01`, `+0x0D0 [0E]=0C`, `+0x0D4 [0E]=0C`, `+0x0C0`, `+0x0C4`, `+0x0C8`, `+0x0CC [0E]=00` | same, once | SoundWire input clocks, Bolero 2.0 only |
| 10 | after 100 ms: `+0x480 [10]=00` | `+0x500 [10]=00` | unmute |
| 11 | after 300 ms: `+0x484 [60]=00`, `+0x498 [03]=2`, 20 us, `=1` | `+0x504`, `+0x518` | high-pass 4 Hz |

- **DEC2 oddity.** Stock treats every mux value above 4 as a digital microphone and sets CFG0 bit 7 for `SWR_MIC5`, although it carries an
  analog microphone. ML does the same for SC7280 and notes that the microphones work. Copy stock; if DEC2 sounds wrong, try `[80]=00`.
- The first 100 ms are muted by design. Do not report them as a fault.
- Off: `[10]=10`, `[20]=00`, `[06]=00`, `[10]=00`, `+0x088 [01]=00`, mux registers to 0.

## 6. Complete order

| Step | Start | Check |
|---:|---|---|
| 1 | GLINK online, `AVCS_CMD_GET_FWK_VERSION`: ASM 2, ADM 4 | as for the speaker |
| 2 | votes 3 and 4 | both handles non-zero |
| 3 | clocks `0x30C`, `0x30D` | status 0 |
| 4 | §5.1 | `01 0F` |
| 5 | LPI pins and slew (§3.3) | read back |
| 6 | §5.2 | read back |
| 7 | GPIO83 low; §5.3 initialisation | version `0x01060000`, frame generator bit |
| 8 | GPIO83 high, wait 10 ms | codec enumerated |
| 9 | codec identification and initialisation | `0x010D` |
| 10 | bias, converters | read back |
| 11 | AFE port configuration and start (§7.1) | status 0 |
| 12 | §5.6 steps 1..9, then §5.4 | bank switched, no error bits in `S+0x200` |
| 13 | ASM/ADM capture stream, buffers, run (§7) | `READ_DONE` arrives |
| 14 | §5.6 steps 10 and 11 | signal |

Stock powers the decimators before the codec port, too [INFERRED from the DAPM order: mux before ADC].

Stop, in this order: ASM close, unmap, ADM close, AFE stop; decimators off; ports off (channel enable 0 on the inactive bank,
frame back to 50 x 2, bank switch, other bank); converters and bias off; GPIO83 low; `S+0x0004 = 0`; §5.2 off; pins to sleep; read
back; unmap registers; clocks `0x30D`, `0x30C` off; release votes 4, 3; GLINK close.

## 7. Q6APR capture

All packets use `hdr_field = 0x0250`. "Payload" excludes the 20-byte header.

### 7.1 AFE port `0xB037`

```c
#pragma pack(push, 1)
typedef struct {
    UINT32 MinorVersion;        // 1
    UINT32 SampleRate;          // 48000
    UINT16 BitWidth;            // 16
    UINT16 DataFormat;          // 0, linear PCM
    UINT16 NumChannels;         // 1 or 2
    UINT16 ActiveChannelsMask;  // DEC1: 0x0002    DEC1 + DEC2: 0x0006
} EPI_AFE_CODEC_DMA_CONFIG;     // 16 bytes, module 0x0001020C, parameter 0x000102B8
typedef struct { EPI_APR_HDR Hdr; EPI_AFE_PORT_SET_PARAM_V2 Cmd; EPI_AFE_PARAM_HDR Param; EPI_AFE_CODEC_DMA_CONFIG Data; }
    EPI_PKT_AFE_CODEC_DMA_CONFIG;   // 64 bytes, AFE_PORT_CMD_SET_PARAM_V2 0x000100EF
#pragma pack(pop)
```

- [VERIFIED] Port and parameter: Q6 `150b0`, `151e4`. Layout: VK and ML agree. The ADSP lists `0xB037` in its port tables (`b08c1c28`,
  `b08c0d98`).
- [VERIFIED] **The mask has bit n for DECn**, not "the first n channels": the TX macro reports the set of active decimators
  (VK `tx_macro_get_channel_map`), and the machine driver passes it on. A mask of `0x1` would record DEC0, which is silent.
- Format: stock uses 48 kHz `S16_LE` (MIX 160, 2255). Start with 16 bit. The port also takes 24 and 32 bit.
- Stock sends the size of its whole configuration union as parameter size. We send 16, as the working I2S configuration does with its
  exact size [INFERRED]. If the ADSP refuses it, pad with zeros.
- Start `0x100E5` and stop `0x100E6` with the existing `EpiAfePortStart` / `EpiAfePortStop`.
- `AFE_PARAM_ID_CDC_SLIMBUS_SLAVE_CFG` belongs to SLIMbus codecs and is not needed.

### 7.2 ADM

The layouts are those of `ADSP_SHMEM_SPEC.md` §6.3. Different from playback:

| Field | Playback | Capture |
|---|---|---|
| `Mode` | 1 | **2** (`ADM_PATH_LIVE_REC`) |
| `Endpoint1`, header ports | `0x1000` | **`0xB037`** |
| `Endpoint2` | `0xFFFF` | `0xFFFF` (no echo reference) |
| `MatrixId` in `0x10325` | 0 | **1** (`ADM_MATRIX_ID_AUDIO_TX`) |

`Flags` 0, topology `0x00010312` (none), 16 bit, 48 kHz, channel map `{3}` for mono or `{1, 2}`. Close with `0x10327`, header ports
`0xB037` and COPP ID. [VERIFIED: VK `adm_open_v2`, `adm_matrix_map`; ML `q6adm.c`]

`EpiAdmBuildOpen`, `EpiAdmBuildOpenV8` and `EpiAdmBuildMatrixMap` hard-code the playback values, so they need a direction argument.

### 7.3 ASM stream

```c
#pragma pack(push, 1)
typedef struct {                // ASM_STREAM_CMD_OPEN_READ_V3 0x00010DB4, 40 bytes
    EPI_APR_HDR Hdr;
    UINT32 ModeFlags;           // 0: legacy session, no per-frame metadata, relative time
    UINT32 SrcEndpoint;         // 0: device matrix
    UINT32 PreprocTopology;     // 0x00010C68: none
    UINT32 EncCfgId;            // 0x00013222: PCM V5 (ASM version >= 2)
    UINT16 BitsPerSample;       // 16
    UINT16 Reserved;
} EPI_PKT_ASM_OPEN_READ_V3;

typedef struct {                // ASM_STREAM_CMD_SET_ENCDEC_PARAM 0x00010C10, 84 bytes
    EPI_APR_HDR Hdr;
    UINT32 ParamId;             // 0x00010DA3: ENCDEC_ENC_CFG_BLK_V2
    UINT32 ParamSize;           // 56
    UINT32 FramesPerBuf;        // 0: as many as fit
    UINT32 EncCfgBlkSize;       // 48
    UINT16 Channels, BitsPerSample;
    UINT32 SampleRate;
    UINT16 IsSigned;            // 1
    UINT16 SampleWordSize;      // 16
    UINT16 Endianness, Mode;    // 0, 0
    UINT8  ChannelMap[32];
} EPI_PKT_ASM_ENC_CFG_PCM_V5;

typedef struct {                // ASM_DATA_CMD_READ_V2 0x00010DAC, 40 bytes
    EPI_APR_HDR Hdr;            // Token = SeqId, bit 31 clear
    UINT32 AddrLsw, AddrMsw;    // DspAddr with bit 32 set; multiple of 32 bytes
    UINT32 MemMapHandle;
    UINT32 SizeBytes;
    UINT32 SeqId;
} EPI_PKT_ASM_READ_V2;

typedef struct {                // ASM_DATA_EVENT_READ_DONE_V2 0x00010D9A, payload exactly 44 bytes
    UINT32 Status;
    UINT32 AddrLsw, AddrMsw;
    UINT32 MemMapHandle;
    UINT32 EncodedBytes;        // valid bytes
    UINT32 Offset;              // first valid byte, from the buffer address
    UINT32 TimeLsw, TimeMsw;    // microseconds of the first sample
    UINT32 Flags;               // bit 31: time valid
    UINT32 NumFrames;
    UINT32 SeqId;
} EPI_ASM_EVENT_READ_DONE_V2;
#pragma pack(pop)
```

[VERIFIED] Open: Q6 `24244`..`242e0` (opcode `0x10BEB + 0x1C9`, 40 bytes). Encoder block: Q6 `27e34`..`27ee4` (84, 56, 48 and all field offsets).
Read: Q6 `2e38c`..`2e414`. `READ_DONE`: VK and ML headers; the comparison inside the stock binary was not traced. ADSP: comparisons with
`0x10DB4` at `b0235354`, `0x10C10` at `b023be10`, `0x10DA3` at `b023be48`, `0x13222` at `b0234e30`, `0x10DAC` at `b0273f34`.

Notes:

- The status is the **first** word here, but the last word in `WRITE_DONE_V2`. Do not reuse that structure.
- Honour `Offset` and `EncodedBytes`; a buffer may be returned partly filled when the stream stops.

### 7.4 Sequence

| # | Command | Answer |
|---:|---|---|
| 1 | votes, clocks, registers (§6, steps 2..10) | |
| 2 | AFE configuration `0x100EF`, start `0x100E5`, port `0xB037` | basic |
| 3 | decimators and SoundWire ports (§6, step 12) | |
| 4 | `OPEN_READ_V3` `0x10DB4`, **session 2** | basic |
| 5 | encoder block `0x10C10` | basic |
| 6 | map `0x10D92`: pool 3, property 0, `PA \| 1 << 32` | `0x10D93`, handle |
| 7 | ADM open `0x10326` or `0x1036A`, mode 2 | `0x10329` / `0x1036B`, COPP ID |
| 8 | matrix map `0x10325`, matrix 1 | basic |
| 9 | `READ_V2` for **all** buffers | |
| 10 | `RUN_V2` `0x10DAA` | basic |
| 11 | `READ_DONE_V2` -> copy -> `READ_V2` again | event |
| 12 | close `0x10BCD`, unmap `0x10D94`, ADM close `0x10327`, AFE stop `0x100E6` | basic |

Stock closes a capture stream directly, without pause or flush (VK `msm_pcm_capture_close`). Session 1 belongs to the speaker.

Buffer: 64 KiB ring, 10 ms periods: 960 bytes mono or 1920 bytes stereo, both multiples of 32. Queue at least 4.

### 7.5 Changes for `epi_q6apr` (new code, nothing changed yet)

| Addition | Note |
|---|---|
| `EpiAfeVoteHw(block, &handle)`, `EpiAfeDevoteHw(block, handle)` | handle 0 is an error |
| `EpiAfeConfigCodecDma(port, fmt, mask)` | require popcount(mask) = channels |
| direction argument for both ADM opens and the matrix map | keep playback as default, so the speaker packets stay byte-identical |
| `EpiAsmOpenRead`, `EpiAsmSetPcmEncoder`, `EpiAsmRead` | |
| `OnReceive`: `0x10D9A`, and a basic result with an error for `0x10DAC` | otherwise counted as `RxUnmatched` today |
| `SetReadDone(callback)` | IRQL <= DISPATCH_LEVEL, no sends from it |

### 7.6 SMMU for writes

- [VERIFIED] Context bank 22 with stage 1 off passes the address through for both directions, and playback with `PA | 1 << 32` runs on the
  phone (`README.md`, `ADSP_SHMEM_SPEC.md`).
- [VERIFIED] Stock maps capture and playback buffers through the same audio ION device, that is, the same SID `0x1801`.
- [INFERRED] The hypervisor (stage 2) lets this SID write to ordinary Windows memory. Playback has only proved **reads**.
- First test: one own 64 KiB buffer, filled with `0xA5`, guard pages of `0xA5` before and after the mapped region, SMMU guard before and
  after. `READ_DONE` with status 0 but an unchanged buffer means that the write was lost.
- Write-combined or uncached mapping as for playback. Issue a read barrier after `READ_DONE`, before reading samples. No cache
  maintenance is needed. Never let the ADSP write into cached memory, because IORT gives this path no coherency.
- A wrong size corrupts memory here instead of only playing noise. Check `Offset + EncodedBytes <= SizeBytes` and never map a page that
  belongs to anything else.

### 7.7 One APR session for speaker and microphone

`SpeakerHw` opens and closes its own GLINK channel `apr_audio_svc`. The provider has the message `Channel %s already exists.`
(`qcglink7325.sys`, file offset `0x1bd78`), so a second open of the same name will probably be refused [INFERRED]. For Discord and
calls both directions run together. `EpiAudio.sys` therefore needs one reference-counted object that owns the GLINK client, `EpiQ6Apr`, and
the disconnect notification, used by `SpeakerHw` and a new `MicHw`. This touches working speaker code and needs its own regression run.

## 8. First run on the phone

Each level is a separate command, run only when the level before was clean. **Write and flush the log before each new register block**,
so a crash names the culprit. Save open work first; keep the way back to a bootable system ready.

**Level 0: no ADSP, no LPASS access** (`micpower`)

1. TLMM: control and I/O of GPIO83. Same block as GPIO97..101, already used on this phone.
2. SPMI pages `0xD100` and `0xD200` on SID 1 (§4.1).

Go if TYPE = `0x04` and EN_CTL bit 7 of L18 = 1. If the page does not answer, go on, but note it.

**Level 1: APR only** (`micvote`)

3. Firmware version; votes 3 and 4; clocks `0x30C` and `0x30D`; wait 100 ms; clocks off; release both votes.

Go if both handles are non-zero, every status is 0, and GLINK stays connected. This level reads no LPASS register, so it is safe with respect to
unclocked access.

**Level 2: reads** (`micregs`). Votes and clocks as in level 1, held during all reads:

| Order | Read | Expected | If wrong |
|---:|---|---|---|
| 4 | **VA `0x033700C0`** | `0x01` | **this is the risky read.** WHEA `0x124` here = vote not effective or access blocked |
| 5 | VA `0x033700C4` | `0x0F` | `0x0E`: Bolero 2.1 |
| 6 | LPI `0x033C0000`, `1000`, `2000`, `E000`; slew `0x0355A000` | below `0x400`; any | record |
| 7 | TX macro `0x03220000`, `004`, `008`, `090` | 0 after boot | record: another owner? |
| 8 | TX macro `0x03220480`, `484`, `498` | `0x04`, `0x10`, `0x01` | reset values, prove decoding |

Values of `0xFFFFFFFF` or `0xDEADBEEF` type mean "blocked": stop. **Do not read `0x03230000` or `0x032A90A8` in this level.**

**Level 3: first writes** (`micswr`)

9. §3.3 and §5.2 with read-back. Then read `S+0x000` (`0x01060000`) and `S+0x100`.
10. §5.3 initialisation, GPIO83 pulse, enumeration. Undo everything.

**Level 4: codec** (`miccodec`)

11. Read `0x3401`..`0x3404`, `0x34B0` ten times; all equal. Then codec initialisation and bias with read-back. Undo.

**Level 5: DMA** (`rec`)

12. §6 completely, SMMU guard, pattern test (§7.6), then a WAV file.

| Symptom | Look at |
|---|---|
| vote refused or handle 0 | packet layout; ADSP firmware version |
| no slave found | GPIO83 level, L18, LPI pin 0 and 1, `S+0x014` bit 0 |
| slave found, reads time out | FIFO set (§5.3), LPI pin 1 |
| `READ_DONE` never comes | AFE channel mask, DEC clock, matrix ID, routing |
| `READ_DONE`, exact zeros | unmute, DEC mux, port lane 1 (LPI pin 2), wrong mask |
| `READ_DONE`, noise floor but no voice | BOB, bias register, converter mode |
| pitch or speed wrong | 48 kHz field in `+0x480`, frame register |

## 9. USB-C analog headset (later, A-4b / A-5)

| Part | Facts |
|---|---|
| **FSA4480** | I2C address `0x42` on SE1 `0x00984000`, GPIO4/5 (DTS 19509..19531). Switches the USB-C pins between USB data and L/R/MIC/GND. Headset mode: register `0x05 = 0x00`, `0x04 = 0x9F`; back to USB: `0x05 = 0x18`, `0x04 = 0x98`, each after `0x04 = 0x80` [VERIFIED: VK `fsa4480-i2c.c`] |
| **Detection** | not an I2C event: the Type-C port reports an audio accessory, which has to come from the Windows USB-C stack [NEEDS PHONE PROBE] |
| **Output** | `RX_CDC_DMA_RX_0` (AFE `0xB030`) -> RX macro `0x03200000` -> SWR RX `0x03210000` (LPI pins 3, 4, 5) -> codec HPHL/HPHR. RX slave ID `0x0D_01170224` (DTS 23034). Clocks `0x30E` and `0x30F`, 22 579 200 Hz. **Needs L17** |
| **Headset microphone** | AMIC2 -> ADC2 (`INP2`), BIAS2 at 2.70 V -> `TX1_CH2` -> `SWR_MIC1` -> DEC0 -> `TX_CDC_DMA_TX_4` (AFE `0xB039`) (MIX 2040..2052, 2204) |

- The same votes, SWR code and codec access serve the headset. A-4a should keep the SWR base address and the FIFO set as parameters.
- SE1 is shared with the ADSP (`qcom,shared`), and unclocked QUP access is the suspected cause of the earlier `0x124`
  (`TFA9873_HW_SPEC.md` §5.3). Use the open-drain GPIO method or solve ownership first.
- The vibration motor is a second slave on the RX bus (DTS 23025). Initialising that bus affects it.

## 10. Plan

### Stage A-4a: `EpiAudioProbe.sys`

New files, for example `epi_swr.hxx`, `epi_wcd938x.hxx`, `epi_lpass_tx.hxx`, templates over an MMIO type like `TlmmAudioPins`, so host tests can
use a model. `EpiAudio.sys` is not touched.

| Command | Level | Done when |
|---|---|---|
| `micpower` | 0 | GPIO83 and L18 recorded |
| `micvote` | 1 | two handles, clean release, 20 times in a row |
| `micregs` | 2 | version `01 0F`, reset values match |
| `micswr` | 3 | SWR version, codec at device 1 |
| `miccodec` | 4 | `0x010D`, variant known, bias read back |
| `rec [ms] [mono\|stereo] [gain]` | 5 | WAV with speech, no SMMU fault, no lost period in 60 s |

- `rec` keeps the audio in driver memory with a fixed limit (for example 10 s) and returns it by IOCTL; the CLI writes the WAV file. Print peak, RMS, DC
  offset, number of zero samples, `READ_DONE` interval.
- Host tests first: APR packets byte by byte against §7; a SWR model that checks command words, FIFO limits, and that no register is
  touched without votes and clocks; failure injection at every step with a check of the complete undo.
- Then stereo, then a run while the speaker plays (needs §7.7).

### Stage A-4b: `EpiAudio.sys`

1. Shared APR session (§7.7), with the speaker regression tests repeated.
2. `MicHw` and a capture engine: ring of 10 ms periods, position from `READ_DONE` and the performance counter.
3. Second WaveRT filter with a capture pin: 48 kHz, 16 bit, 1 and 2 channels. Second topology filter: pin `KSNODETYPE_MICROPHONE` -> volume -> mute ->
   bridge pin. INF: interfaces `WaveMic` and `TopologyMic`, with `KSCATEGORY_AUDIO`, `KSCATEGORY_CAPTURE`, `KSCATEGORY_REALTIME` and
   `KSCATEGORY_TOPOLOGY`.
4. **Volume** in software on the PCM data, with the analog gain fixed (6 as in `handset-mic`, 8 as in `speaker-mic`). **Mute** must write zeros to
   the client buffer. Offer boost as a separate control (converter gain, 1.5 dB per step) only if the level is too low.
5. Power: everything off outside a running stream; the same rule for D3 as for the speaker. A client can record without a visible window, so
   hardware on = Windows privacy indicator on is worth checking.
6. Name: `"Microphone (WCD938x Audio)"`. "Microphone" comes from the node type. The part in brackets normally comes from the friendly name of the
   audio device or interface. The device is called `TFA9873 Audio` today, so give the new interfaces `FriendlyName = "WCD938x Audio"` and look at the
   result; Windows may still show the device name [NEEDS PHONE PROBE]. The alternative is a second device node, which then needs the
   shared session across two adapters. A neutral device name for both is simpler.
7. Acceptance: Sound Settings level meter, Voice Recorder, Discord with speaker and microphone together, sleep and resume, ADSP restart during recording.

## 11. Open points

Settled by the probe on the phone (stage A-4a, all six commands, reported by the coordinator):

| # | Question | Result |
|---:|---|---|
| 1 | L17, L18, GPIO83 | L18 on, 1800 mV, `EN_CTL` `0x80`. L17 off. GPIO83 CTL `0x001`, IO 0: input with pull-down, codec in reset |
| 2 | Votes 3 and 4 from Windows, LPASS readable | yes. LPI pins read `0xC01`, TX macro reset values as in §8 |
| 3 | Bolero | 2.0 (`01 0F`) |
| 4 | Codec | **WCD9385** (`0x34B0` = `0x0A`), SoundWire device 1 |
| 5 | CPU1 command FIFO | works, no read retries. `S+0x100` = `0x03684080` |
| 6 | ADSP writes through SID `0x1801` | yes, no SMMU fault, `READ_DONE` every 8.6 to 12.1 ms |
| 7 | AFE parameter size 16 | accepted. ADM V5 accepted |

Still open:

| # | Question | Settled by |
|---:|---|---|
| 8 | Position of the microphones | `micscan` while scratching each hole |
| 9 | Settled: BOB and DEC2 bit 7 are right, AMIC5 records sound | |
| 10 | Second GLINK open refused | not needed any more: both directions share one channel |
| 11 | Does the ADSP drop votes when the channel closes? | leave a vote in the probe on purpose, last |
| 12 | Why AMIC1 is silent. Its register sequence equals that of stock and that of AMIC5, step by step. Left: a defect or a blocked hole of this phone, or an input that is not fitted | `micscan`; the same test with `amic1` under Android |
| 13 | Does AMIC3 record sound? | `micscan` |
