# GLINK kernel interface and Q6APR protocol (Nothing Phone (1), SM7325)

Reference for `epi_glink.*` and `epi_q6apr.*`. Nothing here has run on the phone yet: the GLINK part comes from static
disassembly, the APR part from public Linux headers, and both were exercised only against host mocks.

## 1. Sources

| Binary (`silicium/woa-kodiak/Drivers/`) | Role | SHA-256 (first 16) |
|---|---|---|
| `SOC/Buses/GLINK/qcglink7325.sys` (PDB `qcglink7280.pdb`) | provider | `5feb0c8e72f3ea7f` |
| `SOC/PMIC/GLINK/qcpmicglink7325.sys` | client | `8a7c5827136381eb` |
| `Audio/ADCM/qcadcm7325.sys` | client | `fe9d86b2acc3a149` |

Addresses below are RVAs (image base `0x140000000`), written `G:` / `P:` / `A:` for the three files. WDF calls were
named from their function-table index with `wdffuncenum.h` (KMDF 1.35), e.g. offset `0x588` = `WdfIoTargetQueryForInterface`.

APR facts: `torvalds/linux` master (`include/linux/soc/qcom/apr.h`, `include/dt-bindings/soc/qcom,apr.h`,
`sound/soc/qcom/qdsp6/q6{core,afe,adm,asm}.c`) compared with the vendor kernel of this phone
(`LineageOS/android_kernel_nothing_sm7325`, `lineage-20`, `techpack/audio/include/dsp/apr_audio-v2.h`). Only numbers and
layouts were used.

## 2. Findings that change the plan

1. **`qcadcm7325.sys` does not speak APR.** It opens channel **`adsp_apps`** (`SMEM` / `lpass`) and runs GPR/AudioReach
   on it (`gpr_*` strings, table at `A:1e7e0`). It contains neither `apr_audio_svc` nor `audio_service`.
2. **The phone's ADSP firmware is an APR image.** `ADSP.HT.5.5-00961-LAHAINA-1` (found in `stock-rom/parts/modem.img`,
   version string at file offset `0x272f710`) contains `apr_audio_svc` (`0x276e24c`) and has no `adsp_apps` string.
   The same holds for `qcadsp7325.mbn` in `woa-kodiak`, but that file is another build: `00769.4-LAHAINA-3`.
   A string search cannot see compressed segments, so the live proof is the CONNECTED event on `apr_audio_svc`.
   The stock `spacewar.dts` agrees (`qcom,msm-audio-apr`, `apr_adsp`), and the vendor kernel binds `apr_audio_svc`.
   So `qcadcm7325.sys` cannot drive this firmware, and this client uses `SMEM` / `lpass` / `apr_audio_svc`.
3. **`glink_tx` can block for ever.** With `GLINK_TX_REQ_INTENT` and no peer intent it waits in the caller's thread for
   `rx_intent_req_timeout_ms`; 0, which both shipping clients pass, means no limit (`G:8600`). We pass 1000.

### Corrections to the task brief

The brief's values on the left were not used. Each correct value is identical in mainline and in the vendor kernel.

| Item | Brief | Correct | What the brief's value really is |
|---|---|---|---|
| `APR_DOMAIN_APPS` | 4 | **5** | 4 is the ADSP |
| `AFE_PARAM_ID_CLOCK_SET` | `0x0001022B` | **`0x00010290`** (module `0x0001028F`) | `AFE_PARAM_ID_CALIB_RES_CFG`, speaker calibration |
| `AFE_PARAM_ID_I2S_CONFIG` | `0x00010203` | **`0x0001020D`** (module `0x0001020C`) | `AFE_PARAM_ID_ENABLE` |
| `AVCS_CMD_GET_FWK_VERSION` | `0x00012915` | **`0x0001292C`**, response `0x0001292D` | not defined in either header |
| message type of commands | 0 or 1 | **2** (`SEQ_CMD`, `hdr_field = 0x0250`) | 0 = event, 1 = command response |
| clock command | port `SET_PARAM_V2` | **`AFE_SVC_CMD_SET_PARAM` `0x000100F3`** | port command, used for the I2S configuration |
| playback data line | SD0 | **SD1** (`channel_mode = 2`) | SD0 (GPIO98) is the TFA9873 current-sense return |

The sequence in the brief also lacked `ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2`; the decoder needs it before the first buffer.

## 3. Getting the interface

- The provider names its device `\Device\GLINK` (`WdfDeviceInitAssignName`, `G:397bc`), registers device interface class
  `{f9d15453-8335-434c-aa72-fcd925f135f3}` (`G:39cb4`) and publishes four query interfaces; ours is
  `{dc424aec-4d0f-4a41-8ea6-b33f4ccadf28}` (GUID at `G:1f5f0`, `WdfDeviceAddQueryInterface` at `G:3a27c`).
- `qcpmicglink7325.sys` waits for the interface-arrival notification (`P:c050` calls `P:3648`), opens the symbolic link
  with `WdfIoTargetOpen` and calls `WdfIoTargetQueryForInterface(target, guid, &if, 0xC0, 1, NULL)` (`P:1ed0`..`1f08`).
- `qcadcm7325.sys` does the same query (`A:7b6f4`..`7b704`, `A:89e58`) and holds both the class GUID and `\Device\GLINK`.
- The provider's own header is `Size = 0xC0` with **`Version`, `Context`, `InterfaceReference` and
  `InterfaceDereference` all left 0** (only the size is stored, `G:3a12c`). Check the reference routines for NULL.
- `EpiGlinkAcquireInterface` sends the same `IRP_MN_QUERY_INTERFACE` through WDM, so a PortCls driver can use it. It tries
  the device name first, then the interface class.

## 4. `GLINK_INTERFACE` (0xC0 bytes)

Slots are filled at `G:3a130`..`3a234` (stack base `sp+0x190`). Signatures come from the implementations; "seen" lists the
clients whose calls confirm the slot.

| Offset | Function | Implementation | Signature | Seen |
|---|---|---|---|---|
| 0x00 / 0x02 | `Size` / `Version` | | `UINT16` each | |
| 0x08 / 0x10 / 0x18 | `Context` / `InterfaceReference` / `InterfaceDereference` | NULL | | |
| 0x20 | `glink_register_link_state_cb` | `G:2710` | `(link_id*, priv)` | P, A |
| 0x28 | `glink_deregister_link_state_cb` | `G:28c0` | `(link_handle)` | P, A |
| 0x30 | `glink_open` | `G:1560` | `(open_config*, handle*)` | P, A |
| 0x38 | `glink_close` | `G:1920` | `(handle)` | P, A |
| 0x40 | `glink_tx` | `G:1af0` | `(handle, pkt_priv, data, size, u32 options)` | P, A |
| 0x48 | `glink_txv` | `G:1b10` | `(handle, pkt_priv, iovec, size, vprovider, pprovider, u32 options)` | |
| 0x50 | `glink_queue_rx_intent` | `G:1db0` | `(handle, pkt_priv, size)` | P, A |
| 0x58 | `glink_rx_done` | `G:2130` | `(handle, ptr, u8 reuse)` | P, A |
| 0x60 | `glink_sigs_set` | `G:2410` | `(handle, u32 sigs)` | |
| 0x68 | `glink_sigs_local_get` | `G:2530` | `(handle, u32* sigs)` | |
| 0x70 | `glink_sigs_remote_get` | `G:2620` | `(handle, u32* sigs)` | |
| 0x78 | `glink_qos_latency` | `G:a330` | `(handle, u32 latency, size_t pkt_size)` | |
| 0x80 | `glink_qos_cancel` | `G:a6a0` | `(handle)` | |
| 0x88 | `glink_qos_start` | `G:a830` | `(handle)` | |
| 0x90 | `glink_qos_get_ramp_time` | `G:aa20` | `(handle, pkt_size)` | |
| 0x98 | `glink_tracer_packet_init` | `G:aaa0` | `(data, u32 size, params*)` | |
| 0xA0 | `glink_tracer_packet_set_event_cfg` | `G:ab90` | `(data, u16, u32)` | |
| 0xA8 | `glink_tracer_packet_log_event` | `G:abd0` | `(data, u16 id)` | |
| 0xB0 | tracer packet size in bytes | `G:ac80` | `(data)` | |
| 0xB8 | tracer packet copy | `G:aca0` | `(dst, dst_size, src, src_size)` | |

The binary has no symbols, so **names are ours**, chosen from behaviour; offsets, argument order and widths are read from
code. The QoS and tracer slots are unused here and their names are the least certain.

Status codes seen: 0 success, -1 bad argument, -3 out of memory, -4 no transport (link down), -5 no peer intent, -6 not
open on both sides, -7 close in the wrong state, -8 call not supported by the transport, -9 QoS failure, -10 intent
request refused, -12 intent wait timed out.

## 5. Structures

### `glink_open_config_type` (0x90 bytes, `G:1714`..`1790`)

| Offset | Field | Notes |
|---|---|---|
| 0x00 | `transport` | `"SMEM"`; NULL selects the best transport of the edge |
| 0x08 | `remote_ss` | required; `"lpass"` |
| 0x10 | `name` | required; copied with `strcpy_s` into 32 bytes, so 31 characters |
| 0x18 | `options` (u32) | bit 0: keep the initial transport (`G:168c`, `G:4058`); bit 1: 0x80/0x88 are valid (`G:1780`). Both clients pass 0 |
| 0x20 | `priv` | |
| 0x28 | `notify_rx` | `(handle, priv, pkt_priv, ptr, size, intent_used)` |
| 0x30 | `notify_rx_tracer_pkt` | `(handle, priv, pkt_priv, ptr, size)` |
| 0x38 | `notify_rxv` | `(handle, priv, pkt_priv, iovec, size, intent_used, vprovider, pprovider)`; replaces `notify_rx` when set |
| 0x40 | `notify_tx_done` | `(handle, priv, pkt_priv, ptr, size)` |
| 0x48 | `notify_state` | required; `(handle, priv, u32 event)` |
| 0x50 | `notify_rx_intent_req` | `(handle, priv, req_size)`, returns a byte: non-zero when an intent was queued |
| 0x58 | `notify_rx_intent` | `(handle, priv, size)` |
| 0x60 | `notify_rx_sigs` | `(handle, priv, u32 prev, u32 curr)` |
| 0x68 | `notify_rx_abort` | `(handle, priv, pkt_priv)` |
| 0x70 | `notify_tx_abort` | `(handle, priv, pkt_priv)` |
| 0x78 | `rx_intent_req_timeout_ms` (u32) | see 6 |
| 0x80 / 0x88 | intent buffer allocate / free | only with option bit 1; prototypes not needed, not pinned down |

Strings passed: `qcpmicglink7325.sys` = `SMEM` / `lpass` / `PMIC_RTR_ADSP_APPS` (`P:34fc`..`3530`);
`qcadcm7325.sys` = `SMEM` / `lpass` / `adsp_apps` (`A:58d0`, table at `A:1e8e0`).

Events: 0 CONNECTED, 1 LOCAL_DISCONNECTED, 2 REMOTE_DISCONNECTED (log strings of `A:4750` next to the compare values).

### `glink_link_id_type` (0x28 bytes, `G:2738`..`282c`)

| Offset | Field | Notes |
|---|---|---|
| 0x00 | `version` (u32) | must be 1 |
| 0x08 | `xport` | copied, 31 characters |
| 0x10 | `remote_ss` | copied; one of apss, mpss, lpass, dsps, wcnss, cdsp, rpm, spss, wdsp, wpss and one more |
| 0x18 | `link_notifier` | `(link_info*, priv)` |
| 0x20 | `handle` | output, written before the first notification |

`link_info`: 0x00 `xport`, 0x08 `remote_ss`, 0x10 `link_state` (u32: 0 up, 1 down).

## 6. Behaviour the client depends on

- **Link notifier**: called synchronously from the register call when the link is already up, with a GLINK spin lock held
  (`G:2830`..`2890`). Deregister takes the same lock. The callback therefore only sets a flag and an event.
- **`glink_open`** stores the handle before the peer can answer. CONNECTED may still arrive before the call returns.
- **`glink_tx`** waits on a mutex (`G:1be4`), so IRQL <= APC_LEVEL. If the peer has no fitting intent it returns -5, or,
  with option bit 0, requests one and blocks. On failure GLINK frees its own state and makes no callback; on success the
  data must stay valid until `notify_tx_done` or `notify_tx_abort`.
- **`glink_queue_rx_intent` / `glink_rx_done`** use spin locks only and are called from callbacks by
  `qcpmicglink7325.sys`. `rx_done(..., TRUE)` queues the same buffer again. GLINK allocates the buffers itself.
- **`glink_close`** is needed after REMOTE_DISCONNECTED too. The order at the end is: rx abort for each intent, tx abort
  for each pending packet, LOCAL_DISCONNECTED (`G:3020`). When the link is down this happens inside `glink_close`.
- Treat every callback as DISPATCH_LEVEL.

`EpiGlinkClient` puts all open and close calls on one system thread, guards senders with rundown protection, reopens after
an ADSP restart, and lets `Stop` return `STATUS_DEVICE_BUSY` rather than free memory that GLINK can still call into.

Defaults: 16 intents of 4096 bytes (`qcadcm7325.sys` uses 20 of 512). A peer request may add up to 32 more.

## 7. APR

Header, 20 bytes, little endian: `hdr_field` u16 (version 3:0, header words 7:4, type 9:8), `pkt_size` u16, `src_svc` u8,
`src_domain` u8, `src_port` u16, `dst_svc` u8, `dst_domain` u8, `dst_port` u16, `token` u32, `opcode` u32.

- Commands: `hdr_field = 0x0250`, source domain 5 (APPS), destination domain 4 (ADSP), same service ID on both sides.
- ASM ports are `(session << 8) | stream`, session 1..8, stream 1. ADM open uses the AFE port ID for both ports, ADM close
  the AFE port ID and the COPP ID. Everything else uses port 0.
- The DSP echoes the token. Engine tokens have bit 31 set and are never reused for the next command in a slot, so a late
  answer is dropped. `WRITE_V2` tokens have bit 31 clear.
- `APR_BASIC_RSP_RESULT` `0x000110E8` carries `{opcode, status}`. For commands with their own response, a zero status is
  only an acknowledgement.

### Playback sequence (tested against the mock)

| # | Command | Opcode | Response |
|---|---|---|---|
| 1 | `AVCS_CMD_GET_FWK_VERSION`, else `AVCS_GET_VERSIONS` | `0x1292C` / `0x12905` | `0x1292D` / `0x12906` |
| 2 | clock `PRI_MI2S_IBIT` (0x100), 3 072 000 Hz, attribute 1, root 0 | `0x100F3` | basic |
| 3 | I2S configuration of port `0x1000` | `0x100EF` | basic |
| 4 | AFE port start | `0x100E5` | basic |
| 5 | `ASM_STREAM_CMD_OPEN_WRITE_V3` | `0x10DB3` | basic |
| 6 | `ASM_CMD_SHARED_MEM_MAP_REGIONS` | `0x10D92` | `0x10D93`, handle |
| 7 | `ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2` | `0x10D98` | basic |
| 8 | `ADM_CMD_DEVICE_OPEN_V5`, or V8 (`EpiAdmOpenV8`) | `0x10326` / `0x1036A` | `0x10329` / `0x1036B`, COPP ID |
| 9 | `ADM_CMD_MATRIX_MAP_ROUTINGS_V5` | `0x10325` | basic |
| 10 | `ASM_SESSION_CMD_RUN_V2` | `0x10DAA` | basic |
| 11 | `ASM_DATA_CMD_WRITE_V2` | `0x10DAB` | event `0x10D99` per buffer |
| 12 | close `0x10BCD`, unmap `0x10D94`, ADM close `0x10327`, port stop `0x100E6`, clock 0 Hz | | basic |

PCM format block: V5 (`0x13222`, 32-entry channel map at the end) when the ASM service version is 2 or more, else V4
(`0x1320C`, 8-entry channel map before endianness and mode).

### Speaker port

`PRIMARY_MI2S_RX` (`0x1000`), 48 kHz, `S32_LE`, stereo, **SD1** (GPIO99 = `mi2s0_data1`), internal word select, bit clock
64 fs = 3.072 MHz. The stock files agree: `mixer_paths_yupikqrd.xml` sets `PRIM_MI2S_RX Format` = `S32_LE` with two
channels, `audio_platform_info_yupikqrd.xml` routes the speaker to `PRI_MI2S_RX`, and the vendor `lahaina.c` uses a 3.072 MHz
IBIT for the primary port. The SD1/SD0 roles come from the TFA9873 work (`tfa98xx.cnt`). `EpiAfeConfigSpacewarSpeaker`
applies all of this.

## 8. Open points for the first device run

1. **Shared memory address.** Linux gives the DSP an SMMU address with the stream ID in bits 32 and up:
   `iova | ((sid & 0xF) << 32)`, SID `0x1801`, so bit 32 is set (`msm_audio_ion.c`, `spacewar.dts`
   `qcom,smmu-sid-mask`). What Windows must pass depends on how SMMU stream `0x1801` is set up there, which is unknown.
   The API takes the DSP address from the caller. A wrong address can cause an SMMU fault or an ADSP crash, so settle
   this before step 6. Steps 1 to 5 use no shared memory.
2. **ADM version.** Mainline uses `DEVICE_OPEN_V5`; the vendor kernel switches to `V8` (`0x1036A`) when the ADM service
   version allows it. Read the version in step 1. If V5 is refused, V8 has to be added.
3. **LPASS votes.** Stock also votes for LPASS core/audio hardware around some blocks. Whether MI2S needs that here is unknown.
4. **Other GLINK clients.** `qcadcm7325.sys` uses a different channel, so the two do not collide on the channel name. Whether
   it disturbs the ADSP when installed with this firmware was not checked.

## 9. Tests

`tests/q6apr_test.cxx` compiles the real sources against a mock GLINK provider and a mock ADSP:

```cmd
call H:\BuildEnv\SetupBuildEnv.cmd amd64
set "K=H:\Program Files\Windows Kits\10"
set "INCLUDE=%INCLUDE%;%K%\Include\10.0.28000.0\ucrt;%K%\Include\10.0.28000.0\um;%K%\Include\10.0.28000.0\shared"
set "LIB=%LIB%;%K%\Lib\10.0.28000.0\ucrt\x64;%K%\Lib\10.0.28000.0\um\x64"
"C:\Program Files\LLVM\bin\clang-cl.exe" /nologo /EHsc /W4 /WX /std:c++17 q6apr_test.cxx /Fe:q6apr_test.exe
```

The mocks encode our reading of the binaries and headers. They show that the code matches this document, not that the
document matches the phone.
