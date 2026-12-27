# spacewar-audio (`TFA9873 Audio`)

Independent open-source Windows 11 ARM64 **PortCls WaveRT** audio driver for the **Nothing Phone (1)** (`spacewar`, Qualcomm Snapdragon 778G / SM7325), developed from scratch based on reverse engineering and mainline Linux hardware descriptions.

## What Works (`v1.0.0.4` — Verified on Real Silicon)

- **Windows Native Audio Endpoint:** `Speakers (TFA9873 Audio)` (`EpiAudio.sys` + `EpiAudio.inf` + `epiaudio.cat`), binds to `ROOT\EPIAUDIO` (zero DSDT edits required) or future `ACPI\AKAT0002`.
- **Q6APR over GLINK (replaces incompatible GPR `qcadcm7325`):**
  - Connects to `\Device\GLINK` (`SMEM/lpass/apr_audio_svc`) on stock Nothing `ADSP.HT.5.5-00961-LAHAINA-1`.
  - Implements `Q6Core`, `Q6AFE` (`PRIMARY_MI2S_RX` `0x1000`, `SD1` GPIO99, 48 kHz `S32_LE` stereo, BCLK 3.072 MHz), `Q6ASM` (`PA | 1<<32` contiguous ring verified on APPS SMMU CB22 Stage-1 bypass with pre-map SMMU guard), and `Q6ADM` (V5 with V8 fallback).
- **Dual NXP/Goodix TFA9873 Smart Amplifiers:**
  - Direct 16-bit register driver (`rev 0x0B73`, `0x34` Top/Left slot 0, `0x35` Bottom/Right slot 1, GPIO101 active-HIGH reset, no proprietary DSP firmware required) over open-drain TLMM GPIO8/9 I2C (avoids `qci2c7325` WHEA `0x124`).
- **Windows WaveRT + Topology:**
  - 48 kHz 16-bit & 32-bit stereo PCM, Windows master volume & mute, lazy hardware activation/power-down on `KSSTATE_STOP` and D3 sleep, zero underruns, zero SMMU faults.
- **3-Stage Pure-Integer Dynamic Speaker Protection DSP (5.6 us / 10 ms period on SM7325):**
  1. ~180 Hz 2nd-order Butterworth HPF (cuts destructive sub-bass excursion; -22.3 dB @ 50 Hz).
  2. Stereo-linked thermal / sustained-RMS auto-ducking governor (-8.1 dB cut after 8 s continuous full-scale tone, smooth recovery on silence).
  3. Stereo-linked fast-attack / smooth-release peak limiter.
  - Zero runtime floating-point instructions in the ARM64 kernel binary.

## Build & Host Tests

Requires EWDK (default mounted at `H:`, WDK `10.0.28000.0`):

```bat
rem Build & test-sign EpiAudio.sys + EpiAudio.inf + epiaudio.cat (ARM64)
src\driver\build_epiaudio.cmd

rem Build diagnostic probe EpiAudioProbe.sys + epiaudioprobe.exe (ARM64)
src\probe\build_epiaudio_probe.cmd

rem Run all 7 host unit test suites (q6apr, tfa9873, tlmm_i2c, probe_flow, wavert_engine, portcls_glue, protect)
src\probe\build_host_tests.cmd
```

## Planned (Stage A-4)

- Internal microphones (`AMIC1` + `AMIC5` via WCD938x SoundWire TX `0x03230000` + Reset GPIO83 → `TX_CDC_DMA_TX_3`) → Windows WaveRT capture endpoint.
- USB-C analog headset (`FSA4480` + WCD938x RX).

## License

MIT — see SPDX headers in each source file. Hardware register/protocol provenance is documented in `src/GLINK_APR_SPEC.md`, `src/TFA9873_HW_SPEC.md`, and `src/ADSP_SHMEM_SPEC.md`.
