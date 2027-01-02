# spacewar-audio (`Nothing Phone (1) Audio`)

Independent open-source Windows 11 ARM64 **PortCls WaveRT** audio driver for the **Nothing Phone (1)** (`spacewar`, Qualcomm Snapdragon 778G / SM7325), developed from scratch based on reverse engineering and mainline Linux hardware descriptions.

## What Works (`v1.3.0.6` — Live-Verified on Windows 11 ARM64 22H2 & 26H2 `26300.10253`)

- **Windows Native Audio Endpoint:** `Speakers (TFA9873 Audio)` (`EpiAudio.sys` + `EpiAudio.inf` + `epiaudio.cat`), binds to `ROOT\EPIAUDIO` (zero DSDT edits required) or future `ACPI\AKAT0002`.
- **Q6APR over GLINK (replaces incompatible GPR `qcadcm7325`):**
  - Connects to `\Device\GLINK` (`SMEM/lpass/apr_audio_svc`) on stock Nothing `ADSP.HT.5.5-00961-LAHAINA-1`.
  - Implements `Q6Core`, `Q6AFE` (`PRIMARY_MI2S_RX` `0x1000`, `SD1` GPIO99, 48 kHz `S32_LE` stereo, BCLK 3.072 MHz), `Q6ASM` (`PA | 1<<32` contiguous ring verified on APPS SMMU CB22 Stage-1 bypass with pre-map SMMU guard), `Q6ADM` (V5 with V8 fallback), and **CVD 2.4 `Q6Voice` VoLTE audio path with top-earpiece receiver support (`v1.3.0.6`)**.
- **Dual NXP/Goodix TFA9873 Smart Amplifiers:**
  - Direct 16-bit register driver (`rev 0x0B73`, `0x34` Top/Left slot 0, `0x35` Bottom/Right slot 1, GPIO101 active-HIGH reset, no proprietary DSP firmware required) over **400 kHz hardware `EpiI2c`** (`spacewar-qup`, `v1.1.0.2+`, `~285 µs` avg, avoiding `qci2c7325` WHEA `0x124`).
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

rem Run all 9 host unit test suites (q6apr, tfa9873, tlmm_i2c, probe_flow, wavert_engine, portcls_glue, protect, mic_probe, duplex_capture)
src\probe\build_host_tests.cmd
```

## Microphones (`v1.1.0.1` — Verified on Real Silicon)

- **Capture endpoint:** `WaveMic` + `TopologyMic` (`WCD9385 Audio`), 48 kHz 16-bit, mono and stereo (shared & exclusive, including exact 4096-frame mono `hnsBufferDuration=0`), Windows volume and mute.
- **Verified microphone inputs (`micscan` + 880 Hz tone vs silence):**
  - **`AMIC3`** (ADC2 / `INP3`, SWR Port 1): loud primary microphone (silence RMS 194 -> tone RMS 8540).
  - **`AMIC5`** (ADC4 / `INP5`, SWR Port 2): working secondary microphone (silence RMS 80 -> tone RMS 2690).
  - **`AMIC1`**: silent on the test phone (ADC noise floor only).
  - Default `MicInputLeft=5` / `MicInputRight=5` (both channels AMIC5); set `MicInputLeft=5, MicInputRight=3` (or `3` / `5`) for true dual-microphone stereo. Mute writes exact zeros, and the first 0.4 s of a recording are silent while filters settle.
- **Speaker and microphones share one GLINK/APR session** (`src/epi_apr_hub.*`) and run alone or together (full duplex verified, zero faults/underruns/overruns).
- LPASS votes and clocks, SoundWire, WCD9385 and the codec reset are on only while a client records.
- `Services\EpiAudio\Parameters`: `MicAnalogGain` 0..20 (1.5 dB steps, default 18), `MicBoostDb` 0..30 (software, default 6). Results:
  `Services\EpiAudio\MicStatus`.
- The hardware sequence is the one that `epiaudioprobe.exe` has run on real silicon (`micpower`, `micvote`, `micregs`, `micswr`, `miccodec`,
  `rec [ms] [mono|stereo] [gain] [out.wav] [amicN]`); `micscan` compares the three microphones (see `src/WCD938X_MIC_SPEC.md`). Do not run the probe while a stream is open.

## Implemented (Hardware Validation Pending)

- USB-C analog headset (`FSA4480` + WCD938x RX, `v1.2.0.0` + host tests).

## License

MIT — see SPDX headers in each source file. Hardware register/protocol provenance is documented in `src/GLINK_APR_SPEC.md`, `src/TFA9873_HW_SPEC.md`, `src/ADSP_SHMEM_SPEC.md`, and `src/WCD938X_MIC_SPEC.md`.
