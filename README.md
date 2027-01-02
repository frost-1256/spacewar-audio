# spacewar-audio (`Nothing Phone (1) Audio`)

Independent open-source Windows 11 ARM64 PortCls WaveRT audio driver (`EpiAudio.sys`, `v1.3.0.6`) for the Nothing Phone (1) (`spacewar`, Qualcomm Snapdragon 778G+ / SM7325). Verified on Windows 11 ARM64 22H2 and 26H2 (`26300.10253`).

## Architecture & Features

- **Playback & VoLTE Voice (`EpiAudio.sys`, `ROOT\EPIAUDIO` / reserved `ACPI\AKAT0002`):**
  - Exposes `Speakers (TFA9873 Audio)` (48 kHz 16-bit & 32-bit stereo WaveRT PCM, master volume/mute, lazy D3/idle power-down) with zero DSDT edits.
  - Speaks Q6APR directly over `\Device\GLINK` (`SMEM/lpass/apr_audio_svc` on `ADSP.HT.5.5-00961-LAHAINA-1`): `Q6Core`, `Q6AFE` (`PRIMARY_MI2S_RX` `0x1000`, `SD1` GPIO99, BCLK 3.072 MHz), `Q6ASM` (`PA | 1<<32` contiguous ring on APPS SMMU `CB22` Stage-1 bypass with pre-DMA SMMU guard), `Q6ADM` (V5 with V8 fallback), and CVD 2.4 `Q6Voice` VoLTE call audio with top-earpiece receiver routing.
  - Drives dual NXP/Goodix TFA9873 smart amplifiers (`rev 0x0B73`, `0x34` Top/Left, `0x35` Bottom/Right, GPIO101 reset, no proprietary DSP blob) over 400 kHz hardware `EpiI2c` (`spacewar-qup`).
  - Runs a 3-stage pure-integer speaker protection DSP in kernel mode (`0` floating-point instructions): ~180 Hz 2nd-order Butterworth HPF, stereo-linked sustained-RMS thermal governor, and fast-attack peak limiter.
- **Microphones (`WCD9385 Audio`, full-duplex shared APR hub `src/epi_apr_hub.*`):**
  - 48 kHz 16-bit mono/stereo WaveRT capture across SoundWire + WCD9385 (`AMIC3` on ADC2/`INP3` and `AMIC5` on ADC4/`INP5`; `AMIC1` is unconnected on `spacewar`), powered only while a capture stream is active.
  - Configurable under `HKLM\SYSTEM\CurrentControlSet\Services\EpiAudio\Parameters`: `MicInputLeft` / `MicInputRight` (default `5` / `5`; set `5` / `3` for dual-mic stereo), `MicAnalogGain` (`0..20`, 1.5 dB steps, default `18`), and `MicBoostDb` (`0..30` dB, default `6`). Live status is written to `Services\EpiAudio\MicStatus`.
- **Pending hardware validation:** USB-C analog headset support (`FSA4480` + WCD938x RX, `v1.2.0.0`, host-tested).

## Build, Host Tests & Diagnostic Probe

Requires EWDK (`10.0.28000.0`, default `H:`):

```bat
rem Build & test-sign EpiAudio.sys + EpiAudio.inf + epiaudio.cat (ARM64)
src\driver\build_epiaudio.cmd

rem Build diagnostic probe EpiAudioProbe.sys + epiaudioprobe.exe (ARM64)
src\probe\build_epiaudio_probe.cmd

rem Run all 9 x64 host unit test suites
src\probe\build_host_tests.cmd
```

`epiaudioprobe.exe` provides low-level bring-up commands (`micpower`, `micvote`, `micregs`, `micswr`, `miccodec`, `micscan`, `rec [ms] [mono|stereo] [gain] [out.wav] [amicN]`); do not run the probe while an `EpiAudio` stream is open.

## License

MIT — see SPDX headers in each source file. Hardware register and protocol provenance is documented in `src/GLINK_APR_SPEC.md`, `src/TFA9873_HW_SPEC.md`, `src/ADSP_SHMEM_SPEC.md`, and `src/WCD938X_MIC_SPEC.md`.
