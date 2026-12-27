# SPDX-License-Identifier: MIT
"""Puts one deliberate bug at a time into a copy of the sources and checks that the host tests notice it.

    python -I tests/mutation_check.py [name part]

Works in build/mutants only. A mutant that survives means that a test is missing.
"""
import concurrent.futures
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = os.path.join(ROOT, "build", "mutants")
CLIENT, HUB, CAPTURE, MICHW, MICPCM = ("src/epi_stream_client.cxx", "src/epi_apr_hub.cxx", "src/epi_capture_engine.cxx", "src/epi_mic_hw.cxx",
                                       "src/epi_mic_pcm.hxx")
ENGINE, DEVICE, HW, PCM, PROTECT = ("src/epi_audio_engine.cxx", "src/epi_audio_device.cxx", "src/epi_speaker_hw.cxx", "src/epi_pcm.hxx",
                                    "src/epi_protect.hxx")
MIC, MMIO, SWR, WCD, TX, APR = ("src/probe/epi_mic_probe.hxx", "src/epi_lpass_mmio.hxx", "src/epi_swr.hxx", "src/epi_wcd938x.hxx",
                                "src/epi_lpass_tx.hxx", "src/epi_q6apr.cxx")

# name, file, original text (must occur exactly once), replacement, test, part of the test names
MUTANTS = [
    ("no ceiling", PCM, "kGain.Q31[2 * ClampCeiling(ceilingNegDb) + step]", "kGain.Q31[0 * ceilingNegDb + step]", "wavert_engine_test", "pcm"),
    ("wrap one frame late", PCM, "if (offset >= ring.Bytes)", "if (offset > ring.Bytes)", "wavert_engine_test", "pcm"),
    ("no gain ramp", PCM, "        left_ = kRampFrames;", "        left_ = 1;", "wavert_engine_test", "sim: pause"),
    ("no fade-out", PCM, "out[2 * i + c] = i < kRampFrames", "out[2 * i + c] = i < 0", "wavert_engine_test", "sim: pause"),
    ("16 bit not shifted", PCM, "[c]) * 65536", "[c]) * 32768", "wavert_engine_test", "sim: content"),
    ("event every period", CLIENT, "return notifyBytes_ && base_ / notifyBytes_ != before / notifyBytes_;", "return notifyBytes_ && base_ != before;", "wavert_engine_test", "sim"),
    ("bursts not smoothed", CLIENT, "readAt_ = now + ChunkUs() / 2;", "readAt_ = now;", "wavert_engine_test", "sim: bursts"),
    ("position runs in pause", CLIENT, "    clocking_ = false;\n    const UINT64 elapsed", "    const UINT64 elapsed", "wavert_engine_test", "sim"),
    ("write offset without the period", CLIENT, ": (base_ + chunk_) % ringBytes_;", ": base_ % ringBytes_;", "wavert_engine_test", "sim: content"),
    ("no stall timeout", ENGINE, "now - progressAt_ >= kStallTimeoutUs", "now - progressAt_ >= 1000000000", "wavert_engine_test", "sim: faults"),
    ("ring still used after detach", CLIENT, "    ringBase_ = nullptr;\n    ringBytes_ = 0;\n", "", "wavert_engine_test", "sim: stop"),
    ("retry after an SMMU refusal", "src/epi_stream_client.hxx", "return s == HwStatus::NoMemory ||", "return s == HwStatus::SmmuUnsafe || s == HwStatus::NoMemory ||", "wavert_engine_test", "sim: faults"),
    ("SMMU state ignored", HW, "if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;", "", "wavert_engine_test", "SMMU refusal"),
    ("first read not checked", HW, "return SmmuStill(HwStep::SmmuFirstRead) ? HwStatus::Ok : HwStatus::MemoryFault;", "return HwStatus::Ok;", "wavert_engine_test", "SMMU refusal"),
    ("address without the stream bit", HW, "dspAddress_ = pa | kDspSidBit;", "dspAddress_ = pa;", "wavert_engine_test", "lifecycle 32"),
    ("amplifiers off after the stream", HW, "    StopAmps();\n    CloseStream();", "    CloseStream();\n    StopAmps();", "wavert_engine_test", "lifecycle 32"),
    ("amplifiers left on", HW, "if (!TfaOk(amps[i]->PowerDown())) reset = true;", "", "wavert_engine_test", "lifecycle 32"),
    ("buffer freed although the ADSP is gone", HW, "    bool keep = mapSent_;", "    bool keep = false;", "wavert_engine_test", "GLINK disconnect"),
    ("D3 does not wait", DEVICE, "    (void)KeWaitForSingleObject(&idle_, Executive, KernelMode, FALSE, &due);", "    (void)due;", "wavert_engine_test", "D3 and"),
    ("high-pass without its zero at DC", PROTECT, "x - 2 * X1 + X2", "x - X1", "protect_test", ""),
    ("high-pass at 90 Hz", PROTECT, "kHighPassHz = 180.0", "kHighPassHz = 90.0", "protect_test", "high-pass"),
    ("limiter follows the left channel only", PROTECT, "Magnitude(left) > Magnitude(right) ? Magnitude(left) : Magnitude(right)", "Magnitude(left)", "protect_test", ""),
    ("limiter releases at once", PROTECT, "* kReleaseRate) >> 40) + 1", "* kReleaseRate) >> 34) + 1", "protect_test", "limiter"),
    ("governor cools too fast", PROTECT, "(distance > 0 ? kHeatRate : kCoolRate)", "kHeatRate", "protect_test", "thermal"),
    ("governor steps", PROTECT, "thermalStep_ = (thermalGoal_ - thermal_) / static_cast<INT64>(kThermalFrames);", "thermal_ = thermalGoal_;", "protect_test", "thermal"),
    ("heat of the right coil ignored", PROTECT, "energy_[1] += right * right;", "energy_[1] += (right * right) & 0;", "protect_test", "stereo"),
    ("a pause cools the coils", PROTECT, "        limiter_ = protectdetail::kUnity;\n        hold_ = 0;\n", "        load_[0] = load_[1] = 0;\n", "protect_test", "pause"),
    ("protection not reset at a start", ENGINE, "    protect_.Reset(config_.Protect, ceiling_);\n", "    if (!stats_.Starts) protect_.Reset(config_.Protect, ceiling_);\n", "wavert_engine_test", "sim: speaker"),
    ("filter state survives a pause", ENGINE, "            protect_.Rest(active_.PeriodFrames);", "", "wavert_engine_test", "sim: speaker"),
    ("fade from the unprotected sample", ENGINE, "last_[c] = work_[samples - kChannels + c];", "last_[c] += 0 * work_[c];", "wavert_engine_test", "sim: speaker"),
    ("protection off by default", "src/driver/driver.cxx", 'L"ProtectEnable", 1)', 'L"ProtectEnable", 0)', "portcls_glue_test", ""),
    ("44.1 kHz accepted", "src/driver/wave.cxx", "wave->nSamplesPerSec != kSampleRate ||", "", "portcls_glue_test", ""),
    ("definite no to a bare KSDATAFORMAT", "src/driver/wave.cxx", "if (request->ValueSize < smallest) return STATUS_BUFFER_TOO_SMALL;",
     "if (request->ValueSize < smallest) return STATUS_NO_MATCH;", "portcls_glue_test", ""),
    ("adapter leaked on removal", "src/driver/driver.cxx", "            adapter->Release();\n            return status;", "            return status;", "portcls_glue_test", ""),
    ("buffer leaked by the stream", "src/driver/wave.cxx", "    if (mdl_) port_->FreePagesFromMdl(mdl_);", "", "portcls_glue_test", ""),
    ("mute sets one channel only", "src/driver/topology.cxx", "if (channel == kAllChannels || channel == c)", "if (channel == c)", "portcls_glue_test", ""),
    ("mic: gate always open", MIC, "return InterlockedCompareExchange(&g_MicPowered, 0, 0) &&", "return true || InterlockedCompareExchange(&g_MicPowered, 0, 0) &&", "mic_probe_test", "level 2"),
    ("mic: link state ignored", "src/probe/epi_audio_probe.cxx", "void OnLinkState(GLINK_LINK_INFO* Info, void*)  // with a GLINK spin lock held\n{\n", "void OnLinkState(GLINK_LINK_INFO* Info, void*)\n{\n    if (Info->LinkState != GLINK_LINK_UP) return;\n", "mic_probe_test", "level 3: link"),
    ("mic: ADSP restart not noticed", MIC, "           !InterlockedCompareExchange(&g_Session.Disconnects, 0, 0) &&\n", "", "mic_probe_test", "level 3: votes"),
    ("mic: level 2 maps for writing", MIC, "mmio.Open(LpassAccess::ReadOnly)", "mmio.Open(LpassAccess::Full)", "mic_probe_test", "level 2"),
    ("mic: handle 0 accepted", APR, "!handle) return EPI_APR_BAD_RESPONSE;       // 0 means: no vote", "false) return EPI_APR_BAD_RESPONSE;", "q6apr_test", ""),
    ("mic: votes released before the clocks", MIC, "    if (MayHaveRun(Out->Npl)) ok = RunAprStep", "    if (MayHaveRun(Out->Npl) && Out->HandleMacro == 1) ok = RunAprStep", "mic_probe_test", "level 1"),
    ("mic: no log before the gate register", MIC, '"write SoundWire clock gate 0x032A90A8"', "nullptr", "mic_probe_test", "level 3"),
    ("mic: another owner ignored", TX, "if (running) return LpassStatus::InUse;", "if (running > 1) return LpassStatus::InUse;", "mic_probe_test", "level 3"),
    ("mic: gate register not restored", TX, "        gate_.Restore();\n", "", "mic_probe_test", "level 3"),
    ("mic: pins not restored", TX, "        pins_.Restore();\n", "", "mic_probe_test", "level 3"),
    ("mic: reset pin not restored", MIC, "        m_Reset.Restore();\n", "", "mic_probe_test", "level 3"),
    ("mic: codec not reset at the end", MIC, "if (o->ResetLow.Ran) keep(Step(&o->ResetHeld, nullptr, [&] { return SetRunning(false); }));", "", "mic_probe_test", "level 3"),
    ("mic: command queue not checked", SWR, "if (((status >> 8) & 0x1F) < writeDepth_) return LpassStatus::Ok;", "if (((status >> 8) & 0x1F) < 99) return LpassStatus::Ok;", "mic_probe_test", "level 3"),
    ("mic: answer of another command", SWR, "((answer >> 8) & 0xF) == id", "true", "mic_probe_test", "level 3"),
    ("mic: only one bank set up", WCD, "        if (LpassOk(st)) st = swr_.SwitchBank(bank, kSwrFrame9M6);", "", "mic_probe_test", "level 5: rec"),
    ("mic: lane 0 for AMIC1 and AMIC3", WCD, "{1, 0, 1, 0, 3, 0, 0, 1},", "{1, 0, 1, 0, 3, 0, 0, 0},", "mic_probe_test", "level 5: rec"),
    ("mic: the right decimator gets the left microphone", TX, "swrMic[n - 1] + 1;", "swrMic[0] + 1;", "mic_probe_test", "level 5: inputs"),
    ("mic: AMIC5 not treated as stock does", TX, "const bool digital = input >= 5;", "const bool digital = input >= 7;", "mic_probe_test", "level 5: inputs"),
    ("mic: AMIC3 without its bias", WCD, "{3, 0, 0x2, 1, 0x3025},", "{3, 0, 0x2, 1, 0x3022},", "mic_probe_test", "level 5: inputs"),
    ("mic: AMIC3 on the channel of AMIC1", WCD, "{3, 0, 0x2, 1, 0x3025},", "{3, 0, 0x1, 1, 0x3025},", "mic_probe_test", "level 5: inputs"),
    ("mic: converter 2 listens to AMIC2", WCD, "{0x3127, 0x90, 0x80, 0}", "{0x3127, 0x90, 0x00, 0}", "mic_probe_test", "level 5: inputs"),
    ("mic: shared port loses a channel", WCD, "channels |= kWcdMics[i].ChannelMask;", "channels = kWcdMics[i].ChannelMask;", "mic_probe_test", "level 5: inputs"),
    ("mic: inputs left to their reset value", WCD, "{0x345A, 0x0F, 0x0F, 0},", "{0x345A, 0x0F, 0x00, 0},", "mic_probe_test", "level 5: inputs"),
    ("mic: bit 5 of 0x300E not as in stock", WCD, "{0x300E, 0x3F, static_cast<uint8_t>(0x20 | code), 0}", "{0x300E, 0x1F, code, 0}", "mic_probe_test", "level 5: inputs"),
    ("mic: a number that is no microphone", MIC, "if (!WcdMicBit(in.Input[0]) ||", "if ((!WcdMicBit(in.Input[0]) && in.Channels == 2) ||", "mic_probe_test", "level 5: inputs"),
    ("mic: codec registers not reported", MIC, "if (NT_SUCCESS(bus) && NT_SUCCESS(st)) hw.ReadPath();", "", "mic_probe_test", "level 5: inputs"),
    ("mic: recording starts while muted", MIC, "inputMs >= kMicRecordMs && Out->Hw.HighPass.Ran", "true", "mic_probe_test", "level 5: rec"),
    ("mic: buffer not filled again", MIC, "    RtlFillMemory(Slot, kMicSlotBytes, kMicFill);\n", "", "mic_probe_test", "level 5: rec"),
    ("mic: lost write not noticed", MIC, "if (lost) Out->Untouched++;", "", "mic_probe_test", "level 5: fill"),
    ("mic: guard pages not checked", MIC, "&& !Out->GuardDamaged;", ";", "mic_probe_test", "level 5: fill"),
    ("mic: SMMU state ignored", MIC, "    if (!Out->SmmuBefore.SafeToMap)\n", "    if (Out->SmmuBefore.Blockers == 0xFFFF)\n", "mic_probe_test", "level 5: refused"),
    ("mic: SMMU not checked again", MIC, "if (!SmmuUnchanged(Out->SmmuBefore, Out->SmmuAtMap)) return STATUS_ACCESS_DENIED;", "", "mic_probe_test", "level 5: fill"),
    ("mic: buffer freed although the ADSP is gone", MIC, "if (!MayHaveRun(Out->AsmMap) || (unmapped && closed && clean))", "if (true || (unmapped && closed && clean))", "mic_probe_test", "level 5: ADSP"),
    ("mic: length of READ_DONE not checked", MIC, "Event->EncodedBytes <= m->PeriodBytes - Event->Offset && ", "", "mic_probe_test", "level 5: wrong"),
    ("mic: READ_DONE of any size", APR, "if (msg.PayloadSize != sizeof(read))", "if (msg.PayloadSize < 8)", "q6apr_test", ""),
    ("mic: device mask by channel count", "src/epi_q6apr.hxx", "#define EPI_SPACEWAR_MIC_MASK_MONO          0x0002", "#define EPI_SPACEWAR_MIC_MASK_MONO          0x0001", "q6apr_test", ""),
    ("mic: SPMI write request", MIC, "constexpr ULONG kIoctlSpmiRead = 0x85B5240C;", "constexpr ULONG kIoctlSpmiRead = 0x85B52410;", "mic_probe_test", "level 0"),
    ("mic: rail read from another block", MIC, "if (Out->Type != kSpmiLdoType) return STATUS_SUCCESS;", "", "mic_probe_test", "level 0"),
    ("duplex: buffer events of the other session", HUB, "AprUser* user = session >= 1 && session <= kSessions ? self->users_[session - 1] : nullptr;\n    if (user && !self->Lost(user)) user->OnReadDone", "AprUser* user = session >= 1 && session <= kSessions ? self->users_[0] : nullptr;\n    if (user && !self->Lost(user)) user->OnReadDone", "duplex_capture_test", "lifecycle mono"),
    ("duplex: channel closed with the first user", HUB, "if (found && --references_ == 0) status = Close();", "if (found) { references_ = 0; status = Close(); }", "duplex_capture_test", "every order"),
    ("duplex: channel never closed", HUB, "if (found && --references_ == 0) status = Close();", "if (found) references_ = 0;", "duplex_capture_test", "lifecycle mono"),
    ("duplex: loss reported to nobody", HUB, "            InterlockedIncrement(&generation_);         // makes every Lost() true\n", "", "duplex_capture_test", "ADSP crash"),
    ("duplex: old commands reach the new ADSP", HUB, "if (!size || Lost(user)) return false;", "if (!size || (Lost(user) && !slow)) return false;", "duplex_capture_test", "back at once"),
    ("duplex: loss noticed late", "src/epi_glink.cxx", "    if (Info->LinkState != GLINK_LINK_UP && self->m_Cfg.OnLost) self->m_Cfg.OnLost(self->m_Cfg.Ctx);\n", "    if (Info->LinkState != GLINK_LINK_UP) return;\n", "duplex_capture_test", "ADSP dies"),
    ("duplex: gate without the hub", MICHW, "return MicLoad(&self->powered_) != 0 && !self->hub_->Lost(self);", "return true || (MicLoad(&self->powered_) != 0 && !self->hub_->Lost(self));", "duplex_capture_test", "ADSP dies"),
    ("duplex: commands not serialized", "src/epi_q6apr.cxx", "OsGateHolder gate(m_Serialized ? &m_Gate : nullptr);", "OsGateHolder gate(m_Serialized && m_Seq == 0xFFFFFFFF ? &m_Gate : nullptr);", "duplex_capture_test", "one command at a time"),
    ("duplex: D3 stops the speaker only", DEVICE, "    mic_.RequestPower(on);\n", "    if (on) mic_.RequestPower(on);\n", "duplex_capture_test", "D3 and D0"),
    ("capture: AMIC1 by default", MICPCM, "kMicInputDefault = 5;", "kMicInputDefault = 1;", "duplex_capture_test", "mic: inputs"),
    ("capture: mono from the right input", MICHW, "{WcdSwrMic(start.Input[0]), WcdSwrMic(start.Input[1])}", "{WcdSwrMic(start.Input[1]), WcdSwrMic(start.Input[1])}", "duplex_capture_test", "mic: inputs"),
    ("capture: right input not switched on", MICHW, "        mics_ |= second;\n", "", "duplex_capture_test", "mic: inputs"),
    ("capture: one microphone not copied", CAPTURE, "if (channels > active_.Channels) DuplicateMono(work_, frames);", "", "duplex_capture_test", "sim: inputs"),
    ("capture: copied in the wrong direction", MICPCM, "for (UINT32 i = frames; i--;) samples", "for (UINT32 i = 0; i < frames; ++i) samples", "duplex_capture_test", "sim: inputs"),
    ("capture: bad input number used", CAPTURE, "if (!IsMicInput(input)) input = kMicInputDefault;", "if (!input) input = kMicInputDefault;", "duplex_capture_test", "sim: inputs"),
    ("capture: levels of the left channel only", CAPTURE, "meter_[c].Add(work_ + c, frames, channels);", "meter_[c].Add(work_, frames, channels);", "duplex_capture_test", "mic: inputs"),
    ("capture: input setting ignored", "src/driver/driver.cxx", 'ReadDword(key, L"MicInputLeft", kMicInputDefault)', 'ReadDword(key, L"MicInputLef", kMicInputDefault)', "portcls_glue_test", ""),
    ("ring: rounded up although an exact split exists", CLIENT, "    if (!count) {\n", "    count = 0;\n    if (!count) {\n", "portcls_glue_test", ""),
    ("ring: exact split ignores the step", CLIENT, "exact % step || exact > kPeriodFramesMax", "exact > kPeriodFramesMax", "wavert_engine_test", "plan"),
    ("ring: first exact split instead of the closest", CLIENT, "if (distance >= best) continue;", "if (count) continue;", "wavert_engine_test", "plan"),
    ("capture: votes not released", MICHW, "const bool macro = macroHandle_ && Command(", "const bool macro = macroHandle_ && !dcodec && Command(", "duplex_capture_test", "lifecycle mono"),
    ("capture: clocks left on", MICHW, "    if (mclkOn_) (void)Command(", "    if (!mclkOn_) (void)Command(", "duplex_capture_test", "lifecycle mono"),
    ("capture: codec not reset", MICHW, "    if (resetTouched_) ok = LpassOk(ResetPin(false)) && ok;\n", "", "duplex_capture_test", "reset pin"),
    ("capture: registers not restored", MICHW, "    if (registersOpen_) ok = LpassOk(tx_.Teardown()) && ok;\n", "", "duplex_capture_test", "lifecycle mono"),
    ("capture: SMMU state ignored", MICHW, "if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;", "", "duplex_capture_test", "SMMU"),
    ("capture: first write not checked", MICHW, "return SmmuStill(MicStep::SmmuFirstWrite) ? HwStatus::Ok : HwStatus::MemoryFault;", "return HwStatus::Ok;", "duplex_capture_test", "SMMU"),
    ("capture: buffer freed although the ADSP is gone", MICHW, "    bool keep = mapSent_;", "    bool keep = false;", "duplex_capture_test", "ADSP crash"),
    ("capture: stray write not noticed", MICHW, "const bool stray = !StillFill(slot + periodBytes_, 64) ||", "const bool stray = false && !StillFill(slot + periodBytes_, 64) ||", "duplex_capture_test", "stray"),
    ("capture: no silence while settling", CAPTURE, "muted[c] = !settled_ || !gain[c];", "muted[c] = !gain[c];", "duplex_capture_test", "sim: content"),
    ("capture: mute is a ramp", MICPCM, "            for (UINT32 i = 0; i < frames; ++i) samples[channels * i + c] = 0;\n            continue;", "            for (UINT32 i = frames / 2; i < frames; ++i) samples[channels * i + c] = 0;\n            continue;", "duplex_capture_test", "sim: volume"),
    ("capture: mute of a mono stream", CAPTURE, " || (channels == 1 && volume_->Mute[1] != 0)", "", "duplex_capture_test", "sim: volume"),
    ("capture: position before the data", CLIENT, "    *write = capture_ ? *play :", "    if (capture_) *play = (base_ + chunk_ + PeriodBytes()) % ringBytes_;\n    *write = capture_ ? *play :", "duplex_capture_test", "sim: content"),
    ("capture: ring wrap", CLIENT, "reinterpret_cast<const UINT8*>(samples) + first, bytes - first);", "reinterpret_cast<const UINT8*>(samples), bytes - first);", "duplex_capture_test", "sim: a ring"),
    ("capture: hardware left on in pause", CAPTURE, "    if (!Running()) return Finish();\n    const HwStatus health", "    if (!Running() && state_ == StreamState::Stop) return Finish();\n    const HwStatus health", "duplex_capture_test", "sim: stop"),
    ("capture: backlog delivered at once", CAPTURE, "if (now < readAt_) return static_cast<UINT32>(readAt_ - now);", "", "duplex_capture_test", "sim: bursts"),
    ("capture: old data after a fault", CLIENT, "        if (capture_) StorePeriod(nullptr);\n", "", "duplex_capture_test", "sim: faults"),
    ("capture: 16 frame step", "src/epi_capture_engine.hxx", "kMicPeriodStep = 16;", "kMicPeriodStep = 8;", "duplex_capture_test", "sim: ring sizes"),
    ("capture: pin that nobody can open", "src/driver/wave.cxx", "KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_SINK,", "KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_SOURCE,", "portcls_glue_test", ""),
    ("capture: volume of the speaker", "src/driver/topology.cxx", "return adapter_->Device(endpoint_).Volume();", "return adapter_->Device(Endpoint::Speaker).Volume();", "portcls_glue_test", ""),
]


def run(index):
    name, path, old, new, test, part = MUTANTS[index]
    root = os.path.join(WORK, str(index))
    for folder in ("src", "tests"):
        shutil.copytree(os.path.join(ROOT, folder), os.path.join(root, folder))
    target = os.path.join(root, path)
    with open(target, encoding="utf-8", newline="") as f:
        text = f.read()
    if text.count(old) != 1:
        return name, "BROKEN: the original text occurs %d times" % text.count(old)
    with open(target, "w", encoding="utf-8", newline="") as f:
        f.write(text.replace(old, new))
    script = os.path.join(root, "src", "probe", "build_host_tests.cmd")
    log = os.path.join(root, "log.txt")
    with open(log, "w") as f:
        done = subprocess.Popen('cmd /s /c ""%s" %s %s"' % (script, test, '"%s"' % part if part else ""), stdout=f, stderr=f)
        try:
            done.wait(timeout=90)
        except subprocess.TimeoutExpired:       # the test itself is a grandchild
            subprocess.run(["taskkill", "/f", "/t", "/pid", str(done.pid)], capture_output=True)
            done.wait()
            with open(log, errors="replace") as f:
                lines = f.read().split()
            # Without a line from the test itself the time went into the build, which proves nothing.
            return name, "BROKEN: the build is too slow" if not lines or lines[-1].endswith((".cxx", "===")) else "caught (hangs)"
    with open(log, errors="replace") as f:
        output = f.read()
    if ": error " in output or "error C" in output or "LNK" in output.replace("LNK4217", ""):
        return name, "BROKEN: does not build\n" + output[-600:]
    if "HOST_TESTS_OK" in output:
        return name, "SURVIVED"
    return name, "caught" if "FAILED" in output or done.returncode else "SURVIVED"


def main():
    wanted = sys.argv[1] if len(sys.argv) > 1 else ""
    shutil.rmtree(WORK, ignore_errors=True)
    os.makedirs(WORK)
    chosen = [i for i in range(len(MUTANTS)) if wanted in MUTANTS[i][0]]
    with concurrent.futures.ThreadPoolExecutor(max(2, min(8, (os.cpu_count() or 4) * 2 // 3))) as pool:
        results = list(pool.map(run, chosen))
    for name, result in results:
        print("%-42s %s" % (name, result))
    shutil.rmtree(WORK, ignore_errors=True)
    bad = [r for r in results if not r[1].startswith("caught")]
    print("%s: %d of %d deliberate bugs caught" % ("FAIL" if bad else "PASS", len(results) - len(bad), len(results)))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
