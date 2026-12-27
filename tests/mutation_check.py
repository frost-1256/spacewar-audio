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
ENGINE, DEVICE, HW, PCM, PROTECT = ("src/epi_audio_engine.cxx", "src/epi_audio_device.cxx", "src/epi_speaker_hw.cxx", "src/epi_pcm.hxx",
                                    "src/epi_protect.hxx")

# name, file, original text (must occur exactly once), replacement, test, part of the test names
MUTANTS = [
    ("no ceiling", PCM, "kGain.Q31[2 * ClampCeiling(ceilingNegDb) + step]", "kGain.Q31[0 * ceilingNegDb + step]", "wavert_engine_test", "pcm"),
    ("wrap one frame late", PCM, "if (offset >= ring.Bytes)", "if (offset > ring.Bytes)", "wavert_engine_test", "pcm"),
    ("no gain ramp", PCM, "        left_ = kRampFrames;", "        left_ = 1;", "wavert_engine_test", "sim: pause"),
    ("no fade-out", PCM, "out[2 * i + c] = i < kRampFrames", "out[2 * i + c] = i < 0", "wavert_engine_test", "sim: pause"),
    ("16 bit not shifted", PCM, "[c]) * 65536", "[c]) * 32768", "wavert_engine_test", "sim: content"),
    ("event every period", ENGINE, "return notifyBytes_ && base_ / notifyBytes_ != before / notifyBytes_;", "return notifyBytes_ && base_ != before;", "wavert_engine_test", "sim"),
    ("bursts not smoothed", ENGINE, "readAt_ = now + ChunkUs() / 2;", "readAt_ = now;", "wavert_engine_test", "sim: bursts"),
    ("position runs in pause", ENGINE, "    clocking_ = false;\n    const UINT64 elapsed", "    const UINT64 elapsed", "wavert_engine_test", "sim"),
    ("write offset without the period", ENGINE, "*write = (base_ + chunk_)", "*write = (base_)", "wavert_engine_test", "sim: content"),
    ("no stall timeout", ENGINE, "now - progressAt_ >= kStallTimeoutUs", "now - progressAt_ >= 1000000000", "wavert_engine_test", "sim: faults"),
    ("ring still used after detach", ENGINE, "    if (WantRun()) LeaveRun();\n    ring_ = {};", "    if (WantRun()) LeaveRun();", "wavert_engine_test", "sim: stop"),
    ("retry after an SMMU refusal", "src/epi_audio_engine.hxx", "return s == HwStatus::NoMemory ||", "return s == HwStatus::SmmuUnsafe || s == HwStatus::NoMemory ||", "wavert_engine_test", "sim: faults"),
    ("SMMU state ignored", HW, "if (!smmuBefore_.SafeToMap) return HwStatus::SmmuUnsafe;", "", "wavert_engine_test", "SMMU refusal"),
    ("first read not checked", HW, "return SmmuStill(HwStep::SmmuFirstRead) ? HwStatus::Ok : HwStatus::MemoryFault;", "return HwStatus::Ok;", "wavert_engine_test", "SMMU refusal"),
    ("address without the stream bit", HW, "dspAddress_ = pa | kDspSidBit;", "dspAddress_ = pa;", "wavert_engine_test", "lifecycle 32"),
    ("amplifiers off after the stream", HW, "    StopAmps();\n    CloseStream();", "    CloseStream();\n    StopAmps();", "wavert_engine_test", "lifecycle 32"),
    ("amplifiers left on", HW, "if (!TfaOk(amps[i]->PowerDown())) reset = true;", "", "wavert_engine_test", "lifecycle 32"),
    ("buffer freed although the ADSP is gone", HW, "    bool keep = mapSent_;", "    bool keep = false;", "wavert_engine_test", "GLINK disconnect"),
    ("D3 does not wait", DEVICE, "    LARGE_INTEGER due = RelativeUs(kPowerOffLimitMs * 1000ull);\n    (void)KeWaitForSingleObject(&idle_, Executive, KernelMode, FALSE, &due);", "", "wavert_engine_test", "D3 and"),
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
            done.wait(timeout=45)
        except subprocess.TimeoutExpired:       # the test itself is a grandchild
            subprocess.run(["taskkill", "/f", "/t", "/pid", str(done.pid)], capture_output=True)
            done.wait()
            return name, "caught (hangs)"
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
