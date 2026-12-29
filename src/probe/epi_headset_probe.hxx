// SPDX-License-Identifier: MIT
//
// Stage 0/1 USB-C analog headset probe commands for EpiAudioProbe.sys:
//   - HeadsetProbe (read-only): FSA4480 0x00..0x1F, optional UCSI mailbox, PM7325 L17/L18,
//     and Bolero RX / LPI RX / SWR RX read-only register check under ADSP votes 3+4 & clocks 0x30E/0x30F.
//   - FsaSwitch: manual break-before-make switch to USB / CTIA / OMTP over EpiI2c bus 0 (0x42).
//   - HphTone: Stage 1 stereo 440/554 Hz tone over RX_CDC_DMA_RX_0 (0xB030) Session 3 ->
//     Bolero RX -> SWR RX (0x0D_01170224) -> WCD9385 HPHL/HPHR -> FSA4480, with strict reverse
//     teardown and guaranteed USB 2.0 restore.
//
// Included by epi_audio_probe.cxx inside its anonymous namespace. PASSIVE_LEVEL, g_Lock held.
#pragma once

constexpr UINT8 kHphSessionId = 3;

void CopyFsaSnapshot(const FsaSnapshot& src, EPIAP_FSA_SNAPSHOT* dst)
{
    dst->DeviceId = src.DeviceId;
    dst->Settings = src.Settings;
    dst->Control = src.Control;
    dst->Status0 = src.Status0;
    dst->Status1 = src.Status1;
    dst->FuncEnable = src.FuncEnable;
    dst->JackStatus = src.JackStatus;
    dst->Reserved = 0;
}

constexpr MIC_REG kHphProbeRegs[EPIAP_HPH_REG_COUNT] = {
    { kLpassVaBase + 0x0C0, 0xFF, 0x01, nullptr },          // VA version 0
    { kLpassVaBase + 0x0C4, 0xFF, 0x0F, nullptr },          // VA version 1
    { LpiCtl(3), 0xFFFFFC00, 0, nullptr },                  // LPI GPIO3 rx_swr_clk
    { LpiCtl(4), 0xFFFFFC00, 0, nullptr },                  // LPI GPIO4 rx_swr_data0
    { LpiCtl(5), 0xFFFFFC00, 0, nullptr },                  // LPI GPIO5 rx_swr_data1
    { kLpassSlew, 0, 0, nullptr },                          // LPI slew 0x0355A000
    { kLpassRxBase + rxreg::kTopCfg0, 0, 0, nullptr },      // RX TOP_CFG0
    { kLpassRxBase + rxreg::kMclkControl, 0, 0, nullptr },  // RX MCLK_CONTROL
    { kLpassRxBase + rxreg::kFsCntControl, 0, 0, nullptr }, // RX FS_CNT_CONTROL
    { kLpassRxBase + rxreg::kSwrControl, 0, 0, nullptr },   // RX SWR_CONTROL
    { kLpassSwrRxGate, 0, 0, nullptr },                     // SWR RX HCTL clock gate
};

// ---------------------------------------------------------------------------------------------------------------
// Stage 0: Read-only headset probe (FSA4480 + UCSI + PM7325 L17/L18 + Bolero RX / LPI RX)
// ---------------------------------------------------------------------------------------------------------------
void HeadsetProbe(EPIAP_HEADSET_PROBE_RESULT* Out)
{
    KernelDelay delay;
    for (UINT32 i = 0; i < EPIAP_HPH_REG_COUNT; i++) {
        Out->Regs[i].Address = kHphProbeRegs[i].Address;
        Out->Regs[i].Mask = kHphProbeRegs[i].Mask;
        Out->Regs[i].Expected = kHphProbeRegs[i].Expected;
    }

    // 1. Read-only FSA4480 0x00..0x1F dump via EpiI2c bus 0, addr 0x42.
    {
        EpiI2cFsaBus<TfaTarget> fsaBus;
        Fsa4480<EpiI2cFsaBus<TfaTarget>, KernelDelay> fsa(fsaBus, delay);
        const NTSTATUS openSt = (NTSTATUS)RunStep(&Out->FsaOpen, [&]() -> NTSTATUS {
            return fsaBus.Open((uint64_t)Now()) ? STATUS_SUCCESS : STATUS_OBJECT_NAME_NOT_FOUND;
        });
        if (NT_SUCCESS(openSt)) {
            const FsaStatus dumpSt = (FsaStatus)RunStep(&Out->FsaDump, [&] { return fsa.DumpRegs(Out->FsaRegs); });
            if (!FsaOk(dumpSt)) SetOverall(&Out->Header, STATUS_IO_DEVICE_ERROR);
            else if (Out->FsaRegs[0] != kFsa4480ExpectedId) SetOverall(&Out->Header, STATUS_REVISION_MISMATCH);
            fsaBus.Close();
        } else {
            SetOverall(&Out->Header, openSt);
        }
    }

    // 2. Optional read-only UCSI connector status (0x80330FA4). Absence is non-fatal.
#if defined(_KERNEL_MODE) && !defined(EPI_AUDIO_HOST_GLUE)
    {
        UsbcAudioState ucsi = {};
        const NTSTATUS ucsiSt = (NTSTATUS)RunStep(&Out->UcsiQuery, [&] { return QueryUcsiAudioState(&ucsi); });
        if (NT_SUCCESS(ucsiSt)) {
            Out->UcsiAvailable = ucsi.Available ? 1u : 0u;
            Out->UcsiConnected = ucsi.Connected ? 1u : 0u;
            Out->UcsiPartnerType = ucsi.PartnerType;
            Out->UcsiAudioAccessory = ucsi.AudioAccessory ? 1u : 0u;
            Out->UcsiVersion = ucsi.Version;
            Out->UcsiCci = ucsi.Cci;
            Out->UcsiMessageIn0 = ucsi.MessageIn0;
        }
    }
#endif

    // 3. Read-only PM7325 L17 (0xD100) and L18 (0xD200) rail check via SPMI.
    for (UINT32 i = 0; i < 2; i++) Out->Rail[i].Page = kSpmiFirstPage + 0x100 * i;
    {
        HANDLE spmi = nullptr;
        const NTSTATUS spmiSt = (NTSTATUS)RunStep(&Out->OpenSpmi, [&]() -> NTSTATUS {
            UNICODE_STRING name = RTL_CONSTANT_STRING(L"\\Device\\Spmi\\SUPERUSER");
            OBJECT_ATTRIBUTES attrs;
            InitializeObjectAttributes(&attrs, &name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, nullptr, nullptr);
            IO_STATUS_BLOCK iosb = {};
            return ZwCreateFile(&spmi, GENERIC_READ | GENERIC_WRITE, &attrs, &iosb, nullptr, FILE_ATTRIBUTE_NORMAL, 0, FILE_OPEN,
                                FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, nullptr, 0);
        });
        if (NT_SUCCESS(spmiSt) && spmi) {
            for (EPIAP_RAIL& rail : Out->Rail) (void)RunStep(&rail.Read, [&] { return ReadRail(spmi, &rail); });
            (void)ZwClose(spmi);
        }
    }

    // 4. Read-only Bolero RX / LPI RX / gate check under ADSP votes 3+4 & clocks 0x30E/0x30F.
    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st)) {
        EpiQ6Apr* apr = &g_Session.Apr;
        EPI_Q6CORE_VERSION v = {};
        BOOLEAN ok = RunAprStep(&Out->Query, [&] { return EpiCoreQueryVersion(apr, &v); }) &&
                     EpiCoreServiceVersion(&v, EPI_APR_SVC_ASM) == 2 &&
                     EpiCoreServiceVersion(&v, EPI_APR_SVC_ADM) == 4;
        if (!ok) {
            st = Out->Query.Code == EPI_APR_OK ? STATUS_REVISION_MISMATCH : STATUS_IO_DEVICE_ERROR;
        } else {
            ok = RunAprStep(&Out->VoteMacro, [&] { return EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &Out->HandleMacro); }) &&
                 RunAprStep(&Out->VoteDcodec, [&] { return EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &Out->HandleDcodec); }) &&
                 RunAprStep(&Out->RxMclk, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_MCLK, EPI_SPACEWAR_HPH_CLK_HZ); }) &&
                 RunAprStep(&Out->RxNpl, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_NPL_MCLK, EPI_SPACEWAR_HPH_CLK_HZ); });
            if (!ok) st = STATUS_IO_DEVICE_ERROR;
        }

        if (NT_SUCCESS(st)) {
            InterlockedExchange(&g_MicPowered, 1);
            LpassKernelMmio mmio(MicGate, nullptr);
            st = (NTSTATUS)RunStep(&Out->Map, [&] { return mmio.Open(LpassAccess::RxReadOnly); });
            if (NT_SUCCESS(st)) {
                const LpassStatus readSt = (LpassStatus)RunStep(&Out->Read, [&]() -> LpassStatus {
                    for (UINT32 i = 0; i < EPIAP_HPH_REG_COUNT; i++) {
                        EPIAP_MIC_REG* r = &Out->Regs[i];
                        r->Value = mmio.Read32(kHphProbeRegs[i].Address);
                        if (!mmio.Ok()) return LpassStatus::Blocked;
                        r->Read = 1;
                        if ((r->Value ^ r->Expected) & r->Mask) Out->Unexpected |= 1u << i;
                        if (LpassLooksBlocked(r->Value)) return LpassStatus::Blocked;
                        if (i < 2 && ((Out->Unexpected >> i) & 1)) return LpassStatus::BadVersion;
                    }
                    return LpassStatus::Ok;
                });
                st = LpassToNt(readSt);
            }
            mmio.Close();
            InterlockedExchange(&g_MicPowered, 0);
        }

        // Strict reverse release of RX clocks and votes 4, 3.
        BOOLEAN offOk = TRUE;
        if (MayHaveRun(Out->RxNpl)) offOk = RunAprStep(&Out->RxNplOff, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_NPL_MCLK, 0); }) && offOk;
        if (MayHaveRun(Out->RxMclk)) offOk = RunAprStep(&Out->RxMclkOff, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_MCLK, 0); }) && offOk;
        if (Out->HandleDcodec) offOk = RunAprStep(&Out->DevoteDcodec, [&] { return EpiAfeDevoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, Out->HandleDcodec); }) && offOk;
        if (Out->HandleMacro) offOk = RunAprStep(&Out->DevoteMacro, [&] { return EpiAfeDevoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, Out->HandleMacro); }) && offOk;
        const auto left = [](const EPIAP_STEP& vote, const EPIAP_STEP& devote) {
            return MayHaveRun(vote) && !(devote.Ran && devote.Code == EPI_APR_OK);
        };
        if (left(Out->VoteMacro, Out->DevoteMacro)) Out->VotesLeft |= EPIAP_VOTE_MACRO;
        if (left(Out->VoteDcodec, Out->DevoteDcodec)) Out->VotesLeft |= EPIAP_VOTE_DCODEC;
        if (NT_SUCCESS(st) && (!offOk || Out->VotesLeft)) st = STATUS_IO_DEVICE_ERROR;
    }
    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);
}

// ---------------------------------------------------------------------------------------------------------------
// Stage 1: Manual FSA4480 break-before-make switch (usb | ctia | omtp)
// ---------------------------------------------------------------------------------------------------------------
void FsaSwitch(const EPIAP_FSA_SWITCH_INPUT& In, EPIAP_FSA_SWITCH_RESULT* Out)
{
    Out->Mode = In.Mode;
    KernelDelay delay;
    EpiI2cFsaBus<TfaTarget> fsaBus;
    Fsa4480<EpiI2cFsaBus<TfaTarget>, KernelDelay> fsa(fsaBus, delay);

    const NTSTATUS openSt = (NTSTATUS)RunStep(&Out->Open, [&]() -> NTSTATUS {
        return fsaBus.Open((uint64_t)Now()) ? STATUS_SUCCESS : STATUS_OBJECT_NAME_NOT_FOUND;
    });
    if (!NT_SUCCESS(openSt)) {
        SetOverall(&Out->Header, openSt);
        return;
    }

    FsaSnapshot snap = {};
    if (FsaOk(fsa.ReadSnapshot(&snap))) CopyFsaSnapshot(snap, &Out->Before);

    const FsaStatus probeSt = (FsaStatus)RunStep(&Out->Probe, [&] { return fsa.Probe(); });
    if (!FsaOk(probeSt)) {
        fsaBus.Close();
        SetOverall(&Out->Header, probeSt == FsaStatus::WrongChip ? STATUS_REVISION_MISMATCH : STATUS_IO_DEVICE_ERROR);
        return;
    }

    const FsaMode target = In.Mode == EPIAP_FSA_MODE_CTIA ? FsaMode::AudioCtia :
                           In.Mode == EPIAP_FSA_MODE_OMTP ? FsaMode::AudioOmtp : FsaMode::Usb;
    const FsaStatus swSt = (FsaStatus)RunStep(&Out->Switch, [&] { return fsa.SetMode(target); });
    if (FsaOk(fsa.ReadSnapshot(&snap))) CopyFsaSnapshot(snap, &Out->After);
    fsaBus.Close();
    if (!FsaOk(swSt)) SetOverall(&Out->Header, STATUS_IO_DEVICE_ERROR);
}

// ---------------------------------------------------------------------------------------------------------------
// Stage 1: Manual headphone stereo tone (AFE 0xB030, Session 3, Bolero RX + SWR RX + WCD9385 HPH + FSA4480)
// ---------------------------------------------------------------------------------------------------------------
void HphTone(const EPIAP_HPH_TONE_INPUT& In, EPIAP_HPH_TONE_RESULT* Out)
{
    Out->DurationMs = In.DurationMs ? ToneClampMs(In.DurationMs) : kToneDefaultMs;
    Out->AmplitudeDb = In.AmplitudeDb ? ToneClampDb(In.AmplitudeDb) : kToneDefaultDb;
    Out->Mode = In.Mode == EPIAP_FSA_MODE_OMTP ? EPIAP_FSA_MODE_OMTP : EPIAP_FSA_MODE_CTIA;
    Out->Gain = In.Gain == 0xFFFFFFFFu ? kWcdHphDefaultGain : (In.Gain > kWcdHphMaxGain ? kWcdHphMaxGain : In.Gain);
    Out->CoppId = EPI_ADM_INVALID_COPP_ID;

    ReadSmmu(&Out->SmmuBefore);
    if (!Out->SmmuBefore.SafeToMap) {
        SetOverall(&Out->Header, STATUS_ACCESS_DENIED);
        return;
    }
    UINT8* ring = (UINT8*)AllocateShared(kRingBytes, &Out->Alloc, &Out->BufferPa);
    if (!ring) {
        SetOverall(&Out->Header, (NTSTATUS)Out->Alloc.Code);
        return;
    }
    RtlZeroMemory(ring, kRingBytes);
    Out->BufferBytes = kRingBytes;
    Out->DspAddress = Out->BufferPa | kDspSidBit;

    KernelDelay delay;
    EpiI2cFsaBus<TfaTarget> fsaBus;
    Fsa4480<EpiI2cFsaBus<TfaTarget>, KernelDelay> fsa(fsaBus, delay);
    bool fsaSwitched = false;

    NTSTATUS st = OpenSession(&Out->Glink);
    if (NT_SUCCESS(st)) {
        EpiQ6Apr* apr = &g_Session.Apr;
        g_Stream.DspAddress = Out->DspAddress;
        g_Stream.Done = g_Stream.Errors = g_Stream.LastStatus = 0;
        KeClearEvent(&g_Stream.Wake);
        apr->SetWriteDone(OnWriteDone, nullptr);

        EPI_Q6CORE_VERSION v = {};
        if (EpiCoreQueryVersion(apr, &v) != EPI_APR_OK ||
            EpiCoreServiceVersion(&v, EPI_APR_SVC_ASM) != 2 ||
            EpiCoreServiceVersion(&v, EPI_APR_SVC_ADM) != 4) {
            st = STATUS_REVISION_MISMATCH;
        }

        if (NT_SUCCESS(st)) {
            const BOOLEAN powerOk =
                RunAprStep(&Out->VoteMacro, [&] { return EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, &Out->HandleMacro); }) &&
                RunAprStep(&Out->VoteDcodec, [&] { return EpiAfeVoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, &Out->HandleDcodec); }) &&
                RunAprStep(&Out->TxMclk, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, EPI_SPACEWAR_MIC_CLK_HZ); }) &&
                RunAprStep(&Out->TxNpl, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, EPI_SPACEWAR_MIC_CLK_HZ); }) &&
                RunAprStep(&Out->RxMclk, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_MCLK, EPI_SPACEWAR_HPH_CLK_HZ); }) &&
                RunAprStep(&Out->RxNpl, [&] { return EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_NPL_MCLK, EPI_SPACEWAR_HPH_CLK_HZ); });
            if (!powerOk) st = STATUS_IO_DEVICE_ERROR;
        }

        if (NT_SUCCESS(st)) {
            const FsaMode target = Out->Mode == EPIAP_FSA_MODE_OMTP ? FsaMode::AudioOmtp : FsaMode::AudioCtia;
            const FsaStatus fst = (FsaStatus)RunStep(&Out->FsaSwitch, [&]() -> FsaStatus {
                if (!fsaBus.Open((uint64_t)Now())) return FsaStatus::BusError;
                const FsaStatus p = fsa.Probe();
                return FsaOk(p) ? fsa.SetMode(target) : p;
            });
            if (FsaOk(fst)) fsaSwitched = true;
            else st = STATUS_IO_DEVICE_ERROR;
        }

        if (NT_SUCCESS(st)) {
            InterlockedExchange(&g_MicPowered, 1);
            LpassKernelMmio mmio(MicGate, nullptr);
            WcdResetMmio resetMmio;
            WcdResetPin<WcdResetMmio> reset(resetMmio);
            LpassTx<LpassKernelMmio, KernelDelay> tx(mmio, delay);
            LpassRx<LpassKernelMmio, KernelDelay> rx(mmio, delay);
            SwrMaster<LpassKernelMmio, KernelDelay> txSwr(mmio, delay, kLpassSwrTxBase, kSwrFifoCpu1);
            SwrMaster<LpassKernelMmio, KernelDelay> rxSwr(mmio, delay, kLpassSwrRxBase, kSwrFifoCpu1);
            Wcd938x<SwrMaster<LpassKernelMmio, KernelDelay>, KernelDelay> codec(txSwr, delay);
            Wcd938xRxSlave<SwrMaster<LpassKernelMmio, KernelDelay>> rxSlave(rxSwr);

            bool regsOpen = false, resetOpen = false, txStarted = false, rxStarted = false, hphOn = false, rxPortsOn = false;
            st = mmio.Open(LpassAccess::FullWithRx);
            if (NT_SUCCESS(st)) {
                regsOpen = true;
                LpassRxVersion ver = {};
                if (!LpassOk(rx.CheckVersion(&ver)) || !LpassOk(tx.EnablePins()) || !LpassOk(tx.EnableClocks())) st = STATUS_IO_DEVICE_ERROR;
                if (NT_SUCCESS(st)) st = LpassToNt((LpassStatus)RunStep(&Out->RxPins, [&] { return rx.EnablePins(); }));
                if (NT_SUCCESS(st)) st = LpassToNt((LpassStatus)RunStep(&Out->RxClocks, [&] { return rx.EnableClocks(); }));
            }
            if (NT_SUCCESS(st)) {
                st = resetMmio.Map(true);
                if (NT_SUCCESS(st)) {
                    resetOpen = true;
                    (void)reset.SetRunning(false);
                    delay.StallUs(reset.kResetHoldUs);
                    if (!LpassOk(tx.DisableSwrGate()) || !LpassOk(txSwr.Start())) st = STATUS_IO_DEVICE_ERROR;
                    else txStarted = true;
                    if (NT_SUCCESS(st) && !LpassOk(rx.DisableSwrGate())) st = STATUS_IO_DEVICE_ERROR;
                    if (NT_SUCCESS(st)) {
                        st = LpassToNt((LpassStatus)RunStep(&Out->RxSwrStart, [&] { return rxSwr.Start(); }));
                        if (NT_SUCCESS(st)) rxStarted = true;
                    }
                    if (NT_SUCCESS(st)) {
                        (void)reset.SetRunning(true);
                        delay.SleepMs(kWcdEnumerationMs);
                        if (!LpassOk(codec.Attach())) st = STATUS_NO_SUCH_DEVICE;
                        Out->TxSwrDevice = codec.Device();
                    }
                    if (NT_SUCCESS(st)) {
                        st = LpassToNt((LpassStatus)RunStep(&Out->RxEnumerate, [&] { return rxSlave.Attach(); }));
                        Out->RxSwrDevice = rxSlave.Device();
                    }
                }
            }
            if (NT_SUCCESS(st)) {
                if (!LpassOk(codec.Init())) st = STATUS_IO_DEVICE_ERROR;
                else {
                    st = LpassToNt((LpassStatus)RunStep(&Out->HphEnable, [&] { return codec.EnableHeadphones(Out->Gain); }));
                    if (NT_SUCCESS(st)) hphOn = true;
                }
            }
            if (NT_SUCCESS(st)) {
                const EPI_PCM_FORMAT fmt = { 48000, 2, 16 };
                if (!RunAprStep(&Out->PortConfig, [&] { return EpiAfeConfigCodecDma(apr, EPI_SPACEWAR_HPH_PORT, &fmt, EPI_SPACEWAR_HPH_MASK_STEREO); }) ||
                    !RunAprStep(&Out->PortStart, [&] { return EpiAfePortStart(apr, EPI_SPACEWAR_HPH_PORT); })) {
                    st = STATUS_IO_DEVICE_ERROR;
                }
            }
            if (NT_SUCCESS(st)) st = LpassToNt((LpassStatus)RunStep(&Out->RxInterp, [&] { return rx.EnableInterpolators(false); }));
            if (NT_SUCCESS(st)) {
                st = LpassToNt((LpassStatus)RunStep(&Out->RxPorts, [&] { return rxSlave.EnablePorts(false); }));
                if (NT_SUCCESS(st)) rxPortsOn = true;
            }
            if (NT_SUCCESS(st)) {
                const EPI_PCM_FORMAT fmt = { 48000, 2, 16 };
                const EPI_ASM_MAP_REGION region = { (UINT32)Out->DspAddress, (UINT32)(Out->DspAddress >> 32), kRingBytes };
                ReadSmmu(&Out->SmmuAtMap);
                UINT16 copp = EPI_ADM_INVALID_COPP_ID;
                BOOLEAN ok =
                    SmmuUnchanged(Out->SmmuBefore, Out->SmmuAtMap) && region.AddrMsw == 1 &&
                    RunAprStep(&Out->AsmOpen, [&] { return EpiAsmOpenWrite(apr, kHphSessionId, kStreamId, 16, TRUE); }) &&
                    RunAprStep(&Out->AsmMap, [&] { return EpiAsmMapRegions(apr, &region, 1, &Out->MapHandle); });
                ReadSmmu(&Out->SmmuMapped);
                ok = ok && SmmuUnchanged(Out->SmmuAtMap, Out->SmmuMapped) &&
                     RunAprStep(&Out->AsmFormat, [&] { return EpiAsmSetPcmFormat(apr, kHphSessionId, kStreamId, &fmt, TRUE); });
                if (ok) {
                    ok = RunAprStep(&Out->AdmOpen, [&] {
                        EPI_APR_STATUS r = EpiAdmOpen(apr, EPI_SPACEWAR_HPH_PORT, &fmt, EPI_ADM_TOPOLOGY_NULL_COPP, &copp);
                        return r == EPI_APR_DSP_ERROR ? EpiAdmOpenV8(apr, EPI_SPACEWAR_HPH_PORT, &fmt, EPI_ADM_TOPOLOGY_NULL_COPP, &copp) : r;
                    });
                    Out->CoppId = copp;
                }
                ok = ok && RunAprStep(&Out->AdmMatrix, [&] { return EpiAdmMatrixMap(apr, kHphSessionId, &copp, 1); }) &&
                     RunAprStep(&Out->AsmRun, [&] { return EpiAsmRun(apr, kHphSessionId, kStreamId); });
                if (!ok) st = STATUS_IO_DEVICE_ERROR;
            }

            if (NT_SUCCESS(st)) {
                (void)rx.Unmute();
                const StereoTone tone(Out->DurationMs, Out->AmplitudeDb);
                const UINT32 periodBytes16 = kPeriodFrames * 2 * sizeof(INT16);
                const LONG tonePeriods = (LONG)((tone.Frames() + kPeriodFrames - 1) / kPeriodFrames);
                const LONG total = kLeadPeriods + tonePeriods + kTrailPeriods;
                Out->PeriodsTotal = (UINT32)total;
                st = (NTSTATUS)RunStep(&Out->Stream, [&]() -> NTSTATUS {
                    static INT32 scratch[kPeriodFrames * 2];
                    LONG next = 0;
                    NTSTATUS sst = STATUS_SUCCESS;
                    for (;;) {
                        const LONG done = InterlockedCompareExchange(&g_Stream.Done, 0, 0);
                        if (InterlockedCompareExchange(&g_Session.Disconnects, 0, 0)) { sst = STATUS_DEVICE_NOT_CONNECTED; break; }
                        if (InterlockedCompareExchange(&g_Stream.Errors, 0, 0)) { sst = STATUS_IO_DEVICE_ERROR; break; }
                        if (done >= 1 && !Out->SmmuFirstRead.Ran) {
                            ReadSmmu(&Out->SmmuFirstRead);
                            if (!SmmuUnchanged(Out->SmmuAtMap, Out->SmmuFirstRead)) { sst = STATUS_IO_DEVICE_ERROR; break; }
                        }
                        while (next < total && next < done + kInFlight && (next < kLeadPeriods || Out->SmmuFirstRead.Ran)) {
                            const UINT32 slot = ((UINT32)next % kSlots) * kSlotBytes;
                            const LONG period = next - kLeadPeriods;
                            if (period < 0) RtlZeroMemory(ring + slot, periodBytes16);
                            else {
                                tone.Fill(scratch, (UINT32)period * kPeriodFrames, kPeriodFrames);
                                auto* dst = (INT16*)(ring + slot);
                                for (UINT32 i = 0; i < kPeriodFrames * 2; i++) {
                                    const INT64 rounded = ((INT64)scratch[i] + 0x8000) >> 16;
                                    dst[i] = (INT16)(rounded > 32767 ? 32767 : rounded < -32768 ? -32768 : rounded);
                                }
                            }
                            _DataSynchronizationBarrier();
                            if (EpiAsmWrite(apr, kHphSessionId, kStreamId, Out->MapHandle, Out->DspAddress + slot, periodBytes16, (UINT32)next) != EPI_APR_OK) {
                                sst = STATUS_IO_DEVICE_ERROR;
                                break;
                            }
                            next++;
                        }
                        if (!NT_SUCCESS(sst) || done >= total) break;
                        LARGE_INTEGER due;
                        due.QuadPart = -(LONGLONG)kPeriodTimeoutMs * 10000;
                        if (KeWaitForSingleObject(&g_Stream.Wake, Executive, KernelMode, FALSE, &due) == STATUS_TIMEOUT &&
                            InterlockedCompareExchange(&g_Stream.Done, 0, 0) == done) {
                            sst = STATUS_IO_TIMEOUT;
                            break;
                        }
                    }
                    Out->PeriodsWritten = (UINT32)next;
                    Out->PeriodsDone = (UINT32)InterlockedCompareExchange(&g_Stream.Done, 0, 0);
                    Out->WriteErrors = (UINT32)InterlockedCompareExchange(&g_Stream.Errors, 0, 0);
                    return sst;
                });
                if (NT_SUCCESS(st)) SleepMs(kDrainMs);
            }

            // Strict reverse teardown: mute -> HPH PAs off -> close stream -> stop port -> RX/TX SWR & LPASS off.
            if (regsOpen) (void)rx.Mute();
            if (hphOn) (void)codec.DisableHeadphones();
            if (MayHaveRun(Out->AsmOpen)) (void)RunAprStep(&Out->AsmClose, [&] { return EpiAsmClose(apr, kHphSessionId, kStreamId); });
            if (Out->MapHandle) (void)RunAprStep(&Out->AsmUnmap, [&] { return EpiAsmUnmapRegions(apr, Out->MapHandle); });
            if (Out->CoppId != EPI_ADM_INVALID_COPP_ID) (void)RunAprStep(&Out->AdmClose, [&] { return EpiAdmClose(apr, EPI_SPACEWAR_HPH_PORT, (UINT16)Out->CoppId); });
            if (MayHaveRun(Out->PortStart)) (void)RunAprStep(&Out->PortStop, [&] { return EpiAfePortStop(apr, EPI_SPACEWAR_HPH_PORT); });
            if (regsOpen) rx.DisableInterpolators();
            if (rxPortsOn) (void)rxSlave.DisablePorts();
            if (resetOpen) { (void)reset.SetRunning(false); delay.StallUs(reset.kResetHoldUs); }
            if (rxStarted) rxSwr.Stop();
            if (txStarted) txSwr.Stop();
            if (regsOpen) { (void)rx.Teardown(); (void)tx.Teardown(); }
            if (resetOpen) reset.Restore();
            resetMmio.Unmap();
            mmio.Close();
            InterlockedExchange(&g_MicPowered, 0);
        }

        // Release RX/TX clocks & votes in reverse order.
        if (MayHaveRun(Out->RxNpl)) (void)EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_NPL_MCLK, 0);
        if (MayHaveRun(Out->RxMclk)) (void)EpiAfeSetClock(apr, EPI_AFE_CLK_RX_CORE_MCLK, 0);
        if (MayHaveRun(Out->TxNpl)) (void)EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_NPL_MCLK, 0);
        if (MayHaveRun(Out->TxMclk)) (void)EpiAfeSetClock(apr, EPI_AFE_CLK_TX_CORE_MCLK, 0);
        const bool devD = Out->HandleDcodec && EpiAfeDevoteHw(apr, EPI_AFE_HW_BLOCK_DCODEC, Out->HandleDcodec) == EPI_APR_OK;
        const bool devM = Out->HandleMacro && EpiAfeDevoteHw(apr, EPI_AFE_HW_BLOCK_MACRO, Out->HandleMacro) == EPI_APR_OK;
        if (MayHaveRun(Out->VoteMacro) && !devM) Out->VotesLeft |= EPIAP_VOTE_MACRO;
        if (MayHaveRun(Out->VoteDcodec) && !devD) Out->VotesLeft |= EPIAP_VOTE_DCODEC;
    }

    if (fsaSwitched) (void)RunStep(&Out->FsaRestore, [&] { return fsa.RestoreUsb(); });
    if (fsaBus.Connected()) fsaBus.Close();

    SetOverall(&Out->Header, st);
    CloseSession(&Out->Header, &Out->Glink);

    ReadSmmu(&Out->SmmuAfter);
    const BOOLEAN clean = SmmuUnchanged(Out->SmmuBefore, Out->SmmuAfter);
    if (!clean) SetOverall(&Out->Header, STATUS_IO_DEVICE_ERROR);
    const BOOLEAN closed = Out->AsmClose.Ran && Out->AsmClose.Code == EPI_APR_OK;
    const BOOLEAN unmapped = Out->AsmUnmap.Ran && Out->AsmUnmap.Code == EPI_APR_OK;
    if (!MayHaveRun(Out->AsmMap) || (unmapped && closed && clean))
        MmFreeContiguousMemorySpecifyCache(ring, kRingBytes, MmWriteCombined);
    else Out->BufferKept = 1;
}

NTSTATUS RunFsaSwitch(PIRP Irp, ULONG InputLength, ULONG OutputLength)
{
    if (!Irp->AssociatedIrp.SystemBuffer || InputLength != sizeof(EPIAP_FSA_SWITCH_INPUT)) return STATUS_INVALID_PARAMETER;
    const EPIAP_FSA_SWITCH_INPUT in = *(const EPIAP_FSA_SWITCH_INPUT*)Irp->AssociatedIrp.SystemBuffer;
    if (in.Mode > EPIAP_FSA_MODE_OMTP) return STATUS_INVALID_PARAMETER;
    return RunRequest<EPIAP_FSA_SWITCH_RESULT>(Irp, OutputLength, [&in](EPIAP_FSA_SWITCH_RESULT* Out) { FsaSwitch(in, Out); });
}

NTSTATUS RunHphTone(PIRP Irp, ULONG InputLength, ULONG OutputLength)
{
    if (!Irp->AssociatedIrp.SystemBuffer || InputLength != sizeof(EPIAP_HPH_TONE_INPUT)) return STATUS_INVALID_PARAMETER;
    const EPIAP_HPH_TONE_INPUT in = *(const EPIAP_HPH_TONE_INPUT*)Irp->AssociatedIrp.SystemBuffer;
    if (in.Mode > EPIAP_FSA_MODE_OMTP) return STATUS_INVALID_PARAMETER;
    return RunRequest<EPIAP_HPH_TONE_RESULT>(Irp, OutputLength, [&in](EPIAP_HPH_TONE_RESULT* Out) { HphTone(in, Out); });
}
