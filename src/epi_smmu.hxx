// SPDX-License-Identifier: MIT
//
// Read-only check of the APPS SMMU entry of the audio stream (SID 0x1801) on the
// Nothing Phone (1) (SM7325). ADSP_SHMEM_SPEC.md, section 4, explains every value.
// Nothing here writes a register.
//
// Memory may only be shared with the ADSP while SmmuState::SafeToMap is set: stage 1
// of context bank 22 is off then, and PA | 1 << 32 is the address the ADSP has to use.
//
// Needs the kernel primitives MmMapIoSpaceEx, MmUnmapIoSpace and READ_REGISTER_ULONG.
// PASSIVE_LEVEL.
#pragma once
#include "audio_soc_profile.hxx"

namespace epi {
namespace audio {

constexpr UINT32 kSmmuBase = kActiveAudioSocProfile.smmuBase;
constexpr UINT32 kSmmuCb22 = kActiveAudioSocProfile.smmuCb22Base;
constexpr UINT32 kSmmuPage = 0x1000;
constexpr UINT32 kAudioSid = kActiveAudioSocProfile.smmuAudioSid;
constexpr UINT32 kAudioSmr = kActiveAudioSocProfile.smmuAudioSmr;
constexpr UINT32 kAudioBank = kActiveAudioSocProfile.smmuAudioBank;
constexpr UINT32 kSmmuFsrFaults = 0x1FE;
constexpr UINT64 kDspSidBit = kActiveAudioSocProfile.smmuDspPaHighBit;   // SID 0x1801 & 0xF, in bits 32..35 of an ADSP address

// Reasons not to map anything.
enum SmmuBlocker : UINT32 {
    kSmmuBlockMap = 1u << 0,            // the register page could not be mapped
    kSmmuBlockBypass = 1u << 1,         // the whole SMMU is off
    kSmmuBlockLayout = 1u << 2,         // IDR0/IDR1 do not match this SoC
    kSmmuBlockMatch = 1u << 3,          // not exactly one entry for the SID
    kSmmuBlockSmr = 1u << 4,
    kSmmuBlockType = 1u << 5,
    kSmmuBlockBank = 1u << 6,
    kSmmuBlockStage1On = 1u << 7,       // another driver owns the bank
    kSmmuBlockBankFault = 1u << 8,
    kSmmuBlockGlobalFault = 1u << 9,
};

struct SmmuState {
    UINT32 Ran;
    UINT32 SafeToMap;
    UINT32 Blockers;
    UINT32 Scr0, Idr0, Idr1, Sgfsr;
    UINT32 Matches;
    UINT32 Smr23, S2cr23;
    UINT32 Cb22Read;
    UINT32 Cb22Sctlr, Cb22Ttbr0Lo, Cb22Ttbr0Hi, Cb22Tcr, Cb22Fsr, Cb22FarLo, Cb22FarHi, Cb22Fsynr0;
};

class SmmuPage {
public:
    explicit SmmuPage(UINT32 physical)
    {
        PHYSICAL_ADDRESS address;
        address.QuadPart = physical;
        base_ = static_cast<volatile UCHAR*>(MmMapIoSpaceEx(address, kSmmuPage, PAGE_READONLY | PAGE_NOCACHE));
    }
    ~SmmuPage()
    {
        if (base_) MmUnmapIoSpace(const_cast<UCHAR*>(base_), kSmmuPage);
    }
    SmmuPage(const SmmuPage&) = delete;
    SmmuPage& operator=(const SmmuPage&) = delete;
    bool Mapped() const { return base_ != nullptr; }
    UINT32 Read(UINT32 offset) const
    {
        return READ_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(base_ + offset));
    }

private:
    volatile UCHAR* base_;
};

// State is SmmuState or a structure with the same fields (the probe's result).
template <class State>
void SmmuRead(State* out)
{
    *out = State{};
    out->Ran = 1;
    const SmmuPage gr0(kSmmuBase);
    if (!gr0.Mapped()) {
        out->Blockers = kSmmuBlockMap;
        return;
    }
    out->Scr0 = gr0.Read(0x000);
    out->Idr0 = gr0.Read(0x020);
    out->Idr1 = gr0.Read(0x024);
    out->Sgfsr = gr0.Read(0x048);

    // Never read a stream entry or a context bank that does not exist.
    const UINT32 streams = out->Idr0 & 0xFF;
    const UINT32 shift = (out->Idr1 >> 31) ? 16 : 12;
    const UINT32 firstBank = 1u << (((out->Idr1 >> 28) & 7) + 1);
    if (streams <= kAudioSmr || streams > 128 || (out->Idr1 & 0xFF) <= kAudioBank ||
        kSmmuBase + (static_cast<UINT64>(firstBank + kAudioBank) << shift) != kSmmuCb22) {
        out->Blockers = kSmmuBlockLayout;
        return;
    }
    for (UINT32 i = 0; i < streams; i++) {
        const UINT32 smr = gr0.Read(0x800 + 4 * i);
        if ((smr >> 31) && (((kAudioSid ^ smr) & ~(smr >> 16)) & 0x7FFF) == 0) out->Matches++;
        if (i == kAudioSmr) out->Smr23 = smr;
    }
    out->S2cr23 = gr0.Read(0xC00 + 4 * kAudioSmr);

    if (out->Scr0 & 1) out->Blockers |= kSmmuBlockBypass;
    if (out->Sgfsr) out->Blockers |= kSmmuBlockGlobalFault;
    if (out->Matches != 1) out->Blockers |= kSmmuBlockMatch;
    if (out->Smr23 != (0x80000000u | kAudioSid)) out->Blockers |= kSmmuBlockSmr;
    if ((out->S2cr23 >> 16) & 3) out->Blockers |= kSmmuBlockType;
    if ((out->S2cr23 & 0xFF) != kAudioBank) out->Blockers |= kSmmuBlockBank;

    const SmmuPage bank(kSmmuCb22);
    if (!bank.Mapped()) {
        out->Blockers |= kSmmuBlockMap;
        return;
    }
    out->Cb22Sctlr = bank.Read(0x000);
    out->Cb22Ttbr0Lo = bank.Read(0x020);
    out->Cb22Ttbr0Hi = bank.Read(0x024);
    out->Cb22Tcr = bank.Read(0x030);
    out->Cb22Fsr = bank.Read(0x058);
    out->Cb22FarLo = bank.Read(0x060);
    out->Cb22FarHi = bank.Read(0x064);
    out->Cb22Fsynr0 = bank.Read(0x068);
    out->Cb22Read = 1;
    if (out->Cb22Sctlr & 1) out->Blockers |= kSmmuBlockStage1On;
    if (out->Cb22Fsr & kSmmuFsrFaults) out->Blockers |= kSmmuBlockBankFault;
    out->SafeToMap = out->Blockers == 0;
}

// The state is still good and the ADSP access in between left no fault record.
template <class State>
bool SmmuUnchanged(const State& before, const State& now)
{
    return now.SafeToMap && now.Cb22Fsr == before.Cb22Fsr && now.Cb22FarLo == before.Cb22FarLo &&
           now.Cb22FarHi == before.Cb22FarHi && now.Cb22Fsynr0 == before.Cb22Fsynr0;
}

} // namespace audio
} // namespace epi
