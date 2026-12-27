// SPDX-License-Identifier: MIT
//
// A model of what the microphones need beside the ADSP: LPASS registers, SoundWire master,
// WCD938x, codec reset pin, PMIC and the log file. For mic_probe_test.cxx and
// duplex_capture_test.cxx; include it after probe_flow_test.cxx. See mic_probe_test.cxx for
// what it checks.
#pragma once
#include <set>

// Busy waits of the driver do not really wait, but they count here.
static LONGLONG ModelUs() { return Now() + g_stallUs; }

// ---------------------------------------------------------------------------------------------------------------
// Registers and codec
// ---------------------------------------------------------------------------------------------------------------
struct MicModel : ExtraMmio, FileSystem
{
    static constexpr UINT32 VA = 0x03370000, TX = 0x03220000, S = 0x03230000, LPI = 0x033C0000, SLEW = 0x0355A000, GATE = 0x032A90A8;
    static constexpr UINT32 RESET = 0x0F153000;

    // What this run may do. 0: GPIO83 read only, 2: LPASS reads, 3: everything.
    int  Level = 3;
    bool Cpu0 = false;                          // which command FIFO is expected
    std::map<UINT32, UINT32> Initial, Regs;     // LPASS without the SoundWire master
    std::map<UINT32, UINT32> Swr;               // offset -> value
    std::map<UINT64, size_t> Mapped;
    UINT32 PinCtl = 0x3C0, PinIo = 0, PinCtl0 = 0x3C0, PinIo0 = 0;
    std::set<UINT32> Blocks;                    // touched in this request
    std::atomic<int> Accesses{0};
    int  Writes = 0;
    bool LogRequired = true;                    // the probe names every block on the disk before it touches it
    int  DieAt = 0;                             // the ADSP dies right after this access
    bool Dead = false;
    enum { Crash, LinkOnly, Restart } Death = Crash;
    int  RaceAllowed = 0;
    std::map<UINT32, UINT32> Stuck;             // register -> bits that never change
    UINT64 FailMap = 0;                         // physical address that cannot be mapped

    // SoundWire
    static constexpr UINT32 kDepth = 8;
    int  EnumerateAs = 1;                       // 0: the codec never shows up
    UINT32 IdLow = 0x01170223, IdHigh = 0x000D;
    int  SlowCommandUs = 100;
    bool FifoStuck = false, NoAnswers = false, BankStuck = false, LinkStuck = false;
    int  SilentFrom = 0;                        // from this command on the codec does not answer
    int  WrongIds = 0;                          // answers with a wrong command ID
    UINT32 ErrorBits = 0;                       // raised by the bank switch
    std::deque<LONGLONG> Pending;               // completion times of writes and reads
    std::deque<std::pair<LONGLONG, UINT32>> Answers;
    UINT32 Bank = 0;
    int  Commands = 0;
    std::vector<UINT32> CommandLog;

    // Codec
    std::map<UINT32, UINT32> Codec;
    UINT32 Efuse = 0x00;                        // 0: WCD9380, 0x0A: WCD9385
    int  CodecChip = 0x0D, CodecStuckReg = 0, IdGlitchAt = 0, IdReads = 0;
    LONGLONG LowSince = 0, HighSince = 0;
    bool WasReset = false;                      // reset pulled after the last codec write
    int  CodecWrites = 0;

    // Log and SPMI
    std::string Log;                            // flushed text
    std::string Unflushed;
    bool LogFails = false, LogWriteFails = false;
    HANDLE LogFile = nullptr, Spmi = nullptr;
    int  Opens = 0, SpmiReads = 0;
    NTSTATUS SpmiOpen = STATUS_SUCCESS, SpmiStatus = STATUS_SUCCESS;
    bool SpmiPending = false, SpmiShort = false;
    std::map<UINT32, UINT8> Pmic;

    MicModel()
    {
        const struct { UINT32 Address, Value; } regs[] = {
            {VA + 0x000, 0}, {VA + 0x004, 0}, {VA + 0x080, 0}, {VA + 0x094, 0x80}, {VA + 0x0C0, 0x01}, {VA + 0x0C4, 0x0F},
            {TX + 0x000, 0}, {TX + 0x004, 0}, {TX + 0x008, 0}, {TX + 0x088, 0}, {TX + 0x090, 0}, {TX + 0x0C0, 0x0E}, {TX + 0x0C4, 0x0E},
            {TX + 0x0C8, 0x0E}, {TX + 0x0CC, 0x0E}, {TX + 0x0D0, 0x0E}, {TX + 0x0D4, 0x0E}, {TX + 0x108, 0}, {TX + 0x10C, 0}, {TX + 0x110, 0},
            {TX + 0x114, 0}, {TX + 0x480, 0x04}, {TX + 0x484, 0x10}, {TX + 0x48C, 0}, {TX + 0x498, 0x01}, {TX + 0x500, 0x04}, {TX + 0x504, 0x10},
            {TX + 0x50C, 0}, {TX + 0x518, 0x01},
            {LPI + 0x0000, 0x005}, {LPI + 0x1000, 0x006}, {LPI + 0x2000, 0x005}, {LPI + 0xE000, 0x005}, {SLEW, 0x00010000}, {GATE, 0x2}};
        for (const auto& r : regs) Initial[r.Address] = r.Value;
        Regs = Initial;
        ResetSwr();
        ResetCodec();
        const struct { UINT32 Address; UINT8 Value; } pmic[] = {
            {0xD104, 4}, {0xD105, 0x33}, {0xD108, 0x00}, {0xD140, 0x08}, {0xD141, 0x07}, {0xD146, 0x00},     // L17: off
            {0xD204, 4}, {0xD205, 0x33}, {0xD208, 0x80}, {0xD240, 0x08}, {0xD241, 0x07}, {0xD246, 0x80}};    // L18: on, 1800 mV
        for (const auto& r : pmic) Pmic[r.Address] = r.Value;
    }

    void ResetSwr()
    {
        Swr.clear();
        for (UINT32 r : {0x004u, 0x008u, 0x204u, 0x208u, 0x210u, 0x308u, 0x314u, 0x500u, 0x1044u, 0x1048u}) Swr[r] = 0;
        for (UINT32 bank = 0; bank < 2; bank++)
        {
            Swr[0x101C + 0x40 * bank] = 0;
            for (UINT32 port = 1; port <= 2; port++)
                for (UINT32 r : {0x1024u, 0x1028u, 0x1034u, 0x103Cu}) Swr[r + 0x100 * port + 0x40 * bank] = 0;
        }
        Pending.clear();
        Answers.clear();
        Bank = 0;
    }
    void ResetCodec()
    {
        Codec.clear();
        for (UINT32 r : {0x3001u, 0x300Eu, 0x300Fu, 0x3011u, 0x3022u, 0x3025u, 0x3026u, 0x3029u, 0x306Bu, 0x306Cu, 0x306Eu, 0x306Fu, 0x3071u, 0x3072u,
                         0x3074u, 0x3075u, 0x308Fu, 0x3103u, 0x312Au, 0x3127u, 0x31DFu, 0x31E1u, 0x3405u, 0x3408u, 0x3409u, 0x3410u, 0x3411u,
                         0x3417u, 0x3457u, 0x345Au, 0x345Bu, 0x34D0u, 0x34D1u, 0x34D2u, 0x34D3u, 0x34D4u}) Codec[r] = 0;
        Codec[0x3401] = Codec[0x3402] = 0;
        Codec[0x3403] = (UINT32)CodecChip;
        Codec[0x3404] = 0x01;
        Codec[0x34B0] = Efuse;
        Codec[0x34CE] = 0x05;
        for (UINT32 port = 1; port <= 2; port++)
            for (UINT32 bank = 0; bank < 2; bank++)
                for (UINT32 r : {0x20u, 0x22u, 0x24u, 0x25u, 0x28u}) Codec[0x100 * port + 0x10 * bank + r] = 0;
    }

    // ---- power ----
    static bool Powered()
    {
        std::lock_guard<std::recursive_mutex> l(MockGlink::s->lock);
        return MockGlink::s->linkUp && MockGlink::s->ch && MockGlink::s->ch->connected && MockGlink::s->dsp.LpassOn();
    }
    // The registers lose their values with the votes. The codec has its own supply.
    void PowerLost() { Regs = Initial; ResetSwr(); }

    bool ResetHigh() const { return (PinCtl & 0x200) && (PinIo & 2); }
    bool Running() const { return Regs.at(TX) & 1 && (Regs.at(TX + 8) & 3) == 1 && (Swr.at(4) & 1) && Swr.at(0x1044) == 2; }
    bool Attached() const { return EnumerateAs && Running() && Swr.at(0x500) == 1 && ResetHigh() && ModelUs() - HighSince >= 5000; }

    // ---- mapping ----
    bool Owns(UINT64 a) override { return (a >= 0x03200000 && a < 0x03600000) || (a >= RESET && a < RESET + 0x1000); }
    bool Map(UINT64 a, size_t size, ULONG protect) override
    {
        if (a == FailMap) return false;
        CHECK(protect == (ULONG)((Level >= 3 ? PAGE_READWRITE : PAGE_READONLY) | PAGE_NOCACHE));
        if (a != RESET)
        {
            CHECK(Level >= 2 && Powered());
            const std::map<UINT64, size_t> allowed = {{VA, 0x1000}, {TX, 0x1000}, {LPI, 0xF000}, {SLEW, 0x1000}, {S, 0x2000}, {0x032A9000, 0x1000}};
            CHECK(allowed.count(a) && allowed.at(a) == size);
            if (a == S || a == 0x032A9000) CHECK(Level >= 3);
        }
        else CHECK(size == 0x1000 && Level != 1 && Level != 2);
        CHECK(!Mapped.count(a));
        Mapped[a] = size;
        return true;
    }
    void Unmap(UINT64 a, size_t size) override { CHECK(Mapped.count(a) && Mapped[a] == size); Mapped.erase(a); }

    // Every access of the driver goes through here.
    bool Access(UINT64 a, bool write)
    {
        bool mapped = false;
        for (const auto& m : Mapped) mapped = mapped || (a >= m.first && a + 4 <= m.first + m.second);
        CHECK(mapped && (a & 3) == 0);
        if (write) { CHECK(Level >= 3); Writes++; }
        if (a >= RESET && a < RESET + 0x1000) { CHECK(a == RESET || a == RESET + 4); return true; }
        Accesses++;
        const bool powered = Powered() && !Dead;
        // On the phone: bugcheck 0x124. One access may already be on its way when the ADSP
        // dies in another thread; nothing can close that gap.
        if (!powered && RaceAllowed) RaceAllowed--;
        else CHECK(powered);
        const UINT32 block = a == GATE ? GATE : a < 0x03300000 ? (UINT32)a & 0xFFFF0000u : a < SLEW ? (UINT32)a & 0xFFFF0000u : SLEW;
        if (block == S || block == GATE) CHECK(Level >= 3);
        if (Blocks.insert(block).second && LogRequired && !LogFails && !LogWriteFails)
        {
            char name[16];
            snprintf(name, sizeof(name), "0x%08X", block == VA && Level == 2 ? VA + 0xC0 : block);
            const bool named = Log.find(name) != std::string::npos || (block == VA && Log.find("0x033700C0") != std::string::npos);
            CHECK(named && Unflushed.empty());
        }
        return powered;
    }
    // GLINK calls the link callback of the driver itself, then closes the channel. The
    // mock only knows the callback of the client.
    static void KillAdsp()
    {
        MockGlink::s->Post([] {
            GLINK_LINK_INFO info = {"SMEM", "lpass", GLINK_LINK_DOWN};
            if (g_probeLink) MockGlink::s->AtDispatch([&] { g_probeLink(&info, nullptr); });
        });
        MockGlink::s->LinkDown();
    }
    // The lock of the mock ADSP also guards this model: the ADSP side reads it in its own thread.
    typedef std::unique_lock<std::recursive_mutex> Hold;
    void MaybeDie()                             // without the lock, because it waits for the ADSP thread
    {
        if (!DieAt || Accesses != DieAt || Dead) return;
        if (Death == LinkOnly)                  // the callback of the driver has run, the channel is not closed yet
        {
            GLINK_LINK_INFO info = {"SMEM", "lpass", GLINK_LINK_DOWN};
            g_probeLink(&info, nullptr);
        }
        else KillAdsp();
        MockGlink::s->Sync();
        if (Death == Restart)                   // and it is back before the driver looks again
        {
            for (int i = 0; i < 2000 && !g_Session.Disconnects; i++) Sleep(1);
            MockGlink::s->LinkUp();
            MockGlink::s->Post([] {
                GLINK_LINK_INFO info = {"SMEM", "lpass", GLINK_LINK_UP};
                if (g_probeLink) MockGlink::s->AtDispatch([&] { g_probeLink(&info, nullptr); });
            });
            for (int i = 0; i < 2000 && !g_Session.Connected; i++) Sleep(1);
            CHECK(g_Session.Connected && g_Session.LinkUp);
        }
        Dead = true;
        PowerLost();
    }

    UINT32 Read(UINT64 a) override
    {
        Hold hold(MockGlink::s->lock);
        const bool counted = a < RESET;
        const bool ok = Access(a, false);
        UINT32 value = 0xFFFFFFFF;
        if (a == RESET) value = PinCtl;
        else if (a == RESET + 4) value = (PinIo & ~1u) | (ResetHigh() ? 1 : 0);
        else if (!ok) return value;
        else if (a >= S && a < S + 0x2000) value = SwrRead((UINT32)a - S);
        else { CHECK(Regs.count((UINT32)a)); value = Regs[(UINT32)a]; }
        hold.unlock();
        if (counted) MaybeDie();
        return value;
    }
    void Write(UINT64 a, UINT32 value) override
    {
        Hold hold(MockGlink::s->lock);
        const bool ok = Access(a, true);
        if (a >= RESET)
        {
            const bool before = ResetHigh();
            (a == RESET ? PinCtl : PinIo) = value;
            if (before && !ResetHigh()) { LowSince = ModelUs(); ResetCodec(); WasReset = true; }
            if (!before && ResetHigh())
            {
                // The first level counts from the start of the test: the pin was low long enough.
                CHECK(!LowSince || ModelUs() - LowSince >= 20);
                HighSince = ModelUs();
            }
            return;
        }
        if (!ok) return;
        if (a >= S && a < S + 0x2000) SwrWrite((UINT32)a - S, value);
        else
        {
            const UINT32 r = (UINT32)a;
            CHECK(Regs.count(r) && r != VA + 0xC0 && r != VA + 0xC4);
            if (r == TX + 8 && !(value & 1)) CHECK(!(Swr[4] & 1));      // stop the master before its clock
            if (r >= TX + 0x480 && r < TX + 0x600 && (value & 0x20)) CHECK(Regs[TX] & 1);
            const UINT32 stuck = Stuck.count(r) ? Stuck[r] : 0;
            Regs[r] = (Regs[r] & stuck) | (value & ~stuck);
        }
        hold.unlock();
        MaybeDie();
    }

    // ---- SoundWire master ----
    UINT32 Busy()
    {
        if (FifoStuck) return kDepth;
        while (!Pending.empty() && Pending.front() <= ModelUs()) Pending.pop_front();
        return (UINT32)Pending.size();
    }
    UINT32 Ready()
    {
        UINT32 n = 0;
        for (const auto& a : Answers) n += a.first <= ModelUs();
        return n;
    }
    UINT32 SwrRead(UINT32 r)
    {
        CHECK((Regs[TX + 8] & 1) && (Regs[TX] & 1));    // the clock of the master
        const UINT32 status = Cpu0 ? 0x30C : 0x328, data = Cpu0 ? 0x318 : 0x334;
        if (r == 0x000) return 0x01060000;
        if (r == 0x014) return Running() && !LinkStuck ? 1 : 0;
        if (r == 0x100) return (kDepth << 10) | (kDepth << 15) | 0x3;
        if (r == 0x104C) return Bank;
        if (r == 0x200) return Swr[0x200];
        if (r == 0x1090) return Attached() ? 1u << (2 * EnumerateAs) : 0;
        if (r >= 0x538 && r < 0x568)
        {
            const int device = (int)(r - 0x530) / 8;
            if (!Attached() || device != EnumerateAs) return 0;
            return r & 4 ? IdHigh : IdLow;
        }
        if (r == status) return Busy() << 8 | Ready() << 16;
        if (r == data)
        {
            if (!Ready()) { CHECK(!"read of an empty FIFO"); return 0xFFFFFFFF; }
            const UINT32 v = Answers.front().second;
            Answers.pop_front();
            return v;
        }
        CHECK(Swr.count(r) == 1);
        return Swr[r];
    }
    void SwrWrite(UINT32 r, UINT32 value)
    {
        CHECK((Regs[TX + 8] & 1) && (Regs[TX] & 1));
        CHECK(!(Regs[GATE] & 2));
        if (r == (Cpu0 ? 0x300u : 0x31Cu)) { CommandWord(value, true); return; }
        if (r == (Cpu0 ? 0x304u : 0x320u)) { CommandWord(value, false); return; }
        CHECK(Swr.count(r) == 1);
        if (r == 0x204) CHECK(Cpu0);
        if (r == 0x208) { Swr[0x200] &= ~value; return; }
        if (r == 0x308) { Answers.clear(); return; }
        if (r == 0x008 && value) { ResetSwr(); Swr[r] = value; return; }
        // The active bank must not be changed while a stream runs through it.
        if (r >= 0x1100 && r < 0x1300 && ((r >> 6) & 1) == Bank && (Swr[r] & 0xFF000000)) CHECK(Swr[0x101C + 0x40 * Bank] == 0x002F0008 || value == Swr[r]);
        Swr[r] = value;
    }
    void CommandWord(UINT32 word, bool write)
    {
        Commands++;
        CommandLog.push_back(word);
        CHECK(Busy() < kDepth);                 // overrun
        CHECK(Running());
        const UINT32 value = word >> 24, device = (word >> 20) & 0xF, id = (word >> 16) & 0xF, reg = word & 0xFFFF;
        Pending.push_back(std::max(ModelUs(), Pending.empty() ? 0 : Pending.back()) + SlowCommandUs);
        if (device == 0xF)
        {
            CHECK(write);
            if (reg == 0x41) CHECK(value == 4 && id == 0);
            else if (reg == 0x60 || reg == 0x70)
            {
                const UINT32 bank = (reg >> 4) & 1;
                CHECK(id == 0xF && bank != Bank && value == (Swr[0x101C + 0x40 * bank] & 0xFF));
                Swr[0x200] |= ErrorBits;
                if (!BankStuck) Bank = bank;
            }
            else if (reg == 0xE0 || reg == 0xF0) CHECK(value == 1 && id < 15);
            else CHECK(!"unknown broadcast");
            return;
        }
        CHECK((int)device == EnumerateAs && Attached() && ModelUs() - HighSince >= 10000 && id < 15);
        CHECK(Codec.count(reg) == 1);
        if (write)
        {
            CHECK(reg != 0x34CE && reg != 0x34B0 && !(reg >= 0x3401 && reg <= 0x3404));
            WasReset = false;
            CodecWrites++;
            if ((int)reg != CodecStuckReg) Codec[reg] = value;
            return;
        }
        CHECK(value == 1);                      // one byte
        if (NoAnswers || (SilentFrom && Commands >= SilentFrom)) return;
        UINT32 answer = Codec[reg];
        if (reg == 0x3403 && IdGlitchAt && ++IdReads == IdGlitchAt) answer ^= 0x40;
        if (WrongIds > 0) { WrongIds--; Answers.push_back({ModelUs() + 200, ((id ^ 1) << 8) | answer}); return; }
        Answers.push_back({ModelUs() + 200, (id << 8) | answer});
    }

    // The microphone behind the input of the decimator: 1, 3, 5, or 0.
    int Source(int channel)
    {
        const UINT32 mux = Regs[TX + 0x108 + 8 * channel] & 0xF;
        return mux == 1 ? 1 : mux == 2 ? 3 : mux == 6 ? 5 : 0;
    }

    // ---- is the chain complete? 0: off, 1: muted, 2: signal ----
    int Signal(int channel)
    {
        const MockDsp& d = MockGlink::s->dsp;
        const UINT32 n = channel + 1;
        const int amic = Source(channel);
        if (!d.micStarted || !(d.micMask & (1u << n)) || !Running()) return 0;
        const UINT32 source = Regs[TX + 0x104 + 8 * n], ctl = Regs[TX + 0x400 + 0x80 * n], cfg = Regs[TX + 0x404 + 0x80 * n];
        bool ok = amic && (source & 3) == 1 && (ctl & 0x2F) == 0x24 && ((cfg & 0x80) != 0) == (amic == 5) && (cfg & 6) == 0;
        ok = ok && (amic != 5 || !(Regs[VA + 0x094] & 0x80));
        ok = ok && Regs[TX + 0x40C + 0x80 * n] == 0 && (Regs[TX + 0x088] & 1) && (Regs[TX + 0x0D0] & 0xE) == 0xC && (Regs[TX + 0x0D4] & 0xE) == 0xC;
        for (UINT32 r = 0xC0; r <= 0xCC; r += 4) ok = ok && !(Regs[TX + r] & 0xE);
        ok = ok && (Regs[TX + 4] & 1) && (Regs[TX + 0x90] & 1) && (Regs[VA + 4] & 3) == 1 && (Regs[VA] & 1) && (Regs[VA + 0x80] & 2);
        ok = ok && (Regs[LPI] & 0x3FF) == 4 && (Regs[LPI + 0x1000] & 0x3FF) == 6 && (Regs[LPI + 0x2000] & 0x3FF) == 6 && (Regs[LPI + 0xE000] & 0x3FF) == 6 &&
             (Regs[SLEW] & 0xFF) == 0x55;
        // Both ends of the SoundWire port, on the active bank.
        // AMIC1 and AMIC3 share port 1.
        const UINT32 port = amic == 5 ? 2 : 1, b = 0x10 * Bank, m = 0x100 * port + 0x40 * Bank, s = 0x100 * port + b;
        const UINT32 interval = amic == 5 ? 7 : 3, offset = amic == 5 ? 5 : 0, lane = amic == 5 ? 0 : 1;
        UINT32 mask = 0;
        for (UINT32 c = 0; c < d.micChannels; c++) if ((Source((int)c) == 5) == (amic == 5)) mask |= Source((int)c) == 1 ? 1 : 2;
        ok = ok && Swr[0x1024 + m] == (mask << 24 | offset << 8 | interval) && Swr[0x1028 + m] == lane && Swr[0x1034 + m] == 0xF0 && Swr[0x103C + m] == 0;
        ok = ok && Codec[s + 0x20] == mask && Codec[s + 0x22] == interval && Codec[s + 0x24] == offset && Codec[s + 0x25] == 0 && Codec[s + 0x28] == lane;
        ok = ok && Swr[0x101C + 0x40 * Bank] == 0x0005000Fu && ((Codec[0x3405] >> (4 * Bank)) & 0xF) == 0;
        // Codec: bias, converter, supplies.
        ok = ok && Codec[amic == 1 ? 0x3022 : amic == 3 ? 0x3025 : 0x3026] == 0x63 && (Codec[0x3409] & (amic == 1 ? 0x10 : amic == 3 ? 0x20 : 0x80)) &&
             (Codec[0x3408] & 0x18) == 0x18 && (Codec[0x345A] & 0x0F) == 0x0F && (Codec[0x3457] & 3) == 2;
        ok = ok && (amic == 5 ? Codec[0x3411] == 0x50 && !(Codec[0x3127] & 0x20) && !(Codec[0x3011] & 0x20)
                              : ((Codec[0x3410] >> (amic == 3 ? 4 : 0)) & 0xF) == 5 && !(Codec[0x3127] & 0x10) && !(Codec[0x300F] & (amic == 3 ? 0x20 : 0x40)));
        ok = ok && (amic != 1 || (Codec[0x300E] & 0x20)) && (amic != 3 || (Codec[0x3127] & 0x80)) && (Codec[0x3103] & 0xCE) == 0xCA && (Codec[0x3001] & 0xC0) == 0x80;
        if (!ok) return 0;
        return ctl & 0x10 ? 1 : 2;
    }

    // Everything as it was, apart from the values that only mean something with a clock.
    bool AllBack()
    {
        bool ok = Mapped.empty() && !LogFile && !Spmi && Opens == 0;
        for (const auto& r : Initial)
            if (Regs[r.first] != r.second && !Stuck.count(r.first)) { printf("    0x%08X is %08X, was %08X\n", r.first, Regs[r.first], r.second); ok = false; }
        ok = ok && !(Swr[4] & 1) && PinCtl == PinCtl0 && ((PinIo ^ PinIo0) & ~1u) == 0;
        return ok && (WasReset || !CodecWrites);        // the codec went through its reset after the last write
    }
    void Preset(UINT32 address, UINT32 value) { Regs[address] = Initial[address] = value; }     // before the test starts
    void Begin(int level)
    {
        CHECK(AllBack());
        Level = level;
        Blocks.clear();
        Accesses = Writes = Commands = CodecWrites = SpmiReads = 0;
        CommandLog.clear();
        Log.clear();
        Dead = false;
        LowSince = 0;
        IdReads = 0;
        Swr[0x200] = 0;
    }

    // ---- files ----
    NTSTATUS Create(HANDLE* file, const wchar_t* name, ULONG access, ULONG share, ULONG disposition, ULONG options) override
    {
        if (!wcscmp(name, L"\\Device\\Spmi\\SUPERUSER"))
        {
            CHECK(Level == 0 && !Spmi && access == (GENERIC_READ | GENERIC_WRITE) && share == 0 && disposition == FILE_OPEN && options == 0x60);
            if (!NT_SUCCESS(SpmiOpen)) return SpmiOpen;
            *file = Spmi = CreateEventW(nullptr, TRUE, FALSE, nullptr);
            Track(*file, &Spmi);
            return STATUS_SUCCESS;
        }
        CHECK(!wcscmp(name, L"\\SystemRoot\\Temp\\EpiAudioProbe.log") && Level >= 2 && !LogFile);
        CHECK(access == (FILE_APPEND_DATA | SYNCHRONIZE) && disposition == FILE_OPEN_IF && options == 0x62);      // appends, written through
        if (LogFails) return STATUS_ACCESS_DENIED;
        *file = LogFile = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        Track(*file, &LogFile);
        return STATUS_SUCCESS;
    }
    NTSTATUS Write(HANDLE file, const char* data, ULONG size, const LARGE_INTEGER& at) override
    {
        CHECK(file == LogFile && at.HighPart == -1 && at.LowPart == FILE_WRITE_TO_END_OF_FILE && size > 2 && data[size - 2] == '\r' && data[size - 1] == '\n');
        if (LogWriteFails) return STATUS_DISK_FULL;
        Unflushed.append(data, size);
        return STATUS_SUCCESS;
    }
    NTSTATUS Flush(HANDLE file) override { CHECK(file == LogFile); Log += Unflushed; Unflushed.clear(); return STATUS_SUCCESS; }
    NTSTATUS Control(HANDLE file, IO_STATUS_BLOCK* iosb, ULONG code, const void* in, ULONG inSize, void* out, ULONG outSize) override
    {
        SpmiReads++;
        CHECK(file == Spmi && code == 0x85B5240C && inSize == 12);      // a read. The write requests are 0x85B52410, 14 and 18
        const UINT32* q = (const UINT32*)in;
        const UINT32 address = q[1] & 0xFFFF;
        CHECK(q[0] == 0 && q[1] >> 16 == 1 && q[2] == outSize && outSize >= 1 && outSize <= 2);
        if (!NT_SUCCESS(SpmiStatus)) return SpmiStatus;
        for (UINT32 i = 0; i < outSize; i++) { CHECK(Pmic.count(address + i)); ((UINT8*)out)[i] = Pmic[address + i]; }
        iosb->Status = STATUS_SUCCESS;
        iosb->Information = SpmiShort ? 0 : outSize;
        return SpmiPending ? STATUS_PENDING : STATUS_SUCCESS;
    }
    // ZwClose() of the shim only closes the handle: notice it afterwards.
    std::vector<std::pair<HANDLE, HANDLE*>> Handles;
    void Track(HANDLE h, HANDLE* slot) { Handles.push_back({h, slot}); }
    void Collect()
    {
        for (auto& h : Handles)
        {
            DWORD flags = 0;
            CHECK(!GetHandleInformation(h.first, &flags));      // closed
            *h.second = nullptr;
        }
        Handles.clear();
    }
};

// The samples of a working chain, by frame number: never 0, and different for each microphone.
struct VoiceOf
{
    int Base, Sign, Cycle;
    explicit VoiceOf(UINT32 amic) : Base(amic == 1 ? 1000 : amic == 3 ? 6000 : -3000), Sign(amic == 5 ? -1 : 1), Cycle(amic == 1 ? 991 : amic == 3 ? 983 : 997) {}
    INT16 At(UINT64 frame) const { return (INT16)(Base + Sign * (int)(frame % Cycle)); }
    int Phase(INT16 sample) const { const int p = (sample - Base) * Sign; return p >= 0 && p < Cycle ? p : -1; }      // -1: somebody else
    bool Follows(INT16 before, INT16 sample) const { return Phase(before) >= 0 && Phase(sample) == (Phase(before) + 1) % Cycle; }
    UINT32 Peak() const { return (UINT32)((Base < 0 ? -Base : Base) + Cycle - 1); }
};

// The ADSP fills one period at `slot`; the chain decides what is in it.
static void HearPeriod(MicModel& h, UINT8* slot, UINT32 channels, UINT64 frame, UINT32 frames)
{
    INT16* pcm = (INT16*)slot;
    for (UINT32 c = 0; c < channels; c++)
    {
        const int signal = h.Signal((int)c);
        const VoiceOf voice((UINT32)h.Source((int)c));
        for (UINT32 f = 0; f < frames; f++) pcm[f * channels + c] = signal == 2 ? voice.At(frame + f) : (INT16)(signal == 1 ? 0 : 7);
    }
}
