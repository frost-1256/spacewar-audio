// SPDX-License-Identifier: MIT
#include <cassert>
#include <cstdio>
#include "../src/epi_i2c_tfa.hxx"
#include "../src/epi_tfa9873.cxx"
using namespace epi;
using namespace epi::audio;

struct Target {
    OpenResult result = OpenResult::Absent;
    unsigned opens = 0, calls = 0, nacks = 0;
    bool offline = false;
    EPII2C_TRANSFER last = {};
    OpenResult Open() { ++opens; return result; }
    void Close() {}
    bool Send(EPII2C_TRANSFER& x, uint64_t) {
        assert(x.bus_id == 1 && x.speed_khz == 400 && !x.flags && x.abi_version == 1);
        ++calls; last = x;
        if (offline) return false;
        if (nacks) { --nacks; x.result_code = EPII2C_NACK; return true; }
        x.result_code = EPII2C_OK;
        x.read_buf[0] = 0x0b; x.read_buf[1] = 0x73;
        return true;
    }
};
struct Legacy {
    unsigned touches = 0, delays = 0;
    I2cStatus Begin() { ++touches; return I2cStatus::Ok; }
    void End() { ++touches; }
    bool ReadReg16(uint8_t,uint8_t,uint16_t*) { ++touches; return false; }
    bool WriteReg16(uint8_t,uint8_t,uint16_t) { ++touches; return false; }
    void DelayMs(uint32_t ms) { assert(ms == kTfaBusRetryMs); ++delays; }
    void SetResetGpio(bool) {}
};
int main() {
    Legacy legacy;
    EpiI2cTfaBus<Target,Legacy,Legacy> b(legacy,legacy);
    auto& t = b.client.target;
    b.Startup(0); t.result = OpenResult::Connected;
    assert(b.Select(1000) && t.opens == 1 && I2cOk(b.Begin()));
    b.End();
    assert(!b.Select(2000000) && t.opens == 2 && I2cOk(b.Begin()));
    const auto before = legacy.touches;
    TfaAmp amp;
    amp.Attach(&b,0x34);
    uint16_t id = 0;
    t.nacks = 1;
    assert(TfaOk(amp.ReadReg(3,&id)) && id == 0x0b73 && t.calls == 2 && legacy.delays == 1);
    const auto& x = t.last;
    assert(x.addr7 == 0x34 && x.write_len == 1 && x.write_buf[0] == 3 && x.read_len == 2);
    assert(b.WriteReg16(0x35,2,0x0628));
    assert(x.addr7 == 0x35 && x.write_len == 3 && !x.read_len && x.write_buf[0] == 2);
    assert(x.write_buf[1] == 6 && x.write_buf[2] == 0x28);
    t.nacks = kTfaBusRetries+1;
    assert(amp.ReadReg(3,&id) == TfaStatus::BusError);
    t.offline = true;
    assert(!b.WriteReg16(0x35,2,0x0628));
    b.End(); t.result = OpenResult::Absent;
    assert(!b.Select(3000000) && !I2cOk(b.Begin()));
    b.End(); assert(legacy.touches == before);
    EpiI2cTfaBus<Target,Legacy,Legacy> startup(legacy,legacy);
    startup.client.target.result = OpenResult::Connected;
    startup.Startup(0);
    startup.client.target.result = OpenResult::Absent;
    assert(!startup.Select(1000) && !I2cOk(startup.Begin()));
    startup.End();
    assert(legacy.touches == before);
    puts("TFA EpiI2c adapter passed");
}
