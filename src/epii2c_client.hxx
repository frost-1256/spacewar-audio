// SPDX-License-Identifier: MIT
#pragma once
#include "epii2c_ioctl.h"

namespace epi {
enum class OpenResult { Connected, Absent, Failed };

// One serialized passive caller. No legacy traffic after even one successful open.
// A transport failure invalidates the handle. Never replay an ambiguous write here.
template<class Target> class I2cClient {
public:
    Target target;
    bool Due(uint64_t us) const { return !connected_ && us >= next_; }
    void Try(uint64_t us) {
        if (!Due(us)) return;
        const auto result = target.Open();
        connected_ = result == OpenResult::Connected;
        if (connected_) bound_ = true;
        fallback_ = !bound_ && result == OpenResult::Absent;
        next_ = us + 2000000;
    }
    bool Legacy() const { return fallback_; }
    bool Connected() const { return connected_; }
    void Close() {
        if (connected_) target.Close();
        connected_ = false;
        next_ = 0;
    }
    uint32_t Send(EPII2C_TRANSFER& x, uint64_t budgetUs) {
        if (!connected_) return EPII2C_CLOCK_FAIL;
        x.abi_version = EPII2C_ABI_VERSION;
        x.flags = 0;
        x.speed_khz = 400;
        x.result_code = EPII2C_BAD_PARAM;
        if (!target.Send(x, budgetUs) || x.abi_version != EPII2C_ABI_VERSION) {
            Close();
            return EPII2C_CLOCK_FAIL;
        }
        return x.result_code;
    }
private:
    uint64_t next_ = 0;
    bool bound_ = false, connected_ = false, fallback_ = false;
};
} // namespace epi
