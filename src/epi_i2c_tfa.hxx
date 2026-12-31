// SPDX-License-Identifier: MIT
#pragma once
#include "epi_tlmm_i2c.hxx"
#include "epii2c_client.hxx"

namespace epi::audio {
// Select once per speaker start. The passive worker owns the handle until Stop.
template<class Target, class Legacy, class Lines>
class EpiI2cTfaBus final : public ITfaBus {
public:
    EpiI2cTfaBus(Legacy& legacy, Lines& lines) : legacy_(legacy), lines_(lines) {}
    I2cClient<Target> client;
    void Startup(uint64_t us) { client.Try(us); if (client.Connected()) client.Close(); }
    bool Select(uint64_t us) { client.Try(us); return client.Legacy(); }
    I2cStatus Begin() {
        if (client.Legacy()) return lines_.Begin();
        return client.Connected() ? I2cStatus::Ok : I2cStatus::NotReady;
    }
    void End() { if (client.Legacy()) lines_.End(); }
    void DelayMs(uint32_t ms) override { legacy_.DelayMs(ms); }
    void SetResetGpio(bool high) override { legacy_.SetResetGpio(high); }
    bool ReadReg16(uint8_t addr, uint8_t reg, uint16_t* value) override {
        if (!value || (addr != kActiveAudioSocProfile.tfaAddrTop && addr != kActiveAudioSocProfile.tfaAddrBottom)) return false;
        if (client.Legacy()) return legacy_.ReadReg16(addr, reg, value);
        EPII2C_TRANSFER x = {};
        x.bus_id = kActiveAudioSocProfile.tfaEpiI2cBusId;
        x.addr7 = addr;
        x.write_len = 1;
        x.read_len = 2;
        x.write_buf[0] = reg;
        if (client.Send(x, 0) != EPII2C_OK) return false;
        *value = static_cast<uint16_t>((x.read_buf[0] << 8) | x.read_buf[1]);
        return true;
    }
    bool WriteReg16(uint8_t addr, uint8_t reg, uint16_t value) override {
        if (addr != kActiveAudioSocProfile.tfaAddrTop && addr != kActiveAudioSocProfile.tfaAddrBottom) return false;
        if (client.Legacy()) return legacy_.WriteReg16(addr, reg, value);
        EPII2C_TRANSFER x = {};
        x.bus_id = kActiveAudioSocProfile.tfaEpiI2cBusId;
        x.addr7 = addr;
        x.write_len = 3;
        x.write_buf[0] = reg;
        x.write_buf[1] = static_cast<uint8_t>(value >> 8);
        x.write_buf[2] = static_cast<uint8_t>(value);
        return client.Send(x, 0) == EPII2C_OK;
    }
private:
    Legacy& legacy_;
    Lines& lines_;
};

#if defined(_KERNEL_MODE) && !defined(EPI_AUDIO_HOST_GLUE)
// PortCls is WDM. Use a synchronous kernel handle on the passive control path.
struct TfaTarget {
    HANDLE handle = nullptr;
    OpenResult Open() {
        UNICODE_STRING path = RTL_CONSTANT_STRING(EPII2C_DEVICE);
        OBJECT_ATTRIBUTES attrs;
        InitializeObjectAttributes(&attrs, &path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, nullptr, nullptr);
        IO_STATUS_BLOCK iosb = {};
        NTSTATUS status = ZwCreateFile(&handle, FILE_READ_DATA | FILE_WRITE_DATA | SYNCHRONIZE,
            &attrs, &iosb, nullptr, 0, FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
            FILE_SYNCHRONOUS_IO_NONALERT, nullptr, 0);
        if (NT_SUCCESS(status)) return OpenResult::Connected;
        return status == STATUS_OBJECT_NAME_NOT_FOUND || status == STATUS_OBJECT_PATH_NOT_FOUND
            ? OpenResult::Absent : OpenResult::Failed;
    }
    void Close() { ZwClose(handle); handle = nullptr; }
    bool Send(EPII2C_TRANSFER& x, uint64_t) {
        IO_STATUS_BLOCK iosb = {};
        const auto status = ZwDeviceIoControlFile(handle, nullptr, nullptr, nullptr, &iosb,
            IOCTL_EPII2C_TRANSFER, &x, sizeof(x), &x, sizeof(x));
        return NT_SUCCESS(status) && iosb.Information == sizeof(x);
    }
};
#else
struct TfaTarget {
    OpenResult Open() { return OpenResult::Absent; }
    void Close() {}
    bool Send(EPII2C_TRANSFER&, uint64_t) { return false; }
};
#endif
} // namespace epi::audio
