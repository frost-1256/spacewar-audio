// SPDX-License-Identifier: MIT
//
// Optional read-only USB-C Audio Adapter Accessory detection via UCSI mailbox
// ({bc8ef524-7dd5-4b44-8846-078f3f43febc}, IOCTL 0x80330FA4) without modifying
// spacewar-port.
//
// Reads the 48-byte UCSI mailbox (passing 4-byte input ULONG size = 48, mandatory for
// qcpmicglink / EpiPmicGlink) and decodes MESSAGE_IN[0..3]:
//   Connected   = (word >> 19) & 1
//   PartnerType = (word >> 29) & 7   (6 == UCSI_CONSTAT_PARTNER_TYPE_AUDIO_ACC)
//
// Pure integer C++17, header-only, 100% host-testable.
#pragma once
#include <stdint.h>
#include "epi_tlmm_audio.hxx"

namespace epi {
namespace audio {

constexpr uint32_t kUcsiReadIoctl = 0x80330FA4u;    // in: ULONG 48, out: 48-byte mailbox
constexpr uint32_t kUcsiMailboxBytes = 48u;
constexpr uint32_t kUcsiCciOffset = 4u;
constexpr uint32_t kUcsiControlOffset = 8u;
constexpr uint32_t kUcsiMessageInOffset = 16u;
constexpr uint8_t  kUcsiCmdGetConnectorStatus = 0x12u;
constexpr uint32_t kUcsiPartnerTypeAudioAcc = 6u;

// {bc8ef524-7dd5-4b44-8846-078f3f43febc} — UCSI interface published by EpiPmicGlink / qcpmicglink.
constexpr uint32_t kUcsiGuidData1 = 0xbc8ef524u;
constexpr uint16_t kUcsiGuidData2 = 0x7dd5u;
constexpr uint16_t kUcsiGuidData3 = 0x4b44u;
constexpr uint8_t  kUcsiGuidData4[8] = {0x88, 0x46, 0x07, 0x8f, 0x3f, 0x43, 0xfe, 0xbc};

struct UsbcAudioState {
    bool Available;         // UCSI mailbox read succeeded and version != 0
    bool Connected;         // UCSI CONSTAT bit 19
    uint32_t PartnerType;   // UCSI CONSTAT bits [31:29]; 6 = Audio Accessory
    bool AudioAccessory;    // Connected && PartnerType == 6
    uint32_t Version;       // mailbox [0..3]
    uint32_t Cci;           // mailbox [4..7]
    uint32_t ControlLo;     // mailbox [8..11]
    uint32_t MessageIn0;    // mailbox [16..19]
};

constexpr uint32_t UcsiLe32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

// Parse a 48-byte UCSI mailbox buffer read via IOCTL 0x80330FA4.
// Only treats MESSAGE_IN[0..3] as Connector Status when VERSION != 0 and
// either CONTROL command byte is GET_CONNECTOR_STATUS (0x12) or parseRawMessage is true.
inline UsbcAudioState ParseUcsiAudioMailbox(const uint8_t (&mailbox)[kUcsiMailboxBytes], bool parseRawMessage = false)
{
    UsbcAudioState s = {};
    s.Version = UcsiLe32(mailbox + 0);
    s.Cci = UcsiLe32(mailbox + kUcsiCciOffset);
    s.ControlLo = UcsiLe32(mailbox + kUcsiControlOffset);
    s.MessageIn0 = UcsiLe32(mailbox + kUcsiMessageInOffset);
    if (s.Version == 0) return s;
    s.Available = true;
    const uint8_t cmd = static_cast<uint8_t>(s.ControlLo & 0xFFu);
    if (!parseRawMessage && cmd != kUcsiCmdGetConnectorStatus) return s;
    s.Connected = ((s.MessageIn0 >> 19) & 1u) != 0;
    s.PartnerType = (s.MessageIn0 >> 29) & 7u;
    s.AudioAccessory = s.Connected && s.PartnerType == kUcsiPartnerTypeAudioAcc;
    return s;
}

#if defined(_KERNEL_MODE) && !defined(EPI_AUDIO_HOST_GLUE)
// Non-intrusive read-only UCSI mailbox snapshot (PASSIVE_LEVEL).
// Never writes CONTROL so it cannot interfere with EpiPort's UCSI state machine.
inline NTSTATUS QueryUcsiAudioState(UsbcAudioState* out)
{
    if (!out) return STATUS_INVALID_PARAMETER;
    *out = {};
    static const GUID kUcsiIf = {
        kUcsiGuidData1, kUcsiGuidData2, kUcsiGuidData3,
        {kUcsiGuidData4[0], kUcsiGuidData4[1], kUcsiGuidData4[2], kUcsiGuidData4[3],
         kUcsiGuidData4[4], kUcsiGuidData4[5], kUcsiGuidData4[6], kUcsiGuidData4[7]}
    };
    PWSTR list = nullptr;
    NTSTATUS status = IoGetDeviceInterfaces(&kUcsiIf, nullptr, 0, &list);
    if (!NT_SUCCESS(status)) return status;
    if (!list || !list[0]) {
        if (list) ExFreePool(list);
        return STATUS_OBJECT_NAME_NOT_FOUND;
    }

    UNICODE_STRING sym;
    RtlInitUnicodeString(&sym, list);
    OBJECT_ATTRIBUTES attrs;
    InitializeObjectAttributes(&attrs, &sym, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, nullptr, nullptr);
    HANDLE file = nullptr;
    IO_STATUS_BLOCK iosb = {};
    status = ZwCreateFile(&file, FILE_READ_DATA | FILE_WRITE_DATA | SYNCHRONIZE, &attrs, &iosb, nullptr,
                          FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                          FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, nullptr, 0);
    ExFreePool(list);
    if (!NT_SUCCESS(status)) return status;

    ULONG reqBytes = kUcsiMailboxBytes;
    uint8_t mailbox[kUcsiMailboxBytes] = {};
    status = ZwDeviceIoControlFile(file, nullptr, nullptr, nullptr, &iosb,
                                   kUcsiReadIoctl, &reqBytes, sizeof(reqBytes),
                                   mailbox, sizeof(mailbox));
    (void)ZwClose(file);
    if (!NT_SUCCESS(status)) return status;
    if (iosb.Information < sizeof(mailbox)) return STATUS_INFO_LENGTH_MISMATCH;
    *out = ParseUcsiAudioMailbox(mailbox, false);
    return STATUS_SUCCESS;
}
#endif

} // namespace audio
} // namespace epi
