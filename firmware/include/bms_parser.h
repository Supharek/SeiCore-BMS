#pragma once

#include <stddef.h>
#include <stdint.h>

#include "jk_bms_protocol.h"

namespace seicore {

// Computes the 8-bit JK BMS checksum: sum(frame[0..298]) & 0xFF
uint8_t compute_jk_checksum(const uint8_t* frame, size_t len);

// Validates 300-byte length, header 0x55 0xAA 0xEB 0x90, and byte 299 checksum
bool verify_jk_frame(const uint8_t* frame, size_t len);

// Returns Frame Type byte (0x01 Settings, 0x02 Cell Info, 0x03 Device Info)
JkFrameType get_jk_frame_type(const uint8_t* frame, size_t len);

// Parses Frame 0x03 (Device Info) and auto-detects JK02_24S vs JK02_32S
bool parse_device_info_frame(const uint8_t* frame, size_t len, BmsDeviceInfo& out);

// Parses Frame 0x02 (Real-time Cell Info, 300 bytes) into BmsTelemetry
bool parse_cell_info_frame(
    const uint8_t* frame,
    size_t len,
    JkProtocolVersion version,
    uint64_t timestamp_ms,
    BmsTelemetry& out);

// Incremental BLE Notification Stream Reassembler
// Handles arbitrary ATT MTU fragmentation (e.g. 20-byte / 128-byte BLE chunks)
// and extracts verified 300-byte frames cleanly.
class JkFrameAssembler {
public:
    JkFrameAssembler();

    void reset();

    // Feed incoming BLE notification bytes. Calls `on_frame` for each valid
    // 300-byte frame extracted. Returns number of complete frames parsed.
    template <typename Callback>
    size_t feed(const uint8_t* data, size_t len, Callback on_frame) {
        size_t frames_emitted = 0;
        for (size_t i = 0; i < len; ++i) {
            if (push_byte(data[i])) {
                on_frame(buffer_, JK_FRAME_LENGTH);
                ++frames_emitted;
                reset();
            }
        }
        return frames_emitted;
    }

    uint32_t valid_frame_count() const { return valid_frames_; }
    uint32_t checksum_error_count() const { return checksum_errors_; }

private:
    bool push_byte(uint8_t byte);
    void resync_buffer();

    uint8_t buffer_[JK_FRAME_LENGTH];
    size_t pos_;
    uint32_t valid_frames_;
    uint32_t checksum_errors_;
};

}  // namespace seicore
