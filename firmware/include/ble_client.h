#pragma once

#include <stdint.h>

#include "bms_parser.h"
#include "jk_bms_protocol.h"

namespace seicore {

enum class BleLinkState : uint8_t {
    IDLE = 0,
    SCANNING,
    CONNECTING,
    HANDSHAKING,
    STREAMING,
    BACKOFF,
    MAINTENANCE_PAUSED
};

class JkBleClient {
public:
    JkBleClient();

    void begin(const char* override_mac = nullptr);
    void set_target_mac(const char* mac_address);
    void update();

    // Maintenance Mode disconnects BLE cleanly so the official JK BMS mobile app can connect.
    void set_maintenance_mode(bool enabled);
    bool is_maintenance_mode() const { return state_ == BleLinkState::MAINTENANCE_PAUSED; }

    BleLinkState state() const { return state_; }
    const char* state_name() const;
    bool is_streaming() const { return state_ == BleLinkState::STREAMING; }

    // Pop latest parsed Frame 0x02 telemetry (returns true if new sample available)
    bool consume_telemetry(BmsTelemetry& out);

    // Access auto-detected BMS device info (from Frame 0x03)
    const BmsDeviceInfo& device_info() const { return device_info_; }
    JkProtocolVersion protocol_version() const { return protocol_version_; }

    uint32_t frames_received() const { return assembler_.valid_frame_count(); }
    uint32_t checksum_errors() const { return assembler_.checksum_error_count(); }

    // Internal hooks invoked from NimBLE static callbacks
    void handle_notify_bytes(const uint8_t* data, size_t len);
    void handle_disconnect();
    void handle_scan_candidate(const char* mac_address, const char* name);

private:
    bool start_scan();
    bool connect_to_target();
    bool send_command(const uint8_t* cmd, size_t len);
    void disconnect_now();
    void schedule_reconnect();
    void process_queued_frames();

    static constexpr size_t FRAME_QUEUE_DEPTH = 4;

    BleLinkState state_;
    JkProtocolVersion protocol_version_;
    JkFrameAssembler assembler_;
    BmsDeviceInfo device_info_;
    BmsTelemetry latest_telemetry_;
    bool has_new_telemetry_;

    char target_mac_[24];
    bool target_found_;
    bool disconnect_requested_;

    uint32_t state_entered_ms_;
    uint32_t last_frame_ms_;
    uint32_t reconnect_delay_ms_;
    uint32_t handshake_step_;

    // Lock-protected ring buffer transferring verified 300B frames out of NimBLE ISR/task context
    uint8_t frame_queue_[FRAME_QUEUE_DEPTH][JK_FRAME_LENGTH];
    volatile size_t queue_head_;
    volatile size_t queue_tail_;
    volatile size_t queue_count_;
};

}  // namespace seicore
