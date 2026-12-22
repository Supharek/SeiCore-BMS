#pragma once

#include <Arduino.h>
#include <stdint.h>

#include "jk_bms_protocol.h"

namespace seicore {

struct RuntimeConfig {
    String custom_wifi_ssid;
    String custom_wifi_password;
    String bms_mac;
};

class StorageSyncManager {
public:
    StorageSyncManager();

    bool begin();
    void update();

    const RuntimeConfig& config() const { return cfg_; }
    void set_wifi_credentials(const String& ssid, const String& password);
    void set_bms_mac(const String& mac);

    // Stream live telemetry to Firebase RTDB (+ USB JSON + Edge Dynamic IR + throttled history)
    bool publish_telemetry(const BmsTelemetry& sample, bool maintenance_mode);

    // Remote BLE control action polled from Firebase `/commands/ble_control`
    enum class RemoteBleAction : uint8_t { NONE = 0, RELEASE = 1, RESUME = 2 };
    RemoteBleAction poll_remote_ble_command(uint32_t& duration_ms_out);

    // Immediately notify Firebase RTDB when ESP32 enters/exits BLE Maintenance Mode
    void publish_maintenance_status(bool maintenance_mode, const char* ble_state_name);

    bool wifi_connected() const;
    bool firebase_authenticated() const { return id_token_.length() > 20; }
    String wifi_ssid() const;
    String wifi_ip() const;
    int32_t wifi_rssi() const;
    bool is_syncing() const { return syncing_; }
    uint32_t samples_sent() const { return samples_sent_; }
    uint32_t ir_bursts_sent() const { return ir_bursts_sent_; }
    uint32_t http_errors() const { return http_errors_; }

private:
    void load_nvs_config();
    void register_wifi_networks();
    void ensure_wifi_async();
    bool ensure_firebase_auth();
    bool firebase_sign_in();
    bool firebase_refresh_token();
    bool firebase_put_json(const String& path, const String& json_payload);
    bool firebase_post_json(const String& path, const String& json_payload);
    void check_and_push_dynamic_ir(const BmsTelemetry& curr);
    void track_charge_session(const BmsTelemetry& curr);
    void print_usb_json_line(const BmsTelemetry& sample);

    RuntimeConfig cfg_;
    bool syncing_;
    bool was_wifi_connected_;
    uint32_t last_wifi_attempt_ms_;
    uint32_t last_history_push_ms_;
    uint32_t last_cmd_poll_ms_;
    uint32_t token_acquired_ms_;
    uint32_t last_auth_attempt_ms_;

    String id_token_;
    String refresh_token_;
    String last_handled_cmd_ts_;
    bool cmd_initialized_;

    uint32_t samples_sent_;
    uint32_t ir_bursts_sent_;
    uint32_t http_errors_;

    // Previous sample for Bidirectional Edge Dynamic IR (dV / dI) detection
    BmsTelemetry prev_sample_;
    bool has_prev_sample_;

    // Automatic Charge Session & Runner Cell tracker
    bool in_charge_session_;
    uint32_t charge_start_ms_;
    uint32_t charge_low_since_ms_;
    uint8_t charge_start_soc_;
    float charge_start_ah_;
    float charge_peak_a_;
    float charge_peak_temp_c_;
    uint16_t charge_peak_delta_mv_;
    uint8_t charge_runner_cell_;
    uint16_t charge_runner_mv_;
};

}  // namespace seicore
