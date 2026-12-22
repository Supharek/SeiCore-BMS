#include "ble_client.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <cstring>

#include "config.h"

namespace seicore {

namespace {

JkBleClient* g_ble_instance = nullptr;
NimBLEClient* g_nimble_client = nullptr;
NimBLERemoteCharacteristic* g_jk_char = nullptr;
portMUX_TYPE g_queue_mux = portMUX_INITIALIZER_UNLOCKED;

void on_jk_notify(
    NimBLERemoteCharacteristic* /*chr*/,
    uint8_t* data,
    size_t length,
    bool /*is_notify*/) {
    if (g_ble_instance != nullptr && data != nullptr && length > 0) {
        g_ble_instance->handle_notify_bytes(data, length);
    }
}

class JkClientCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient* client) override {
        Serial.printf("[BLE] Connected to %s (RSSI %d dBm)\n",
                      client->getPeerAddress().toString().c_str(),
                      client->getRssi());
    }

    void onDisconnect(NimBLEClient* client) override {
        Serial.printf("[BLE] Disconnected from %s\n",
                      client->getPeerAddress().toString().c_str());
        if (g_ble_instance != nullptr) {
            g_ble_instance->handle_disconnect();
        }
    }
};

class JkScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* advertised_device) override {
        if (g_ble_instance == nullptr || advertised_device == nullptr) {
            return;
        }
        std::string mac = advertised_device->getAddress().toString();
        std::string name = advertised_device->getName();

        bool mac_match =
            (std::strlen(JK_BMS_MAC_ADDRESS) > 0) &&
            (strcasecmp(mac.c_str(), JK_BMS_MAC_ADDRESS) == 0);
        bool service_match = advertised_device->isAdvertisingService(NimBLEUUID(JK_SERVICE_UUID));
        bool name_match =
            (std::strlen(JK_BMS_NAME_PREFIX) > 0) &&
            (name.rfind(JK_BMS_NAME_PREFIX, 0) == 0);

        if (mac_match || (std::strlen(JK_BMS_MAC_ADDRESS) == 0 && (service_match || name_match))) {
            Serial.printf("[BLE] Discovered JK BMS: name='%s' mac=%s rssi=%d\n",
                          name.c_str(), mac.c_str(), advertised_device->getRSSI());
            g_ble_instance->handle_scan_candidate(mac.c_str(), name.c_str());
            NimBLEDevice::getScan()->stop();
        }
    }
};

JkClientCallbacks g_client_callbacks;
JkScanCallbacks g_scan_callbacks;

}  // namespace

JkBleClient::JkBleClient()
    : state_(BleLinkState::IDLE),
      protocol_version_(
          JK_PROTOCOL_MODE == 1 ? JkProtocolVersion::JK02_24S : JkProtocolVersion::JK02_32S),
      has_new_telemetry_(false),
      target_found_(false),
      disconnect_requested_(false),
      state_entered_ms_(0),
      last_frame_ms_(0),
      reconnect_delay_ms_(BLE_RECONNECT_BASE_MS),
      handshake_step_(0),
      queue_head_(0),
      queue_tail_(0),
      queue_count_(0) {
    std::memset(&device_info_, 0, sizeof(device_info_));
    std::memset(&latest_telemetry_, 0, sizeof(latest_telemetry_));
    std::memset(target_mac_, 0, sizeof(target_mac_));
    if (std::strlen(JK_BMS_MAC_ADDRESS) > 0) {
        std::strncpy(target_mac_, JK_BMS_MAC_ADDRESS, sizeof(target_mac_) - 1);
        target_found_ = true;
    }
}

void JkBleClient::begin(const char* override_mac) {
    g_ble_instance = this;
    if (override_mac != nullptr && std::strlen(override_mac) > 0) {
        std::strncpy(target_mac_, override_mac, sizeof(target_mac_) - 1);
        target_mac_[sizeof(target_mac_) - 1] = '\0';
        target_found_ = true;
    }
    NimBLEDevice::init("SeiCore-Edge");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    NimBLEDevice::setMTU(256);

    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&g_scan_callbacks, false);
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(80);

    state_ = target_found_ ? BleLinkState::CONNECTING : BleLinkState::SCANNING;
    state_entered_ms_ = millis();
    Serial.println("[BLE] NimBLE initialized (SeiCore-Edge Standalone)");
}

void JkBleClient::set_target_mac(const char* mac_address) {
    disconnect_now();
    NimBLEDevice::getScan()->stop();
    if (mac_address != nullptr && std::strlen(mac_address) > 0) {
        std::strncpy(target_mac_, mac_address, sizeof(target_mac_) - 1);
        target_mac_[sizeof(target_mac_) - 1] = '\0';
        target_found_ = true;
        state_ = BleLinkState::CONNECTING;
    } else {
        target_mac_[0] = '\0';
        target_found_ = false;
        state_ = BleLinkState::SCANNING;
    }
    state_entered_ms_ = millis();
}

void JkBleClient::set_maintenance_mode(bool enabled) {
    if (enabled && state_ != BleLinkState::MAINTENANCE_PAUSED) {
        Serial.println("[BLE] Entering Maintenance Mode — releasing JK BMS BLE link");
        disconnect_now();
        NimBLEDevice::getScan()->stop();
        state_ = BleLinkState::MAINTENANCE_PAUSED;
        state_entered_ms_ = millis();
    } else if (!enabled && state_ == BleLinkState::MAINTENANCE_PAUSED) {
        Serial.println("[BLE] Exiting Maintenance Mode — resuming JK BMS connection");
        reconnect_delay_ms_ = BLE_RECONNECT_BASE_MS;
        state_ = target_found_ ? BleLinkState::CONNECTING : BleLinkState::SCANNING;
        state_entered_ms_ = millis();
    }
}

const char* JkBleClient::state_name() const {
    switch (state_) {
        case BleLinkState::IDLE: return "IDLE";
        case BleLinkState::SCANNING: return "SCANNING";
        case BleLinkState::CONNECTING: return "CONNECTING";
        case BleLinkState::HANDSHAKING: return "HANDSHAKING";
        case BleLinkState::STREAMING: return "STREAMING";
        case BleLinkState::BACKOFF: return "BACKOFF";
        case BleLinkState::MAINTENANCE_PAUSED: return "MAINTENANCE";
        default: return "UNKNOWN";
    }
}

bool JkBleClient::consume_telemetry(BmsTelemetry& out) {
    if (!has_new_telemetry_) {
        return false;
    }
    out = latest_telemetry_;
    has_new_telemetry_ = false;
    return true;
}

void JkBleClient::handle_notify_bytes(const uint8_t* data, size_t len) {
    static uint32_t rx_chunks = 0;
    ++rx_chunks;
    if (rx_chunks <= 16) {
        Serial.printf("[BLE] RX chunk #%lu (%u bytes): %02X %02X %02X %02X %02X\n",
                      static_cast<unsigned long>(rx_chunks),
                      static_cast<unsigned>(len),
                      len > 0 ? data[0] : 0,
                      len > 1 ? data[1] : 0,
                      len > 2 ? data[2] : 0,
                      len > 3 ? data[3] : 0,
                      len > 4 ? data[4] : 0);
    }
    assembler_.feed(data, len, [this](const uint8_t* frame, size_t frame_len) {
        if (frame_len != JK_FRAME_LENGTH) {
            return;
        }
        portENTER_CRITICAL(&g_queue_mux);
        if (queue_count_ < FRAME_QUEUE_DEPTH) {
            std::memcpy(frame_queue_[queue_tail_], frame, JK_FRAME_LENGTH);
            queue_tail_ = (queue_tail_ + 1) % FRAME_QUEUE_DEPTH;
            ++queue_count_;
        }
        portEXIT_CRITICAL(&g_queue_mux);
    });
}

void JkBleClient::handle_disconnect() {
    g_jk_char = nullptr;
    if (!disconnect_requested_ && state_ != BleLinkState::MAINTENANCE_PAUSED) {
        schedule_reconnect();
    }
    disconnect_requested_ = false;
}

void JkBleClient::handle_scan_candidate(const char* mac_address, const char* /*name*/) {
    if (mac_address != nullptr && std::strlen(mac_address) > 0) {
        std::strncpy(target_mac_, mac_address, sizeof(target_mac_) - 1);
        target_mac_[sizeof(target_mac_) - 1] = '\0';
        target_found_ = true;
    }
}

bool JkBleClient::start_scan() {
    NimBLEScan* scan = NimBLEDevice::getScan();
    if (scan->isScanning()) {
        return true;
    }
    Serial.println("[BLE] Scanning for JK-BD6A24S10P (Service 0xFFE0)...");
    return scan->start(5, nullptr, false);
}

bool JkBleClient::connect_to_target() {
    if (!target_found_ || std::strlen(target_mac_) == 0) {
        return false;
    }

    if (g_nimble_client == nullptr) {
        g_nimble_client = NimBLEDevice::createClient();
        g_nimble_client->setClientCallbacks(&g_client_callbacks, false);
        g_nimble_client->setConnectTimeout(6);
    }

    if (g_nimble_client->isConnected()) {
        g_nimble_client->disconnect();
    }

    NimBLEAddress addr(target_mac_);
    Serial.printf("[BLE] Connecting to JK BMS %s...\n", target_mac_);
    if (!g_nimble_client->connect(addr)) {
        Serial.println("[BLE] Connection attempt failed");
        return false;
    }

    NimBLERemoteService* service = g_nimble_client->getService(JK_SERVICE_UUID);
    if (service == nullptr) {
        Serial.println("[BLE] Service 0xFFE0 not found on peer");
        disconnect_now();
        return false;
    }

    // Inspect all characteristics under 0xFFE0 (some JK BMS revisions expose
    // separate handles/UUIDs for notify vs write, e.g. 0xFFE1 + 0xFFE2).
    g_jk_char = nullptr;
    NimBLERemoteCharacteristic* notify_char = nullptr;
    const std::vector<NimBLERemoteCharacteristic*>* chars = service->getCharacteristics(true);
    if (chars != nullptr) {
        for (NimBLERemoteCharacteristic* chr : *chars) {
            Serial.printf("[BLE] Char %s handle=0x%04x [R:%d W:%d WNR:%d N:%d I:%d]\n",
                          chr->getUUID().toString().c_str(),
                          chr->getHandle(),
                          chr->canRead(),
                          chr->canWrite(),
                          chr->canWriteNoResponse(),
                          chr->canNotify(),
                          chr->canIndicate());
            if (chr->canNotify() && notify_char == nullptr) {
                notify_char = chr;
            }
            if ((chr->canWriteNoResponse() || chr->canWrite()) && g_jk_char == nullptr) {
                g_jk_char = chr;
            }
        }
    }

    if (notify_char == nullptr) {
        notify_char = service->getCharacteristic(JK_CHARACTERISTIC_UUID);
    }
    if (g_jk_char == nullptr) {
        g_jk_char = notify_char;
    }

    if (notify_char == nullptr || g_jk_char == nullptr) {
        Serial.println("[BLE] Characteristic 0xFFE1 not found");
        disconnect_now();
        return false;
    }

    // IMPORTANT: pass response=true so BLE GATT CCCD (0x2902) write is acknowledged by JK BMS!
    if (!notify_char->subscribe(true, on_jk_notify, true)) {
        Serial.println("[BLE] Failed to subscribe to notifications (response=true), retrying...");
        if (!notify_char->subscribe(true, on_jk_notify, false)) {
            Serial.println("[BLE] Failed to subscribe to 0xFFE1 notifications");
            disconnect_now();
            return false;
        }
    }

    assembler_.reset();
    handshake_step_ = 0;
    reconnect_delay_ms_ = BLE_RECONNECT_BASE_MS;
    Serial.printf("[BLE] Subscribed handle=0x%04x, TX handle=0x%04x — starting JK handshake\n",
                  notify_char->getHandle(),
                  g_jk_char->getHandle());
    return true;
}

bool JkBleClient::send_command(const uint8_t* cmd, size_t len) {
    if (g_jk_char == nullptr || g_nimble_client == nullptr || !g_nimble_client->isConnected()) {
        return false;
    }
    bool use_response = !g_jk_char->canWriteNoResponse() && g_jk_char->canWrite();
    bool ok = g_jk_char->writeValue(cmd, len, use_response);
    Serial.printf("[BLE] writeValue(len=%u, resp=%d) -> %s\n",
                  static_cast<unsigned>(len),
                  use_response ? 1 : 0,
                  ok ? "OK" : "FAIL");
    return ok;
}

void JkBleClient::disconnect_now() {
    disconnect_requested_ = true;
    g_jk_char = nullptr;
    if (g_nimble_client != nullptr) {
        if (g_nimble_client->isConnected()) {
            g_nimble_client->disconnect();
            delay(120);
        }
        NimBLEDevice::deleteClient(g_nimble_client);
        g_nimble_client = nullptr;
    }
}

void JkBleClient::schedule_reconnect() {
    state_ = BleLinkState::BACKOFF;
    state_entered_ms_ = millis();
    Serial.printf("[BLE] Scheduling reconnect in %lu ms\n",
                  static_cast<unsigned long>(reconnect_delay_ms_));
    reconnect_delay_ms_ =
        (reconnect_delay_ms_ * 2 > BLE_RECONNECT_MAX_MS) ? BLE_RECONNECT_MAX_MS : (reconnect_delay_ms_ * 2);
}

void JkBleClient::process_queued_frames() {
    uint8_t local_frame[JK_FRAME_LENGTH];

    while (true) {
        bool has_frame = false;
        portENTER_CRITICAL(&g_queue_mux);
        if (queue_count_ > 0) {
            std::memcpy(local_frame, frame_queue_[queue_head_], JK_FRAME_LENGTH);
            queue_head_ = (queue_head_ + 1) % FRAME_QUEUE_DEPTH;
            --queue_count_;
            has_frame = true;
        }
        portEXIT_CRITICAL(&g_queue_mux);

        if (!has_frame) {
            break;
        }

        JkFrameType type = get_jk_frame_type(local_frame, JK_FRAME_LENGTH);
        if (type == JkFrameType::SETTINGS) {
            Serial.println("[BMS] Received Frame 0x01 (Settings)");
        } else if (type == JkFrameType::DEVICE_INFO) {
            BmsDeviceInfo info;
            if (parse_device_info_frame(local_frame, JK_FRAME_LENGTH, info)) {
                device_info_ = info;
                if (JK_PROTOCOL_MODE == 0) {
                    protocol_version_ = info.detected_protocol;
                }
                Serial.printf("[BMS] Device Info: vendor='%s' hw='%s' sw='%s' protocol=%s\n",
                              info.vendor_id,
                              info.hardware_version,
                              info.software_version,
                              protocol_version_ == JkProtocolVersion::JK02_32S ? "JK02_32S" : "JK02_24S");
                // Device Info complete -> trigger 0x96 cleanly after a brief settle gap
                if (state_ == BleLinkState::HANDSHAKING && handshake_step_ == 1) {
                    handshake_step_ = 2;
                    last_frame_ms_ = millis();
                }
            }
        } else if (type == JkFrameType::CELL_INFO) {
            BmsTelemetry parsed;
            if (parse_cell_info_frame(local_frame, JK_FRAME_LENGTH, protocol_version_, millis(), parsed)) {
                latest_telemetry_ = parsed;
                has_new_telemetry_ = true;
                last_frame_ms_ = millis();
                if (state_ == BleLinkState::HANDSHAKING) {
                    state_ = BleLinkState::STREAMING;
                    state_entered_ms_ = millis();
                    Serial.println("[BLE] Frame 0x02 live stream active!");
                }
            }
        }
    }
}

void JkBleClient::update() {
    process_queued_frames();

    const uint32_t now = millis();

    switch (state_) {
        case BleLinkState::MAINTENANCE_PAUSED:
            return;

        case BleLinkState::IDLE:
            state_ = target_found_ ? BleLinkState::CONNECTING : BleLinkState::SCANNING;
            state_entered_ms_ = now;
            break;

        case BleLinkState::SCANNING:
            if (target_found_) {
                state_ = BleLinkState::CONNECTING;
                state_entered_ms_ = now;
            } else if (!NimBLEDevice::getScan()->isScanning()) {
                if (now - state_entered_ms_ > 6000) {
                    schedule_reconnect();
                } else {
                    start_scan();
                }
            }
            break;

        case BleLinkState::CONNECTING:
            if (connect_to_target()) {
                state_ = BleLinkState::HANDSHAKING;
                state_entered_ms_ = now;
                last_frame_ms_ = now;
            } else {
                if (std::strlen(JK_BMS_MAC_ADDRESS) == 0) {
                    target_found_ = false;  // Re-scan if auto-discovered target vanished
                }
                schedule_reconnect();
            }
            break;

        case BleLinkState::HANDSHAKING:
            // Step 0: Send 0x97 (Request Device Info) after brief settle
            // Step 1: Wait for Frame 0x03 (or 2.2s fallback) so 0x96 does not collide with 0x97 reply!
            // Step 2: Wait 350ms after Frame 0x03, then send 0x96 (Request Cell Info / Start Stream)
            // Step 3: If Frame 0x02 hasn't started after 3s, re-send 0x96 once more
            if (handshake_step_ == 0 && (now - state_entered_ms_) >= 400) {
                Serial.println("[BLE] TX 0x97 (Request Device Info)");
                send_command(JK_CMD_DEVICE_INFO, sizeof(JK_CMD_DEVICE_INFO));
                handshake_step_ = 1;
                last_frame_ms_ = now;
            } else if (handshake_step_ == 1 && (now - last_frame_ms_) >= 2200) {
                handshake_step_ = 2;
                last_frame_ms_ = now;
            } else if (handshake_step_ == 2 && (now - last_frame_ms_) >= 350) {
                Serial.println("[BLE] TX 0x96 (Request Cell Info / Start Stream)");
                send_command(JK_CMD_CELL_INFO, sizeof(JK_CMD_CELL_INFO));
                handshake_step_ = 3;
                last_frame_ms_ = now;
            } else if (handshake_step_ == 3 && (now - last_frame_ms_) >= 3000) {
                Serial.println("[BLE] Re-TX 0x96 (Request Cell Info / Start Stream)");
                send_command(JK_CMD_CELL_INFO, sizeof(JK_CMD_CELL_INFO));
                handshake_step_ = 4;
                last_frame_ms_ = now;
            } else if ((now - state_entered_ms_) > 15000) {
                Serial.println("[BLE] Handshake timed out — reconnecting");
                disconnect_now();
                schedule_reconnect();
            }
            break;

        case BleLinkState::STREAMING:
            if (g_nimble_client == nullptr || !g_nimble_client->isConnected()) {
                schedule_reconnect();
                break;
            }
            if ((now - last_frame_ms_) > STREAM_STALE_TIMEOUT_MS) {
                Serial.println("[BLE] Stream stalled >10s — re-sending 0x96");
                if (!send_command(JK_CMD_CELL_INFO, sizeof(JK_CMD_CELL_INFO))) {
                    disconnect_now();
                    schedule_reconnect();
                } else {
                    last_frame_ms_ = now;
                }
            }
            break;

        case BleLinkState::BACKOFF:
            if ((now - state_entered_ms_) >= reconnect_delay_ms_) {
                state_ = target_found_ ? BleLinkState::CONNECTING : BleLinkState::SCANNING;
                state_entered_ms_ = now;
            }
            break;
    }
}

}  // namespace seicore
