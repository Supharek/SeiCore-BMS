#include "storage_sync.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WiFiMulti.h>
#include <esp_task_wdt.h>
#include <algorithm>
#include <cmath>
#include <cstring>

#include "config.h"
#include "secrets.h"

namespace seicore {

namespace {

Preferences g_prefs;
WiFiMulti g_wifi_multi;
WiFiClientSecure g_tls_client;

float safe_temp_or_null(float val, bool& is_valid) {
    if (std::isnan(val) || val < -60.0f || val > 180.0f) {
        is_valid = false;
        return 0.0f;
    }
    is_valid = true;
    return val;
}

float normalize_ir_25c(float raw_ir_mohm, float batt_temp_c) {
    float clamped_t = std::max(-5.0f, std::min(65.0f, batt_temp_c));
    float factor = std::exp(0.018f * (25.0f - clamped_t));
    return std::max(0.5f, raw_ir_mohm / factor);
}

void populate_telemetry_json(
    const BmsTelemetry& s,
    JsonObject obj,
    bool include_firebase_meta,
    bool maintenance_mode,
    const String& ssid,
    int32_t rssi) {
    obj["pack_id"] = PACK_ID;
    obj["bms_model"] = BMS_MODEL;
    obj["pack_voltage_v"] = roundf(static_cast<float>(s.pack_voltage_mv)) * 0.001f;
    obj["pack_current_a"] = roundf(static_cast<float>(s.pack_current_ma)) * 0.001f;
    obj["power_w"] = roundf(static_cast<float>(s.pack_power_mw) * 0.01f) * 0.1f;
    obj["soc_pct"] = s.soc_pct;
    obj["remaining_capacity_ah"] = static_cast<float>(s.remaining_capacity_mah) * 0.001f;
    obj["nominal_capacity_ah"] = static_cast<float>(s.nominal_capacity_mah) * 0.001f;
    obj["cycle_count"] = s.cycle_count;

    bool ok = false;
    float t = safe_temp_or_null(s.mos_temp_c, ok);
    if (ok) obj["mos_temp_c"] = t;
    t = safe_temp_or_null(s.temp1_c, ok);
    if (ok) obj["temp1_c"] = t;
    t = safe_temp_or_null(s.temp2_c, ok);
    if (ok) obj["temp2_c"] = t;

    obj["balance_current_a"] = static_cast<float>(s.balance_current_ma) * 0.001f;
    obj["balance_state"] = static_cast<uint8_t>(s.balance_state);
    obj["errors_bitmask"] = s.errors_bitmask;

    if (include_firebase_meta) {
        JsonObject sv = obj["ts"].to<JsonObject>();
        sv[".sv"] = "timestamp";
        obj["wifi_ssid"] = ssid;
        obj["wifi_rssi"] = rssi;
        obj["maintenance_mode"] = maintenance_mode;
    }

    const uint8_t count =
        (s.active_cell_count > 0 && s.active_cell_count <= JK_MAX_CELLS_24S)
            ? s.active_cell_count
            : JK_MAX_CELLS_24S;

    JsonArray voltages = obj["cell_voltages_mv"].to<JsonArray>();
    JsonArray wire_res = obj["cell_wire_res_mohm"].to<JsonArray>();
    for (uint8_t i = 0; i < count; ++i) {
        voltages.add(s.cell_voltages_mv[i]);
        wire_res.add(s.cell_wire_res_mohm[i]);
    }
}

}  // namespace

StorageSyncManager::StorageSyncManager()
    : syncing_(false),
      was_wifi_connected_(false),
      last_wifi_attempt_ms_(0),
      last_history_push_ms_(0),
      last_cmd_poll_ms_(0),
      token_acquired_ms_(0),
      last_auth_attempt_ms_(0),
      cmd_initialized_(false),
      samples_sent_(0),
      ir_bursts_sent_(0),
      http_errors_(0),
      has_prev_sample_(false),
      in_charge_session_(false),
      charge_start_ms_(0),
      charge_low_since_ms_(0),
      charge_start_soc_(0),
      charge_start_ah_(0.0f),
      charge_peak_a_(0.0f),
      charge_peak_temp_c_(0.0f),
      charge_peak_delta_mv_(0),
      charge_runner_cell_(1),
      charge_runner_mv_(0) {
    std::memset(&prev_sample_, 0, sizeof(prev_sample_));
}

bool StorageSyncManager::begin() {
    load_nvs_config();

    // Reuse a single TLS client for low RAM footprint on ESP32 alongside NimBLE
    g_tls_client.setInsecure();

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);

    register_wifi_networks();
    Serial.printf("[CLOUD] Firebase RTDB: %s\n", FIREBASE_DB_URL);

    esp_task_wdt_reset();
    Serial.println("[WIFI] Scanning configured Multi-WiFi presets...");
    if (g_wifi_multi.run(6000) == WL_CONNECTED) {
        was_wifi_connected_ = true;
        Serial.printf("[WIFI] Connected to '%s' | IP=%s | RSSI=%d dBm\n",
                      WiFi.SSID().c_str(),
                      WiFi.localIP().toString().c_str(),
                      WiFi.RSSI());
        ensure_firebase_auth();
    } else {
        Serial.println("[WIFI] No preset AP reachable right now — will keep retrying");
    }
    last_wifi_attempt_ms_ = millis();
    esp_task_wdt_reset();
    return true;
}

void StorageSyncManager::load_nvs_config() {
    g_prefs.begin("seicore", true);
    cfg_.custom_wifi_ssid = g_prefs.getString("wifi_ssid", "");
    cfg_.custom_wifi_password = g_prefs.getString("wifi_pass", "");
    cfg_.bms_mac = g_prefs.getString("bms_mac", JK_BMS_MAC_ADDRESS);
    g_prefs.end();
}

void StorageSyncManager::register_wifi_networks() {
    for (size_t i = 0; i < WIFI_PRESET_COUNT; ++i) {
        const char* ssid = WIFI_PRESETS[i].ssid;
        const char* pass = WIFI_PRESETS[i].password;
        if (pass != nullptr && pass[0] != '\0') {
            g_wifi_multi.addAP(ssid, pass);
        } else {
            g_wifi_multi.addAP(ssid, nullptr);
        }
        Serial.printf("[WIFI] Preset #%u: '%s' (%s)\n",
                      static_cast<unsigned>(i + 1),
                      ssid,
                      (pass != nullptr && pass[0] != '\0') ? "WPA2" : "OPEN");
    }

    if (cfg_.custom_wifi_ssid.length() > 0) {
        const char* pass =
            cfg_.custom_wifi_password.length() > 0 ? cfg_.custom_wifi_password.c_str() : nullptr;
        g_wifi_multi.addAP(cfg_.custom_wifi_ssid.c_str(), pass);
        Serial.printf("[WIFI] Custom NVS AP: '%s'\n", cfg_.custom_wifi_ssid.c_str());
    }
}

void StorageSyncManager::set_wifi_credentials(const String& ssid, const String& password) {
    cfg_.custom_wifi_ssid = ssid;
    cfg_.custom_wifi_password = password;
    g_prefs.begin("seicore", false);
    g_prefs.putString("wifi_ssid", ssid);
    g_prefs.putString("wifi_pass", password);
    g_prefs.end();

    if (ssid.length() > 0) {
        const char* pass = password.length() > 0 ? cfg_.custom_wifi_password.c_str() : nullptr;
        g_wifi_multi.addAP(cfg_.custom_wifi_ssid.c_str(), pass);
        Serial.printf("[WIFI] Added custom AP '%s' — connecting...\n", ssid.c_str());
        WiFi.disconnect(false);
        last_wifi_attempt_ms_ = 0;
    }
}

void StorageSyncManager::set_bms_mac(const String& mac) {
    cfg_.bms_mac = mac;
    g_prefs.begin("seicore", false);
    g_prefs.putString("bms_mac", mac);
    g_prefs.end();
    Serial.printf("[BLE] Saved target MAC: %s\n", mac.length() ? mac.c_str() : "(AUTO-SCAN)");
}

bool StorageSyncManager::wifi_connected() const {
    return WiFi.status() == WL_CONNECTED;
}

String StorageSyncManager::wifi_ssid() const {
    return wifi_connected() ? WiFi.SSID() : String("offline");
}

String StorageSyncManager::wifi_ip() const {
    return wifi_connected() ? WiFi.localIP().toString() : String("disconnected");
}

int32_t StorageSyncManager::wifi_rssi() const {
    return wifi_connected() ? WiFi.RSSI() : 0;
}

void StorageSyncManager::ensure_wifi_async() {
    const bool connected = wifi_connected();
    if (connected) {
        if (!was_wifi_connected_) {
            was_wifi_connected_ = true;
            Serial.printf("[WIFI] Connected to '%s' | IP=%s | RSSI=%d dBm\n",
                          WiFi.SSID().c_str(),
                          WiFi.localIP().toString().c_str(),
                          WiFi.RSSI());
        }
        return;
    }

    if (was_wifi_connected_) {
        was_wifi_connected_ = false;
        Serial.println("[WIFI] Connection lost — will switch to next available preset");
    }

    const uint32_t now = millis();
    if (last_wifi_attempt_ms_ == 0 || (now - last_wifi_attempt_ms_) >= WIFI_RETRY_INTERVAL_MS) {
        last_wifi_attempt_ms_ = now;
        esp_task_wdt_reset();
        Serial.println("[WIFI] Scanning Multi-WiFi presets...");
        if (g_wifi_multi.run(5000) == WL_CONNECTED) {
            was_wifi_connected_ = true;
            Serial.printf("[WIFI] Connected to '%s' | IP=%s | RSSI=%d dBm\n",
                          WiFi.SSID().c_str(),
                          WiFi.localIP().toString().c_str(),
                          WiFi.RSSI());
        }
        esp_task_wdt_reset();
    }
}

bool StorageSyncManager::firebase_sign_in() {
    if (!wifi_connected()) return false;
    esp_task_wdt_reset();

    HTTPClient http;
    String url = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=") +
                 String(FIREBASE_API_KEY);

    JsonDocument req_doc;
    req_doc["email"] = FIREBASE_DEVICE_EMAIL;
    req_doc["password"] = FIREBASE_DEVICE_PASSWORD;
    req_doc["returnSecureToken"] = true;
    String body;
    serializeJson(req_doc, body);

    http.begin(g_tls_client, url);
    http.setTimeout(7000);
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(body);
    String resp = http.getString();
    http.end();
    esp_task_wdt_reset();

    if (code == 200) {
        JsonDocument res_doc;
        if (deserializeJson(res_doc, resp) == DeserializationError::Ok) {
            id_token_ = res_doc["idToken"].as<String>();
            refresh_token_ = res_doc["refreshToken"].as<String>();
            token_acquired_ms_ = millis();
            Serial.println("[CLOUD] Firebase Auth OK (esp32@seicore.app)");
            return id_token_.length() > 20;
        }
    }
    Serial.printf("[CLOUD] Firebase Auth failed (HTTP %d)\n", code);
    return false;
}

bool StorageSyncManager::firebase_refresh_token() {
    if (refresh_token_.length() == 0) {
        return firebase_sign_in();
    }
    esp_task_wdt_reset();

    HTTPClient http;
    String url = String("https://securetoken.googleapis.com/v1/token?key=") + String(FIREBASE_API_KEY);
    String body = String("grant_type=refresh_token&refresh_token=") + refresh_token_;

    http.begin(g_tls_client, url);
    http.setTimeout(7000);
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    int code = http.POST(body);
    String resp = http.getString();
    http.end();
    esp_task_wdt_reset();

    if (code == 200) {
        JsonDocument res_doc;
        if (deserializeJson(res_doc, resp) == DeserializationError::Ok) {
            id_token_ = res_doc["id_token"].as<String>();
            refresh_token_ = res_doc["refresh_token"].as<String>();
            token_acquired_ms_ = millis();
            Serial.println("[CLOUD] Firebase token refreshed");
            return id_token_.length() > 20;
        }
    }
    return firebase_sign_in();
}

bool StorageSyncManager::ensure_firebase_auth() {
    if (!wifi_connected()) return false;
    const uint32_t now = millis();

    if (id_token_.length() > 20 && (now - token_acquired_ms_) < TOKEN_REFRESH_INTERVAL_MS) {
        return true;
    }
    if (last_auth_attempt_ms_ != 0 && (now - last_auth_attempt_ms_) < 15000) {
        return false;
    }
    last_auth_attempt_ms_ = now;
    return (refresh_token_.length() > 0) ? firebase_refresh_token() : firebase_sign_in();
}

bool StorageSyncManager::firebase_put_json(const String& path, const String& json_payload) {
    if (!ensure_firebase_auth()) return false;
    syncing_ = true;
    esp_task_wdt_reset();

    HTTPClient http;
    String url = String(FIREBASE_DB_URL) + path + String(".json?auth=") + id_token_;
    http.begin(g_tls_client, url);
    http.setTimeout(5000);
    http.addHeader("Content-Type", "application/json");
    int code = http.PUT(json_payload);
    http.end();
    syncing_ = false;
    esp_task_wdt_reset();

    if (code >= 200 && code < 300) {
        return true;
    }
    if (code == 401) {
        id_token_ = "";  // Force immediate token refresh next tick
    }
    ++http_errors_;
    Serial.printf("[CLOUD] PUT %s failed (HTTP %d)\n", path.c_str(), code);
    return false;
}

bool StorageSyncManager::firebase_post_json(const String& path, const String& json_payload) {
    if (!ensure_firebase_auth()) return false;
    syncing_ = true;
    esp_task_wdt_reset();

    HTTPClient http;
    String url = String(FIREBASE_DB_URL) + path + String(".json?auth=") + id_token_;
    http.begin(g_tls_client, url);
    http.setTimeout(5000);
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(json_payload);
    http.end();
    syncing_ = false;
    esp_task_wdt_reset();

    if (code >= 200 && code < 300) {
        return true;
    }
    if (code == 401) {
        id_token_ = "";
    }
    ++http_errors_;
    return false;
}

void StorageSyncManager::update() {
#if SEICORE_ENABLE_FIREBASE_CLOUD
    ensure_wifi_async();
    if (wifi_connected() && !firebase_authenticated()) {
        ensure_firebase_auth();
    }
#endif
}

void StorageSyncManager::print_usb_json_line(const BmsTelemetry& sample) {
#if SEICORE_ENABLE_USB_JSON_STREAM
    JsonDocument doc;
    populate_telemetry_json(sample, doc.to<JsonObject>(), false, false, wifi_ssid(), wifi_rssi());
    Serial.print("SEICORE_JSON:");
    serializeJson(doc, Serial);
    Serial.println();
#endif
}

void StorageSyncManager::check_and_push_dynamic_ir(const BmsTelemetry& curr) {
    if (!has_prev_sample_) {
        prev_sample_ = curr;
        has_prev_sample_ = true;
        return;
    }

    const uint64_t dt_ms =
        (curr.timestamp_ms > prev_sample_.timestamp_ms) ? (curr.timestamp_ms - prev_sample_.timestamp_ms) : 0;
    const float prev_i = static_cast<float>(prev_sample_.pack_current_ma) * 0.001f;
    const float curr_i = static_cast<float>(curr.pack_current_ma) * 0.001f;
    const float signed_di = curr_i - prev_i;

    // Classify clean step events in BOTH charging and discharging directions
    const char* event_type = nullptr;
    float step_mag_a = 0.0f;
    bool voltage_rises = false;

    if (prev_i >= 4.5f && signed_di <= -EDGE_IR_MIN_CHARGE_STEP_A && curr_i >= -1.5f) {
        // Charger cutoff step (+9.7A -> 0A): ultra-clean IR measurement!
        event_type = "cutoff_step";
        step_mag_a = -signed_di;
        voltage_rises = false;
    } else if (signed_di >= EDGE_IR_MIN_CHARGE_STEP_A && curr_i >= 4.5f) {
        // Charger plug-in step (0A -> +9.7A): clean upward IR step!
        event_type = "charge_step";
        step_mag_a = signed_di;
        voltage_rises = true;
    } else if (signed_di <= -EDGE_IR_MIN_DISCHARGE_STEP_A) {
        // High-current motorcycle launch / throttle burst
        event_type = "discharge_burst";
        step_mag_a = -signed_di;
        voltage_rises = false;
    }

    const uint8_t n_cells = curr.active_cell_count;
    if (event_type != nullptr && dt_ms >= 200 && dt_ms <= EDGE_IR_MAX_DT_MS &&
        n_cells > 0 && n_cells == prev_sample_.active_cell_count && n_cells <= JK_MAX_CELLS_24S) {
        float batt_temp = !std::isnan(curr.temp1_c) ? curr.temp1_c : 30.0f;
        float ir_vals[JK_MAX_CELLS_24S];
        float sag_vals[JK_MAX_CELLS_24S];
        float sorted_ir[JK_MAX_CELLS_24S];

        float max_ir = 0.0f;
        uint8_t weakest_idx = 1;
        float sum_ir = 0.0f;
        float sum_dv = 0.0f;

        for (uint8_t i = 0; i < n_cells; ++i) {
            float raw_dv = voltage_rises
                               ? (static_cast<float>(curr.cell_voltages_mv[i]) -
                                  static_cast<float>(prev_sample_.cell_voltages_mv[i]))
                               : (static_cast<float>(prev_sample_.cell_voltages_mv[i]) -
                                  static_cast<float>(curr.cell_voltages_mv[i]));
            float dv_mv = std::max(0.0f, raw_dv);
            sag_vals[i] = dv_mv;
            sum_dv += dv_mv;
            float norm_ir = std::min(120.0f, normalize_ir_25c(dv_mv / step_mag_a, batt_temp));
            ir_vals[i] = norm_ir;
            sorted_ir[i] = norm_ir;
            sum_ir += norm_ir;
            if (norm_ir > max_ir) {
                max_ir = norm_ir;
                weakest_idx = static_cast<uint8_t>(i + 1);
            }
        }

        // Minimum average cell shift: >= 12mV for charge/cutoff steps, >= 25mV for bursts
        const float min_avg_dv = (std::strcmp(event_type, "discharge_burst") == 0) ? 25.0f : 12.0f;
        if ((sum_dv / n_cells) >= min_avg_dv) {
            std::sort(sorted_ir, sorted_ir + n_cells);
            float med_ir = sorted_ir[n_cells / 2];

            JsonDocument doc;
            JsonObject sv = doc["ts"].to<JsonObject>();
            sv[".sv"] = "timestamp";
            doc["event_type"] = event_type;
            doc["delta_i_a"] = roundf(step_mag_a * 10.0f) * 0.1f;
            doc["pack_dynamic_ir_mohm"] = roundf(sum_ir * 10.0f) * 0.1f;
            doc["median_cell_ir_mohm"] = roundf(med_ir * 100.0f) * 0.01f;
            doc["max_cell_ir_mohm"] = roundf(max_ir * 100.0f) * 0.01f;
            doc["weakest_cell_index"] = weakest_idx;
            doc["battery_temp_c"] = batt_temp;

            JsonArray ir_arr = doc["cell_dynamic_ir_mohm"].to<JsonArray>();
            JsonArray sag_arr = doc["cell_voltage_sag_mv"].to<JsonArray>();
            for (uint8_t i = 0; i < n_cells; ++i) {
                ir_arr.add(roundf(ir_vals[i] * 100.0f) * 0.01f);
                sag_arr.add(roundf(sag_vals[i] * 10.0f) * 0.1f);
            }

            String payload;
            serializeJson(doc, payload);
            String path = String("/packs/") + String(PACK_ID) + String("/ir_events");
            if (firebase_post_json(path, payload)) {
                ++ir_bursts_sent_;
                Serial.printf("[IR] %s dI=%.1fA -> median=%.2f mOhm, weakest=C%u (%.2f mOhm)\n",
                              event_type, step_mag_a, med_ir, weakest_idx, max_ir);
            }
        }
    }

    prev_sample_ = curr;
}

void StorageSyncManager::track_charge_session(const BmsTelemetry& curr) {
    const float curr_i = static_cast<float>(curr.pack_current_ma) * 0.001f;
    const float rem_ah = static_cast<float>(curr.remaining_capacity_mah) * 0.001f;
    const uint32_t now = millis();

    if (!in_charge_session_) {
        if (curr_i >= 1.5f) {
            in_charge_session_ = true;
            charge_start_ms_ = now;
            charge_low_since_ms_ = 0;
            charge_start_soc_ = curr.soc_pct;
            charge_start_ah_ = rem_ah;
            charge_peak_a_ = curr_i;
            charge_peak_temp_c_ = !std::isnan(curr.temp1_c) ? curr.temp1_c : 30.0f;
            charge_peak_delta_mv_ = curr.delta_cell_mv;
            charge_runner_cell_ = curr.max_cell_index;
            charge_runner_mv_ = curr.max_cell_mv;
            Serial.printf("[CHARGE] Session started at SOC=%u%% (%.2f Ah)\n", curr.soc_pct, rem_ah);
        }
        return;
    }

    // Update live charging session peaks
    if (curr_i > charge_peak_a_) charge_peak_a_ = curr_i;
    if (!std::isnan(curr.temp1_c) && curr.temp1_c > charge_peak_temp_c_) {
        charge_peak_temp_c_ = curr.temp1_c;
    }
    if (curr.delta_cell_mv > charge_peak_delta_mv_) {
        charge_peak_delta_mv_ = curr.delta_cell_mv;
    }
    if (curr.max_cell_mv > charge_runner_mv_) {
        charge_runner_mv_ = curr.max_cell_mv;
        charge_runner_cell_ = curr.max_cell_index;
    }

    // Detect end of charge session (current < 0.4A continuously for 15s)
    if (curr_i < 0.4f) {
        if (charge_low_since_ms_ == 0) {
            charge_low_since_ms_ = now;
        } else if ((now - charge_low_since_ms_) >= 15000) {
            const uint32_t dur_sec = (now - charge_start_ms_) / 1000UL;
            if (dur_sec >= 90 && wifi_connected()) {
                JsonDocument doc;
                JsonObject sv = doc["end_ts"].to<JsonObject>();
                sv[".sv"] = "timestamp";
                doc["start_soc"] = charge_start_soc_;
                doc["end_soc"] = curr.soc_pct;
                doc["added_ah"] = roundf(std::max(0.0f, rem_ah - charge_start_ah_) * 100.0f) * 0.01f;
                doc["peak_charge_a"] = roundf(charge_peak_a_ * 10.0f) * 0.1f;
                doc["peak_temp_c"] = roundf(charge_peak_temp_c_ * 10.0f) * 0.1f;
                doc["peak_delta_mv"] = charge_peak_delta_mv_;
                doc["runner_cell_index"] = charge_runner_cell_;
                doc["runner_cell_mv"] = charge_runner_mv_;
                doc["duration_min"] = static_cast<uint32_t>(std::max(1UL, dur_sec / 60UL));

                String payload;
                serializeJson(doc, payload);
                String path = String("/packs/") + String(PACK_ID) + String("/charge_sessions");
                if (firebase_post_json(path, payload)) {
                    Serial.printf("[CHARGE] Session saved: %u%%->%u%% (+%.2fAh, Runner C%u=%umV)\n",
                                  charge_start_soc_, curr.soc_pct,
                                  std::max(0.0f, rem_ah - charge_start_ah_),
                                  charge_runner_cell_, charge_runner_mv_);
                }
            }
            in_charge_session_ = false;
            charge_low_since_ms_ = 0;
        }
    } else {
        charge_low_since_ms_ = 0;
    }
}

bool StorageSyncManager::publish_telemetry(const BmsTelemetry& sample, bool maintenance_mode) {
    print_usb_json_line(sample);

#if SEICORE_ENABLE_FIREBASE_CLOUD
    if (!wifi_connected()) {
        return false;
    }

    JsonDocument doc;
    populate_telemetry_json(
        sample, doc.to<JsonObject>(), true, maintenance_mode, wifi_ssid(), wifi_rssi());
    String payload;
    serializeJson(doc, payload);

    String live_path = String("/packs/") + String(PACK_ID) + String("/live");
    bool ok = firebase_put_json(live_path, payload);
    if (ok) {
        ++samples_sent_;
        if (samples_sent_ <= 3 || samples_sent_ % 20 == 0) {
            Serial.printf("[CLOUD] LIVE #%lu -> Firebase OK (%s)\n",
                          static_cast<unsigned long>(samples_sent_),
                          wifi_ssid().c_str());
        }
    }

    // Smart throttled history: 3s while riding, 30s while parked
    const uint32_t now = millis();
    const float abs_i = std::fabs(static_cast<float>(sample.pack_current_ma) * 0.001f);
    const uint32_t hist_interval = (abs_i >= 1.5f) ? HISTORY_RIDE_INTERVAL_MS : HISTORY_IDLE_INTERVAL_MS;
    if (ok && (last_history_push_ms_ == 0 || (now - last_history_push_ms_) >= hist_interval)) {
        last_history_push_ms_ = now;
        String hist_path = String("/packs/") + String(PACK_ID) + String("/history");
        firebase_post_json(hist_path, payload);
    }

    // Bidirectional Dynamic IR burst detection & Charge Session tracking
    check_and_push_dynamic_ir(sample);
    track_charge_session(sample);
    return ok;
#else
    return true;
#endif
}

void StorageSyncManager::publish_maintenance_status(bool maintenance_mode, const char* ble_state_name) {
#if SEICORE_ENABLE_FIREBASE_CLOUD
    if (!wifi_connected() || !ensure_firebase_auth()) {
        return;
    }
    JsonDocument doc;
    doc["maintenance_mode"] = maintenance_mode;
    doc["ble_state"] = ble_state_name;
    String payload;
    serializeJson(doc, payload);

    esp_task_wdt_reset();
    HTTPClient http;
    String url = String(FIREBASE_DB_URL) + String("/packs/") + String(PACK_ID) +
                 String("/live.json?auth=") + id_token_;
    http.begin(g_tls_client, url);
    http.setTimeout(4000);
    http.addHeader("Content-Type", "application/json");
    int code = http.PATCH(payload);
    http.end();
    esp_task_wdt_reset();
    Serial.printf("[CLOUD] PATCH maintenance_mode=%d (ble=%s) -> HTTP %d\n",
                  maintenance_mode ? 1 : 0, ble_state_name, code);
#endif
}

StorageSyncManager::RemoteBleAction StorageSyncManager::poll_remote_ble_command(uint32_t& duration_ms_out) {
#if SEICORE_ENABLE_FIREBASE_CLOUD
    const uint32_t now = millis();
    if (!wifi_connected() || (now - last_cmd_poll_ms_) < CMD_POLL_INTERVAL_MS) {
        return RemoteBleAction::NONE;
    }
    last_cmd_poll_ms_ = now;
    if (!ensure_firebase_auth()) {
        return RemoteBleAction::NONE;
    }

    esp_task_wdt_reset();
    HTTPClient http;
    String url = String(FIREBASE_DB_URL) + String("/packs/") + String(PACK_ID) +
                 String("/commands/ble_control.json?auth=") + id_token_;
    http.begin(g_tls_client, url);
    http.setTimeout(3500);
    int code = http.GET();
    String resp = (code == 200) ? http.getString() : String();
    http.end();
    esp_task_wdt_reset();

    if (code != 200) {
        if (code == 401) id_token_ = "";
        return RemoteBleAction::NONE;
    }

    if (resp.length() < 4 || resp == "null") {
        // First clean poll with no existing command -> mark initialized so the very next click fires!
        cmd_initialized_ = true;
        return RemoteBleAction::NONE;
    }

    JsonDocument doc;
    if (deserializeJson(doc, resp) != DeserializationError::Ok) {
        return RemoteBleAction::NONE;
    }
    String req_ts = doc["requested_at"].as<String>();
    String action = doc["action"].as<String>();
    uint32_t dur_sec = doc["duration_sec"] | 300U;
    if (req_ts.length() == 0 || req_ts == "null") {
        cmd_initialized_ = true;
        return RemoteBleAction::NONE;
    }

    if (!cmd_initialized_) {
        // Ignore stale command left over from before ESP32 rebooted
        cmd_initialized_ = true;
        last_handled_cmd_ts_ = req_ts;
        return RemoteBleAction::NONE;
    }

    if (req_ts != last_handled_cmd_ts_) {
        last_handled_cmd_ts_ = req_ts;
        if (action.equalsIgnoreCase("release")) {
            duration_ms_out = std::max(60U, std::min(900U, dur_sec)) * 1000UL;
            Serial.printf("[CLOUD] Remote BLE RELEASE command (%lu sec)\n",
                          static_cast<unsigned long>(duration_ms_out / 1000UL));
            return RemoteBleAction::RELEASE;
        }
        if (action.equalsIgnoreCase("resume")) {
            Serial.println("[CLOUD] Remote BLE RESUME command — reconnecting immediately!");
            return RemoteBleAction::RESUME;
        }
    }
#endif
    return RemoteBleAction::NONE;
}

}  // namespace seicore
