#include <Arduino.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>
#include <cmath>

#include "ble_client.h"
#include "config.h"
#include "jk_bms_protocol.h"
#include "storage_sync.h"

using namespace seicore;

namespace {

JkBleClient g_ble_client;
StorageSyncManager g_sync;

uint32_t g_last_push_ms = 0;
uint32_t g_maint_entered_ms = 0;
uint32_t g_maint_duration_ms = MAINT_AUTO_EXIT_MS;
String g_serial_cmd_buf;

void init_watchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    esp_task_wdt_init(&wdt_cfg);
#else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
    esp_task_wdt_add(nullptr);
}

void print_help() {
    Serial.println();
    Serial.println("--- SeiCore Edge Cloud Serial Commands ---");
    Serial.println("  status                  Show BLE, Wi-Fi & Firebase Cloud status");
    Serial.println("  wifi <SSID> <PASSWORD>  Add custom Wi-Fi AP to Multi-WiFi");
    Serial.println("  mac <MAC|auto>          Pin JK BMS MAC address or set `auto`");
    Serial.println("  maint                   Toggle Maintenance Mode (release BLE for JK app)");
    Serial.println("  reboot                  Restart ESP32");
    Serial.println("------------------------------------------");
}

void print_status() {
    Serial.println("================ SEICORE CLOUD STATUS ================");
    Serial.printf("  BLE State   : %s (frames=%lu, crc_err=%lu)\n",
                  g_ble_client.state_name(),
                  static_cast<unsigned long>(g_ble_client.frames_received()),
                  static_cast<unsigned long>(g_ble_client.checksum_errors()));
    Serial.printf("  Protocol    : %s\n",
                  g_ble_client.protocol_version() == JkProtocolVersion::JK02_32S ? "JK02_32S" : "JK02_24S");
    Serial.printf("  Wi-Fi       : %s (SSID='%s', IP=%s, RSSI=%ld dBm)\n",
                  g_sync.wifi_connected() ? "CONNECTED" : "OFFLINE",
                  g_sync.wifi_ssid().c_str(),
                  g_sync.wifi_ip().c_str(),
                  static_cast<long>(g_sync.wifi_rssi()));
    Serial.printf("  Firebase    : %s (live_sent=%lu, ir_bursts=%lu, err=%lu)\n",
                  g_sync.firebase_authenticated() ? "AUTHENTICATED" : "SIGNING_IN",
                  static_cast<unsigned long>(g_sync.samples_sent()),
                  static_cast<unsigned long>(g_sync.ir_bursts_sent()),
                  static_cast<unsigned long>(g_sync.http_errors()));
    Serial.println("======================================================");
}

void handle_serial_command(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("help")) {
        print_help();
    } else if (line.equalsIgnoreCase("status")) {
        print_status();
    } else if (line.equalsIgnoreCase("maint")) {
        bool next = !g_ble_client.is_maintenance_mode();
        g_ble_client.set_maintenance_mode(next);
        g_maint_entered_ms = next ? millis() : 0;
        g_maint_duration_ms = MAINT_AUTO_EXIT_MS;
    } else if (line.equalsIgnoreCase("reboot")) {
        Serial.println("[SYS] Rebooting ESP32...");
        delay(200);
        ESP.restart();
    } else if (line.startsWith("wifi ")) {
        String rest = line.substring(5);
        rest.trim();
        int sp = rest.indexOf(' ');
        if (sp < 0) {
            g_sync.set_wifi_credentials(rest, "");
        } else {
            String ssid = rest.substring(0, sp);
            String pass = rest.substring(sp + 1);
            pass.trim();
            g_sync.set_wifi_credentials(ssid, pass);
        }
    } else if (line.startsWith("mac ")) {
        String mac = line.substring(4);
        mac.trim();
        if (mac.equalsIgnoreCase("auto")) {
            g_sync.set_bms_mac("");
            g_ble_client.set_target_mac("");
        } else {
            g_sync.set_bms_mac(mac);
            g_ble_client.set_target_mac(mac.c_str());
        }
    } else {
        Serial.printf("[CMD] Unknown command '%s'. Type `help`.\n", line.c_str());
    }
}

void poll_serial_console() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (g_serial_cmd_buf.length() > 0) {
                handle_serial_command(g_serial_cmd_buf);
                g_serial_cmd_buf = "";
            }
        } else if (g_serial_cmd_buf.length() < 160) {
            g_serial_cmd_buf += c;
        }
    }
}

void print_serial_telemetry(const BmsTelemetry& t) {
    const char* bal_str = "OFF";
    if (t.balance_state == JkBalanceState::CHARGING) bal_str = "CHG";
    if (t.balance_state == JkBalanceState::DISCHARGING) bal_str = "DIS";

    Serial.printf("[SEICORE] %uS | %.2fV %+.1fA | SOC:%u%% | min:%umV(C%u) max:%umV(C%u) dV:%umV | MOS:%.1fC | Bal:%s | Cloud:%s(sent=%lu)\n",
                  t.active_cell_count,
                  t.pack_voltage_mv * 0.001f,
                  t.pack_current_ma * 0.001f,
                  t.soc_pct,
                  t.min_cell_mv, t.min_cell_index,
                  t.max_cell_mv, t.max_cell_index,
                  t.delta_cell_mv,
                  std::isnan(t.mos_temp_c) ? -99.9f : t.mos_temp_c,
                  bal_str,
                  g_sync.wifi_connected() ? g_sync.wifi_ssid().c_str() : "OFF",
                  static_cast<unsigned long>(g_sync.samples_sent()));
}

void update_status_led() {
    const uint32_t now = millis();
    bool led_on = false;

    if (g_sync.is_syncing()) {
        led_on = ((now / 80) % 2) == 0;
    } else if (g_ble_client.is_maintenance_mode()) {
        const uint32_t phase = now % 1500;
        led_on = (phase < 120) || (phase >= 240 && phase < 360);
    } else if (g_ble_client.is_streaming()) {
        led_on = true;
    } else {
        led_on = ((now / 600) % 2) == 0;
    }

    digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(400);

    Serial.println();
    Serial.println("================================================");
    Serial.println("  SeiCore Edge — Cloud ESP32 BLE -> Firebase    ");
    Serial.println("  Multi-WiFi: Configured presets (config.h)    ");
    Serial.printf("  Target BMS: %s (%s)\n", BMS_MODEL, PACK_ID);
    Serial.println("================================================");

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    init_watchdog();
    g_sync.begin();
    g_ble_client.begin(g_sync.config().bms_mac.c_str());
    print_help();
}

void loop() {
    esp_task_wdt_reset();

    poll_serial_console();
    g_ble_client.update();
    g_sync.update();

    // Check remote BLE Release / Resume command from Firebase Web Dashboard
    uint32_t remote_dur_ms = 0;
    auto ble_action = g_sync.poll_remote_ble_command(remote_dur_ms);
    if (ble_action == StorageSyncManager::RemoteBleAction::RELEASE) {
        g_ble_client.set_maintenance_mode(true);
        g_maint_entered_ms = millis();
        g_maint_duration_ms = remote_dur_ms;
        g_sync.publish_maintenance_status(true, g_ble_client.state_name());
    } else if (ble_action == StorageSyncManager::RemoteBleAction::RESUME) {
        g_ble_client.set_maintenance_mode(false);
        g_maint_entered_ms = 0;
        g_sync.publish_maintenance_status(false, g_ble_client.state_name());
    }

    // Auto-exit Maintenance Mode after duration expires
    if (g_ble_client.is_maintenance_mode() && (millis() - g_maint_entered_ms) >= g_maint_duration_ms) {
        Serial.println("[MAINT] Maintenance timer finished — reconnecting to JK BMS");
        g_ble_client.set_maintenance_mode(false);
        g_sync.publish_maintenance_status(false, g_ble_client.state_name());
    }

    BmsTelemetry sample;
    if (g_ble_client.consume_telemetry(sample)) {
        const uint32_t now = millis();
        if ((now - g_last_push_ms) >= LIVE_PUSH_INTERVAL_MS) {
            g_last_push_ms = now;
            print_serial_telemetry(sample);
            g_sync.publish_telemetry(sample, g_ble_client.is_maintenance_mode());
        }
    }

    update_status_led();
    delay(15);
}
