#pragma once

#include <stddef.h>
#include <stdint.h>

namespace seicore {

// ============================================================================
// SeiCore Edge — Standalone ESP32 Cloud Configuration (Firebase + Multi-WiFi)
// ============================================================================
// IMPORTANT HARDWARE SAFETY (when installing on the motorcycle):
// Power the ESP32 via a wide-input DC-DC Buck Converter (12V–90V -> 5V)
// tapped ONLY from the main switched ignition line (with a 1A–2A inline fuse).
// NEVER tap power from individual BMS balance wires!

#define SEICORE_ENABLE_SD_CARD 0
#define SEICORE_ENABLE_MAINT_BUTTON 0
#define SEICORE_ENABLE_FIREBASE_CLOUD 1
#define SEICORE_ENABLE_USB_JSON_STREAM 1

// --- Vehicle / Pack Identity ---
static constexpr const char* PACK_ID = "seicore-moto-01";
static constexpr const char* BMS_MODEL = "JK-BD6A24S10P (FiwBattery)";

// --- JK BMS BLE Target ---
static constexpr const char* JK_BMS_MAC_ADDRESS = "";
static constexpr const char* JK_BMS_NAME_PREFIX = "JK-";

// Protocol layout override:
//   0 = AUTO (detect from Frame 0x03 hardware version: >=11.x -> JK02_32S, else JK02_24S)
static constexpr uint8_t JK_PROTOCOL_MODE = 0;

// --- Hardware Pinout ---
static constexpr int PIN_STATUS_LED = 2;

// --- Timing & Watchdog ---
static constexpr uint32_t WDT_TIMEOUT_SEC = 30;
static constexpr uint32_t LIVE_PUSH_INTERVAL_MS = 1500;       // Live Firebase RTDB push (~1.5s)
static constexpr uint32_t HISTORY_RIDE_INTERVAL_MS = 3000;    // Save history every 3s while riding
static constexpr uint32_t HISTORY_IDLE_INTERVAL_MS = 30000;   // Save history every 30s when parked
static constexpr uint32_t CMD_POLL_INTERVAL_MS = 2500;        // Poll remote BLE release/resume every 2.5s
static constexpr uint32_t TOKEN_REFRESH_INTERVAL_MS = 45UL * 60UL * 1000UL;  // 45 min
static constexpr uint32_t STREAM_STALE_TIMEOUT_MS = 10000;
static constexpr uint32_t BLE_RECONNECT_BASE_MS = 2000;
static constexpr uint32_t BLE_RECONNECT_MAX_MS = 20000;
static constexpr uint32_t MAINT_AUTO_EXIT_MS = 5UL * 60UL * 1000UL;  // 5 min default maintenance
static constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 20000;

// Bidirectional Dynamic IR burst detection thresholds on Edge
static constexpr float EDGE_IR_MIN_DISCHARGE_STEP_A = 12.0f;  // Acceleration burst
static constexpr float EDGE_IR_MIN_CHARGE_STEP_A = 6.0f;      // Charger plug-in / cutoff step
static constexpr uint32_t EDGE_IR_MAX_DT_MS = 4000;

// --- Multi-WiFi Presets (ESP32 auto-connects to strongest available 2.4GHz AP) ---
struct WifiPreset {
    const char* ssid;
    const char* password;  // Empty "" for open networks
};

static constexpr WifiPreset WIFI_PRESETS[] = {
    {"YOUR_HOME_WIFI", ""},             // 1. Home Wi-Fi (Open or add password)
    {"YOUR_CAMPUS_WIFI", ""},           // 2. Campus Wi-Fi
    {"YOUR_HOTSPOT_SSID", "YOUR_HOTSPOT_PASSWORD"},  // 3. Personal Hotspot
};
static constexpr size_t WIFI_PRESET_COUNT = sizeof(WIFI_PRESETS) / sizeof(WIFI_PRESETS[0]);

}  // namespace seicore
