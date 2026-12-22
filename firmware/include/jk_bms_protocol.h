#pragma once

#include <stddef.h>
#include <stdint.h>

namespace seicore {

// ============================================================================
// Smart BMS JK-BD6A24S10P BLE Protocol Constants & Structures
// ============================================================================
// Verified against syssi/esphome-jk-bms (JK02_24S & JK02_32S protocol specs).

static constexpr const char* JK_SERVICE_UUID = "0000ffe0-0000-1000-8000-00805f9b34fb";
static constexpr const char* JK_CHARACTERISTIC_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb";

// 20-byte Handshake Commands (sent to Characteristic 0xFFE1)
// 1. Request Device Info (0x97) -> BMS replies with Frame 0x03
static constexpr uint8_t JK_CMD_DEVICE_INFO[20] = {
    0xAA, 0x55, 0x90, 0xEB, 0x97, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11
};

// 2. Request Cell Info (0x96) -> BMS replies with Frame 0x01 and streams Frame 0x02 (~1 Hz)
static constexpr uint8_t JK_CMD_CELL_INFO[20] = {
    0xAA, 0x55, 0x90, 0xEB, 0x96, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10
};

// Incoming Response Frame Header & Dimensions
static constexpr uint8_t JK_FRAME_HEADER[4] = {0x55, 0xAA, 0xEB, 0x90};
static constexpr size_t JK_FRAME_LENGTH = 300;
static constexpr size_t JK_CHECKSUM_INDEX = 299;
static constexpr size_t JK_MAX_CELLS_24S = 24;
static constexpr size_t JK_MAX_CELLS_32S = 32;

// Frame Type Identifiers (Byte 4)
enum class JkFrameType : uint8_t {
    SETTINGS = 0x01,
    CELL_INFO = 0x02,
    DEVICE_INFO = 0x03,
    UNKNOWN = 0xFF
};

// Protocol layout variant (JK-BD6A24S10P ships in both HW <=v10 and HW >=v11)
enum class JkProtocolVersion : uint8_t {
    JK02_24S = 1,  // Hardware < v11.0 (offset = 0, 24 cell slots)
    JK02_32S = 2   // Hardware >= v11.0 (offset = +32, 32 cell slots)
};

// Active Balancer State (Byte 140 + offset)
enum class JkBalanceState : uint8_t {
    OFF = 0,
    CHARGING = 1,
    DISCHARGING = 2
};

// ============================================================================
// Frame 0x02 Byte Offsets (Little-Endian)
// Base offsets are for JK02_24S (offset = 0).
// For JK02_32S:
//   - Cell voltages occupy bytes 6..69 (32 * uint16_t)
//   - Cell stats shift by +16 bytes
//   - Cell wire resistances start at byte 80 (64 + 16) and occupy 64 bytes
//   - MOS temperature moves to byte 144 (int16_t, 0.1 C)
//   - Pack totals / temps / SOC / cycles shift by +32 bytes
// ============================================================================
namespace jk_offset {

static constexpr size_t FRAME_TYPE = 4;
static constexpr size_t FRAME_COUNTER = 5;
static constexpr size_t CELL_VOLTAGES_START = 6;       // uint16_t[N], 1 mV

// Base offsets (JK02_24S; add +16 for JK02_32S)
static constexpr size_t AVG_CELL_VOLTAGE_BASE = 58;    // uint16_t, 1 mV
static constexpr size_t DELTA_CELL_VOLTAGE_BASE = 60;  // uint16_t, 1 mV
static constexpr size_t MAX_CELL_INDEX_BASE = 62;      // uint8_t
static constexpr size_t MIN_CELL_INDEX_BASE = 63;      // uint8_t
static constexpr size_t CELL_RESISTANCES_BASE = 64;    // uint16_t[N], 1 mOhm

// MOS Temperature differs between 24S and 32S
static constexpr size_t MOS_TEMP_24S = 134;            // int16_t, 0.1 C
static constexpr size_t MOS_TEMP_32S = 144;            // int16_t, 0.1 C

// Pack-level base offsets (JK02_24S; add +32 for JK02_32S)
static constexpr size_t PACK_VOLTAGE_BASE = 118;       // uint32_t, 1 mV
static constexpr size_t PACK_POWER_BASE = 122;         // uint32_t, 1 mW
static constexpr size_t PACK_CURRENT_BASE = 126;       // int32_t, 1 mA (signed)
static constexpr size_t TEMP_SENSOR_1_BASE = 130;      // int16_t, 0.1 C
static constexpr size_t TEMP_SENSOR_2_BASE = 132;      // int16_t, 0.1 C
static constexpr size_t ERRORS_24S = 136;              // uint16_t bitmask
static constexpr size_t ERRORS_32S = 166;              // uint32_t bitmask (134 + 32)
static constexpr size_t BALANCE_CURRENT_BASE = 138;    // int16_t, 1 mA
static constexpr size_t BALANCE_STATE_BASE = 140;      // uint8_t (0=off,1=chg,2=dis)
static constexpr size_t SOC_BASE = 141;                // uint8_t, 1 %
static constexpr size_t REMAINING_CAP_BASE = 142;      // uint32_t, 1 mAh
static constexpr size_t NOMINAL_CAP_BASE = 146;        // uint32_t, 1 mAh
static constexpr size_t CYCLE_COUNT_BASE = 150;        // uint32_t, count
static constexpr size_t TOTAL_CYCLE_CAP_BASE = 154;    // uint32_t, 1 mAh

// Disconnected thermistor sentinel value reported by JK BMS (-200.0 C)
static constexpr int16_t TEMP_DISCONNECTED_RAW = -2000;

}  // namespace jk_offset

struct BmsDeviceInfo {
    char vendor_id[17];
    char hardware_version[9];
    char software_version[9];
    uint32_t uptime_sec;
    JkProtocolVersion detected_protocol;
    bool valid;
};

struct BmsTelemetry {
    uint64_t timestamp_ms;
    uint8_t frame_counter;
    uint8_t active_cell_count;
    JkProtocolVersion protocol_version;

    uint16_t cell_voltages_mv[JK_MAX_CELLS_24S];
    uint16_t cell_wire_res_mohm[JK_MAX_CELLS_24S];

    uint16_t avg_cell_mv;
    uint16_t delta_cell_mv;
    uint16_t min_cell_mv;
    uint16_t max_cell_mv;
    uint8_t min_cell_index;  // 1-based cell number
    uint8_t max_cell_index;  // 1-based cell number

    uint32_t pack_voltage_mv;
    int32_t pack_current_ma;  // Negative = discharging, Positive = charging/regen
    uint32_t pack_power_mw;

    float mos_temp_c;
    float temp1_c;
    float temp2_c;

    int16_t balance_current_ma;
    JkBalanceState balance_state;

    uint8_t soc_pct;
    uint32_t remaining_capacity_mah;
    uint32_t nominal_capacity_mah;
    uint32_t cycle_count;
    uint32_t total_cycle_capacity_mah;
    uint32_t errors_bitmask;

    bool checksum_valid;
};

}  // namespace seicore
