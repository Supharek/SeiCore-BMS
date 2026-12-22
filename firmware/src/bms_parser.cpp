#include "bms_parser.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace seicore {

namespace {

inline uint16_t read_u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline int16_t read_i16_le(const uint8_t* p) {
    return static_cast<int16_t>(read_u16_le(p));
}

inline uint32_t read_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline int32_t read_i32_le(const uint8_t* p) {
    return static_cast<int32_t>(read_u32_le(p));
}

inline float decode_temp_tenths_c(int16_t raw) {
    if (raw == jk_offset::TEMP_DISCONNECTED_RAW) {
        return NAN;
    }
    return static_cast<float>(raw) * 0.1f;
}

void copy_ascii_trimmed(const uint8_t* src, size_t max_len, char* dst, size_t dst_size) {
    size_t copy_len = (max_len < dst_size - 1) ? max_len : (dst_size - 1);
    size_t out_idx = 0;
    for (size_t i = 0; i < copy_len; ++i) {
        uint8_t c = src[i];
        if (c == 0x00) {
            break;
        }
        if (c >= 0x20 && c <= 0x7E) {
            dst[out_idx++] = static_cast<char>(c);
        }
    }
    while (out_idx > 0 && dst[out_idx - 1] == ' ') {
        --out_idx;
    }
    dst[out_idx] = '\0';
}

}  // namespace

uint8_t compute_jk_checksum(const uint8_t* frame, size_t len) {
    if (frame == nullptr || len < JK_FRAME_LENGTH) {
        return 0;
    }
    uint32_t sum = 0;
    for (size_t i = 0; i < JK_CHECKSUM_INDEX; ++i) {
        sum += frame[i];
    }
    return static_cast<uint8_t>(sum & 0xFFU);
}

bool verify_jk_frame(const uint8_t* frame, size_t len) {
    if (frame == nullptr || len < JK_FRAME_LENGTH) {
        return false;
    }
    if (std::memcmp(frame, JK_FRAME_HEADER, sizeof(JK_FRAME_HEADER)) != 0) {
        return false;
    }
    return compute_jk_checksum(frame, len) == frame[JK_CHECKSUM_INDEX];
}

JkFrameType get_jk_frame_type(const uint8_t* frame, size_t len) {
    if (frame == nullptr || len <= jk_offset::FRAME_TYPE) {
        return JkFrameType::UNKNOWN;
    }
    switch (frame[jk_offset::FRAME_TYPE]) {
        case 0x01:
            return JkFrameType::SETTINGS;
        case 0x02:
            return JkFrameType::CELL_INFO;
        case 0x03:
            return JkFrameType::DEVICE_INFO;
        default:
            return JkFrameType::UNKNOWN;
    }
}

bool parse_device_info_frame(const uint8_t* frame, size_t len, BmsDeviceInfo& out) {
    std::memset(&out, 0, sizeof(out));
    if (!verify_jk_frame(frame, len) || get_jk_frame_type(frame, len) != JkFrameType::DEVICE_INFO) {
        return false;
    }

    // Frame 0x03 standard JK layout:
    // Bytes 6..21  : Vendor ID (16 bytes ASCII)
    // Bytes 22..29 : Hardware Version (8 bytes ASCII, e.g., "11.XW" or "10.XW")
    // Bytes 30..37 : Software Version (8 bytes ASCII, e.g., "11.26")
    // Bytes 38..41 : Uptime in seconds (uint32_t LE)
    copy_ascii_trimmed(frame + 6, 16, out.vendor_id, sizeof(out.vendor_id));
    copy_ascii_trimmed(frame + 22, 8, out.hardware_version, sizeof(out.hardware_version));
    copy_ascii_trimmed(frame + 30, 8, out.software_version, sizeof(out.software_version));
    out.uptime_sec = read_u32_le(frame + 38);

    // Hardware version >= 11 uses JK02_32S (32-cell slot frame layout)
    int hw_major = std::atoi(out.hardware_version);
    out.detected_protocol =
        (hw_major >= 11) ? JkProtocolVersion::JK02_32S : JkProtocolVersion::JK02_24S;
    out.valid = true;
    return true;
}

bool parse_cell_info_frame(
    const uint8_t* frame,
    size_t len,
    JkProtocolVersion version,
    uint64_t timestamp_ms,
    BmsTelemetry& out) {
    std::memset(&out, 0, sizeof(out));
    out.timestamp_ms = timestamp_ms;
    out.protocol_version = version;

    if (!verify_jk_frame(frame, len) || get_jk_frame_type(frame, len) != JkFrameType::CELL_INFO) {
        out.checksum_valid = false;
        return false;
    }

    out.checksum_valid = true;
    out.frame_counter = frame[jk_offset::FRAME_COUNTER];

    const bool is_32s = (version == JkProtocolVersion::JK02_32S);
    const size_t half_offset = is_32s ? 16 : 0;
    const size_t full_offset = is_32s ? 32 : 0;

    // 1. Parse Cell Voltages (1..24 for JK-BD6A24S10P)
    uint16_t min_mv = 0xFFFF;
    uint16_t max_mv = 0;
    uint8_t min_idx = 0;
    uint8_t max_idx = 0;
    uint8_t active_cells = 0;
    uint32_t sum_mv = 0;

    for (size_t i = 0; i < JK_MAX_CELLS_24S; ++i) {
        uint16_t mv = read_u16_le(frame + jk_offset::CELL_VOLTAGES_START + (i * 2));
        out.cell_voltages_mv[i] = mv;
        if (mv > 0) {
            ++active_cells;
            sum_mv += mv;
            if (mv < min_mv) {
                min_mv = mv;
                min_idx = static_cast<uint8_t>(i + 1);
            }
            if (mv > max_mv) {
                max_mv = mv;
                max_idx = static_cast<uint8_t>(i + 1);
            }
        }
    }

    out.active_cell_count = active_cells;
    out.min_cell_mv = (active_cells > 0) ? min_mv : 0;
    out.max_cell_mv = (active_cells > 0) ? max_mv : 0;
    out.min_cell_index = min_idx;
    out.max_cell_index = max_idx;

    // BMS-reported average & delta (fallback to computed if zero)
    uint16_t reported_avg = read_u16_le(frame + jk_offset::AVG_CELL_VOLTAGE_BASE + half_offset);
    uint16_t reported_delta = read_u16_le(frame + jk_offset::DELTA_CELL_VOLTAGE_BASE + half_offset);
    out.avg_cell_mv =
        (reported_avg > 0)
            ? reported_avg
            : ((active_cells > 0) ? static_cast<uint16_t>(sum_mv / active_cells) : 0);
    out.delta_cell_mv =
        (reported_delta > 0)
            ? reported_delta
            : ((active_cells > 0) ? static_cast<uint16_t>(max_mv - min_mv) : 0);

    // 2. Parse Cell Wire Resistance (1..24, mOhm)
    const size_t res_start = jk_offset::CELL_RESISTANCES_BASE + half_offset;
    for (size_t i = 0; i < JK_MAX_CELLS_24S; ++i) {
        out.cell_wire_res_mohm[i] = read_u16_le(frame + res_start + (i * 2));
    }

    // 3. Pack Electrical Totals
    out.pack_voltage_mv = read_u32_le(frame + jk_offset::PACK_VOLTAGE_BASE + full_offset);
    out.pack_power_mw = read_u32_le(frame + jk_offset::PACK_POWER_BASE + full_offset);
    out.pack_current_ma = read_i32_le(frame + jk_offset::PACK_CURRENT_BASE + full_offset);

    // 4. Temperatures (0.1 C)
    out.temp1_c = decode_temp_tenths_c(read_i16_le(frame + jk_offset::TEMP_SENSOR_1_BASE + full_offset));
    out.temp2_c = decode_temp_tenths_c(read_i16_le(frame + jk_offset::TEMP_SENSOR_2_BASE + full_offset));
    if (is_32s) {
        out.mos_temp_c = decode_temp_tenths_c(read_i16_le(frame + jk_offset::MOS_TEMP_32S));
        out.errors_bitmask = read_u32_le(frame + jk_offset::ERRORS_32S);
    } else {
        out.mos_temp_c = decode_temp_tenths_c(read_i16_le(frame + jk_offset::MOS_TEMP_24S));
        out.errors_bitmask = static_cast<uint32_t>(read_u16_le(frame + jk_offset::ERRORS_24S));
    }

    // 5. Active Balancer State & Current
    out.balance_current_ma = read_i16_le(frame + jk_offset::BALANCE_CURRENT_BASE + full_offset);
    uint8_t bal_raw = frame[jk_offset::BALANCE_STATE_BASE + full_offset];
    if (bal_raw <= 2) {
        out.balance_state = static_cast<JkBalanceState>(bal_raw);
    } else {
        out.balance_state = JkBalanceState::OFF;
    }

    // 6. Capacity, SOC & Cycle Count
    out.soc_pct = frame[jk_offset::SOC_BASE + full_offset];
    out.remaining_capacity_mah = read_u32_le(frame + jk_offset::REMAINING_CAP_BASE + full_offset);
    out.nominal_capacity_mah = read_u32_le(frame + jk_offset::NOMINAL_CAP_BASE + full_offset);
    out.cycle_count = read_u32_le(frame + jk_offset::CYCLE_COUNT_BASE + full_offset);
    out.total_cycle_capacity_mah = read_u32_le(frame + jk_offset::TOTAL_CYCLE_CAP_BASE + full_offset);

    return true;
}

// ============================================================================
// JkFrameAssembler Implementation
// ============================================================================

JkFrameAssembler::JkFrameAssembler()
    : pos_(0), valid_frames_(0), checksum_errors_(0) {
    std::memset(buffer_, 0, sizeof(buffer_));
}

void JkFrameAssembler::reset() {
    pos_ = 0;
}

bool JkFrameAssembler::push_byte(uint8_t byte) {
    // Match 4-byte frame header 0x55 0xAA 0xEB 0x90 before accumulating payload
    if (pos_ < sizeof(JK_FRAME_HEADER)) {
        if (byte == JK_FRAME_HEADER[pos_]) {
            buffer_[pos_++] = byte;
        } else {
            pos_ = (byte == JK_FRAME_HEADER[0]) ? 1 : 0;
            if (pos_ == 1) {
                buffer_[0] = byte;
            }
        }
        return false;
    }

    buffer_[pos_++] = byte;
    if (pos_ < JK_FRAME_LENGTH) {
        return false;
    }

    // Reached 300 bytes -> validate checksum
    if (verify_jk_frame(buffer_, JK_FRAME_LENGTH)) {
        ++valid_frames_;
        return true;
    }

    // Checksum failed (e.g. packet drop mid-frame); search inside buffer for
    // the next 0x55 0xAA 0xEB 0x90 header so we recover without losing the next frame.
    ++checksum_errors_;
    resync_buffer();
    return false;
}

void JkFrameAssembler::resync_buffer() {
    for (size_t i = 1; i + sizeof(JK_FRAME_HEADER) <= JK_FRAME_LENGTH; ++i) {
        if (std::memcmp(buffer_ + i, JK_FRAME_HEADER, sizeof(JK_FRAME_HEADER)) == 0) {
            size_t remaining = JK_FRAME_LENGTH - i;
            std::memmove(buffer_, buffer_ + i, remaining);
            pos_ = remaining;
            return;
        }
    }
    pos_ = 0;
}

}  // namespace seicore
