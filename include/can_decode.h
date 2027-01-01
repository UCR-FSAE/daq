#pragma once

/**
 * can_decode.h - Pure decode layer
 * ==========================================================================
 * Bytes assembled with explicit shifts, never packed structs or bit-fields
 * Every decoder checks DLC first; bad frames keep the last good value
 * ==========================================================================
 */

#include <stdint.h>
#include "can_ids.h"
#include "SensorSample.h"

struct CanBusHealth;

struct CanFrame {
    uint32_t id       = 0;
    uint8_t  len      = 0;
    uint8_t  data[8]  = {0};
    bool     extended = false;
    bool     remote   = false;
};

// Result of decoding one frame
enum class DecodeStatus : uint8_t {
    Ok,
    Implausible,
    BadLength,
};

// Result of routing one frame through dispatch_frame()
enum class DispatchResult : uint8_t {
    Accepted,
    Rejected,
    UnknownId,
    Ignored,
};

// --------------
// Byte Helpers
// --------------
// Widen each byte before shifting
inline uint16_t le_u16(const uint8_t* b, uint8_t i) {
    return static_cast<uint16_t>(static_cast<uint16_t>(b[i]) | (static_cast<uint16_t>(b[i + 1]) << 8));
}

// 2s-complement signed
inline int16_t le_i16(const uint8_t* b, uint8_t i) {
    return static_cast<int16_t>(le_u16(b, i));
}

inline uint32_t le_u32(const uint8_t* b, uint8_t i) {
    return  static_cast<uint32_t>(b[i])
         | (static_cast<uint32_t>(b[i + 1]) << 8)
         | (static_cast<uint32_t>(b[i + 2]) << 16)
         | (static_cast<uint32_t>(b[i + 3]) << 24);
}

// ---------------
// Scale Factors
// ---------------
namespace inv_scale {
constexpr float temp_c     = 0.1f;
constexpr float low_v      = 0.01f;
constexpr float high_v     = 0.1f;
constexpr float current_a  = 0.1f;
constexpr float torque_nm  = 0.1f;
constexpr float angle_deg  = 0.1f;
constexpr float freq_hz    = 0.1f;
constexpr float speed_rpm  = 1.0f;
constexpr float timer_s    = 0.003f;
}

namespace bms_scale {
constexpr float temp_c     = 0.1f;
}

namespace ir_scale {
constexpr float temp_c     = 0.1f;       // TODO: confirm
}

// ---------------
// Signal Limits
// ---------------
namespace limits {
constexpr float inv_temp_min_c  = -50.0f;
constexpr float inv_temp_max_c  =  250.0f;

constexpr float cell_temp_min_c = -40.0f;
constexpr float cell_temp_max_c =  120.0f;

constexpr float hv_min_v        = -20.0f;
constexpr float hv_max_v        =  1000.0f;

constexpr float lv_min_v        = -1.0f;
constexpr float lv_max_v        =  30.0f;

constexpr float motor_rpm_abs   =  20000.0f;
constexpr float current_abs_a   =  1000.0f;
constexpr float torque_abs_nm   =  500.0f;

constexpr float rotor_temp_min_c = 0.0f;   // TODO: sensor range unsure
constexpr float rotor_temp_max_c = 0.0f;   // TODO: sensor range unsure
}

// ----------
// Decoders
// ----------
DecodeStatus decode(const CanFrame& f, InvTemps1& out);
DecodeStatus decode(const CanFrame& f, InvTemps3& out);
DecodeStatus decode(const CanFrame& f, InvMotorPos& out);
DecodeStatus decode(const CanFrame& f, InvCurrents& out);
DecodeStatus decode(const CanFrame& f, InvVoltages& out);
DecodeStatus decode(const CanFrame& f, InvIntVolts& out);
DecodeStatus decode(const CanFrame& f, InvStates& out);
DecodeStatus decode(const CanFrame& f, InvFaults& out);
DecodeStatus decode(const CanFrame& f, InvTorque& out);

DecodeStatus decode(const CanFrame& f, BmsCellTemps& out);

DecodeStatus decode_rotor_temp(const CanFrame& f, float& temp_c);

InvVsmState to_inv_vsm_state(uint8_t raw);
InvState    to_inv_state(uint8_t raw);

// Routes one frame to its decoder; accepted frames fill their SensorSample
DispatchResult dispatch_frame(const CanFrame& f, CanBusHealth& bus, uint32_t now_ms);

DispatchResult dispatch_ir_frame(const CanFrame& f, CanBusHealth& bus, uint32_t now_ms);
