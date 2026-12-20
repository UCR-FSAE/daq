#pragma once
/**
 * can_signals.h — What the rest of DAQ reads
 * =======================================================
 * Freshness is tracked per msg
 * Faults stay as bitmasks
 * =======================================================
 */

#include <stdint.h>
#include <cmath>
#include "can_ids.h"

struct MsgStatus {
    uint32_t last_rx_ms    = 0;
    uint32_t rx_count      = 0;
    uint32_t decode_errors = 0;
    uint32_t implausible   = 0;
    uint16_t timeout_ms;
    bool     ever_rx       = false;

    explicit MsgStatus(uint16_t timeout) : timeout_ms(timeout) {}

    // Check if a frame has been accepted within the last `timeout_ms`
    bool fresh(uint32_t now_ms) const {
        return ever_rx && static_cast<uint32_t>(now_ms - last_rx_ms) <= timeout_ms;
    }

    // Get milliseconds since the last accepted frame
    uint32_t age_ms(uint32_t now_ms) const {
        return ever_rx ? static_cast<uint32_t>(now_ms - last_rx_ms) : UINT32_MAX;
    }
};

// Show decoded payload plus its freshness status
template <typename T>
struct Msg {
    T         data{};
    MsgStatus status;

    explicit Msg(uint16_t timeout_ms) : status(timeout_ms) {}

    // Shorthand for status.fresh(now_ms)
    bool fresh(uint32_t now_ms) const { return status.fresh(now_ms); }
};

// ----------
// Inverter
// ----------
// Vehicle State Machine state, 0x0AA byte 0
enum class InvVsmState : uint8_t {
    Start             = 0,
    PrechargeInit     = 1,
    PrechargeActive   = 2,
    PrechargeComplete = 3,
    Wait              = 4,
    Ready             = 5,
    MotorRunning      = 6,
    BlinkFaultCode    = 7,
    ShutdownInProcess = 14,
    RecyclePower      = 15,
    Unknown           = 0xFF,
};

// Inverter (power stage) state, 0x0AA byte 2; Non-listed states are internal
enum class InvState : uint8_t {
    PowerOn    = 0,
    Stop       = 1,
    OpenLoop   = 2,
    ClosedLoop = 3,
    Wait       = 4,
    Internal   = 5,
    IdleRun    = 8,
    IdleStop   = 9,
    Unknown    = 0xFF,
};

// 0x0A0 Temp1
struct InvTemps1 {
    float igbt_a_c           = NAN;
    float igbt_b_c           = NAN;
    float igbt_c_c           = NAN;
    float gate_driver_c      = NAN;

    // Hottest point in the inverter power stage
    float peak_c() const {
        return std::fmax(std::fmax(igbt_a_c, igbt_b_c), std::fmax(igbt_c_c, gate_driver_c));
    }
};

// 0x0A2 Temp3 & Torque Shudder
struct InvTemps3 {
    float rtd4_c             = NAN;
    float rtd5_c             = NAN;
    float motor_c            = NAN;
    float shudder_torque_nm  = NAN;
};

// 0x0A5 Motor Pos Info
struct InvMotorPos {
    float angle_deg          = NAN;
    float speed_rpm          = NAN;
    float elec_freq_hz       = NAN;
    float delta_resolver_deg = NAN;
};

// 0x0A6 Current Info
struct InvCurrents {
    float phase_a_a          = NAN;
    float phase_b_a          = NAN;
    float phase_c_a          = NAN;
    float dc_bus_a           = NAN;
};

// 0x0A7 Voltage Info
struct InvVoltages {
    float dc_bus_v           = NAN;
    float output_v           = NAN;
    float vab_vd_v           = NAN;
    float vbc_vq_v           = NAN;
};

// 0x0A9 Internal Volts
struct InvIntVolts {
    float ref_1v5_v          = NAN;
    float ref_2v5_v          = NAN;
    float ref_5v0_v          = NAN;
    float lv_12v_v           = NAN;
};

// 0x0AA Internal States
struct InvStates {
    InvVsmState vsm_state       = InvVsmState::Unknown;
    InvState    inverter_state  = InvState::Unknown;
    uint8_t     relay_bits      = 0;
    bool        enabled         = false;
    bool        enable_lockout  = true;
    bool        direction_fwd   = false;
    bool        bms_active      = false;
    bool        bms_limiting    = false;
};

// 0x0AB Fault Codes
struct InvFaults {
    uint32_t post = 0;
    uint32_t run  = 0;

    bool any() const { return (post | run) != 0; }
};

// 0x0AC Torque & Timer Information
struct InvTorque {
    float cmd_nm      = NAN;
    float feedback_nm = NAN;
    float uptime_s    = NAN;
};

// Inverter Msgs the DAQ Collects
struct InverterData {
    Msg<InvTemps1>   temps1   {can_ids::timeout_for_period(can_ids::inv::period_slow_ms)};
    Msg<InvTemps3>   temps3   {can_ids::timeout_for_period(can_ids::inv::period_slow_ms)};
    Msg<InvMotorPos> motor_pos{can_ids::timeout_for_period(can_ids::inv::period_fast_ms)};
    Msg<InvCurrents> currents {can_ids::timeout_for_period(can_ids::inv::period_fast_ms)};
    Msg<InvVoltages> voltages {can_ids::timeout_for_period(can_ids::inv::period_fast_ms)};
    Msg<InvIntVolts> int_volts{can_ids::timeout_for_period(can_ids::inv::period_slow_ms)};
    Msg<InvStates>   states   {can_ids::timeout_for_period(can_ids::inv::period_fast_ms)};
    Msg<InvFaults>   faults   {can_ids::timeout_for_period(can_ids::inv::period_fast_ms)};
    Msg<InvTorque>   torque   {can_ids::timeout_for_period(can_ids::inv::period_fast_ms)};
};

// -----
// BMS
// -----
// 0x60D Cell temperatures (max/min/avg)
struct BmsCellTemps {
    float max_c = NAN;
    float min_c = NAN;
    float avg_c = NAN;
};

// BMS Msgs the DAQ Collects
struct BmsData {
    Msg<BmsCellTemps> cell_temps{can_ids::timeout_for_period(can_ids::bms::period_ms)};
};

// ---------------
// IR Tire Temps
// ---------------
struct TireTemps {
    float inner_c     = NAN;
    float mid_inner_c = NAN;
    float mid_outer_c = NAN;
    float outer_c     = NAN;
};

struct IrData {
    Msg<TireTemps> front_left {can_ids::timeout_for_period(can_ids::ir::period_ms)};
    Msg<TireTemps> front_right{can_ids::timeout_for_period(can_ids::ir::period_ms)};
    Msg<TireTemps> rear_left  {can_ids::timeout_for_period(can_ids::ir::period_ms)};
    Msg<TireTemps> rear_right {can_ids::timeout_for_period(can_ids::ir::period_ms)};
};

// ------------
// Bus Health
// ------------
// Diagnostics for the bus itself; logged next to the data
struct CanBusHealth {
    uint32_t rx_total            = 0;
    uint32_t rx_accepted         = 0;
    uint32_t rx_rejected         = 0;
    uint32_t rx_unknown_id       = 0;
    uint32_t rx_ignored          = 0;
    uint32_t rx_hw_overrun       = 0;
    uint32_t rx_queue_high_water = 0;
    uint32_t tx_ok               = 0;
    uint32_t tx_fail             = 0;
    uint32_t tx_blocked          = 0;
    uint8_t  rx_err_counter      = 0;
    uint8_t  tx_err_counter      = 0;
    bool     error_passive       = false;
    bool     bus_off             = false;
    uint32_t last_any_rx_ms      = 0;
    bool     ever_rx             = false;

    // Check first to log "bus down / unplugged / wrong baud" event
    bool bus_silent(uint32_t now_ms, uint32_t timeout_ms = 100) const {
        return !ever_rx || static_cast<uint32_t>(now_ms - last_any_rx_ms) > timeout_ms;
    }
};

// -----------
// Top Level
// -----------
// Everything the DAQ knows about the car from CAN
struct VehicleState {
    InverterData inverter;
    BmsData      bms;
    IrData       ir;
    CanBusHealth bus;       // vehicle bus
    CanBusHealth ir_bus;    // private IR bus
};
