#include <Arduino.h>
#include <elapsedMillis.h>
#include <FlexCAN_T4.h>
#include <string.h>
#include <cmath>
#include "can_manager.h"

elapsedMillis current_time_ms;

CanManager can_mgr;

namespace {
struct RangeCheck {
    bool all_ok = true;

    float operator()(float v, float lo, float hi) {
        if (!(v >= lo && v <= hi)) {
            all_ok = false;
            return NAN;
        }
        return v;
    }

    void flag() { all_ok = false; }

    DecodeStatus status() const { return all_ok ? DecodeStatus::Ok : DecodeStatus::Implausible; }
};

inline float s16(const CanFrame& f, uint8_t i, float scale) { return static_cast<float>(le_i16(f.data, i)) * scale; }
inline float u16(const CanFrame& f, uint8_t i, float scale) { return static_cast<float>(le_u16(f.data, i)) * scale; }

template <typename T>
DispatchResult accept(Msg<T>& slot, const CanFrame& f, uint32_t now_ms) {
    T tmp;
    const DecodeStatus st = decode(f, tmp);

    if (st == DecodeStatus::BadLength) {
        ++slot.status.decode_errors;
        return DispatchResult::Rejected;
    }
    if (st == DecodeStatus::Implausible) {
        ++slot.status.implausible;
    }

    slot.data              = tmp;
    slot.status.last_rx_ms = now_ms;
    slot.status.ever_rx    = true;
    ++slot.status.rx_count;
    return DispatchResult::Accepted;
}

}

// -----------------
// Enum Converters
// -----------------
// 0x0AA byte 0
InvVsmState to_inv_vsm_state(uint8_t raw) {
    switch (raw) {
        case 0:  return InvVsmState::Start;
        case 1:  return InvVsmState::PrechargeInit;
        case 2:  return InvVsmState::PrechargeActive;
        case 3:  return InvVsmState::PrechargeComplete;
        case 4:  return InvVsmState::Wait;
        case 5:  return InvVsmState::Ready;
        case 6:  return InvVsmState::MotorRunning;
        case 7:  return InvVsmState::BlinkFaultCode;
        case 14: return InvVsmState::ShutdownInProcess;
        case 15: return InvVsmState::RecyclePower;
        default: return InvVsmState::Unknown;
    }
}

// 0x0AA byte 2
InvState to_inv_state(uint8_t raw) {
    switch (raw) {
        case 0:  return InvState::PowerOn;
        case 1:  return InvState::Stop;
        case 2:  return InvState::OpenLoop;
        case 3:  return InvState::ClosedLoop;
        case 4:  return InvState::Wait;
        case 5: case 6: case 7:
        case 10: case 11: case 12:
                 return InvState::Internal;
        case 8:  return InvState::IdleRun;
        case 9:  return InvState::IdleStop;
        default: return InvState::Unknown;
    }
}

// -------------------
// Inverter Decoders
// -------------------
// 0x0A0 Temp1
DecodeStatus decode(const CanFrame& f, InvTemps1& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.igbt_a_c      = rc(s16(f, 0, inv_scale::temp_c), limits::inv_temp_min_c, limits::inv_temp_max_c);
    out.igbt_b_c      = rc(s16(f, 2, inv_scale::temp_c), limits::inv_temp_min_c, limits::inv_temp_max_c);
    out.igbt_c_c      = rc(s16(f, 4, inv_scale::temp_c), limits::inv_temp_min_c, limits::inv_temp_max_c);
    out.gate_driver_c = rc(s16(f, 6, inv_scale::temp_c), limits::inv_temp_min_c, limits::inv_temp_max_c);
    return rc.status();
}

// 0x0A2 Temp3
DecodeStatus decode(const CanFrame& f, InvTemps3& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.rtd4_c            = rc(s16(f, 0, inv_scale::temp_c),    limits::inv_temp_min_c, limits::inv_temp_max_c);
    out.rtd5_c            = rc(s16(f, 2, inv_scale::temp_c),    limits::inv_temp_min_c, limits::inv_temp_max_c);
    out.motor_c           = rc(s16(f, 4, inv_scale::temp_c),    limits::inv_temp_min_c, limits::inv_temp_max_c);
    out.shudder_torque_nm = rc(s16(f, 6, inv_scale::torque_nm), -limits::torque_abs_nm, limits::torque_abs_nm);
    return rc.status();
}

// 0x0A5 Motor Pos
DecodeStatus decode(const CanFrame& f, InvMotorPos& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.angle_deg          = s16(f, 0, inv_scale::angle_deg);
    out.speed_rpm          = rc(s16(f, 2, inv_scale::speed_rpm), -limits::motor_rpm_abs, limits::motor_rpm_abs);
    out.elec_freq_hz       = s16(f, 4, inv_scale::freq_hz);
    out.delta_resolver_deg = s16(f, 6, inv_scale::angle_deg);
    return rc.status();
}

// 0x0A6 Currents
DecodeStatus decode(const CanFrame& f, InvCurrents& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.phase_a_a = rc(s16(f, 0, inv_scale::current_a), -limits::current_abs_a, limits::current_abs_a);
    out.phase_b_a = rc(s16(f, 2, inv_scale::current_a), -limits::current_abs_a, limits::current_abs_a);
    out.phase_c_a = rc(s16(f, 4, inv_scale::current_a), -limits::current_abs_a, limits::current_abs_a);
    out.dc_bus_a  = rc(s16(f, 6, inv_scale::current_a), -limits::current_abs_a, limits::current_abs_a);
    return rc.status();
}

// 0x0A7 Voltages
DecodeStatus decode(const CanFrame& f, InvVoltages& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.dc_bus_v = rc(s16(f, 0, inv_scale::high_v), limits::hv_min_v,  limits::hv_max_v);
    out.output_v = rc(s16(f, 2, inv_scale::high_v), limits::hv_min_v,  limits::hv_max_v);
    out.vab_vd_v = rc(s16(f, 4, inv_scale::high_v), -limits::hv_max_v, limits::hv_max_v);
    out.vbc_vq_v = rc(s16(f, 6, inv_scale::high_v), -limits::hv_max_v, limits::hv_max_v);
    return rc.status();
}

// 0x0A9 Internal Volts
DecodeStatus decode(const CanFrame& f, InvIntVolts& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.ref_1v5_v = rc(s16(f, 0, inv_scale::low_v), limits::lv_min_v, limits::lv_max_v);
    out.ref_2v5_v = rc(s16(f, 2, inv_scale::low_v), limits::lv_min_v, limits::lv_max_v);
    out.ref_5v0_v = rc(s16(f, 4, inv_scale::low_v), limits::lv_min_v, limits::lv_max_v);
    out.lv_12v_v  = rc(s16(f, 6, inv_scale::low_v), limits::lv_min_v, limits::lv_max_v);
    return rc.status();
}

// 0x0AA States
DecodeStatus decode(const CanFrame& f, InvStates& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.vsm_state      = to_inv_vsm_state(f.data[0]);
    out.inverter_state = to_inv_state(f.data[2]);
    if (out.vsm_state == InvVsmState::Unknown || out.inverter_state == InvState::Unknown) rc.flag();

    out.relay_bits     = f.data[3];
    out.enabled        = (f.data[6] & (1u << 0)) != 0;
    out.enable_lockout = (f.data[6] & (1u << 7)) != 0;
    out.direction_fwd  = (f.data[7] & (1u << 0)) != 0;
    out.bms_active     = (f.data[7] & (1u << 1)) != 0;
    out.bms_limiting   = (f.data[7] & (1u << 2)) != 0;
    return rc.status();
}

// 0x0AB Faults
DecodeStatus decode(const CanFrame& f, InvFaults& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    out.post = le_u32(f.data, 0);
    out.run  = le_u32(f.data, 4);
    return DecodeStatus::Ok;
}

// 0x0AC Torque
DecodeStatus decode(const CanFrame& f, InvTorque& out) {
    if (f.len != can_ids::inv::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.cmd_nm      = rc(s16(f, 0, inv_scale::torque_nm), -limits::torque_abs_nm, limits::torque_abs_nm);
    out.feedback_nm = rc(s16(f, 2, inv_scale::torque_nm), -limits::torque_abs_nm, limits::torque_abs_nm);
    out.uptime_s    = static_cast<float>(le_u32(f.data, 4)) * inv_scale::timer_s;
    return rc.status();
}

// --------------
// BMS Decoders
// --------------
// 0x60D Cell Temps (unsigned, degC = raw * 0.1 per team CAN doc)
DecodeStatus decode(const CanFrame& f, BmsCellTemps& out) {
    if (f.len != can_ids::bms::dlc_cell_temps) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.max_c = rc(u16(f, 0, bms_scale::temp_c), limits::cell_temp_min_c, limits::cell_temp_max_c);
    out.min_c = rc(u16(f, 2, bms_scale::temp_c), limits::cell_temp_min_c, limits::cell_temp_max_c);
    out.avg_c = rc(u16(f, 4, bms_scale::temp_c), limits::cell_temp_min_c, limits::cell_temp_max_c);
    if (!(out.min_c <= out.avg_c && out.avg_c <= out.max_c)) rc.flag();
    return rc.status();
}

// -------------
// IR Decoders
// -------------
DecodeStatus decode(const CanFrame& f, TireTemps& out) {
    if (f.len != can_ids::ir::dlc) return DecodeStatus::BadLength;
    RangeCheck rc;
    out.inner_c     = rc(s16(f, 0, ir_scale::temp_c), limits::tire_temp_min_c, limits::tire_temp_max_c);
    out.mid_inner_c = rc(s16(f, 2, ir_scale::temp_c), limits::tire_temp_min_c, limits::tire_temp_max_c);
    out.mid_outer_c = rc(s16(f, 4, ir_scale::temp_c), limits::tire_temp_min_c, limits::tire_temp_max_c);
    out.outer_c     = rc(s16(f, 6, ir_scale::temp_c), limits::tire_temp_min_c, limits::tire_temp_max_c);
    return rc.status();
}

// ---------
// Routing
// ---------
namespace {
void tally(CanBusHealth& bus, DispatchResult r) {
    switch (r) {
        case DispatchResult::Accepted:  ++bus.rx_accepted;   break;
        case DispatchResult::Rejected:  ++bus.rx_rejected;   break;
        case DispatchResult::UnknownId: ++bus.rx_unknown_id; break;
        case DispatchResult::Ignored:   ++bus.rx_ignored;    break;
    }
}
}

DispatchResult dispatch_frame(const CanFrame& f, VehicleState& vs, uint32_t now_ms) {
    namespace ids = can_ids;

    ++vs.bus.rx_total;
    vs.bus.last_any_rx_ms = now_ms;
    vs.bus.ever_rx        = true;

    DispatchResult r;

    if (f.extended || f.remote)              r = DispatchResult::Ignored;
    // Inverter
    else if (f.id == ids::inv::temp1)        r = accept(vs.inverter.temps1,    f, now_ms);
    else if (f.id == ids::inv::temp3)        r = accept(vs.inverter.temps3,    f, now_ms);
    else if (f.id == ids::inv::motor_pos)    r = accept(vs.inverter.motor_pos, f, now_ms);
    else if (f.id == ids::inv::curr)         r = accept(vs.inverter.currents,  f, now_ms);
    else if (f.id == ids::inv::volts)        r = accept(vs.inverter.voltages,  f, now_ms);
    else if (f.id == ids::inv::int_volts)    r = accept(vs.inverter.int_volts, f, now_ms);
    else if (f.id == ids::inv::states)       r = accept(vs.inverter.states,    f, now_ms);
    else if (f.id == ids::inv::faults)       r = accept(vs.inverter.faults,    f, now_ms);
    else if (f.id == ids::inv::torque)       r = accept(vs.inverter.torque,    f, now_ms);
    // BMS
    else if (f.id == ids::bms::cell_temps)   r = accept(vs.bms.cell_temps,     f, now_ms);
    // Rear IR
    else if (f.id == ids::ir::rear_left)     r = accept(vs.ir.rear_left,       f, now_ms);
    else if (f.id == ids::ir::rear_right)    r = accept(vs.ir.rear_right,      f, now_ms);
    else                                     r = DispatchResult::UnknownId;

    tally(vs.bus, r);
    return r;
}

DispatchResult dispatch_ir_frame(const CanFrame& f, VehicleState& vs, uint32_t now_ms) {
    namespace ids = can_ids;

    ++vs.ir_bus.rx_total;
    vs.ir_bus.last_any_rx_ms = now_ms;
    vs.ir_bus.ever_rx        = true;

    DispatchResult r;

    if (f.extended || f.remote)              r = DispatchResult::Ignored;
    else if (f.id == ids::ir::front_left)    r = accept(vs.ir.front_left,  f, now_ms);
    else if (f.id == ids::ir::front_right)   r = accept(vs.ir.front_right, f, now_ms);
    else                                     r = DispatchResult::UnknownId;

    tally(vs.ir_bus, r);
    return r;
}

/**
 * CAN Manager
 * ==========================================================================
 * Before events() is ever called, callbacks run INSIDE the CAN ISR
 * After the first events(), the ISR only queues; each events() runs one callback in loop()
 * begin() calls events() once BEFORE enabling the FIFO interrupt to force the queued mode
 * ==========================================================================
 */
namespace {

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> g_can;

FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16> g_ir_can;

// Driver callbacks have no user-data arg, so the active manager lives here
CanManager* g_active = nullptr;

// Timestamp used by the callback; set by drain_rx()
uint32_t g_callback_now_ms = 0;

uint32_t g_hw_overruns = 0;
uint32_t g_ir_hw_overruns = 0;

CanFrame to_can_frame(const CAN_message_t& msg) {
    CanFrame f;
    f.id       = msg.id;
    f.len      = msg.len > 8 ? 8 : msg.len;
    f.extended = msg.flags.extended;
    f.remote   = msg.flags.remote;
    memcpy(f.data, msg.buf, f.len);
    return f;
}

void on_receive(const CAN_message_t& msg) {
    if (msg.flags.overrun) ++g_hw_overruns;
    if (g_active != nullptr) g_active->ingest(to_can_frame(msg), g_callback_now_ms);
}

void on_ir_receive(const CAN_message_t& msg) {
    if (msg.flags.overrun) ++g_ir_hw_overruns;
    if (g_active != nullptr) g_active->ingest_ir(to_can_frame(msg), g_callback_now_ms);
}

}

// Accept-all FIFO
bool CanManager::begin(const CanConfig& cfg) {
    if (g_active != nullptr && g_active != this) return false;
    if (started_) return true;

    cfg_     = cfg;
    g_active = this;

    g_can.begin();
    g_can.setBaudRate(can_ids::baud_rate, cfg_.listen_only ? LISTEN_ONLY : TX);
    g_can.enableFIFO();
    g_can.setFIFOFilter(ACCEPT_ALL);
    g_can.onReceive(on_receive);
    g_can.events();
    g_can.enableFIFOInterrupt();

    // Always TX mode: the sensors only talk, so the DAQ must be the node that ACKs
    g_ir_can.begin();
    g_ir_can.setBaudRate(can_ids::ir::private_baud_rate, TX);
    g_ir_can.enableFIFO();
    g_ir_can.setFIFOFilter(ACCEPT_ALL);
    g_ir_can.onReceive(on_ir_receive);
    g_ir_can.events();
    g_ir_can.enableFIFOInterrupt();

    started_ = true;
    return true;
}

void CanManager::update(uint32_t now_ms) {
    if (!started_) return;
    now_ms_ = now_ms;

    drain_rx(g_can, vs_.bus, g_hw_overruns);
    poll_bus_errors(g_can, vs_.bus);
    drain_rx(g_ir_can, vs_.ir_bus, g_ir_hw_overruns);
    poll_bus_errors(g_ir_can, vs_.ir_bus);
}

void CanManager::ingest(const CanFrame& frame, uint32_t now_ms) {
    const DispatchResult result = dispatch_frame(frame, vs_, now_ms);
    if (frame_hook_ != nullptr) frame_hook_(frame, now_ms, result);
}

// TODO: frame hook not called; no bus tag
void CanManager::ingest_ir(const CanFrame& frame, uint32_t now_ms) {
    dispatch_ir_frame(frame, vs_, now_ms);
}

bool CanManager::send(const CanFrame& frame) {
    if (!started_ || cfg_.listen_only || !is_tx_allowed(frame.id) || frame.len > 8) {
        ++vs_.bus.tx_blocked;
        return false;
    }

    CAN_message_t msg;
    msg.id             = frame.id;
    msg.len            = frame.len;
    msg.flags.extended = false;
    msg.flags.remote   = false;
    memcpy(msg.buf, frame.data, frame.len);

    if (g_can.write(msg) > 0) {
        ++vs_.bus.tx_ok;
        return true;
    }
    ++vs_.bus.tx_fail;
    return false;
}

bool CanManager::is_tx_allowed(uint32_t id) {
    if (id == can_ids::UNASSIGNED) return false;
    return id == can_ids::dash::speed;
}

// Templated so both buses share one drain and one error poll
template <typename Bus>
void CanManager::drain_rx(Bus& bus, CanBusHealth& health, const uint32_t& hw_overruns) {
    const uint32_t depth = bus.getRXQueueCount();
    if (depth > health.rx_queue_high_water) health.rx_queue_high_water = depth;

    g_callback_now_ms = now_ms_;
    uint16_t n = 0;
    do {
        bus.events();
        ++n;
    } while (bus.getRXQueueCount() > 0 && n < cfg_.max_frames_per_update);

    health.rx_hw_overrun = hw_overruns;
}

template <typename Bus>
void CanManager::poll_bus_errors(Bus& bus, CanBusHealth& health) {
    CAN_error_t err;
    if (!bus.error(err, false)) return;

    health.rx_err_counter = err.RX_ERR_COUNTER;
    health.tx_err_counter = err.TX_ERR_COUNTER;
    const uint32_t fltconf = (err.ESR1 >> 4) & 0x3u;
    health.error_passive  = (fltconf == 1u);
    health.bus_off        = (fltconf >= 2u);
}

void setup() {
  // put your setup code here, to run once:
  // CAN RX and TX Pinouts
  // constexpr uint8_t TEENSY_RX_PIN =     23;
  // constexpr uint8_t TEENSY_TX_PIN =     22;

  // i2c pins
  // constexpr uint8_t SCL_IMU_PIN =       24;
  // constexpr uint8_t SDA_IMU_PIN =       25;
  // constexpr uint8_t INT_INU_PIN =       5;
  // constexpr uint8_t SCL_THERM_PIN =     19;
  // constexpr uint8_t SDA_THERM_PIN =     18;

  // GPS pins
  // constexpr uint8_t GPS_TX_PIN =        35;
  // constexpr uint8_t GPS_RX_PIN =        34;

  // digital pins
  // constexpr uint8_t DIG1_PIN =          29;
  // constexpr uint8_t DIG2_PIN =          30;
  // constexpr uint8_t DIG3_PIN =          31;
  // constexpr uint8_t DIG4_PIN =          32;

  // TELEM pins
  // constexpr uint8_t TELEM_RX_PIN =      7;
  // constexpr uint8_t TELEM_TX_PIN =      8;

  // ADC SPI pins
  // constexpr uint8_t ADC_SCLK_PIN =      13;
  // constexpr uint8_t ADC_SDI_PIN =       11; // MOSI
  // constexpr uint8_t ADC_SDO_PIN =       12; // MISO
  // constexpr uint8_t CS_PIN =            10;
  // constexpr uint8_t RST_PIN =           1;

  // serial writing
  Serial.begin(115200);

  // CAN
  can_mgr.begin();
}

void loop() {
  // collect adc data

  // collect thermistor data

  // collect can data
  can_mgr.update(current_time_ms);

  // collect gps data

  // collect IMU data

  // write to telemetry

  // write to sd card

}
