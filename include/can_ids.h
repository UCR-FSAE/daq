#pragma once

/**
 * can_ids.h - CAN identifier, length, and period tracking
 * 
 * CAN IDs exist here and here only
 * CAN IDs that are currently not defined marked as UNASSIGNED (0xFFFFFFFF)
 */

#include <stdint.h>
#include <stddef.h>

namespace can_ids {

constexpr uint32_t baud_rate = 500000;

// Sentinel for unassigned CAN frames
constexpr uint32_t UNASSIGNED = 0xFFFFFFFFFu;

// Converts a message's nominal transmit period into a staleness timeout
constexpr uint16_t timeout_for_period(uint16_t period_ms) { return static_cast<uint16_t>(period_ms * 3u); }

// -------------------
// Inverter - RX Only
// -------------------
namespace inv {

// CAN_ID_Offset EEPROM parameter
constexpr uint32_t base = 0x0A0;

// Controller Broadcasted CAN Messages
constexpr uint32_t temp1                   = base + 0x00;
constexpr uint32_t temp2                   = base + 0x01;
constexpr uint32_t temp3                   = base + 0x02;
constexpr uint32_t analog_input_volts      = base + 0x03;
constexpr uint32_t digital_input_sts       = base + 0x04;
constexpr uint32_t motor_pos               = base + 0x05;
constexpr uint32_t curr                    = base + 0x06;
constexpr uint32_t volts                   = base + 0x07;
constexpr uint32_t flux                    = base + 0x08;
constexpr uint32_t int_volts               = base + 0x09;
constexpr uint32_t states                  = base + 0x0A;
constexpr uint32_t faults                  = base + 0x0B;
constexpr uint32_t torque                  = base + 0x0C;
constexpr uint32_t mod_index_and_flux_out  = base + 0x0D;
constexpr uint32_t firmware_info           = base + 0x0E;
constexpr uint32_t diagnostic_data         = base + 0x0F;

// VCU to Inverter command IDs
constexpr uint32_t cmd_msg                 = base + 0x20;
constexpr uint32_t param_cmd               = base + 0x21;
constexpr uint32_t param_resp              = base + 0x22;

// Highest ID in Inverters reserved block
constexpr uint32_t range_end               = base + 0x3F;

constexpr uint8_t  dlc                     = 8;
constexpr uint16_t period_slow_ms          = 100;
constexpr uint16_t period_fast_ms          = 10;
}

// --------------
// VCU - RX Only
// --------------
namespace vcu {

constexpr uint32_t status                  = UNASSIGNED;   // TODO: FSM state + fault flags
constexpr uint8_t  dlc_status              = 3;
constexpr uint16_t period_ms               = 10;
}

// -------------------
// Rear DAQ - RX Only
// -------------------
namespace rear_daq {

constexpr uint32_t wheels                  = UNASSIGNED;   // TODO: rear-left / rear-right wheel RPM
constexpr uint32_t thermal                 = UNASSIGNED;   // TODO: rear brake rotor temps + coolant temps
constexpr uint32_t cool_shock              = UNASSIGNED;   // TODO: coolant flow + rear shock pot travel

constexpr uint8_t dlc_wheels               = 4;
constexpr uint8_t dlc_thermal              = 8;
constexpr uint8_t dlc_cool_shocl           = 6;

constexpr uint16_t period_wheels_ms        = 10;           // TODO: confirm wheel speed wants >= 100 Hz.
constexpr uint16_t period_thermal_ms       = 100;          // TODO: confirm temps change slowly.
constexpr uint16_t period_shock_ms         = 10;
}

// --------------
// BMS - RX Only
// --------------
namespace bms {

constexpr uint32_t cell_temps              = 0x60D;
constexpr uint32_t pack                    = UNASSIGNED;   // TODO: pack V, pack I, SoC, power
constexpr uint32_t rms                     = UNASSIGNED;   // TODO: RMS voltage & current
constexpr uint32_t cell_volts              = UNASSIGNED;   // TODO: max/min/avg cell voltage
constexpr uint32_t status                  = UNASSIGNED;   // TODO: BMS FSM state & fault flags

constexpr uint8_t dlc_cell_temps           = 6;
constexpr uint8_t dlc_pack                 = 7;
constexpr uint8_t dlc_rms                  = 4;
constexpr uint8_t dlc_cell_volts           = 6;
constexpr uint8_t dlc_status               = 4;

constexpr uint16_t period_ms               = 100;
}

// ----------
// Dash — TX
// ----------
namespace dash {
constexpr uint32_t speed                    = UNASSIGNED;   // TODO: vehicle speed frame; TX disabled till set
constexpr uint8_t  dlc_speed                = 4;
constexpr uint16_t period_ms                = 50;
}

// Every ID this node receives
constexpr uint32_t all_rx_ids[] = {
    inv::temp1,
    inv::temp3,
    inv::motor_pos,
    inv::curr,
    inv::volts,
    inv::int_volts,
    inv::states,
    inv::faults,
    inv::torque,
    bms::cell_temps,
    bms::pack,
    bms::rms,
    bms::cell_volts,
    bms::status,
    rear_daq::wheels,
    rear_daq::thermal,
    rear_daq::cool_shock,
    vcu::status,
    dash::speed,  // included so we never TX on an ID we also decode
};

//  Check if any two "assigned" IDs are equal except UNASSIGNED
constexpr bool has_duplicate_ids(const uint32_t* ids, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        if (ids[i] == UNASSIGNED) continue;
        for (size_t j = i + 1; j < n; ++j) {
            if (ids[i] == ids[j]) return true;
        }
    }
    return false;
}

static_assert(!has_duplicate_ids(all_rx_ids, sizeof(all_rx_ids) / sizeof(all_rx_ids[0])),
              "Two CAN msgs share the same ID in can_ids.h");

static_assert(dash::speed == UNASSIGNED || dash::speed < inv::base || dash::speed > inv::range_end,
              "Dash TX ID must not sit inside the inverter's reserved ID block");

static_assert(dash::speed == UNASSIGNED || dash::speed <= 0x7FF,
              "Dash TX ID must be a standard 11-bit identifier");

}