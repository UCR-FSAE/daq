#pragma once

/**
 * can_ids.h - CAN identifier, length, and period tracking
 * ==========================================================================
 * CAN IDs exist here and here only
 * CAN IDs that are currently not defined marked as UNASSIGNED (0xFFFFFFFF)
 * ==========================================================================
 */

#include <stdint.h>
#include <stddef.h>

namespace can_ids {

constexpr uint32_t baud_rate = 500000;

// Sentinel for unassigned CAN frames
constexpr uint32_t UNASSIGNED = 0xFFFFFFFFu;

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
constexpr uint32_t temp3                   = base + 0x02;
constexpr uint32_t motor_pos               = base + 0x05;
constexpr uint32_t curr                    = base + 0x06;
constexpr uint32_t volts                   = base + 0x07;
constexpr uint32_t int_volts               = base + 0x09;
constexpr uint32_t states                  = base + 0x0A;
constexpr uint32_t faults                  = base + 0x0B;
constexpr uint32_t torque                  = base + 0x0C;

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

constexpr uint32_t status                  = UNASSIGNED;   // TODO
constexpr uint8_t  dlc_status              = 3;
constexpr uint16_t period_ms               = 10;
}

// -------------------
// Rear DAQ - RX Only
// -------------------
namespace rear_daq {

constexpr uint32_t wheels                  = UNASSIGNED;   // TODO
constexpr uint32_t thermal                 = UNASSIGNED;   // TODO: rear brake rotor temps + coolant temps
constexpr uint32_t cool_shock              = UNASSIGNED;   // TODO

constexpr uint8_t dlc_wheels               = 4;
constexpr uint8_t dlc_thermal              = 8;
constexpr uint8_t dlc_cool_shock           = 6;

constexpr uint16_t period_wheels_ms        = 10;           // TODO: confirm wheel speed wants >= 100 Hz
constexpr uint16_t period_thermal_ms       = 100;          // TODO: confirm temps change slowly
constexpr uint16_t period_shock_ms         = 10;
}

// -----------------------------------------
// IR Tire Temps - RX Only (PROPOSED layout)
// -----------------------------------------
// Front sensors talk on the private bus; the rear DAQ forwards its sensors' raw frames onto the vehicle bus under new IDs
namespace ir {

constexpr uint32_t private_baud_rate       = 500000;       // TODO: confirm

// Private bus: each sensor's own ID
constexpr uint32_t front_left              = UNASSIGNED;   // TODO: confirm
constexpr uint32_t front_right             = UNASSIGNED;   // TODO: confirm

// Vehicle bus: remapped by the rear DAQ
constexpr uint32_t rear_left               = UNASSIGNED;   // TODO: confirm
constexpr uint32_t rear_right              = UNASSIGNED;   // TODO: confirm

constexpr uint8_t  dlc                     = 8;            // TODO: confirm
constexpr uint16_t period_ms               = 20;           // TODO: confirm
}

// --------------
// BMS - RX Only
// --------------
namespace bms {

constexpr uint32_t cell_temps              = 0x60D;
constexpr uint32_t pack                    = UNASSIGNED;   // TODO
constexpr uint32_t rms                     = UNASSIGNED;   // TODO
constexpr uint32_t cell_volts              = UNASSIGNED;   // TODO: max/min/avg
constexpr uint32_t status                  = UNASSIGNED;   // TODO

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
constexpr uint32_t speed                    = UNASSIGNED;   // TODO: vehicle speed frame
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
    ir::rear_left,
    ir::rear_right,
    vcu::status,
    dash::speed,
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

constexpr uint32_t private_rx_ids[] = { ir::front_left, ir::front_right };

static_assert(!has_duplicate_ids(private_rx_ids, sizeof(private_rx_ids) / sizeof(private_rx_ids[0])),
              "Two private IR bus msgs share the same ID in can_ids.h");

static_assert(dash::speed == UNASSIGNED || dash::speed < inv::base || dash::speed > inv::range_end,
              "Dash TX ID must not sit inside the inverter's reserved ID block");

static_assert(dash::speed == UNASSIGNED || dash::speed <= 0x7FF,
              "Dash TX ID must be a standard 11-bit identifier");

}