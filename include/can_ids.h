#pragma once

/**
 * can_ids.h - CAN identifier, length, and period tracking
 * 
 * CAN IDs exist here and here only
 * CAN IDs that are currently not defined marked as UNASSIGNED (0xFFFFFFFF)
 * CAN ID with (0xFFFFFFFF) does not exist
 */

#include <stdint.h>
#include <stddef.h>

namespace can_ids {

constexpr uint32_t baud_rate = 500000;

// Sentinel for unassigned CAN frames
constexpr uint32_t UNASSIGNED = 0xFFFFFFFFFu;

}

namespace inverter {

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
constexpr uint32_t internal_volts          = base + 0x09;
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


}