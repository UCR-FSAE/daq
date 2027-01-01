#pragma once
#include "SDLogger.h"

// Every record type the SD logger knows about. Written into each log file's
// header so tools/decode_sdlog.py can decode it. Add a row when you add a sensor.
static const SDLogger::TypeInfo kLogTypes[] = {
    {REC_CAR_SPEED,         sizeof(CarSpeedData),       "car_speed",        "<f"},
    {REC_WHEEL_SPEED,       sizeof(WheelSpeedData),     "wheel_speed",      "<8f"},
    {REC_BRAKE_TEMP,        sizeof(BrakeTempData),      "rotor_temp",       "<4f"},
    {REC_SHOCK_LENGTH,      sizeof(ShockPotData),       "shock_pots",       "<4f"},
    {REC_STEERING_ANGLE,    sizeof(SteeringData),       "steer_angle",      "<f"},
    {REC_GPS_LOCATION,      sizeof(GpsLocationData),    "gps_location",     "<l2d"},
    {REC_GPS_SPEED,         sizeof(GpsSpeedData),       "gps_speed",        "<d"},
    {REC_GPS_COURSE,        sizeof(GpsCourseData),      "gps_course",       "<d"},
    {REC_INV_TEMPS1,        sizeof(InvTemps1),          "inv_temps1",       "<4f"},
    {REC_INV_TEMPS3,        sizeof(InvTemps3),          "inv_temps3",       "<4f"},
    {REC_INV_MOTOR_POS,     sizeof(InvMotorPos),        "inv_motor_pos",    "<4f"},
    {REC_INV_CURRENTS,      sizeof(InvCurrents),        "inv_currents",     "<4f"},
    {REC_INV_VOLTAGES,      sizeof(InvVoltages),        "inv_voltages",     "<4f"},
    {REC_INV_INT_VOLTS,     sizeof(InvIntVolts),        "inv_int_volts",    "<4f"},
    {REC_INV_STATES,        sizeof(InvStates),          "inv_states",       "<3B5?"},
    {REC_INV_FAULTS,        sizeof(InvFaults),          "inv_faults",       "<2I"},
    {REC_INV_TORQUE,        sizeof(InvTorque),          "inv_torque",       "<3f"},
    {REC_BMS_CELL_TEMPS,    sizeof(BmsCellTemps),       "bms_cell_temps",   "<3f"},
    // ... //
};

static const uint8_t kNumLogTypes = sizeof(kLogTypes) / sizeof(kLogTypes[0]);

// RecordId, sizeof(_____Data), "quick description", "payload size"
// Payload size is expressed in variables used:
// f = float
// ? = bool
// d = double
// l = long
// B = uint8_t
// I = uint32_t
// can be whatever order you want :)
