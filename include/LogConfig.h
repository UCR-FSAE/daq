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
    // ... //
};

static const uint8_t kNumLogTypes = sizeof(kLogTypes) / sizeof(kLogTypes[0]);

// RecordId, sizeof(_____Data), "quick description", "payload size"
// Payload size is expressed in variables used:
// f = float
// ? = bool
// d = double
// l = long
// can be whatever order you want :)
