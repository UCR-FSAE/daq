#pragma once
#include <stdint.h>
#include <cmath>

// Every interrupt/periodically-sampled sensor exposes one of these
// The driver fills data + timestampMs and sets newSample=true
// The SD logger writes data+timestamp only when newSample is true, then clears it
template <typename T>
struct SensorSample {
    uint32_t timestampMs = 0;  // from the shared elapsedMillis current_time_ms (main.cpp)
    T data{};  // logged units (mps, degC, g, ...)
    volatile bool updated = false;
};

// Record IDs (keep in sync with tools/decode_sdlog.py and the file header table(in include/LogConfig.h))
enum RecordId : uint8_t {
    REC_PAD = 0,
    REC_CAR_SPEED,
    REC_WHEEL_SPEED,
    REC_BRAKE_TEMP,
    REC_SHOCK_LENGTH,
    REC_STEERING_ANGLE,
    REC_GPS_LOCATION,
    REC_GPS_SPEED,
    REC_GPS_COURSE,
    REC_INV_TEMPS1,
    REC_INV_TEMPS3,
    REC_INV_MOTOR_POS,
    REC_INV_CURRENTS,
    REC_INV_VOLTAGES,
    REC_INV_INT_VOLTS,
    REC_INV_STATES,
    REC_INV_FAULTS,
    REC_INV_TORQUE,
    REC_BMS_CELL_TEMPS,
    // ... //
};

// SD logging python code expects a very specific size for all these
// data values that we need to enter (in include/LogConfig.h) so we add
// __attribute__((packed)) to make sure the compiler doesn't pad vals
#define PACKING __attribute__((packed))

// --------------- Data types --------------------------------
struct PACKING CarSpeedData { float speedMps; };
struct PACKING WheelSpeedData { float frequencyHz[4], speedRpm[4]; };

// struct __attribute__((packed)) ImuData { float ax, ay, az, gx, gy, gz; };  Need to see if this is CAN or not

struct PACKING BrakeTempData { float tempC[4] = {NAN, NAN, NAN, NAN}; };  // rotor temps from the IR sensors; NAN = no data

struct PACKING ShockPotData { float travelMm[4]; };
struct PACKING SteeringData { float angleDeg; };

struct PACKING GpsLocationData { long ageMs; double latDeg, lonDeg; };
struct PACKING GpsSpeedData { double speedMps; };
struct PACKING GpsCourseData { double courseDeg; };

struct PACKING CoolingData { float flowLpm, tempC[2]; };

struct PACKING BmsTempData {  };
struct PACKING BmsPackData {  };
struct PACKING BmsSOCData {  };
struct PACKING BmsFaultData {  };

// struct PACKING InverterData {  };

// ---------------------
// CAN: inverter, BMS
// ---------------------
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

// Inverter state, 0x0AA byte 2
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

// Temp1, 0x0A0 
struct PACKING InvTemps1 {
    float igbt_a_c           = NAN;
    float igbt_b_c           = NAN;
    float igbt_c_c           = NAN;
    float gate_driver_c      = NAN;
};

// Temp3 & Torque Shudder, 0x0A2
struct PACKING InvTemps3 {
    float rtd4_c             = NAN;
    float rtd5_c             = NAN;
    float motor_c            = NAN;
    float shudder_torque_nm  = NAN;
};

// Motor Pos Info, 0x0A5
struct PACKING InvMotorPos {
    float angle_deg          = NAN;
    float speed_rpm          = NAN;
    float elec_freq_hz       = NAN;
    float delta_resolver_deg = NAN;
};

// Current Info, 0x0A6
struct PACKING InvCurrents {
    float phase_a_a          = NAN;
    float phase_b_a          = NAN;
    float phase_c_a          = NAN;
    float dc_bus_a           = NAN;
};

// Voltage Info, 0x0A7
struct PACKING InvVoltages {
    float dc_bus_v           = NAN;
    float output_v           = NAN;
    float vab_vd_v           = NAN;
    float vbc_vq_v           = NAN;
};

// Internal Volts, 0x0A9
struct PACKING InvIntVolts {
    float ref_1v5_v          = NAN;
    float ref_2v5_v          = NAN;
    float ref_5v0_v          = NAN;
    float lv_12v_v           = NAN;
};

// Internal States, 0x0AA
struct PACKING InvStates {
    InvVsmState vsm_state       = InvVsmState::Unknown;
    InvState    inverter_state  = InvState::Unknown;
    uint8_t     relay_bits      = 0;
    bool        enabled         = false;
    bool        enable_lockout  = true;
    bool        direction_fwd   = false;
    bool        bms_active      = false;
    bool        bms_limiting    = false;
};

// Fault Codes, 0x0AB
struct PACKING InvFaults {
    uint32_t post = 0;
    uint32_t run  = 0;
};

// Torque & Timer Information, 0x0AC
struct PACKING InvTorque {
    float cmd_nm      = NAN;
    float feedback_nm = NAN;
    float uptime_s    = NAN;
};

// Cell temperatures (max/min/avg), 0x60D
struct PACKING BmsCellTemps {
    float max_c = NAN;
    float min_c = NAN;
    float avg_c = NAN;
};

struct PACKING VcuStateData {  };

struct PACKING LoggingRequestData { bool log = false; };

// struct __attribute__((packed)) Faults {};    later :)
