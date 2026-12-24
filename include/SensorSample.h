#pragma once

// Every interrupt/periodically-sampled sensor exposes one of these
// The driver fills data + timestampMs and sets newSample=true
// The SD logger writes data+timestamp only when newSample is true, then clears it
template <typename T>
struct SensorSample {
    uint32_t timestampMs = 0;  // from the shared elapsedMillis current_time_ms (main.cpp)
    T data{};  // logged units (mps, degC, g, ...)
    volatile bool updated = false;
};

// Record IDs (keep in sync with tools/decode_sdlog.py and the file header table)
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
    REC_COOLING_DATA
};

// --------------- Data types --------------------------------
struct CarSpeedData { float speedMps; };
struct WheelSpeedData { float frequencyHz[4], speedRpm[4]; };

// struct ImuData { float ax, ay, az, gx, gy, gz; };  Need to see if this is CAN or not

struct BrakeTempData { float tempC[4]; };

struct ShockPotData { float travelMm[4]; };
struct SteeringData { float angleDeg; };

struct GpsLocationData { long ageMs; double latDeg, lonDeg; };
struct GpsSpeedData { double speedMps; };
struct GpsCourseData { double courseDeg; };

struct CoolingData { float flowLpm, tempC[2]; };

struct BmsTempData {  };
struct BmsPackData {  };
struct BmsSOCData {  };
struct BmsFaultData {  };

struct InverterData {  };

struct VcuStateData {  };

struct LoggingRequestData { bool log; };

// struct Faults {};    later :)
