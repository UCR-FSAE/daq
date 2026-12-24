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

struct PACKING BrakeTempData { float tempC[4]; };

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

struct PACKING VcuStateData {  };

struct PACKING LoggingRequestData { bool log; };

// struct __attribute__((packed)) Faults {};    later :)
