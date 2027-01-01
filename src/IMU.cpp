#include "IMU.h"
#include "WheelSpeed.h"
#include "StopZero.h"

#include <ICM_20948.h>
#include <Wire.h>

namespace IMU {

namespace {

// Teensy 4.1 IMU I2C pinout: SDA 18, SCL 19 (Wire).
constexpr uint8_t SDA_PIN = 18;
constexpr uint8_t SCL_PIN = 19;
constexpr bool I2C_AD0_HIGH = true; // Address 0x69; false selects 0x68.

constexpr uint16_t SAMPLE_RATE_HZ = 100;
constexpr uint32_t POLL_INTERVAL_US = 5000;
constexpr float MG_TO_M_S2 = 0.00980665f;
constexpr float DEGREES_TO_RADIANS = 0.017453292519943295f;
constexpr uint8_t EXPECTED_WHO_AM_I = 0xEA;
constexpr uint8_t ACC_GYRO_MASK =
    ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr;

// Identity until the board's physical mounting orientation is verified.
constexpr float SENSOR_TO_VEHICLE[3][3] = {
    {1.0f, 0.0f, 0.0f},
    {0.0f, 1.0f, 0.0f},
    {0.0f, 0.0f, 1.0f},
};

ICM_20948_I2C sensor;
StopZero zero;
Measurement data = {};
Diagnostics diagnostics = {};
uint32_t lastPollUs = 0;

bool configureSensor() {
    if (sensor.setSampleMode(ACC_GYRO_MASK,
                             ICM_20948_Sample_Mode_Continuous) !=
        ICM_20948_Stat_Ok) {
        return false;
    }

    ICM_20948_fss_t fullScale;
    fullScale.a = gpm2;
    fullScale.g = dps250;
    if (sensor.setFullScale(ACC_GYRO_MASK, fullScale) != ICM_20948_Stat_Ok) {
        return false;
    }

    ICM_20948_dlpcfg_t filterConfig;
    filterConfig.a = acc_d23bw9_n34bw4;
    filterConfig.g = gyr_d23bw9_n35bw9;

    if (sensor.setDLPFcfg(ACC_GYRO_MASK, filterConfig) != ICM_20948_Stat_Ok ||
        sensor.enableDLPF(ACC_GYRO_MASK, true) != ICM_20948_Stat_Ok) {
        return false;
    }

    // With DLPF enabled, accel and gyro use nominal 1125 Hz and 1100 Hz base
    // rates. A divider of 10 produces approximately 102 Hz accel and 100 Hz
    // gyro. The library uses separate divider fields for the two sensors.
    constexpr uint16_t accelDivider = (1125 / SAMPLE_RATE_HZ) - 1;
    constexpr uint8_t gyroDivider = (1100 / SAMPLE_RATE_HZ) - 1;
    ICM_20948_smplrt_t sampleRate;
    sampleRate.a = accelDivider;
    sampleRate.g = gyroDivider;
    if (sensor.setSampleRate(ACC_GYRO_MASK, sampleRate) != ICM_20948_Stat_Ok) {
        return false;
    }

    return true;
}

// ignore the partial average if the IMU drops a reading
void communicationError() {
    zero.discard();
    diagnostics.zero_samples = 0;
    diagnostics.sample_valid = false;
    ++diagnostics.communication_errors;
}

}

bool begin() {
    zero = StopZero{};
    diagnostics.zero_count = 0;
    diagnostics.zero_samples = 0;
    diagnostics.sample_valid = false;
    diagnostics.initialized = false;

    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(400000);

    if (sensor.begin(Wire, I2C_AD0_HIGH) != ICM_20948_Stat_Ok ||
        sensor.getWhoAmI() != EXPECTED_WHO_AM_I || !configureSensor()) {
        communicationError();
        return false;
    }

    diagnostics.initialized = true;
    lastPollUs = micros() - POLL_INTERVAL_US;
    return true;
}

bool update() {
    if (!diagnostics.initialized) return false;

    const uint32_t nowUs = micros();
    if (nowUs - lastPollUs < POLL_INTERVAL_US) return false;
    lastPollUs = nowUs;

    // polling faster than the IMU updates is normal
    if (!sensor.dataReady()) {
        if (sensor.status != ICM_20948_Stat_NoData) communicationError();
        return false;
    }

    sensor.getAGMT();
    if (sensor.status != ICM_20948_Stat_Ok) {
        communicationError();
        return false;
    }

    const float rawAccel[3] = {sensor.accX(), sensor.accY(), sensor.accZ()};
    const float rawGyro[3] = {sensor.gyrX(), sensor.gyrY(), sensor.gyrZ()};
    float vehicleAccel[3] = {};
    float vehicleGyro[3] = {};
    for (uint8_t row = 0; row < 3; ++row) {
        for (uint8_t column = 0; column < 3; ++column) {
            vehicleAccel[row] += SENSOR_TO_VEHICLE[row][column] * rawAccel[column];
            vehicleGyro[row] += SENSOR_TO_VEHICLE[row][column] * rawGyro[column];
        }
    }

    // zero in mg and deg/s before converting to m/s^2 and rad/s
    const auto pulses = WheelSpeed::pulseTotals();
    data.timestamp_us = micros();
    zero.update(data.timestamp_us, pulses.left, pulses.right, vehicleAccel, vehicleGyro);
    diagnostics.zero_count = zero.calibrations;
    diagnostics.zero_samples = zero.samples;

    data.accel_x = vehicleAccel[0] * MG_TO_M_S2;
    data.accel_y = vehicleAccel[1] * MG_TO_M_S2;
    data.accel_z = vehicleAccel[2] * MG_TO_M_S2;
    data.gyro_x = vehicleGyro[0] * DEGREES_TO_RADIANS;
    data.gyro_y = vehicleGyro[1] * DEGREES_TO_RADIANS;
    data.gyro_z = vehicleGyro[2] * DEGREES_TO_RADIANS;

    // keep the original sensor readings for comparison
    data.raw_accel_x_mg = rawAccel[0];
    data.raw_accel_y_mg = rawAccel[1];
    data.raw_accel_z_mg = rawAccel[2];
    data.raw_gyro_x_dps = rawGyro[0];
    data.raw_gyro_y_dps = rawGyro[1];
    data.raw_gyro_z_dps = rawGyro[2];
    diagnostics.sample_valid = true;

    return true;
}

const Measurement& getData() {
    return data;
}

const Diagnostics& getDiagnostics() {
    return diagnostics;
}

}
