#pragma once

#include <math.h>
#include <stdint.h>

namespace IMU {

// wait for both front wheels to stop, then average about 1 second of data at 100 Hz
constexpr uint32_t STOP_TIME_US = 1000000;
constexpr uint32_t MAX_SAMPLE_GAP_US = 50000;
constexpr uint16_t ZERO_SAMPLES = 100;

// at rest the accel should read ~1g regardless of how the board is mounted
constexpr float MIN_ACCEL_MG = 900.0f;
constexpr float MAX_ACCEL_MG = 1100.0f;
constexpr float MAX_GYRO_DPS = 3.0f;

// max change from the running average on any one axis
constexpr float ACCEL_TOLERANCE_MG = 25.0f;
constexpr float GYRO_TOLERANCE_DPS = 0.75f;

class StopZero {
public:
    uint32_t calibrations = 0;
    uint16_t samples = 0;

    void update(uint32_t nowUs, uint32_t left, uint32_t right,
                float accel[3], float gyro[3]) {
        if (stopped(nowUs, left, right)) {
            collectSample(accel, gyro);
        }

        // keep using the last good zero while the car is moving or we're averaging
        for (int i = 0; i < 3; ++i) {
            accel[i] -= _accelOffset[i];
            gyro[i] -= _gyroOffset[i];
        }
    }

    void discard() {
        samples = 0;
    }

private:
    uint32_t _lastSampleUs = 0;
    uint32_t _stopStartUs = 0;
    uint32_t _lastLeft = 0, _lastRight = 0;
    uint32_t _leftAtZero = 0, _rightAtZero = 0;

    float _avgAccel[3] = {}, _avgGyro[3] = {};
    float _accelOffset[3] = {}, _gyroOffset[3] = {};

    bool stopped(uint32_t nowUs, uint32_t left, uint32_t right) {
        const bool wheelMoved = left != _lastLeft || right != _lastRight;
        const bool missedSamples = nowUs - _lastSampleUs > MAX_SAMPLE_GAP_US;
        _lastLeft = left;
        _lastRight = right;
        _lastSampleUs = nowUs;

        // even one hall pulse restarts the timer
        if (wheelMoved || missedSamples) {
            _stopStartUs = nowUs;
            discard();
            return false;
        }

        // both sensors need to pulse after startup and between zeros
        if (left == _leftAtZero || right == _rightAtZero) {
            return false;
        }
        return nowUs - _stopStartUs >= STOP_TIME_US;
    }

    bool stable(const float accel[3], const float gyro[3]) const {
        float accelSquared = 0;
        float gyroSquared = 0;
        for (int i = 0; i < 3; ++i) {
            accelSquared += accel[i] * accel[i];
            gyroSquared += gyro[i] * gyro[i];

            // first sample sets the average
            if (samples == 0) continue;
            if (fabsf(accel[i] - _avgAccel[i]) > ACCEL_TOLERANCE_MG ||
                fabsf(gyro[i] - _avgGyro[i]) > GYRO_TOLERANCE_DPS) {
                return false;
            }
        }

        return accelSquared >= MIN_ACCEL_MG * MIN_ACCEL_MG &&
               accelSquared <= MAX_ACCEL_MG * MAX_ACCEL_MG &&
               gyroSquared <= MAX_GYRO_DPS * MAX_GYRO_DPS;
    }

    void collectSample(const float accel[3], const float gyro[3]) {
        // wheels can be stopped while the car is still rocking
        if (!stable(accel, gyro)) {
            discard();
            return;
        }

        ++samples;
        for (int i = 0; i < 3; ++i) {
            _avgAccel[i] += (accel[i] - _avgAccel[i]) / samples;
            _avgGyro[i] += (gyro[i] - _avgGyro[i]) / samples;
        }
        if (samples < ZERO_SAMPLES) return;

        // this also zeros out gravity at the current angle of the car
        for (int i = 0; i < 3; ++i) {
            _accelOffset[i] = _avgAccel[i];
            _gyroOffset[i] = _avgGyro[i];
        }
        _leftAtZero = _lastLeft;
        _rightAtZero = _lastRight;
        ++calibrations;
        samples = 0;
    }
};

} // namespace IMU
