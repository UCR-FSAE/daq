
#include "WheelSpeed.h"
#include <SensorSamples.h>

namespace WheelSpeed {

namespace {

// ---------------- CONFIGURATION ----------------

constexpr uint8_t PINS[COUNT] = {
    29, 30      // confirm these
};

// Adjust for actual gear tooth counts
constexpr float PULSES_PER_REV[COUNT] = {
    24.0f, 24.0f
};

// Wheel RPM to car speed constants
constexpr float TIRE_DIAMETER_M = 16.0f * 0.0254f;  // 16 inch diam, 0.4064 m
constexpr float RPM_TO_CAR_SPEED = PI * TIRE_DIAMETER_M / 60.0f; // magic constant, use like: rmp * RPM_TO_CAR_SPEED = car speed

// Measurement interval: 20 ms | 50 Hz
constexpr uint32_t UPDATE_US = 20000;

// Switch to multi-pulse averaging at 4 pulses
constexpr uint32_t MULTI_PULSE_THRESHOLD = 4;

// Stop detection
constexpr uint32_t MIN_TIMEOUT_US = 40000;
constexpr uint32_t MAX_TIMEOUT_US = 1000000;

// ---------------- ISR DATA ----------------

volatile uint32_t totals[COUNT] = {};
volatile uint32_t pulseCount[COUNT] = {};
volatile uint32_t firstPulseUs[COUNT] = {};
volatile uint32_t lastPulseUs[COUNT] = {};
volatile uint32_t lastPeriodUs[COUNT] = {};
volatile bool seenPulse[COUNT] = {};

// ---------------- MODULE DATA ----------------

uint32_t lastUpdateUs = 0;

// ---------------- INTERRUPTS ----------------

void handlePulse(uint8_t wheel) {
    uint32_t now = micros();

    if (seenPulse[wheel]) {
        lastPeriodUs[wheel] =
            now - lastPulseUs[wheel];
    } else {
        seenPulse[wheel] = true;
    }

    lastPulseUs[wheel] = now;

    if (pulseCount[wheel] == 0) {
        firstPulseUs[wheel] = now;
    }

    pulseCount[wheel]++;
    ++totals[wheel];
}

void isrFL() { handlePulse(FL); }
void isrFR() { handlePulse(FR); }

} // Anonymous namespace

// pulseCount resets every 20 ms. keep a separate total so the IMU sees single pulses too
PulseTotals pulseTotals() {
    noInterrupts();
    PulseTotals result{totals[FL], totals[FR]};
    interrupts();
    return result;
}

// ---------------- INITIALIZATION ----------------

void begin() {
    for (uint8_t i = 0; i < COUNT; i++) {
        pinMode(PINS[i], INPUT);
    }

    attachInterrupt(
        digitalPinToInterrupt(PINS[FL]),
        isrFL, RISING
    );

    attachInterrupt(
        digitalPinToInterrupt(PINS[FR]),
        isrFR, RISING
    );

    lastUpdateUs = micros();
}

// ---------------- FREQUENCY CALCULATION ----------------

void update(elapsedMillis& daq_time) {
    uint32_t now = micros();

    if ((uint32_t)(now - lastUpdateUs) < UPDATE_US) {
        return;
    }

    uint32_t counts[COUNT];
    uint32_t first[COUNT];
    uint32_t last[COUNT];
    uint32_t period[COUNT];

    // Copy ISR data atomically
    noInterrupts();

    uint32_t sampleUs = micros();

    for (uint8_t i = 0; i < COUNT; i++) {
        counts[i] = pulseCount[i];
        first[i] = firstPulseUs[i];
        last[i] = lastPulseUs[i];
        period[i] = lastPeriodUs[i];

        pulseCount[i] = 0;
    }

    interrupts();

    lastUpdateUs = sampleUs;

    // Process each wheel
    for (uint8_t i = 0; i < COUNT; i++) {
        float hz = 0.0f;

        if (period[i] > 0) {
            uint32_t age = sampleUs - last[i];

            uint64_t timeout =
                (uint64_t)period[i] * 3;

            if (timeout < MIN_TIMEOUT_US)
                timeout = MIN_TIMEOUT_US;

            if (timeout > MAX_TIMEOUT_US)
                timeout = MAX_TIMEOUT_US;

            if (age <= timeout) {

                // Multiple pulse average
                if (counts[i] >= MULTI_PULSE_THRESHOLD) {
                    uint32_t span = last[i] - first[i];

                    if (span > 0) {
                        hz = (counts[i] - 1) *
                             1000000.0f / span;
                    }
                }

                // Single period measurement
                else {
                    hz = 1000000.0f / period[i];
                }
            }
        }

        wheelSpeedSample.data.frequencyHz[i] = hz;

        wheelSpeedSample.data.speedRpm[i] =
            hz * 60.0f / PULSES_PER_REV[i];
    }

    wheelSpeedSample.data.frequencyHz[2] = NAN;
    wheelSpeedSample.data.frequencyHz[3] = NAN;
    wheelSpeedSample.data.speedRpm[2] = NAN;
    wheelSpeedSample.data.speedRpm[3] = NAN;

    wheelSpeedSample.updated = true;
    wheelSpeedSample.timestampMs = daq_time;

    // update car speed as the average of the front wheels * the wheel diameter scaling factor
    carSpeedSample.data.speedMps =
        ((wheelSpeedSample.data.speedRpm[0] + wheelSpeedSample.data.speedRpm[1]) / 2.0) * RPM_TO_CAR_SPEED;

    carSpeedSample.updated = true;
    carSpeedSample.timestampMs = daq_time;
}

} // namespace WheelSpeed
