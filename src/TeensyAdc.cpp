#include "TeensyAdc.h"
#include "SensorSamples.h"
#include "faults.h"

namespace TeensyAdc {

static uint16_t raw[COUNT] = {};
static uint32_t lastShockMs = 0, lastSteerMs = 0;

// counts -> volts at the pin (3.3 V ref) -> volts at the sensor
static float countsToSensorVolts(uint16_t counts) {
    const float pinV = counts * (ADC_VREF / ADC_MAX_COUNT);
    return pinV / DIVIDER_RATIO;
}

static void readChannel(Channel ch) {
    raw[ch] = (uint16_t)analogRead(PIN[ch]);
}

// Keeps the average rate; after a long loop it skips ahead instead of bursting catch-up samples.
static bool due(uint32_t now_ms, uint32_t& last, uint32_t period) {
    if (now_ms - last < period) return false;
    last = (now_ms - last >= 2 * period) ? now_ms : last + period;
    return true;
}

void begin() {
    analogReadResolution(ADC_BITS);
    analogReadAveraging(ADC_AVERAGING);
    // ~100k pulldown so an unplugged pin reads ~15 counts (isOpen()). analogRead() keeps it: the
    // Teensy 4 core only clears the pad keeper when no pull-up/down is set. If a divider is added,
    // the pulldown is in parallel with its bottom resistor: measure DIVIDER_RATIO with it on.
    for (uint8_t i = 0; i < COUNT; i++) pinMode(PIN[i], INPUT_PULLDOWN);
    lastShockMs = lastSteerMs = current_time_ms;
}

void update(uint32_t now_ms) {
    if (due(now_ms, lastShockMs, SHOCK_PERIOD_MS)) {
        readChannel(SHOCK_FL);
        readChannel(SHOCK_FR);
        for (uint8_t i = 0; i < 2; i++) {
            const Channel ch = (Channel)(SHOCK_FL + i);
            // open -> NAN, so an unplugged pot (~0 V = "full compression") can't pass as real travel
            shockPotSample.data.travelMm[i] = isOpen(ch) ? NAN
                                            : (SHOCK_V_FULL_EXT[i] - countsToSensorVolts(raw[ch])) * SHOCK_MM_PER_V[i];
        }
        shockPotSample.data.travelMm[2] = NAN;   // rear shocks are not on this board
        shockPotSample.data.travelMm[3] = NAN;
        shockPotSample.timestampMs = now_ms;
        shockPotSample.newSample = true;
        last_adc_ms = now_ms;
    }
    if (due(now_ms, lastSteerMs, STEER_PERIOD_MS)) {
        readChannel(STEERING);
        steeringSample.data.angleDeg = isOpen(STEERING) ? NAN
                                     : (countsToSensorVolts(raw[STEERING]) - STEER_V_CENTER) * STEER_DEG_PER_V;
        steeringSample.timestampMs = now_ms;
        steeringSample.newSample = true;
        last_adc_ms = now_ms;
    }
}

uint16_t rawCounts(Channel ch) { return ch < COUNT ? raw[ch] : 0; }
bool     isOpen(Channel ch)    { return ch < COUNT && raw[ch] <= OPEN_RAW_MAX; }

}
