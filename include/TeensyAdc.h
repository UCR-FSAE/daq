#pragma once
#include <Arduino.h>

// Teensy 4.1 built-in ADC driver for the front-of-car DAQ (27E board).
// Replaces the ADS8688 on this board: 2 front shock pots + steering pot.
//
// Signal chain: sensor 0-5 V -> 5V->3.3V divider -> Teensy analog pin (3.3 V ref, 12-bit).
// update() is called every loop(); it reads the shocks at SHOCK_RATE_HZ and the
// steering at STEER_RATE_HZ, fills shockPotSample / steeringSample (logged by
// logSensorsToSD()) and sets last_adc_ms (FAULT_ADC_STALE).
namespace TeensyAdc {

enum Channel : uint8_t { SHOCK_FL = 0, SHOCK_FR, STEERING, COUNT };

// ---- pins ----
constexpr uint8_t PIN[COUNT] = {
    24,   // SHOCK_1 = A10 = front left
    25,   // SHOCK_2 = A11 = front right
    26,   // STEERING = A12
};

// ---- sample rates ----
constexpr uint32_t SHOCK_RATE_HZ = 500;
constexpr uint32_t STEER_RATE_HZ = 100;
constexpr uint32_t SHOCK_PERIOD_MS = 1000 / SHOCK_RATE_HZ;   // 2 ms
constexpr uint32_t STEER_PERIOD_MS = 1000 / STEER_RATE_HZ;   // 10 ms

// ---- ADC / divider ----
constexpr uint8_t  ADC_BITS      = 12;
constexpr uint8_t  ADC_AVERAGING = 4;
constexpr float    ADC_MAX_COUNT = (1 << ADC_BITS) - 1;      // 4095
constexpr float    ADC_VREF      = 3.3f;
// pin volts = sensor volts * DIVIDER_RATIO
// TODO: measure with a multimeter (feed a known voltage, compare sensor side vs pin side)
constexpr float    DIVIDER_RATIO = 0.66f;
// A channel is treated as unplugged when its raw reading is <= OPEN_RAW_MAX.
// Bench (INPUT_PULLDOWN, TeensyAdc::begin()): an unplugged pin reads ~15 counts (ADC
// offset/leakage through the ~100k pulldown), so 40 catches unplugged with margin.
// Known limitation: a LowDoller STS at full compression drives the pin to ~0-3 counts, so a
// sensor at ~0 V at the end of its travel can't be told apart from unplugged and logs NAN.
// A pull-up/pull-down toggle check could separate them later.
// Raw counts, not volts, so DIVIDER_RATIO calibration doesn't move the threshold.
// No fault bit yet, just isOpen().
constexpr uint16_t OPEN_RAW_MAX  = 40;

// ---- shocks: LowDoller STS 1/2" x 2", 50.8 mm stroke over 0-5 V ----
// Compression LOWERS the voltage. travel (mm, + = compression) = (V_FULL_EXT - V) * MM_PER_V
// TODO: replace with bench calibration (sensor volts at full extension, mm per volt)
constexpr float SHOCK_V_FULL_EXT[2] = {5.0f, 5.0f};      // FL, FR
constexpr float SHOCK_MM_PER_V[2]   = {10.16f, 10.16f};  // FL, FR (50.8 mm / 5 V nominal)

// ---- steering: Kaz rotary pot, ~248 deg lock to lock, right = positive ----
// deg = (V - STEER_V_CENTER) * STEER_DEG_PER_V
// TODO: calibrate on car (volts with wheels straight, volts at each lock)
constexpr float STEER_V_CENTER  = 2.5f;
constexpr float STEER_DEG_PER_V = 50.0f;

void begin();
void update(uint32_t now_ms);   // non-blocking, call every loop()

// Latest reading per channel (0 until that channel has been read once).
uint16_t rawCounts(Channel ch);
float    sensorVolts(Channel ch);   // volts at the sensor, before the divider
bool     isOpen(Channel ch);        // rawCounts <= OPEN_RAW_MAX -> unplugged / broken wire

}
