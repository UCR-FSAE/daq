#pragma once
#include <Arduino.h>

// Teensy 4.1 built-in ADC for the front-of-car DAQ (27E board): 2 front shock pots + steering pot.
// update() (every loop) fills shockPotSample / steeringSample and sets last_adc_ms (FAULT_ADC_STALE).
// The 27E Rev1 has NO 5V->3.3V divider: DIVIDER_RATIO is a placeholder until the hardware is decided.
// on the 27E, pins 24/25 are SHOCK_1/SHOCK_2 (Wire2 there makes them read ~4095) and the IMU's I2C 
// isn't routed (only INT -> pin 5). 
namespace TeensyAdc {

enum Channel : uint8_t { SHOCK_FL = 0, SHOCK_FR, STEERING, COUNT };

constexpr uint8_t PIN[COUNT] = {
    24,   // SHOCK_1 = A10 = front left
    25,   // SHOCK_2 = A11 = front right
    26,   // STEERING = A12
};

constexpr uint32_t SHOCK_RATE_HZ = 500;
constexpr uint32_t STEER_RATE_HZ = 100;
constexpr uint32_t SHOCK_PERIOD_MS = 1000 / SHOCK_RATE_HZ;   // 2 ms
constexpr uint32_t STEER_PERIOD_MS = 1000 / STEER_RATE_HZ;   // 10 ms

constexpr uint8_t  ADC_BITS      = 12;
constexpr uint8_t  ADC_AVERAGING = 4;
constexpr float    ADC_MAX_COUNT = (1 << ADC_BITS) - 1;      // 4095
constexpr float    ADC_VREF      = 3.3f;
// pin volts = sensor volts * DIVIDER_RATIO. TODO: placeholder until the divider hardware is decided.
constexpr float    DIVIDER_RATIO = 0.66f;
// Open (unplugged) when raw <= OPEN_RAW_MAX: with INPUT_PULLDOWN an unplugged pin reads ~15 counts.
// A sensor at ~0 V at full travel (LowDoller at full compression: ~0-3 counts) also reads open -> NAN.
constexpr uint16_t OPEN_RAW_MAX  = 40;

// Shocks: LowDoller STS, 50.8 mm stroke over 0-5 V, compression LOWERS the voltage.
// travel mm (+ = compression) = (V_FULL_EXT - V) * MM_PER_V. TODO: placeholders, bench-calibrate.
constexpr float SHOCK_V_FULL_EXT[2] = {5.0f, 5.0f};      // FL, FR
constexpr float SHOCK_MM_PER_V[2]   = {10.16f, 10.16f};  // FL, FR (50.8 mm / 5 V nominal)

// Steering: Kaz rotary pot, ~248 deg lock to lock, right = positive.
// deg = (V - STEER_V_CENTER) * STEER_DEG_PER_V. TODO: placeholders, calibrate on car.
constexpr float STEER_V_CENTER  = 2.5f;
constexpr float STEER_DEG_PER_V = 50.0f;

void     begin();
void     update(uint32_t now_ms);   // non-blocking, call every loop()
uint16_t rawCounts(Channel ch);     // latest reading (0 before the first read)
bool     isOpen(Channel ch);        // rawCounts <= OPEN_RAW_MAX

}
