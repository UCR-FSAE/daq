#include <Arduino.h>
#include <elapsedMillis.h>
#include "SensorSamples.h"
#include "faults.h"
#include "GPS.h"
#include "WheelSpeed.h"
// See "DAQ DOC" for peripheral PNs
// See "VCU Pinouts" google sheet for pinouts

// current_time_ms is always an up-to-date variable storing the elapsed time since startup in milliseconds
// USE CURRENT_TIME_MS FOR INTERUPT TIMESTAMPS AND DATA SENDING RATES
elapsedMillis current_time_ms;

// ---- wheel speed -> car speed ----
// Hoosier 16.0 x 7.5-10, nominal unloaded diameter; calibrate later against GPS speed
constexpr float TIRE_DIAMETER_M = 16.0f * 0.0254f;  // 0.4064 m
// Wheels that are actually wired (FL, FR, RL, RR). Car speed = average of the active ones.
constexpr bool WHEEL_ACTIVE[WheelSpeed::COUNT] = {true, false, false, false};
float wheel_speed_mps[WheelSpeed::COUNT] = {};  // per-wheel speed, updated every 20 ms

void setup() {
  // put your setup code here, to run once:
  // CAN RX and TX Pinouts
  // constexpr uint8_t TEENSY_RX_PIN =     23;
  // constexpr uint8_t TEENSY_TX_PIN =     22;

  // i2c pins
  // constexpr uint8_t SCL_IMU_PIN =       24;
  // constexpr uint8_t SDA_IMU_PIN =       25;
  // constexpr uint8_t INT_INU_PIN =       5;
  // constexpr uint8_t SCL_THERM_PIN =     19;
  // constexpr uint8_t SDA_THERM_PIN =     18;

  // GPS pins
  // constexpr uint8_t GPS_TX_PIN =        35;
  // constexpr uint8_t GPS_RX_PIN =        34;

  // digital pins
  // constexpr uint8_t DIG1_PIN =          29;
  // constexpr uint8_t DIG2_PIN =          30;
  // constexpr uint8_t DIG3_PIN =          31;
  // constexpr uint8_t DIG4_PIN =          32;

  // TELEM pins
  // constexpr uint8_t TELEM_RX_PIN =      7;
  // constexpr uint8_t TELEM_TX_PIN =      8;

  // ADC SPI pins
  // constexpr uint8_t ADC_SCLK_PIN =      13;
  // constexpr uint8_t ADC_SDI_PIN =       11; // MOSI
  // constexpr uint8_t ADC_SDO_PIN =       12; // MISO
  // constexpr uint8_t CS_PIN =            10;
  // constexpr uint8_t RST_PIN =           1;

  // serial writing
  Serial.begin(115200);

  // GPS on Serial8 (RX8 = pin 34, TX8 = pin 35)
  gps::gpsInit();

  // wheel speed: 4 hall sensors via DIG1-DIG4 buffers (pins 29-32), interrupt driven
  WheelSpeed::begin();

  // SD card logger (new boot number, rolling 64 MB parts)
  if (!sdLoggerBegin()) Serial.println("SD init failed");
}

void loop() {
  // put your main code here, to run repeatedly:

  // collect adc data (4x shock pots, 1x steering pot, 1x flow meter)

  // collect thermistor data (4x brake pad temps, 2x coolant temps)

  // collect wheel speed data (4x hall sensors, recomputes hz/rpm every 20 ms)
  if (WheelSpeed::update()) {
    const WheelSpeed::Measurement& w = WheelSpeed::getData();
    float sum = 0.0f;
    uint8_t active = 0;
    for (uint8_t i = 0; i < WheelSpeed::COUNT; i++) {
      wheel_speed_mps[i] = w.rpm[i] * PI * TIRE_DIAMETER_M / 60.0f;
      if (WHEEL_ACTIVE[i]) { sum += wheel_speed_mps[i]; active++; }
    }
    if (active > 0) {
      carSpeedSample.data.speedMps = sum / active;
      carSpeedSample.timestampMs = current_time_ms;
      carSpeedSample.newSample = true;  // logSensorsToSD() logs it, then clears the flag
    }
  }

  // ---- DEBUG wheel speed - delete after testing (prints every 500 ms) ----
  {
    static uint32_t last_wheel_debug_ms = 0;
    if (current_time_ms - last_wheel_debug_ms >= 500) {
      last_wheel_debug_ms = current_time_ms;
      const WheelSpeed::Measurement& w = WheelSpeed::getData();
      Serial.printf("WHEEL hz FL=%.1f FR=%.1f RL=%.1f RR=%.1f | rpm FL=%.0f FR=%.0f RL=%.0f RR=%.0f"
                    " | m/s FL=%.2f FR=%.2f RL=%.2f RR=%.2f | car %.2f m/s %.1f km/h\n",
                    w.frequencyHz[WheelSpeed::FL], w.frequencyHz[WheelSpeed::FR],
                    w.frequencyHz[WheelSpeed::RL], w.frequencyHz[WheelSpeed::RR],
                    w.rpm[WheelSpeed::FL], w.rpm[WheelSpeed::FR],
                    w.rpm[WheelSpeed::RL], w.rpm[WheelSpeed::RR],
                    wheel_speed_mps[WheelSpeed::FL], wheel_speed_mps[WheelSpeed::FR],
                    wheel_speed_mps[WheelSpeed::RL], wheel_speed_mps[WheelSpeed::RR],
                    carSpeedSample.data.speedMps, carSpeedSample.data.speedMps * 3.6f);
    }
  }
  // ---- end DEBUG wheel speed ----

  // collect can data (CAN lol, im not writing allat)
  
  // collect gps data (speed, time)
  // last_gps_ms = time of the last VALID fix (not last byte received); drives GPS_STALE + STATUS gps=
  if (gps::update() && gps::getUpdates().lat) {
    last_gps_ms = current_time_ms;
  }

  // ---- DEBUG - delete after testing (1 Hz GPS diagnostics) ----
  {
    extern TinyGPSPlus NEO_M8N;  // defined in GPS.cpp
    static uint32_t last_gps_debug_ms = 0;
    if (current_time_ms - last_gps_debug_ms >= 1000) {
      last_gps_debug_ms = current_time_ms;
      Serial8.print("$TEST\r\n");  // LOOPBACK TEST - delete after (jumper pin 35 -> 34, chars should rise ~7/s)
      Serial.printf("GPSDBG chars=%lu ok=%lu bad=%lu sats=%lu fix=%s\n",
                    (unsigned long)NEO_M8N.charsProcessed(),
                    (unsigned long)NEO_M8N.passedChecksum(),
                    (unsigned long)NEO_M8N.failedChecksum(),
                    (unsigned long)NEO_M8N.satellites.value(),
                    NEO_M8N.location.isValid() ? "yes" : "no");
    }
  }
  // ---- end DEBUG ----

  // collect IMU data (longitudinal, lateral, & vertical accel as well as roll pitch & yaw rate)

  // write to telemetry

  // write to sd card
  logSensorsToSD();

  // check for faults + run their actions (keep this at the end of loop)
  checkFaults(current_time_ms);
}
