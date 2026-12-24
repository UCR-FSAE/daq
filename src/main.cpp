
#include <Arduino.h>
#include "GPS.h"
#include "WheelSpeed.h"
#include <elapsedMillis.h>
#include "SensorSamples.h"
#include "can_manager.h"
#include "TeensyAdc.h"
// See "DAQ DOC" for peripheral PNs
// See "VCU Pinouts" google sheet for pinouts

// current_time_ms is always an up-to-date variable storing the elapsed time since startup in milliseconds
// USE CURRENT_TIME_MS FOR INTERUPT TIMESTAMPS AND DATA SENDING RATES
elapsedMillis current_time_ms;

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
  WheelSpeed::begin(); // ^^^ uses the four digital pins above ^^^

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
  
  gps::gpsInit();

  // SD card logger (new boot number, rolling 64 MB parts)
  if (!sdLoggerBegin()) Serial.println("SD init failed");

  TeensyAdc::begin();
  
  can_mgr.begin();
}

void loop() {
    if (WheelSpeed::update()) {
        const auto& ws = WheelSpeed::getData();
    } 
  // put your main code here, to run repeatedly:

  // collect adc data (2x front shock pots @ 500 Hz, steering pot @ 100 Hz)
  TeensyAdc::update(current_time_ms);

  // collect can data (see can_signals.h for accessable data)
  can_mgr.update(current_time_ms);
  
  // collect gps data (lat, lon, speed, time)
  if (gps::update()) {
    const auto& gps_data = gps::getData();
    const auto& gps_updates = gps::getUpdates();
    // example implementation for yall
    if (gps_updates.age) Serial.println(gps_data.age);
    if (gps_updates.lat) Serial.println(gps_data.lat);
    if (gps_updates.lon) Serial.println(gps_data.lon);
    if (gps_updates.speed) Serial.println(gps_data.speed);
    if (gps_updates.course) Serial.println(gps_data.course);
  }

  // collect IMU data (longitudinal, lateral, & vertical accel as well as roll pitch & yaw rate)

  // write speed to CAN

  // write to sd card
  logSensorsToSD();
}
