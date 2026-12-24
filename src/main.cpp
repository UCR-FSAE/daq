#include <elapsedMillis.h>
#include "GPS.h"
#include "WheelSpeed.h"
#include "SensorSamples.h"
#include "can_manager.h"
#include "TeensyAdc.h"
// See "DAQ DOC" for peripheral PNs
// See "VCU Pinouts" google sheet for pinouts

// current_time_ms is always an up-to-date variable storing the elapsed time since startup in milliseconds
elapsedMillis current_time_ms;

void setup() {
  // serial writing
  Serial.begin(115200);

  // sensor reading
  TeensyAdc::begin();
  WheelSpeed::begin();
  gps::gpsInit();

  // can reading/writing
  can_mgr.begin();

  // sd card writing
  if (!sdLoggerBegin()) Serial.println("SD init failed");
}

void loop() {
  // collect CAN data (see can_signals.h for accessable data)
  can_mgr.update(current_time_ms);

  // collect adc data (2x front shock pots @ 500 Hz, steering pot @ 100 Hz)
  TeensyAdc::update(current_time_ms);
  
  // collect gps data (lat, lon, speed, time)
  gps::update(current_time_ms);

  // collect IMU data (longitudinal, lateral, & vertical accel as well as roll pitch & yaw rate)

  // collect wheel speed data
  WheelSpeed::update();

  // write to sd card
  logSensorsToSD();
}
