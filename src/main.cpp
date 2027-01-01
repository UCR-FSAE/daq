#include <elapsedMillis.h>

#include "SDLogger.h"
#include "SensorSamples.h"

#include "can_manager.h"

#include "GPS.h"
#include "WheelSpeed.h"
#ifdef DAQ_EXTERNAL_IMU
#include "IMU.h"
#endif
#include "TeensyAdc.h"
// Update "DAQ DOC" for correct peripheral PNs
// See "VCU Pinouts" google sheet for pinouts

// current_time_ms is always an up-to-date variable storing the elapsed time since startup in milliseconds
elapsedMillis current_time_ms;

void setup() {
  // serial debugging
  Serial.begin(115200);

  // sensor reading
  TeensyAdc::begin();
  WheelSpeed::begin();
#ifdef DAQ_EXTERNAL_IMU
  if (!IMU::begin()) Serial.println("IMU init failed");
#endif
  gps::gpsInit();

  // can reading/writing
  can_mgr.begin();

  // sd card writing
  if (!SDLogger::begin()) Serial.println("SD init failed");
}

void loop() {
  // collect data (see include/SensorSample.h "data types" section for full list of data/variables collected)
  can_mgr.update(current_time_ms);
  TeensyAdc::update(current_time_ms);
  gps::update(current_time_ms);
  WheelSpeed::update(current_time_ms);
#ifdef DAQ_EXTERNAL_IMU
  const uint32_t previousZeroCount = IMU::getDiagnostics().zero_count;
  if (IMU::update() && IMU::getDiagnostics().zero_count != previousZeroCount) {
    Serial.println("IMU zero complete");
  }
#endif

  // write to sd card
  if (loggingRequestSample.data.log) {
  // writes only if flag set, then clears
    SDLogger::logIfNew(REC_CAR_SPEED,  carSpeedSample);
    SDLogger::logIfNew(REC_WHEEL_SPEED,  wheelSpeedSample);
    SDLogger::logIfNew(REC_BRAKE_TEMP,  brakeTempSample);
    SDLogger::logIfNew(REC_SHOCK_LENGTH,  shockPotSample);
    SDLogger::logIfNew(REC_STEERING_ANGLE,  steeringSample);
    SDLogger::logIfNew(REC_GPS_LOCATION,  gpsLocationSample);
    SDLogger::logIfNew(REC_GPS_SPEED,  gpsSpeedSample);
    SDLogger::logIfNew(REC_GPS_COURSE,  gpsCourseSample);
    SDLogger::logIfNew(REC_INV_TEMPS1,  invTemps1Sample);
    SDLogger::logIfNew(REC_INV_TEMPS3,  invTemps3Sample);
    SDLogger::logIfNew(REC_INV_MOTOR_POS,  invMotorPosSample);
    SDLogger::logIfNew(REC_INV_CURRENTS,  invCurrentsSample);
    SDLogger::logIfNew(REC_INV_VOLTAGES,  invVoltagesSample);
    SDLogger::logIfNew(REC_INV_INT_VOLTS,  invIntVoltsSample);
    SDLogger::logIfNew(REC_INV_STATES,  invStatesSample);
    SDLogger::logIfNew(REC_INV_FAULTS,  invFaultsSample);
    SDLogger::logIfNew(REC_INV_TORQUE,  invTorqueSample);
    SDLogger::logIfNew(REC_BMS_CELL_TEMPS,  bmsCellTempsSample);
    // ... //

    SDLogger::service();  // one sector write if card isn't busy
  }
}
