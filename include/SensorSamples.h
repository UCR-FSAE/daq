#pragma once
#include <elapsedMillis.h>
#include "SensorSample.h"

// Shared clock defined in main.cpp. Use it for every sensor timestamp.
extern elapsedMillis current_time_ms;

// One latest-sample slot per sensor. Each peripheral's .h/.cpp fills its slot
// (data + timestampMs = current_time_ms, then newSample = true).
// main.cpp's "write to sd card" step logs a slot only when its flag is set.
extern SensorSample<CarSpeedData>  carSpeedSample;
extern SensorSample<WheelSpeedData>  wheelSpeedSample;
extern SensorSample<BrakeTempData>  brakeTempSample;
extern SensorSample<ShockPotData>  shockPotSample;
extern SensorSample<SteeringData>  steeringSample;
extern SensorSample<GpsLocationData>  gpsLocationSample;
extern SensorSample<GpsSpeedData>  gpsSpeedSample;
extern SensorSample<GpsCourseData>  gpsCourseSample;
extern SensorSample<InvTemps1>  invTemps1Sample;
extern SensorSample<InvTemps3>  invTemps3Sample;
extern SensorSample<InvMotorPos>  invMotorPosSample;
extern SensorSample<InvCurrents>  invCurrentsSample;
extern SensorSample<InvVoltages>  invVoltagesSample;
extern SensorSample<InvIntVolts>  invIntVoltsSample;
extern SensorSample<InvStates>  invStatesSample;
extern SensorSample<InvFaults>  invFaultsSample;
extern SensorSample<InvTorque>  invTorqueSample;
extern SensorSample<BmsCellTemps>  bmsCellTempsSample;
// ... //
extern SensorSample<LoggingRequestData>  loggingRequestSample;
