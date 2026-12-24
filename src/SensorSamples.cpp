#include "SensorSamples.h"

// One latest-sample slot per sensor (see SensorSamples.h).
SensorSample<CarSpeedData>  carSpeedSample;
SensorSample<WheelSpeedData>  wheelSpeedSample;
SensorSample<BrakeTempData>  brakeTempSample;
SensorSample<ShockPotData>  ShockPotSample;
SensorSample<SteeringData>  SteeringSample;
SensorSample<GpsLocationData>  GpsLocationSample;
SensorSample<GpsSpeedData>  GpsSpeedSample;
SensorSample<GpsCourseData>  GpsCourseSample;
SensorSample<CoolingData>  CoolingSample;
// ... //
SensorSample<LoggingRequestData>  LoggingRequestSample;
