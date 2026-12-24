#include "SensorSamples.h"

// One latest-sample slot per sensor (see SensorSamples.h).
SensorSample<CarSpeedData>  carSpeedSample;
SensorSample<WheelSpeedData>  wheelSpeedSample;
SensorSample<BrakeTempData>  brakeTempSample;
SensorSample<ShockPotData>  shockPotSample;
SensorSample<SteeringData>  steeringSample;
SensorSample<GpsLocationData>  gpsLocationSample;
SensorSample<GpsSpeedData>  gpsSpeedSample;
SensorSample<GpsCourseData>  gpsCourseSample;
// ... //
SensorSample<LoggingRequestData>  loggingRequestSample;
