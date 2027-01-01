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
SensorSample<InvTemps1>  invTemps1Sample;
SensorSample<InvTemps3>  invTemps3Sample;
SensorSample<InvMotorPos>  invMotorPosSample;
SensorSample<InvCurrents>  invCurrentsSample;
SensorSample<InvVoltages>  invVoltagesSample;
SensorSample<InvIntVolts>  invIntVoltsSample;
SensorSample<InvStates>  invStatesSample;
SensorSample<InvFaults>  invFaultsSample;
SensorSample<InvTorque>  invTorqueSample;
SensorSample<BmsCellTemps>  bmsCellTempsSample;
// ... //
SensorSample<LoggingRequestData>  loggingRequestSample;
