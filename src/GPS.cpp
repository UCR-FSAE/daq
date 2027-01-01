#include <GPS.h>
#include <SensorSamples.h>
#include <TinyGPS++.h>

TinyGPSPlus NEO_M8N;

void gps::gpsInit() {
  // Adding size to the gps serial buffer in case other code (ie sd card) stalls
  static uint8_t gpsExtra[2048];
  GPS_SERIAL.addMemoryForRead(gpsExtra, sizeof(gpsExtra));

  GPS_SERIAL.begin(GPS_BAUD);
}

void gps::update(elapsedMillis& daq_time) {
  bool updated = false;

  while(GPS_SERIAL.available()) {  // technically non-blocking because buffer is fixed at 2048, need to make sure this doesn't cause issues
    if (NEO_M8N.encode((char)GPS_SERIAL.read())){
      updated = true;
    }
  }

  if (!updated) return;

  if (NEO_M8N.location.isValid() && NEO_M8N.location.isUpdated()) {
    gpsLocationSample.data.ageMs = NEO_M8N.location.age();
    gpsLocationSample.data.latDeg = NEO_M8N.location.lat();
    gpsLocationSample.data.lonDeg = NEO_M8N.location.lng();

    gpsLocationSample.updated = true;
    gpsLocationSample.timestampMs = daq_time;
  } 

  if (NEO_M8N.speed.isValid() && NEO_M8N.speed.isUpdated()) {
    gpsSpeedSample.data.speedMps = NEO_M8N.speed.mps();
    gpsSpeedSample.updated = true;
    gpsSpeedSample.timestampMs = daq_time;
  } 

  if (NEO_M8N.course.isValid() && NEO_M8N.course.isUpdated()) {
    gpsCourseSample.data.courseDeg = NEO_M8N.course.deg();
    gpsCourseSample.updated = true;
    gpsCourseSample.timestampMs = daq_time;
  }
}
