#include <GPS.h>

TinyGPSPlus NEO_M8N;
gps::Measurement data = {};
gps::Update_Flags new_data = {};

void gps::gpsInit() {
  // Adding size to the gps serial buffer in case other code (ie sd card) stalls
  static uint8_t gpsExtra[2048];
  GPS_SERIAL.addMemoryForRead(gpsExtra, sizeof(gpsExtra));

  GPS_SERIAL.begin(GPS_BAUD);
}

bool gps::update() {
  bool updated = false;

  while(GPS_SERIAL.available()) {  // technically non-blocking because buffer is fixed at 2048, need to make sure this doesn't cause issues
    if (NEO_M8N.encode((char)GPS_SERIAL.read())){
      updated = true;
    }
  }

  if (!updated) return false;

  if (NEO_M8N.location.isValid() && NEO_M8N.location.isUpdated()) {
    data.age = NEO_M8N.location.age();
    data.lat = NEO_M8N.location.lat();
    data.lon = NEO_M8N.location.lng();

    new_data.age = true;
    new_data.lat = true;
    new_data.lon = true;
  } else {
    new_data.age = false;
    new_data.lat = false;
    new_data.lon = false;
  }

  if (NEO_M8N.speed.isValid() && NEO_M8N.speed.isUpdated()) {
    data.speed = NEO_M8N.speed.mps();
    new_data.speed = true;
  } else {
    new_data.speed = false;
  }

  if (NEO_M8N.course.isValid() && NEO_M8N.course.isUpdated()) {
    data.course = NEO_M8N.course.deg();
    new_data.course = true;
  } else {
    new_data.course = false;
  }

  return true;
}

gps::Measurement& gps::getData(){
  return data;
}

gps::Update_Flags& gps::getUpdates(){
  return new_data;
}

// helper, converts hhmmsscs (utc) time into miliseconds elapsed since midnight
uint32_t utcToMs(uint32_t utc_time) {
  uint8_t hh = utc_time / 1000000;
  uint8_t mm = (utc_time / 10000) % 100;
  uint8_t ss = (utc_time / 100) % 100;
  uint8_t cs = utc_time % 100;

  return ((hh * 60UL + mm) * 60UL + ss) * 1000UL + cs * 10UL;
}