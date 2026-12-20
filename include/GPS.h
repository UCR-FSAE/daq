#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include <TinyGPS++.h>
#include <elapsedMillis.h>

// GPS things
#define GPS_SERIAL  Serial8
// NEO-M8N ships at 9600 baud. This module was configured to 115200 and the setting saved,
// so a fresh/replacement module must be set to 115200 (and saved) before it works here.
#define GPS_BAUD    115200
#define GPS_DELAY   123  // (in miliseconds) should be to the order of ~200

namespace gps {

struct Measurement {
    long age = -999;   // time since string parsed ms
    double lat = -999, lon = -999;    // lat and lon decimal degrees
    double speed = -999;     // speed over ground mps
    double course = -999;    // course over ground degrees
};

struct Update_Flags {
    bool age = false, lat = false, lon = false, speed = false, course = false;
};

void gpsInit();
bool update();
Measurement& getData();
Update_Flags& getUpdates();

}  // namespace gps

#endif // GPS_H
