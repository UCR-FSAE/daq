#ifndef GPS_H
#define GPS_H

#include <TinyGPS++.h>
#include <elapsedMillis.h>

// GPS things
#define GPS_SERIAL  Serial8
#define GPS_BAUD    115200

namespace gps {

void gpsInit();
void update(elapsedMillis&);

}  // namespace gps

#endif // GPS_H
