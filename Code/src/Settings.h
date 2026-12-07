// Persistent settings (stored in flash, survive reboots)
#pragma once
#include <Preferences.h>
#include <math.h>

struct Settings {
  bool imperial = false;    // km / miles
  bool autoPause = true;
  int8_t tzOffset = 0;      // hours from UTC
  bool euDst = true;        // EU summer time (+1h, last Sun Mar - last Sun Oct)
  uint8_t brightness = 4;   // 1..4  (25..100 %)
  bool logGpx = true;       // record rides to SD as .gpx
  bool flip = true;         // rotate screen 180 degrees
  bool headingUp = false;   // map: rotate so your direction points up (satnav style)
  uint8_t mapLevel = 4;     // map zoom level (0 globe .. 5 close)
  float lastLat = NAN, lastLon = NAN;   // last known position (map without a fix)
  uint16_t bcurve[11] = {0};             // learned battery curve (mV at 0,10..100 %), from a discharge test
  void setCurve(const uint16_t *c) { for (int i = 0; i < 11; i++) bcurve[i] = c[i]; }

  void load() {
    Preferences p; p.begin("bikeputer", true);
    imperial = p.getBool("imp", imperial);
    autoPause = p.getBool("apause", autoPause);
    tzOffset = p.getChar("tz", tzOffset);
    euDst = p.getBool("dst", euDst);
    brightness = p.getUChar("bright", brightness);
    logGpx = p.getBool("gpx", logGpx);
    flip = p.getBool("flip", flip);
    headingUp = p.getBool("hdgup", headingUp);
    mapLevel = p.getUChar("mapz", mapLevel);
    lastLat = p.getFloat("lat", lastLat);
    lastLon = p.getFloat("lon", lastLon);
    if (p.getBytesLength("bcurve") == sizeof(bcurve)) p.getBytes("bcurve", bcurve, sizeof(bcurve));
    p.end();
  }
  void save() {
    Preferences p; p.begin("bikeputer", false);
    p.putBool("imp", imperial);
    p.putBool("apause", autoPause);
    p.putChar("tz", tzOffset);
    p.putBool("dst", euDst);
    p.putUChar("bright", brightness);
    p.putBool("gpx", logGpx);
    p.putBool("flip", flip);
    p.putBool("hdgup", headingUp);
    p.putUChar("mapz", mapLevel);
    p.putFloat("lat", lastLat);
    p.putFloat("lon", lastLon);
    p.putBytes("bcurve", bcurve, sizeof(bcurve));
    p.end();
  }
  void reset() { *this = Settings(); save(); }
};
