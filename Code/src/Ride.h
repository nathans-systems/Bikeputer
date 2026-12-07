// Ride statistics: distance, speeds, moving time, ascent
#pragma once
#include <Arduino.h>
#include <math.h>
#include "config.h"

struct Ride {
  bool active = false;
  bool paused = false;        // manual pause
  bool autoPaused = false;
  bool hadFix = false;

  uint32_t startMs = 0, lastTickMs = 0;
  uint32_t elapsedMs = 0;     // wall time since start (incl. pauses)
  uint32_t movingMs = 0;      // time actually moving
  double distM = 0;
  float speedKmh = 0;         // smoothed current speed
  float maxKmh = 0;
  float ascentM = 0;
  float climbRef = NAN;       // ascent hysteresis reference
  double lastLat = 0, lastLon = 0;
  bool haveLast = false;
  uint32_t lastFixMs = 0;

  void start() {
    *this = Ride();
    active = true;
    startMs = lastTickMs = millis();
  }

  float avgKmh() const { return movingMs > 5000 ? (float)(distM / (movingMs / 1000.0) * 3.6) : 0; }

  static double haversine(double lat1, double lon1, double lat2, double lon2) {
    const double R = 6371000.0, k = M_PI / 180.0;
    double dLat = (lat2 - lat1) * k, dLon = (lon2 - lon1) * k;
    double a = sin(dLat / 2) * sin(dLat / 2) + cos(lat1 * k) * cos(lat2 * k) * sin(dLon / 2) * sin(dLon / 2);
    return 2 * R * atan2(sqrt(a), sqrt(1 - a));
  }

  // call every loop
  void tick(bool autoPauseEnabled) {
    if (!active) return;
    uint32_t now = millis();
    uint32_t dt = now - lastTickMs;
    lastTickMs = now;
    elapsedMs = now - startMs;
    if (now - lastFixMs > 3000) speedKmh = 0;   // GPS lost: show 0
    autoPaused = autoPauseEnabled && speedKmh < AUTOPAUSE_KMH;
    if (!paused && !autoPaused) movingMs += dt;
  }

  // call on every new good GPS fix
  void onFix(double lat, double lon, float kmh, float hdop, int sats) {
    if (!active) return;
    bool good = hdop > 0 && hdop < GOOD_HDOP && sats >= MIN_SATS;
    if (!good) return;
    hadFix = true;
    lastFixMs = millis();
    speedKmh = speedKmh * 0.4f + kmh * 0.6f;
    if (speedKmh < 1.0f) speedKmh = 0;
    bool moving = speedKmh >= AUTOPAUSE_KMH || !autoPaused;
    if (haveLast && !paused && moving && speedKmh >= 1.0f) {
      double d = haversine(lastLat, lastLon, lat, lon);
      if (d < MAX_JUMP_M) distM += d;
    }
    lastLat = lat; lastLon = lon; haveLast = true;
    if (!paused && sats >= 5 && hdop < 3.0f && speedKmh > maxKmh) maxKmh = speedKmh;
  }

  // call ~1 Hz with an altitude (barometric preferred)
  // count = false while stopped: follow the altitude but don't add ascent (stops baro drift adding up)
  void onAltitude(float altM, bool count) {
    if (!active || isnan(altM)) return;
    if (isnan(climbRef) || paused || !count) { climbRef = altM; return; }
    if (altM - climbRef >= CLIMB_HYST_M) { ascentM += altM - climbRef; climbRef = altM; }
    else if (climbRef - altM >= CLIMB_HYST_M) climbRef = altM;
  }
};
