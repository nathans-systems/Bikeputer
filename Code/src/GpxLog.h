// Writes the ride to the SD card as a standard .gpx track (Strava / Komoot can import it)
#pragma once
#include <Arduino.h>
#include <SD.h>

class GpxLog {
 public:
  bool open(const char *name) {
    if (!SD.exists("/rides")) SD.mkdir("/rides");
    snprintf(_path, sizeof(_path), "/rides/%s.gpx", name);
    _f = SD.open(_path, FILE_WRITE);
    if (!_f) return false;
    _f.print("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
             "<gpx version=\"1.1\" creator=\"Bikeputer\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n"
             "<trk><name>Bikeputer ride</name><type>cycling</type>\n<trkseg>\n");
    _segOpen = true; _points = 0; _lastFlush = millis();
    return true;
  }
  bool isOpen() { return (bool)_f; }
  const char *path() const { return _path; }
  uint32_t points() const { return _points; }

  void point(double lat, double lon, float ele, const char *isoTime, float tempC, float rawC = NAN) {
    if (!_f) return;
    if (!_segOpen) { _f.print("<trkseg>\n"); _segOpen = true; }
    _f.printf("<trkpt lat=\"%.7f\" lon=\"%.7f\"><ele>%.1f</ele><time>%s</time>", lat, lon, ele, isoTime);
    // atemp = corrected air temperature; rawtemp = sensor reading, kept so the correction can be refitted later
    if (!isnan(tempC)) _f.printf("<extensions><atemp>%.1f</atemp><rawtemp>%.2f</rawtemp></extensions>", tempC, rawC);
    _f.print("</trkpt>\n");
    _points++;
    if (millis() - _lastFlush > 10000) { _f.flush(); _lastFlush = millis(); }
  }
  void pause() { if (_f && _segOpen) { _f.print("</trkseg>\n"); _segOpen = false; _f.flush(); } }

  void close() {
    if (!_f) return;
    if (_segOpen) _f.print("</trkseg>\n");
    _f.print("</trk>\n</gpx>\n");
    _f.close();
    _segOpen = false;
  }
  void discard() { if (_f) _f.close(); SD.remove(_path); }

 private:
  File _f;
  char _path[48] = "";
  bool _segOpen = false;
  uint32_t _points = 0, _lastFlush = 0;
};
