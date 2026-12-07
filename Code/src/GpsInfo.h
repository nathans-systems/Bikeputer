// Extra NMEA parsing that TinyGPS++ doesn't do: satellites in view (GSV), fix type and
// satellites used (GSA), module text messages (TXT) and link statistics for debugging.
#pragma once
#include <Arduino.h>

struct SatInfo {
  char sys;          // 'P' GPS, 'L' GLONASS, 'A' Galileo, 'B' BeiDou, 'Q' QZSS, 'S' SBAS
  uint8_t prn;
  int8_t elev;       // degrees, -1 unknown
  int16_t az;        // degrees, -1 unknown
  int8_t snr;        // dB-Hz, -1 = tracked but not heard
  bool used;         // used in the position fix
  uint32_t seen;     // millis() of last report
};

class GpsInfo {
 public:
  static const int MAX_SATS = 64;
  SatInfo sats[MAX_SATS];
  int nSats = 0;

  int fixType = 0;              // 1 none, 2 = 2D, 3 = 3D (0 = not reported yet)
  float pdop = NAN, hdop = NAN, vdop = NAN;
  uint32_t bytes = 0, lines = 0, badLines = 0, lastByteMs = 0;
  uint32_t firstFixMs = 0;      // TTFF (ms after boot), 0 = no fix yet
  char lastTxt[40] = "";
  char types[8][4] = {};        // sentence types seen
  uint32_t typeCount[8] = {};

  void feed(char c) {
    bytes++;
    lastByteMs = millis();
    if (c == '$') { _len = 0; _buf[_len++] = c; return; }
    if (c == '\r') return;
    if (c == '\n') { _buf[_len] = 0; if (_len > 6) parse(); _len = 0; return; }
    if (_len < sizeof(_buf) - 1) _buf[_len++] = c;
  }

  // satellites heard recently
  int inView() const { int n = 0; uint32_t now = millis(); for (int i = 0; i < nSats; i++) if (now - sats[i].seen < 6000) n++; return n; }
  int usedCount() const { int n = 0; uint32_t now = millis(); for (int i = 0; i < nSats; i++) if (now - sats[i].seen < 6000 && sats[i].used) n++; return n; }
  int bestSnr() const { int b = -1; uint32_t now = millis(); for (int i = 0; i < nSats; i++) if (now - sats[i].seen < 6000 && sats[i].snr > b) b = sats[i].snr; return b; }
  int heard(int minSnr) const { int n = 0; uint32_t now = millis(); for (int i = 0; i < nSats; i++) if (now - sats[i].seen < 6000 && sats[i].snr >= minSnr) n++; return n; }
  bool alive() const { return bytes > 0 && millis() - lastByteMs < 2000; }

  static const char *sysName(char s) {
    switch (s) { case 'P': return "GPS"; case 'L': return "GLONASS"; case 'A': return "Galileo";
                 case 'B': return "BeiDou"; case 'Q': return "QZSS"; case 'S': return "SBAS"; default: return "?"; }
  }

 private:
  char _buf[100];
  size_t _len = 0;

  static char talkerSys(const char *t) {
    if (t[0] == 'G' && t[1] == 'P') return 'P';
    if (t[0] == 'G' && t[1] == 'L') return 'L';
    if (t[0] == 'G' && t[1] == 'A') return 'A';
    if ((t[0] == 'G' && t[1] == 'B') || (t[0] == 'B' && t[1] == 'D')) return 'B';
    if (t[0] == 'G' && t[1] == 'Q') return 'Q';
    return 'N';
  }

  static bool checksumOk(const char *s) {
    const char *star = strchr(s, '*');
    if (!star || strlen(star) < 3) return false;
    uint8_t c = 0;
    for (const char *p = s + 1; p < star; p++) c ^= (uint8_t)*p;
    return c == (uint8_t)strtol(star + 1, nullptr, 16);
  }

  SatInfo *find(char sys, uint8_t prn) {
    for (int i = 0; i < nSats; i++) if (sats[i].sys == sys && sats[i].prn == prn) return &sats[i];
    uint32_t now = millis();
    for (int i = 0; i < nSats; i++) if (now - sats[i].seen > 15000) { sats[i] = {sys, prn, -1, -1, -1, false, 0}; return &sats[i]; }
    if (nSats < MAX_SATS) { sats[nSats] = {sys, prn, -1, -1, -1, false, 0}; return &sats[nSats++]; }
    return nullptr;
  }

  void countType(const char *t) {
    for (int i = 0; i < 8; i++) {
      if (types[i][0] == 0) { memcpy(types[i], t, 3); types[i][3] = 0; typeCount[i] = 1; return; }
      if (!strncmp(types[i], t, 3)) { typeCount[i]++; return; }
    }
  }

  void parse() {
    lines++;
    if (!checksumOk(_buf)) { badLines++; return; }
    *strchr(_buf, '*') = 0;
    // split into fields (empty fields kept)
    char *f[24]; int nf = 0;
    char *p = _buf;
    f[nf++] = p;
    while (*p && nf < 24) { if (*p == ',') { *p = 0; f[nf++] = p + 1; } p++; }
    if (strlen(f[0]) < 6) return;
    const char *talker = f[0] + 1, *type = f[0] + 3;
    countType(type);
    char sys = talkerSys(talker);
    uint32_t now = millis();

    if (!strncmp(type, "GSV", 3)) {
      for (int k = 0; k < 4; k++) {
        int b = 4 + k * 4;
        if (b >= nf || !*f[b]) break;
        int prn = atoi(f[b]);
        char s = sys;
        if (prn >= 33 && prn <= 64 && s == 'P') s = 'S';   // SBAS reported under GP
        SatInfo *si = find(s, (uint8_t)prn);
        if (!si) continue;
        si->elev = (b + 1 < nf && *f[b + 1]) ? atoi(f[b + 1]) : -1;
        si->az = (b + 2 < nf && *f[b + 2]) ? atoi(f[b + 2]) : -1;
        si->snr = (b + 3 < nf && *f[b + 3]) ? atoi(f[b + 3]) : -1;
        si->seen = now;
      }
    } else if (!strncmp(type, "GSA", 3)) {
      if (nf > 2 && *f[2]) fixType = atoi(f[2]);
      if (nf > 15 && *f[15]) pdop = atof(f[15]);
      if (nf > 16 && *f[16]) hdop = atof(f[16]);
      if (nf > 17 && *f[17]) vdop = atof(f[17]);
      char s = sys;
      if (nf > 18 && *f[18]) {          // NMEA 4.1 system id
        switch (atoi(f[18])) { case 1: s = 'P'; break; case 2: s = 'L'; break; case 3: s = 'A'; break;
                               case 4: s = 'B'; break; case 5: s = 'Q'; break; }
      }
      for (int i = 0; i < nSats; i++) if (sats[i].sys == s) sats[i].used = false;
      for (int i = 3; i <= 14 && i < nf; i++) {
        if (!*f[i]) continue;
        int prn = atoi(f[i]);
        for (int j = 0; j < nSats; j++) if (sats[j].prn == prn && (sats[j].sys == s || s == 'N')) sats[j].used = true;
      }
      if (fixType >= 2 && firstFixMs == 0) firstFixMs = now;
    } else if (!strncmp(type, "TXT", 3)) {
      if (nf > 4) { strncpy(lastTxt, f[4], sizeof(lastTxt) - 1); lastTxt[sizeof(lastTxt) - 1] = 0; }
    }
  }
};
