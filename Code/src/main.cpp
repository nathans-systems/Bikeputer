// Bikeputer firmware: GPS bike computer
//   BTN1 = up / previous page      BTN2 = OK (short: select / pause, long: ride menu)
//   BTN3 = down / next page        BOOT = back
#include <Arduino.h>
#include <sys/time.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_BME280.h>
#include <TinyGPSPlus.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSans9pt7b.h>

#include "config.h"
#include "PhoneLink.h"     // BLE headers must come before PNGdec (its zlib macros break them)
#include "SevenSeg.h"
#include "Buttons.h"
#include "Settings.h"
#include "TimeUtil.h"
#include "Ride.h"
#include "GpxLog.h"
#include "GpsInfo.h"
#include "MapView.h"
#include "Logo.h"

// ---------------------------------------------------------------- hardware
Adafruit_ST7789 tft(&SPI, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
GFXcanvas16 *cv = nullptr;           // full-screen frame buffer (no flicker)
Adafruit_BME280 bme;
TinyGPSPlus gps;
GpsInfo gpsInfo;
Button btnUp(PIN_BTN_UP), btnOk(PIN_BTN_OK), btnDown(PIN_BTN_DOWN), btnBack(PIN_BTN_BACK);

Settings cfg;
Ride ride;
GpxLog gpx;

// ---------------------------------------------------------------- palette
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
const uint16_t BG      = rgb(8, 8, 8);
const uint16_t PANEL   = rgb(24, 24, 24);
const uint16_t RULE    = rgb(48, 48, 48);
const uint16_t TXT     = rgb(236, 232, 224);   // warm white
const uint16_t MUTED   = rgb(140, 136, 128);
const uint16_t FAINT   = rgb(80, 78, 74);
const uint16_t ACCENT  = rgb(255, 140, 0);     // signal orange
const uint16_t ACC_DK  = rgb(70, 38, 0);
const uint16_t GOOD    = rgb(150, 230, 40);
const uint16_t WARN    = rgb(255, 205, 0);
const uint16_t ALERT     = rgb(255, 50, 40);
const uint16_t INK     = rgb(10, 10, 10);       // text on accent

// ---------------------------------------------------------------- sensor state
bool bmeOk = false, sdOk = false;
float tempC = NAN, humPct = NAN, presHpa = NAN, baroAlt = NAN;
float tempRaw = NAN;          // what the BME280 reads, before the self-heating correction

// ---- temperature correction ----
// The BME280 sits on the PCB, so it reads the board, not the air. Fitted to the 7 Dec 2026 ride
// against Met Eireann (Casement / Phoenix Park, 10 C): the board adds H0/(1+KH*sqrt(speed)) degrees,
// and the sensor follows the air with a TAU-second lag. Air = sensor + TAU*slope - heating.
const float TC_H0 = 8.0f, TC_KH = 0.647f, TC_TAU = 345.0f;
const int TC_WIN = 120;                 // seconds of history for the slope
float tcHist[TC_WIN + 1]; int tcN = 0, tcHead = 0;
float correctTemp(float raw, float kmh) {
  tcHist[tcHead] = raw; tcHead = (tcHead + 1) % (TC_WIN + 1); if (tcN < TC_WIN + 1) tcN++;
  float oldest = tcHist[(tcHead + (TC_WIN + 1) - tcN) % (TC_WIN + 1)];
  float slope = tcN > 10 ? (raw - oldest) / (tcN - 1) : 0;            // C per second (one sample a second)
  float lag = constrain(TC_TAU * slope, -6.0f, 6.0f);
  if (kmh < 3) kmh = 3;                 // standing still wasn't covered by the calibration ride
  float heat = TC_H0 / (1 + TC_KH * sqrtf(kmh));
  float air = raw + lag - heat;
  static float sm = NAN;
  sm = isnan(sm) ? air : sm + (air - sm) / 30.0f;                       // 30 s smoothing
  return sm;
}
float altOffset = 0; bool altCalibrated = false;
float vbat = 0, vbus = 0;
uint64_t sdTotal = 0;

// ---------------------------------------------------------------- UI state
enum State { ST_MENU, ST_MAP, ST_WAITFIX, ST_RIDE, ST_RIDEMENU, ST_SUMMARY, ST_SETTINGS, ST_GPS, ST_SYSTEM, ST_CONFIRM, ST_PHONE, ST_DEV };
State state = ST_MENU, confirmReturn = ST_MENU;
enum Pending { P_NONE, P_DISCARD, P_REBOOT, P_RESET };
Pending pending = P_NONE;
int sel = 0, page = 0, gpsPage = 0;
const int NUM_PAGES = 6, GPS_PAGES = 4;
float heading = 0;          // last direction of travel (degrees)
uint32_t lastPosSave = 0;
bool dirty = true;

// ================================================================= helpers
bool gpsGood() {
  return gps.location.isValid() && gps.location.age() < 3000 &&
         gps.satellites.value() >= MIN_SATS && gps.hdop.isValid() && gps.hdop.hdop() < GOOD_HDOP;
}

int64_t gpsEpoch() {
  if (!gps.date.isValid() || !gps.time.isValid() || gps.date.year() < 2024) return -1;
  return TimeUtil::toEpoch(gps.date.year(), gps.date.month(), gps.date.day(),
                           gps.time.hour(), gps.time.minute(), gps.time.second());
}

bool localTime(TimeUtil::Local &l) {
  int64_t e = gpsEpoch();
  if (e < 0) return false;
  l = TimeUtil::toLocal(e, cfg.tzOffset, cfg.euDst, gps.date.year());
  return true;
}

float currentAltitude() {
  if (bmeOk && !isnan(baroAlt) && altCalibrated) return baroAlt + altOffset;   // barometer, once matched to GPS
  if (gpsGood() && gps.altitude.isValid()) return gps.altitude.meters();
  if (bmeOk && !isnan(baroAlt)) return baroAlt;
  return NAN;
}

int batteryPct(float v) {
  if (cfg.bcurve[10] > cfg.bcurve[0] && cfg.bcurve[0] > 2500) {      // learned from a discharge test
    int mv = (int)(v * 1000);
    if (mv <= cfg.bcurve[0]) return 0;
    if (mv >= cfg.bcurve[10]) return 100;
    for (int i = 1; i <= 10; i++)
      if (mv < cfg.bcurve[i]) return (i - 1) * 10 + (cfg.bcurve[i] > cfg.bcurve[i - 1] ? (mv - cfg.bcurve[i - 1]) * 10 / (cfg.bcurve[i] - cfg.bcurve[i - 1]) : 0);
    return 100;
  }
  static const float tbl[][2] = {{3.30, 0}, {3.50, 5}, {3.60, 10}, {3.70, 30}, {3.75, 45}, {3.80, 55},
                                 {3.85, 65}, {3.90, 72}, {4.00, 85}, {4.10, 94}, {4.20, 100}};
  const int n = sizeof(tbl) / sizeof(tbl[0]);
  if (v <= tbl[0][0]) return 0;
  if (v >= tbl[n - 1][0]) return 100;
  for (int i = 1; i < n; i++)
    if (v < tbl[i][0])
      return (int)(tbl[i - 1][1] + (v - tbl[i - 1][0]) / (tbl[i][0] - tbl[i - 1][0]) * (tbl[i][1] - tbl[i - 1][1]));
  return 100;
}

void applyBrightness() {
  int duty = cfg.brightness * 64 - 1;         // 63 .. 255
  ledcWrite(0, 255 - duty);                   // P-FET: low = on
}

// unit conversions
float spd(float kmh) { return cfg.imperial ? kmh * 0.621371f : kmh; }
float dist(double m) { return cfg.imperial ? (float)(m / 1609.344) : (float)(m / 1000.0); }
float alt(float m) { return cfg.imperial ? m * 3.28084f : m; }
const char *spdUnit() { return cfg.imperial ? "MPH" : "KM/H"; }
const char *distUnit() { return cfg.imperial ? "MI" : "KM"; }
const char *altUnit() { return cfg.imperial ? "FT" : "M"; }

void fmtSpeed(char *b, float v) { snprintf(b, 12, v >= 99.95f ? "%.0f" : "%.1f", v); }
void fmtDist(char *b, float v) { snprintf(b, 12, v >= 99.995f ? "%.1f" : "%.2f", v); }
void fmtDur(char *b, uint32_t ms) {
  uint32_t s = ms / 1000;
  if (s >= 3600) snprintf(b, 12, "%lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
  else snprintf(b, 12, "%lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

// ================================================================= GPS diagnosis
struct Diag { uint16_t col; const char *title; const char *l1; const char *l2; const char *l3; };
Diag gpsDiag() {
  static char buf[40];
  if (!gpsInfo.alive())
    return {ALERT, "NO DATA FROM GPS", "Check module is plugged in", "Pins V G T R P match board", "Power: GPS_EN / Q3"};
  if (gpsInfo.badLines > 20 && gpsInfo.badLines * 4 > gpsInfo.lines)
    return {ALERT, "GARBLED DATA", "Baud rate mismatch", "Try GPS_BAUD 9600", "in config.h"};
  int view = gpsInfo.inView(), heard = gpsInfo.heard(1), best = gpsInfo.bestSnr();
  if (view == 0 || heard == 0)
    return {ALERT, "NO SATELLITES", "Ceramic side facing up", "Antenna plug clicked in?", "Go outside, open sky"};
  if (best < 25)
    return {WARN, "WEAK SIGNALS", "Sky is blocked - go outside", "Antenna 10cm+ from board", "Avoid glass and metal"};
  if (!gpsGood() && gpsInfo.fixType >= 2 && gps.location.isValid()) {
    float h = gps.hdop.isValid() ? gps.hdop.hdop() : gpsInfo.hdop;
    snprintf(buf, sizeof(buf), "Fix found but HDOP %.0f (need <%d)", h, (int)GOOD_HDOP);
    return {WARN, "POOR ACCURACY", buf, "Sky view too narrow - indoors?", "Go outside: it locks in seconds"};
  }
  if (!gpsGood()) {
    uint32_t s = millis() / 1000;
    snprintf(buf, sizeof(buf), "Searching for %lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
    return {WARN, "ACQUIRING FIX", "Signals OK - keep still", "Cold start takes 1-5 min outside", buf};
  }
  snprintf(buf, sizeof(buf), "Accuracy about %.0f m", gps.hdop.hdop() * 2.5);
  return {GOOD, "LOCKED", gpsInfo.fixType == 3 ? "3D fix" : "2D fix", buf, "Ready to ride"};
}

const char *fixName() {
  if (gpsGood()) return gpsInfo.fixType == 2 ? "2D FIX" : "3D FIX";
  if (gpsInfo.fixType >= 2 && gps.location.isValid()) return "POOR FIX";
  return gpsInfo.alive() ? "NO FIX" : "NO GPS";
}

// ================================================================= drawing primitives
void text(const char *s, int x, int y, const GFXfont *f, uint16_t col, int align = 0) {
  cv->setFont(f);
  cv->setTextColor(col);
  int16_t bx, by; uint16_t bw, bh;
  cv->getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
  if (align == 1) x -= bw / 2 + bx;
  else if (align == 2) x -= bw + bx;
  cv->setCursor(x, y);
  cv->print(s);
}
int textW(const char *s, const GFXfont *f) {
  cv->setFont(f);
  int16_t bx, by; uint16_t bw, bh;
  cv->getTextBounds(s, 0, 0, &bx, &by, &bw, &bh);
  return bw;
}
void tiny(const char *s, int x, int y, uint16_t col) {   // built-in 5x7 font
  cv->setFont(nullptr); cv->setTextSize(1); cv->setTextColor(col); cv->setCursor(x, y); cv->print(s);
}

void push() { tft.drawRGBBitmap(0, 0, cv->getBuffer(), 240, 240); }

// ---- icons (centre x,y, ~22px) ----
void iconPlay(int x, int y, uint16_t c) { cv->fillTriangle(x - 7, y - 10, x - 7, y + 10, x + 10, y, c); }
void iconSat(int x, int y, uint16_t c) {
  cv->fillRect(x - 4, y - 4, 8, 8, c);
  cv->fillRect(x - 13, y - 3, 7, 6, c); cv->fillRect(x + 6, y - 3, 7, 6, c);
  cv->drawLine(x, y + 4, x, y + 8, c);
  cv->drawCircle(x, y + 12, 4, c);
}
void iconChip(int x, int y, uint16_t c) {
  cv->drawRect(x - 7, y - 7, 15, 15, c); cv->fillRect(x - 3, y - 3, 7, 7, c);
  for (int i = -4; i <= 4; i += 4) {
    cv->drawFastHLine(x - 11, y + i, 4, c); cv->drawFastHLine(x + 8, y + i, 4, c);
    cv->drawFastVLine(x + i, y - 11, 4, c); cv->drawFastVLine(x + i, y + 8, 4, c);
  }
}
void iconGear(int x, int y, uint16_t c, uint16_t bg) {
  for (int i = 0; i < 8; i++) {
    float a = i * PI / 4;
    cv->fillCircle(x + (int)(cosf(a) * 9), y + (int)(sinf(a) * 9), 3, c);
  }
  cv->fillCircle(x, y, 8, c); cv->fillCircle(x, y, 3, bg);
}
void iconPhone(int x, int y, uint16_t c) {
  cv->drawRoundRect(x - 7, y - 12, 15, 25, 3, c); cv->drawRoundRect(x - 6, y - 11, 13, 23, 2, c);
  cv->fillRect(x - 4, y - 8, 9, 14, c);
  cv->fillRect(x - 2, y + 8, 5, 2, c);
}
void iconMap(int x, int y, uint16_t c) {
  const int px[8] = {-11, -4, 4, 11, 11, 4, -4, -11}, py[8] = {-8, -11, -8, -11, 8, 11, 8, 11};
  for (int i = 0; i < 8; i++) {
    int j = (i + 1) % 8;
    cv->drawLine(x + px[i], y + py[i], x + px[j], y + py[j], c);
    cv->drawLine(x + px[i], y + py[i] + 1, x + px[j], y + py[j] + 1, c);
  }
  cv->drawFastVLine(x - 4, y - 11, 19, c); cv->drawFastVLine(x + 4, y - 8, 19, c);
  cv->fillCircle(x + 7, y - 2, 2, c);
}
void iconStop(int x, int y, uint16_t c) { cv->fillRoundRect(x - 8, y - 8, 16, 16, 3, c); }
void iconTrash(int x, int y, uint16_t c) {
  cv->fillRect(x - 9, y - 9, 18, 3, c); cv->fillRect(x - 3, y - 12, 6, 3, c);
  cv->drawRect(x - 7, y - 5, 14, 16, c); cv->drawFastVLine(x - 2, y - 2, 10, c); cv->drawFastVLine(x + 2, y - 2, 10, c);
}

// ---- status bar: clock · title or page dots · satellites · battery ----
void statusBar(const char *title = nullptr) {
  cv->fillRect(0, 0, 240, 24, PANEL);
  cv->drawFastHLine(0, 24, 240, ACCENT);
  char b[24];
  TimeUtil::Local l;
  if (localTime(l)) snprintf(b, sizeof(b), "%02d:%02d", l.hour, l.minute); else strcpy(b, "--:--");
  text(b, 5, 18, &FreeSansBold12pt7b, TXT);

  if (state == ST_RIDE && ride.active) {
    if (ride.paused) { cv->fillRect(76, 5, 5, 14, WARN); cv->fillRect(84, 5, 5, 14, WARN); }
    else if (ride.autoPaused) text("A", 75, 18, &FreeSansBold9pt7b, WARN);
    else if ((millis() / 600) % 2) cv->fillCircle(82, 12, 6, ALERT);
    for (int i = 0; i < NUM_PAGES; i++) {
      int x = 97 + i * 9;
      if (i == page) cv->fillCircle(x, 12, 3, ACCENT); else cv->drawCircle(x, 12, 3, FAINT);
    }
  } else if (title) {
    text(title, 74, 17, &FreeSansBold9pt7b, ACCENT);
  }

  // satellites used/in view (only when no title, to keep it clean)
  if (!title) {
    int used = gpsGood() ? gps.satellites.value() : 0;
    snprintf(b, sizeof(b), "%d", used);
    uint16_t sc = gpsGood() ? GOOD : (gpsInfo.heard(1) ? WARN : ALERT);
    text(b, 182, 18, &FreeSansBold9pt7b, sc, 2);
    cv->fillRect(158, 9, 5, 5, sc); cv->fillRect(152, 10, 4, 3, sc); cv->fillRect(165, 10, 4, 3, sc);
  }

  // battery
  int pct = batteryPct(vbat);
  uint16_t bc = pct > 30 ? GOOD : pct > 15 ? WARN : ALERT;
  cv->drawRoundRect(205, 6, 29, 13, 2, TXT);
  cv->fillRect(234, 9, 3, 7, TXT);
  cv->fillRect(207, 8, 25 * pct / 100, 9, bc);
  if (vbus > 4.0f) { cv->fillTriangle(221, 4, 213, 13, 219, 13, ACCENT); cv->fillTriangle(217, 21, 226, 11, 219, 11, ACCENT); }
}

// big list row with optional icon and subtitle
typedef void (*IconFn)(int, int, uint16_t);
void bigRow(int y, int h, bool selected, const char *label, const char *sub, IconFn icon, int gearIcon = 0) {
  uint16_t fg = selected ? INK : TXT, sc = selected ? INK : MUTED, ic = selected ? INK : ACCENT;
  if (selected) cv->fillRect(0, y, 240, h, ACCENT);
  else cv->drawFastHLine(12, y + h - 1, 216, RULE);
  int tx = 14;
  if (icon || gearIcon) {
    if (gearIcon) iconGear(26, y + h / 2, ic, selected ? ACCENT : BG); else icon(26, y + h / 2, ic);
    tx = 52;
  }
  if (sub && *sub) {
    text(label, tx, y + h / 2 - 1, &FreeSansBold12pt7b, fg);
    text(sub, tx, y + h / 2 + 17, &FreeSans9pt7b, sc);
  } else text(label, tx, y + h / 2 + 8, &FreeSansBold12pt7b, fg);
  if (selected) cv->fillTriangle(226, y + h / 2 - 7, 226, y + h / 2 + 7, 233, y + h / 2, INK);
}

// ================================================================= screens
void drawMenu() {
  cv->fillScreen(BG);
  statusBar();
  char s1[40], s2[40], s3[40], s4[40], s5[40];
  if (gpsGood()) snprintf(s1, sizeof(s1), "GPS locked - %d sats", gpsInfo.usedCount());
  else snprintf(s1, sizeof(s1), "Searching - %d in view", gpsInfo.inView());
  snprintf(s2, sizeof(s2), "%s - %s", MapView::LEVEL_NAMES[cfg.mapLevel], MapTiles::ok ? "street map" : MapView::tilesOnSd ? "SD tiles" : "built-in map");
  for (char *p = s2 + 1; *p && *p != ' '; p++) *p = tolower(*p);
  snprintf(s3, sizeof(s3), "%s", gpsDiag().title);
  for (char *p = s3 + 1; *p; p++) *p = tolower(*p);
  snprintf(s4, sizeof(s4), "%s", sdOk ? "Send rides to the app" : "No SD card");
  snprintf(s5, sizeof(s5), "%s - auto-pause %s", cfg.imperial ? "mi" : "km", cfg.autoPause ? "on" : "off");
  const int h = 43;
  bigRow(25 + 0 * h, h, sel == 0, "Start ride", s1, iconPlay);
  bigRow(25 + 1 * h, h, sel == 1, "Map", s2, iconMap);
  bigRow(25 + 2 * h, h, sel == 2, "GPS", s3, iconSat);
  bigRow(25 + 3 * h, h, sel == 3, "Phone", s4, iconPhone);
  bigRow(25 + 4 * h, h, sel == 4, "Settings", s5, nullptr, 1);
}

const char *const SET_ITEMS[] = {"Units", "Auto-pause", "Brightness", "Time zone", "Summer time",
                                 "Record GPX", "Flip screen", "Map view", "Map zoom", "System info", "Developer", "Reboot", "Reset settings", "Back"};
const int SET_N = 14;

void drawSettings() {
  cv->fillScreen(BG);
  statusBar("SETTINGS");
  String v[SET_N];
  v[0] = cfg.imperial ? "mi" : "km";
  v[1] = cfg.autoPause ? "On" : "Off";
  v[2] = String(cfg.brightness * 25) + "%";
  v[3] = String("UTC") + (cfg.tzOffset >= 0 ? "+" : "") + String((int)cfg.tzOffset);
  v[4] = cfg.euDst ? "Auto" : "Off";
  v[5] = cfg.logGpx ? (sdOk ? "On" : "No SD") : "Off";
  v[6] = cfg.flip ? "On" : "Off";
  v[7] = cfg.headingUp ? "Heading up" : "North up";
  v[8] = MapView::LEVEL_NAMES[cfg.mapLevel];
  const int h = 43, visible = 5;
  int first = sel - 2; if (first < 0) first = 0; if (first > SET_N - visible) first = SET_N - visible;
  for (int i = first; i < first + visible; i++) {
    int y = 25 + (i - first) * h;
    bool s = i == sel;
    if (s) cv->fillRect(0, y, 236, h, ACCENT); else cv->drawFastHLine(12, y + h - 1, 212, RULE);
    text(SET_ITEMS[i], 14, y + 29, &FreeSansBold12pt7b, s ? INK : (i >= 11 ? MUTED : TXT));
    if (v[i].length()) {
      int w = textW(v[i].c_str(), &FreeSansBold9pt7b);
      if (s) cv->fillRoundRect(222 - w - 14, y + 11, w + 16, 22, 11, INK);
      else cv->drawRoundRect(222 - w - 14, y + 11, w + 16, 22, 11, FAINT);
      text(v[i].c_str(), 222 - 6, y + 27, &FreeSansBold9pt7b, s ? ACCENT : TXT, 2);
    }
  }
  // scroll track
  int trackH = 215, barH = trackH * visible / SET_N, barY = 25 + (trackH - barH) * first / (SET_N - visible);
  cv->fillRect(237, 25, 3, trackH, PANEL);
  cv->fillRect(237, barY, 3, barH, ACCENT);
}

void drawRideMenu() {
  cv->fillScreen(BG);
  statusBar("RIDE PAUSED");
  char d[16], t[16], s2[40];
  fmtDist(d, dist(ride.distM)); fmtDur(t, ride.movingMs);
  snprintf(s2, sizeof(s2), "%s %s - %s", d, cfg.imperial ? "mi" : "km", t);
  const int h = 70;
  bigRow(25, h, sel == 0, "Resume", "Keep recording", iconPlay);
  bigRow(25 + h, h, sel == 1, "Save & finish", s2, iconStop);
  bigRow(25 + 2 * h, h, sel == 2, "Discard", "Delete this ride", iconTrash);
}

void drawConfirm() {
  cv->fillScreen(BG);
  statusBar("CONFIRM");
  const char *q = pending == P_DISCARD ? "Discard ride?" : pending == P_REBOOT ? "Reboot now?" : "Reset settings?";
  const char *s = pending == P_DISCARD ? "The ride will be deleted" : pending == P_REBOOT ? "An active ride is not saved" : "Back to factory defaults";
  text(q, 120, 92, &FreeSansBold18pt7b, TXT, 1);
  text(s, 120, 122, &FreeSans9pt7b, MUTED, 1);
  for (int i = 0; i < 2; i++) {
    int x = i == 0 ? 14 : 126;
    bool s2 = sel == i;
    if (s2) cv->fillRoundRect(x, 160, 100, 52, 8, i == 1 ? ACCENT : TXT);
    else cv->drawRoundRect(x, 160, 100, 52, 8, FAINT);
    text(i == 0 ? "NO" : "YES", x + 50, 194, &FreeSansBold12pt7b, s2 ? INK : MUTED, 1);
  }
}

// ---- sky plot ----
uint16_t snrColour(int snr) { return snr < 0 ? FAINT : snr < 20 ? ALERT : snr < 30 ? WARN : GOOD; }

void skyPlot(int cx, int cy, int r, bool labels) {
  cv->drawCircle(cx, cy, r, RULE);
  cv->drawCircle(cx, cy, r * 2 / 3, RULE);
  cv->drawCircle(cx, cy, r / 3, RULE);
  cv->drawFastHLine(cx - r, cy, 2 * r, RULE);
  cv->drawFastVLine(cx, cy - r, 2 * r, RULE);
  tiny("N", cx - 2, cy - r - 10, ACCENT);
  if (labels) { tiny("E", cx + r + 4, cy - 3, MUTED); tiny("S", cx - 2, cy + r + 3, MUTED); tiny("W", cx - r - 9, cy - 3, MUTED); }
  uint32_t now = millis();
  for (int i = 0; i < gpsInfo.nSats; i++) {
    const SatInfo &s = gpsInfo.sats[i];
    if (now - s.seen > 6000 || s.elev < 0 || s.az < 0) continue;
    float rr = r * (90 - s.elev) / 90.0f, a = s.az * PI / 180.0f;
    int x = cx + (int)(rr * sinf(a)), y = cy - (int)(rr * cosf(a));
    uint16_t c = snrColour(s.snr);
    if (s.snr < 0) cv->drawCircle(x, y, 4, c); else cv->fillCircle(x, y, 4, c);
    if (s.used) cv->drawCircle(x, y, 7, ACCENT);
    if (labels) { char b[6]; snprintf(b, sizeof(b), "%c%d", s.sys == 'P' ? 'G' : s.sys == 'L' ? 'R' : s.sys == 'A' ? 'E' : s.sys == 'B' ? 'C' : s.sys, s.prn); tiny(b, x + 7, y - 3, MUTED); }
  }
}

void drawWaitFix() {
  cv->fillScreen(BG);
  statusBar("START RIDE");
  bool ok = gpsGood();
  Diag d = gpsDiag();
  skyPlot(64, 98, 52, false);
  char b[16];
  snprintf(b, sizeof(b), "%d", ok ? gpsInfo.usedCount() : gpsInfo.inView());
  SevenSeg::draw(*cv, 232, 46, 62, b, ok ? GOOD : TXT, SevenSeg::RIGHT);
  text(ok ? "SATS USED" : "IN VIEW", 232, 128, &FreeSansBold9pt7b, MUTED, 2);
  snprintf(b, sizeof(b), "%d heard", gpsInfo.heard(1));
  text(b, 232, 146, &FreeSans9pt7b, MUTED, 2);
  cv->drawFastHLine(0, 160, 240, RULE);
  text(d.title, 12, 182, &FreeSansBold12pt7b, d.col);
  if (ok) {
    cv->fillRoundRect(10, 194, 220, 40, 8, ACCENT);
    text("OK  START RIDE", 120, 221, &FreeSansBold12pt7b, INK, 1);
  } else {
    text(d.l1, 12, 204, &FreeSans9pt7b, TXT);
    text("Hold OK to ride without GPS", 12, 228, &FreeSans9pt7b, MUTED);
  }
}

// ---- ride ----
// biggest digit height (up to hMax) that fits in maxW pixels
int fitH(const char *val, int hMax, int maxW) {
  int h = hMax;
  while (h > 20 && SevenSeg::textWidth(val, h) > maxW) h--;
  return h;
}

void rowInline(int y, const char *label, const char *unit, const char *val, int h, uint16_t col) {
  text(label, 6, y + h / 2 + 2, &FreeSansBold12pt7b, ACCENT);
  if (unit && *unit) text(unit, 6, y + h / 2 + 20, &FreeSansBold9pt7b, MUTED);
  int hh = fitH(val, h, 234 - 68);
  SevenSeg::draw(*cv, 234, y + (h - hh), hh, val, col, SevenSeg::RIGHT);
}

void row3(int i, const char *label, const char *unit, const char *val, uint16_t col) {
  int y = 26 + i * 71;
  text(label, 6, y + 14, &FreeSansBold9pt7b, ACCENT);
  if (unit && *unit) text(unit, 234, y + 14, &FreeSansBold9pt7b, MUTED, 2);
  int h = fitH(val, 52, 228);
  SevenSeg::draw(*cv, 234, y + 17 + (52 - h), h, val, col, SevenSeg::RIGHT);
  if (i < 2) cv->drawFastHLine(0, y + 70, 240, RULE);
}

void drawMapView(bool inRide, int level = -1);
void drawRide() {
  cv->fillScreen(BG);
  if (page >= 4) { drawMapView(true, page == 4 ? 4 : 5); return; }   // ride maps: STREET and CLOSE
  statusBar();
  char v[16], v2[16];
  uint16_t valCol = (ride.paused || ride.autoPaused) ? WARN : TXT;

  switch (page) {
    case 0: {
      fmtSpeed(v, spd(ride.speedKmh));
      SevenSeg::draw(*cv, 120, 30, 86, v, valCol, SevenSeg::CENTER);
      text(spdUnit(), 234, 137, &FreeSansBold12pt7b, ACCENT, 2);
      fmtSpeed(v2, spd(ride.avgKmh()));
      String avg = String("AVG ") + v2;
      text(avg.c_str(), 6, 137, &FreeSansBold12pt7b, MUTED);
      cv->drawFastHLine(0, 142, 240, RULE);
      fmtDist(v, dist(ride.distM));
      rowInline(146, "DIST", distUnit(), v, 44, TXT);
      cv->drawFastHLine(0, 193, 240, RULE);
      fmtDur(v, ride.movingMs);
      rowInline(197, "TIME", "", v, 41, TXT);
      break;
    }
    case 1:
      fmtDist(v, dist(ride.distM));      row3(0, "DISTANCE", distUnit(), v, valCol);
      fmtSpeed(v, spd(ride.avgKmh()));   row3(1, "AVG SPEED", spdUnit(), v, TXT);
      fmtSpeed(v, spd(ride.maxKmh));     row3(2, "MAX SPEED", spdUnit(), v, TXT);
      break;
    case 2: {
      float a = currentAltitude();
      if (isnan(a)) strcpy(v, "--"); else snprintf(v, sizeof(v), "%.0f", alt(a));
      row3(0, "ALTITUDE", altUnit(), v, TXT);
      snprintf(v, sizeof(v), "%.0f", alt(ride.ascentM));
      row3(1, "CLIMB", altUnit(), v, TXT);
      if (isnan(tempC)) strcpy(v, "--"); else snprintf(v, sizeof(v), "%.1f", cfg.imperial ? tempC * 1.8f + 32 : tempC);
      row3(2, "TEMP", cfg.imperial ? "F" : "C", v, TXT);
      break;
    }
    case 3: {
      TimeUtil::Local l;
      if (localTime(l)) snprintf(v, sizeof(v), "%d:%02d", l.hour, l.minute); else strcpy(v, "--:--");
      row3(0, "CLOCK", "", v, TXT);
      fmtDur(v, ride.movingMs);  row3(1, "MOVING", "", v, valCol);
      fmtDur(v, ride.elapsedMs); row3(2, "ELAPSED", "", v, TXT);
      break;
    }
  }
  if (!ride.hadFix || millis() - ride.lastFixMs > 5000) {
    cv->fillRoundRect(70, 2, 100, 20, 4, ALERT);
    text("NO GPS", 120, 17, &FreeSansBold9pt7b, TXT, 1);
  }
}

void drawSummary() {
  cv->fillScreen(BG);
  statusBar("RIDE SAVED");
  char v[16], u[24];
  fmtDist(v, dist(ride.distM));
  SevenSeg::draw(*cv, 120, 36, 64, v, TXT, SevenSeg::CENTER);
  text(cfg.imperial ? "MILES" : "KILOMETRES", 120, 122, &FreeSansBold9pt7b, ACCENT, 1);
  // 2x2 grid
  auto cell = [&](int cx, int cy, const char *label, const char *val) {
    text(label, cx, cy, &FreeSansBold9pt7b, MUTED, 1);
    text(val, cx, cy + 24, &FreeSansBold12pt7b, TXT, 1);
  };
  cv->drawFastHLine(0, 132, 240, RULE); cv->drawFastVLine(120, 136, 88, RULE); cv->drawFastHLine(8, 180, 224, RULE);
  fmtDur(v, ride.movingMs);                                   cell(60, 152, "MOVING", v);
  fmtSpeed(v, spd(ride.avgKmh())); snprintf(u, sizeof(u), "%s", v); cell(180, 152, "AVG", u);
  fmtSpeed(v, spd(ride.maxKmh));                              cell(60, 198, "MAX", v);
  snprintf(v, sizeof(v), "%.0f %s", alt(ride.ascentM), cfg.imperial ? "ft" : "m"); cell(180, 198, "CLIMB", v);
  if (gpx.points()) tiny(gpx.path() + 7, 8, 230, FAINT);
}

// ---- GPS screens ----
void kv(int &y, const char *k, const char *v, uint16_t col = TXT, int step = 21) {
  text(k, 8, y, &FreeSansBold9pt7b, MUTED);
  text(v, 232, y, &FreeSansBold9pt7b, col, 2);
  y += step;
}

void gpsSky() {
  skyPlot(92, 130, 80, true);
  char b[16];
  int x = 230;
  text("USED", x, 50, &FreeSansBold9pt7b, MUTED, 2);
  snprintf(b, sizeof(b), "%d", gpsInfo.usedCount());
  text(b, x, 76, &FreeSansBold18pt7b, gpsGood() ? GOOD : TXT, 2);
  text("VIEW", x, 104, &FreeSansBold9pt7b, MUTED, 2);
  snprintf(b, sizeof(b), "%d", gpsInfo.inView());
  text(b, x, 130, &FreeSansBold18pt7b, TXT, 2);
  text(fixName(), x, 160, &FreeSansBold9pt7b, gpsGood() ? GOOD : WARN, 2);
  // legend
  int ly = 222;
  cv->fillCircle(12, ly, 4, GOOD); tiny("strong", 19, ly - 3, MUTED);
  cv->fillCircle(66, ly, 4, WARN); tiny("ok", 73, ly - 3, MUTED);
  cv->fillCircle(96, ly, 4, ALERT);  tiny("weak", 103, ly - 3, MUTED);
  cv->drawCircle(140, ly, 4, FAINT); tiny("silent", 147, ly - 3, MUTED);
  cv->drawCircle(198, ly, 7, ACCENT); tiny("used", 208, ly - 3, MUTED);
  tiny("G=GPS R=GLONASS E=Galileo C=BeiDou", 18, 232, FAINT);
}

void gpsSignal() {
  // collect fresh satellites, strongest first
  int idx[GpsInfo::MAX_SATS], n = 0;
  uint32_t now = millis();
  for (int i = 0; i < gpsInfo.nSats; i++) if (now - gpsInfo.sats[i].seen < 6000) idx[n++] = i;
  for (int i = 1; i < n; i++) for (int j = i; j > 0 && gpsInfo.sats[idx[j]].snr > gpsInfo.sats[idx[j - 1]].snr; j--) { int t = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = t; }
  if (n > 12) n = 12;
  const int base = 196, top = 46, maxDb = 50;
  for (int db = 10; db <= 50; db += 10) {
    int y = base - (base - top) * db / maxDb;
    for (int x = 22; x < 238; x += 4) cv->drawPixel(x, y, db == 30 ? FAINT : RULE);
    char b[4]; snprintf(b, sizeof(b), "%d", db); tiny(b, 4, y - 3, FAINT);
  }
  if (n == 0) text("No satellites heard", 128, 120, &FreeSansBold9pt7b, MUTED, 1);
  int bw = 216 / 12;
  for (int k = 0; k < n; k++) {
    const SatInfo &s = gpsInfo.sats[idx[k]];
    int x = 24 + k * bw, snr = s.snr < 0 ? 0 : s.snr;
    int h = (base - top) * (snr > maxDb ? maxDb : snr) / maxDb;
    uint16_t c = snrColour(s.snr);
    if (h > 0) cv->fillRect(x, base - h, bw - 4, h, c); else cv->drawFastHLine(x, base - 1, bw - 4, FAINT);
    if (s.used) cv->fillRect(x, base + 2, bw - 4, 3, ACCENT);
    char b[6];
    snprintf(b, sizeof(b), "%c", s.sys == 'P' ? 'G' : s.sys == 'L' ? 'R' : s.sys == 'A' ? 'E' : s.sys == 'B' ? 'C' : s.sys);
    tiny(b, x + 4, base + 8, MUTED);
    snprintf(b, sizeof(b), "%d", s.prn);
    tiny(b, x + (s.prn > 9 ? 1 : 4), base + 18, TXT);
  }
  text("SIGNAL dB-Hz", 8, 42, &FreeSansBold9pt7b, MUTED);
  tiny("30+ = good   orange bar = used", 30, 228, FAINT);
}

void gpsData() {
  char b[40];
  int y = 46;
  kv(y, "Fix", fixName(), gpsGood() ? GOOD : WARN);
  snprintf(b, sizeof(b), "%d used / %d view", gpsInfo.usedCount(), gpsInfo.inView()); kv(y, "Satellites", b);
  if (!isnan(gpsInfo.hdop)) snprintf(b, sizeof(b), "H%.1f V%.1f P%.1f", gpsInfo.hdop, gpsInfo.vdop, gpsInfo.pdop); else strcpy(b, "-");
  kv(y, "DOP", b);
  if (gps.location.isValid()) snprintf(b, sizeof(b), "%.6f", gps.location.lat()); else strcpy(b, "-"); kv(y, "Latitude", b);
  if (gps.location.isValid()) snprintf(b, sizeof(b), "%.6f", gps.location.lng()); else strcpy(b, "-"); kv(y, "Longitude", b);
  if (gps.altitude.isValid()) snprintf(b, sizeof(b), "%.1f m", gps.altitude.meters()); else strcpy(b, "-"); kv(y, "Altitude", b);
  if (gps.speed.isValid()) snprintf(b, sizeof(b), "%.1f km/h  %.0f deg", gps.speed.kmph(), gps.course.deg()); else strcpy(b, "-");
  kv(y, "Speed", b);
  if (gps.date.isValid() && gps.time.isValid())
    snprintf(b, sizeof(b), "%02d/%02d %02d:%02d:%02d", gps.date.day(), gps.date.month(), gps.time.hour(), gps.time.minute(), gps.time.second());
  else strcpy(b, "-");
  kv(y, "UTC", b);
  if (gpsInfo.firstFixMs) snprintf(b, sizeof(b), "%.0f s", gpsInfo.firstFixMs / 1000.0); else strcpy(b, "waiting");
  kv(y, "Time to fix", b);
}

void gpsDebug() {
  Diag d = gpsDiag();
  cv->fillRoundRect(6, 30, 228, 92, 8, PANEL);
  cv->fillRect(6, 30, 6, 92, d.col);
  text(d.title, 20, 54, &FreeSansBold12pt7b, d.col);
  text(d.l1, 20, 76, &FreeSans9pt7b, TXT);
  text(d.l2, 20, 96, &FreeSans9pt7b, TXT);
  text(d.l3, 20, 116, &FreeSans9pt7b, MUTED);
  char b[48];
  int y = 142;
  uint32_t age = gpsInfo.bytes ? (millis() - gpsInfo.lastByteMs) : 0;
  snprintf(b, sizeof(b), "%lu B  last %lums", (unsigned long)gpsInfo.bytes, (unsigned long)age);
  kv(y, "Link", b, gpsInfo.alive() ? GOOD : ALERT, 19);
  snprintf(b, sizeof(b), "%lu ok / %lu bad", (unsigned long)(gpsInfo.lines - gpsInfo.badLines), (unsigned long)gpsInfo.badLines);
  kv(y, "Sentences", b, gpsInfo.badLines ? WARN : TXT, 19);
  snprintf(b, sizeof(b), "%d, pwr %s", GPS_BAUD, digitalRead(PIN_GPS_EN) == LOW ? "on" : "off");
  kv(y, "Port", b, TXT, 19);
  // sentence types seen
  String t;
  for (int i = 0; i < 8 && gpsInfo.types[i][0]; i++) { if (t.length()) t += " "; t += gpsInfo.types[i]; }
  tiny(t.length() ? t.c_str() : "no sentences yet", 8, y - 10, MUTED);
  if (gpsInfo.lastTxt[0]) { String m = String("module: ") + gpsInfo.lastTxt; tiny(m.c_str(), 8, y + 2, FAINT); }
}

void drawGps() {
  cv->fillScreen(BG);
  const char *titles[GPS_PAGES] = {"GPS - SKY", "GPS - SIGNAL", "GPS - DATA", "GPS - HELP"};
  statusBar(titles[gpsPage]);
  switch (gpsPage) {
    case 0: gpsSky(); break;
    case 1: gpsSignal(); break;
    case 2: gpsData(); break;
    case 3: gpsDebug(); break;
  }
  for (int i = 0; i < GPS_PAGES; i++) {   // page dots on the right edge
    int yy = 100 + i * 12;
    if (i == gpsPage) cv->fillRect(236, yy, 4, 8, ACCENT); else cv->fillRect(237, yy + 2, 2, 4, FAINT);
  }
}

void drawSystem() {
  cv->fillScreen(BG);
  statusBar("SYSTEM");
  char b[48];
  // battery gauge
  int pct = batteryPct(vbat);
  uint16_t bc = pct > 30 ? GOOD : pct > 15 ? WARN : ALERT;
  cv->drawRoundRect(8, 34, 200, 40, 6, TXT); cv->fillRect(208, 46, 6, 16, TXT);
  cv->fillRoundRect(12, 38, 192 * pct / 100, 32, 4, bc);
  snprintf(b, sizeof(b), "%d%%", pct);
  text(b, 108, 63, &FreeSansBold12pt7b, pct > 50 ? INK : TXT, 1);
  snprintf(b, sizeof(b), "%.2f V  %s", vbat, vbus > 4.0f ? "- charging from USB" : "- on battery");
  text(b, 8, 94, &FreeSans9pt7b, MUTED);
  int y = 120;
  if (sdOk) snprintf(b, sizeof(b), "%.1f GB", sdTotal / 1073741824.0); else strcpy(b, "no card");
  kv(y, "SD card", b, sdOk ? TXT : ALERT);
  if (bmeOk) snprintf(b, sizeof(b), "%.1f C  %.0f%%", tempC, humPct); else strcpy(b, "no sensor");
  kv(y, "Climate", b, bmeOk ? TXT : ALERT);
  if (bmeOk) snprintf(b, sizeof(b), "%.0f hPa", presHpa); else strcpy(b, "-");
  kv(y, "Pressure", b);
  uint32_t s = millis() / 1000;
  snprintf(b, sizeof(b), "%lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
  kv(y, "Uptime", b);
  kv(y, "Firmware", "v" FW_VERSION, ACCENT);
}

// ---- map ----
void mapPosition(double &lat, double &lon, bool &live) {
  live = gps.location.isValid() && gps.location.age() < 5000;
  if (live) { lat = gps.location.lat(); lon = gps.location.lng(); return; }
  lat = isnan(cfg.lastLat) ? 53.35 : cfg.lastLat;
  lon = isnan(cfg.lastLon) ? -6.26 : cfg.lastLon;
}

void scaleBar() {
  if (MapView::mPerPx <= 0) return;
  static const float mSteps[] = {5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000, 200000, 500000};
  static const float fSteps[] = {10, 20, 50, 100, 200, 500, 1000, 2640, 5280, 10560, 26400, 52800, 105600, 264000, 528000, 1056000};
  float best = 0, px = 0;
  for (int i = 0; i < 16; i++) {
    float m = cfg.imperial ? fSteps[i] * 0.3048f : mSteps[i];
    float p = m / MapView::mPerPx;
    if (p <= 80) { best = cfg.imperial ? fSteps[i] : mSteps[i]; px = p; }
  }
  if (px < 4) return;
  char b[16];
  if (cfg.imperial) { if (best >= 5280) snprintf(b, sizeof(b), "%g mi", best / 5280); else snprintf(b, sizeof(b), "%g ft", best); }
  else { if (best >= 1000) snprintf(b, sizeof(b), "%g km", best / 1000); else snprintf(b, sizeof(b), "%g m", best); }
  int x = 8, y = 232;
  cv->fillRect(x - 2, y - 18, (int)px + 50, 22, BG);
  cv->fillRect(x, y - 3, (int)px, 4, TXT);
  cv->fillRect(x, y - 7, 2, 8, TXT); cv->fillRect(x + (int)px - 2, y - 7, 2, 8, TXT);
  tiny(b, x + (int)px + 5, y - 6, TXT);
}

void northArrow(float rot) {
  int cx = 222, cy = 46;
  cv->fillCircle(cx, cy, 12, BG);
  cv->drawCircle(cx, cy, 12, FAINT);
  float a = -rot * DEG_TO_RAD;
  int tx = cx + (int)(9 * sinf(a)), ty = cy - (int)(9 * cosf(a));
  int lx = cx + (int)(5 * sinf(a + 2.4f)), ly = cy - (int)(5 * cosf(a + 2.4f));
  int rx = cx + (int)(5 * sinf(a - 2.4f)), ry = cy - (int)(5 * cosf(a - 2.4f));
  cv->fillTriangle(tx, ty, lx, ly, rx, ry, ALERT);
  tiny("N", cx - 2, cy + 2, TXT);
}

void drawMapView(bool inRide, int level) {
  if (level < 0) level = cfg.mapLevel;
  double lat, lon; bool live;
  mapPosition(lat, lon, live);
  bool moving = live && gps.speed.isValid() && gps.speed.kmph() > 4;
  bool hUp = cfg.headingUp && level > 0;
  MapView::draw(*cv, level, lat, lon, heading, moving, hUp, 25, ACCENT, live ? ACCENT : FAINT);
  statusBar(inRide ? nullptr : "MAP");
  // zoom label
  const char *ln = MapView::LEVEL_NAMES[level];
  int w = textW(ln, &FreeSansBold9pt7b);
  cv->fillRoundRect(6, 30, w + 14, 22, 11, BG);
  text(ln, 13, 46, &FreeSansBold9pt7b, ACCENT);
  if (level > 0) { northArrow(hUp ? heading : 0); scaleBar(); }
  if (!live) {
    cv->fillRoundRect(40, 196, 160, 24, 6, BG);
    text(gpsInfo.alive() ? "Waiting for GPS" : "No GPS data", 120, 213, &FreeSansBold9pt7b, WARN, 1);
  } else if (inRide) {     // speed + distance boxes, satnav style
    char v[16], b[24];
    fmtSpeed(v, spd(ride.speedKmh)); snprintf(b, sizeof(b), "%s", v);
    cv->fillRoundRect(146, 184, 90, 52, 8, BG); cv->drawRoundRect(146, 184, 90, 52, 8, RULE);
    tiny(cfg.imperial ? "MPH" : "KM/H", 154, 189, ACCENT);
    text(b, 228, 228, &FreeSansBold18pt7b, TXT, 2);
    fmtDist(v, dist(ride.distM));
    snprintf(b, sizeof(b), "%s %s", v, cfg.imperial ? "mi" : "km");
    int bw = textW(b, &FreeSansBold12pt7b) + 14;
    cv->fillRoundRect(4, 182, bw, 26, 6, BG);
    text(b, 11, 202, &FreeSansBold12pt7b, TXT);
  } else if (level == 0) {
    char b[40]; snprintf(b, sizeof(b), "%.4f, %.4f", lat, lon);
    int w2 = textW(b, &FreeSansBold9pt7b) + 16;
    cv->fillRoundRect(120 - w2 / 2, 218, w2, 20, 10, BG);
    text(b, 120, 233, &FreeSansBold9pt7b, MUTED, 1);
  }
}

#include "DevMode.h"

// ---- phone link screen ----
int phoneSel = 0, phoneRides = 0;
uint32_t linkStart = 0;

int countRides() {
  if (!sdOk) return 0;
  int n = 0;
  File dir = SD.open("/rides");
  if (dir) { for (File f = dir.openNextFile(); f; f = dir.openNextFile()) { if (!f.isDirectory()) n++; f.close(); } dir.close(); }
  return n;
}

void startLink() {
  digitalWrite(PIN_GPS_EN, HIGH);        // GPS off while linked: saves power, keeps the receiver out of the radio's way
  PhoneLink::start(FW_VERSION);
  linkStart = millis();
}
void stopLink() {
  PhoneLink::stop();
  digitalWrite(PIN_GPS_EN, LOW);         // GPS back on
}

void bluetoothGlyph(int x, int y, int s, uint16_t c) {   // the runic B, s = half height
  int w = s / 2;
  for (int d = 0; d < 3; d++) {
    cv->drawLine(x + d - 1, y - s, x + d - 1, y + s, c);
    cv->drawLine(x - 1, y - s + d, x + w, y - s / 2 + d, c);
    cv->drawLine(x + w, y - s / 2 + d, x - w - 1, y + s / 2 + d - 1, c);
    cv->drawLine(x - 1, y + s - d, x + w, y + s / 2 - d, c);
    cv->drawLine(x + w, y + s / 2 - d, x - w - 1, y - s / 2 - d + 1, c);
  }
}

void drawPhone() {
  cv->fillScreen(BG);
  statusBar("PHONE");
  PhoneLink::Phase ph = PhoneLink::phase();
  int cx = 120, cy = 86;
  char b[48];
  if (ph == PhoneLink::OFF) {
    cv->fillCircle(cx, cy, 34, PANEL);
    bluetoothGlyph(cx, cy, 20, ACCENT);
    text("Link to the app", 120, 146, &FreeSansBold12pt7b, TXT, 1);
    snprintf(b, sizeof(b), sdOk ? "%d ride%s on the SD card" : "No SD card", phoneRides, phoneRides == 1 ? "" : "s");
    text(b, 120, 168, &FreeSans9pt7b, MUTED, 1);
    cv->fillRoundRect(20, 186, 200, 40, 8, ACCENT);
    text("Start link", 120, 213, &FreeSansBold12pt7b, INK, 1);
    return;
  }
  bool conn = ph == PhoneLink::CONNECTED;
  uint16_t col = conn ? GOOD : ACCENT;
  // pulsing rings while waiting
  if (!conn) {
    uint32_t t = (millis() - linkStart) % 1500;
    for (int k = 0; k < 3; k++) {
      int r = 36 + ((t + k * 500) % 1500) * 22 / 1500;
      uint16_t rc = r < 44 ? ACCENT : r < 51 ? MUTED : FAINT;
      cv->drawCircle(cx, cy, r, rc);
    }
  } else {
    cv->drawCircle(cx, cy, 40, GOOD); cv->drawCircle(cx, cy, 41, GOOD);
  }
  cv->fillCircle(cx, cy, 34, PANEL);
  bluetoothGlyph(cx, cy, 20, col);
  text(conn ? "Phone connected" : PhoneLink::status, 120, 150, &FreeSansBold12pt7b, conn ? GOOD : TXT, 1);
  if (!conn) {
    text("Open the app and tap", 120, 172, &FreeSans9pt7b, MUTED, 1);
    text("Link to device", 120, 190, &FreeSansBold9pt7b, ACCENT, 1);
  } else if (PhoneLink::curSize) {
    int pct = (int)(100ULL * PhoneLink::curOffset / PhoneLink::curSize);
    cv->drawRoundRect(20, 162, 200, 14, 4, RULE);
    cv->fillRoundRect(22, 164, 196 * pct / 100, 10, 3, ACCENT);
    snprintf(b, sizeof(b), "%s  %d%%", PhoneLink::curName, pct);
    text(b, 120, 196, &FreeSans9pt7b, TXT, 1);
  } else {
    text("Pick rides in the app", 120, 180, &FreeSans9pt7b, MUTED, 1);
  }
  cv->drawFastHLine(0, 210, 240, RULE);
  tiny("GPS OFF WHILE LINKED", 8, 222, FAINT);
  tiny("BACK = STOP", 166, 222, MUTED);
}

void render() {
  switch (state) {
    case ST_MENU:     drawMenu(); break;
    case ST_MAP:      cv->fillScreen(BG); drawMapView(false); break;
    case ST_WAITFIX:  drawWaitFix(); break;
    case ST_RIDE:     drawRide(); break;
    case ST_RIDEMENU: drawRideMenu(); break;
    case ST_SUMMARY:  drawSummary(); break;
    case ST_SETTINGS: drawSettings(); break;
    case ST_GPS:      drawGps(); break;
    case ST_SYSTEM:   drawSystem(); break;
    case ST_CONFIRM:  drawConfirm(); break;
    case ST_PHONE:    drawPhone(); break;
    case ST_DEV:      Dev::render(); break;
  }
  if (Dev::showTiming) {
    char b[16]; snprintf(b, sizeof(b), "%lums", (unsigned long)Dev::lastRenderMs);
    cv->fillRect(0, 230, 40, 10, BG); tiny(b, 1, 231, WARN);
  }
  push();
}

// ================================================================= sensors
void readSensors() {
  uint32_t a = 0, b = 0;
  for (int i = 0; i < 8; i++) { a += analogReadMilliVolts(PIN_VBAT); b += analogReadMilliVolts(PIN_VBUS); }
  float nb = a / 8.0f * VBAT_RATIO / 1000.0f, nu = b / 8.0f * VBUS_RATIO / 1000.0f;
  vbat = vbat == 0 ? nb : vbat * 0.8f + nb * 0.2f;
  vbus = nu;

  if (bmeOk) {
    tempRaw = bme.readTemperature();
    float kmh = gps.speed.isValid() && gps.location.age() < 3000 ? gps.speed.kmph() : 0;
    tempC = correctTemp(tempRaw, kmh);
    humPct = bme.readHumidity();
    presHpa = bme.readPressure() / 100.0f;
    float a2 = bme.readAltitude(1013.25f);
    baroAlt = isnan(baroAlt) ? a2 : baroAlt * 0.7f + a2 * 0.3f;
    if (!altCalibrated && gpsGood() && gps.altitude.isValid() && gps.hdop.hdop() < 2.5f && gps.satellites.value() >= 6) {
      altOffset = gps.altitude.meters() - baroAlt;
      altCalibrated = true;
      ride.climbRef = NAN;          // don't count the calibration step as climbing
    }
  }
}

// ================================================================= ride control
void isoTime(char *b, size_t n) {
  if (gps.date.isValid() && gps.time.isValid())
    snprintf(b, n, "%04d-%02d-%02dT%02d:%02d:%02dZ", gps.date.year(), gps.date.month(), gps.date.day(),
             gps.time.hour(), gps.time.minute(), gps.time.second());
  else b[0] = 0;
}

void beginRide() {
  ride.start();
  MapView::clearTrail();
  page = 0;
  if (cfg.logGpx && sdOk) {
    char name[32];
    TimeUtil::Local l;
    if (localTime(l)) snprintf(name, sizeof(name), "%04d-%02d-%02d_%02d%02d%02d", l.year, l.month, l.day, l.hour, l.minute, l.second);
    else snprintf(name, sizeof(name), "ride_%lu", (unsigned long)millis());
    if (!gpx.open(name)) Serial.println("GPX: could not create file");
  }
  state = ST_RIDE;
}

void finishRide(bool save) {
  ride.active = false;
  if (save) gpx.close(); else gpx.discard();
  state = save ? ST_SUMMARY : ST_MENU;
  sel = 0;
}

void setPaused(bool p) {
  ride.paused = p;
  if (p) gpx.pause();
}

// ================================================================= input
void handleInput() {
  BtnEvent up = btnUp.poll(), ok = btnOk.poll(), down = btnDown.poll(), back = btnBack.poll();
  if (!up && !ok && !down && !back) return;
  dirty = true;

  auto listNav = [&](int n) {
    if (up == BTN_SHORT) sel = (sel + n - 1) % n;
    if (down == BTN_SHORT) sel = (sel + 1) % n;
  };

  switch (state) {
    case ST_MENU:
      listNav(5);
      if (ok == BTN_SHORT) {
        State next[] = {ST_WAITFIX, ST_MAP, ST_GPS, ST_PHONE, ST_SETTINGS};
        state = next[sel];
        if (state == ST_PHONE) { phoneSel = 0; phoneRides = countRides(); }
        if (state == ST_SETTINGS) sel = 0;
        if (state == ST_GPS) gpsPage = 0;
      }
      break;

    case ST_WAITFIX:
      if (ok == BTN_SHORT && gpsGood()) beginRide();
      else if (ok == BTN_LONG) beginRide();
      if (back == BTN_SHORT) { state = ST_MENU; sel = 0; }
      break;

    case ST_RIDE:
      if (up == BTN_SHORT) page = (page + NUM_PAGES - 1) % NUM_PAGES;
      if (down == BTN_SHORT) page = (page + 1) % NUM_PAGES;
      if (ok == BTN_SHORT) setPaused(!ride.paused);
      if (ok == BTN_LONG || back == BTN_SHORT) { setPaused(true); state = ST_RIDEMENU; sel = 0; }
      break;

    case ST_RIDEMENU:
      listNav(3);
      if (back == BTN_SHORT) { setPaused(false); state = ST_RIDE; }
      if (ok == BTN_SHORT) {
        if (sel == 0) { setPaused(false); state = ST_RIDE; }
        else if (sel == 1) finishRide(true);
        else { pending = P_DISCARD; confirmReturn = ST_RIDEMENU; state = ST_CONFIRM; sel = 0; }
      }
      break;

    case ST_SUMMARY:
      if (ok == BTN_SHORT || back == BTN_SHORT) { state = ST_MENU; sel = 0; }
      break;

    case ST_GPS:
      if (up == BTN_SHORT) gpsPage = (gpsPage + GPS_PAGES - 1) % GPS_PAGES;
      if (down == BTN_SHORT) gpsPage = (gpsPage + 1) % GPS_PAGES;
      if (ok == BTN_SHORT || back == BTN_SHORT) { state = ST_MENU; sel = 2; }
      break;

    case ST_SYSTEM:
      if (ok == BTN_SHORT || back == BTN_SHORT) { state = ST_SETTINGS; sel = 9; }
      break;

    case ST_DEV:
      if (Dev::input(up, ok, down, back) == 1) { state = ST_SETTINGS; sel = 10; }
      break;

    case ST_PHONE:
      if (PhoneLink::phase() == PhoneLink::OFF) {
        if (ok == BTN_SHORT) startLink();
        if (back == BTN_SHORT) { state = ST_MENU; sel = 3; }
      } else {
        if (back == BTN_SHORT || ok == BTN_LONG) { stopLink(); state = ST_MENU; sel = 3; }
      }
      break;

    case ST_MAP:
      if (up == BTN_SHORT && cfg.mapLevel < MapView::LEVELS - 1) { cfg.mapLevel++; cfg.save(); }
      if (down == BTN_SHORT && cfg.mapLevel > 0) { cfg.mapLevel--; cfg.save(); }
      if (ok == BTN_LONG) { cfg.headingUp = !cfg.headingUp; cfg.save(); }
      if (ok == BTN_SHORT || back == BTN_SHORT) { state = ST_MENU; sel = 1; }
      break;

    case ST_SETTINGS:
      listNav(SET_N);
      if (back == BTN_SHORT) { state = ST_MENU; sel = 4; break; }
      if (ok == BTN_SHORT || ok == BTN_LONG) {
        int step = ok == BTN_LONG ? -1 : 1;
        switch (sel) {
          case 0: cfg.imperial = !cfg.imperial; break;
          case 1: cfg.autoPause = !cfg.autoPause; break;
          case 2: cfg.brightness = cfg.brightness % 4 + 1; applyBrightness(); break;
          case 3: cfg.tzOffset += step; if (cfg.tzOffset > 14) cfg.tzOffset = -12; if (cfg.tzOffset < -12) cfg.tzOffset = 14; break;
          case 4: cfg.euDst = !cfg.euDst; break;
          case 5: cfg.logGpx = !cfg.logGpx; break;
          case 6: cfg.flip = !cfg.flip; tft.setRotation(cfg.flip ? 2 : 0); break;
          case 7: cfg.headingUp = !cfg.headingUp; break;
          case 8: cfg.mapLevel = (cfg.mapLevel + MapView::LEVELS + step) % MapView::LEVELS; break;
          case 9: state = ST_SYSTEM; return;
          case 10: state = ST_DEV; Dev::pageId = 0; return;
          case 11: pending = P_REBOOT; confirmReturn = ST_SETTINGS; state = ST_CONFIRM; sel = 0; return;
          case 12: pending = P_RESET; confirmReturn = ST_SETTINGS; state = ST_CONFIRM; sel = 0; return;
          case 13: state = ST_MENU; sel = 4; return;
        }
        cfg.save();
      }
      break;

    case ST_CONFIRM:
      if (up == BTN_SHORT || down == BTN_SHORT) sel = 1 - sel;
      if (back == BTN_SHORT) { state = confirmReturn; sel = 0; break; }
      if (ok == BTN_SHORT) {
        if (sel == 1) {
          if (pending == P_DISCARD) { finishRide(false); pending = P_NONE; return; }
          if (pending == P_REBOOT) {
            cv->fillScreen(BG); text("Rebooting", 120, 128, &FreeSansBold18pt7b, ACCENT, 1); push();
            delay(400); ESP.restart();
          }
          if (pending == P_RESET) { cfg.reset(); applyBrightness(); tft.setRotation(cfg.flip ? 2 : 0); }
        }
        pending = P_NONE;
        state = confirmReturn;
        sel = 0;
      }
      break;
  }
}

// ================================================================= setup / loop
void splash() {
  cv->fillScreen(BG);
  cv->drawBitmap(120 - LOGO_W / 2, 18, LOGO_BITS, LOGO_W, LOGO_H, ACCENT);
  cv->fillRect(70, 180, 100, 2, RULE);
  text("BIKEPUTER", 120, 202, &FreeSansBold9pt7b, TXT, 1);
  tiny("v" FW_VERSION, 120 - (strlen("v" FW_VERSION) * 6) / 2, 216, MUTED);
  push();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  btnUp.begin(); btnOk.begin(); btnDown.begin(); btnBack.begin();
  static Button *btnList[] = {&btnUp, &btnOk, &btnDown, &btnBack, nullptr};
  startButtonTask(btnList);
  pinMode(PIN_SD_CS, OUTPUT);  digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_TFT_CS, OUTPUT); digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_GPS_EN, OUTPUT); digitalWrite(PIN_GPS_EN, LOW);   // GPS on from boot (faster fix)
  analogReadResolution(12);

  cfg.load();

  ledcSetup(0, 5000, 8);
  ledcAttachPin(PIN_TFT_BL, 0);
  ledcWrite(0, 255);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
  tft.init(240, 240, TFT_SPI_MODE);
  tft.setRotation(cfg.flip ? 2 : 0);
  tft.setSPISpeed(40000000);
  cv = new GFXcanvas16(240, 240);
  cv->setTextWrap(false);
  splash();
  applyBrightness();

  Serial1.setRxBufferSize(2048);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  Wire.begin(PIN_SDA, PIN_SCL);
  bmeOk = bme.begin(0x76, &Wire) || bme.begin(0x77, &Wire);
  sdOk = SD.begin(PIN_SD_CS, SPI, 20000000);
  if (sdOk) sdTotal = SD.totalBytes();
  MapView::begin(sdOk);
  readSensors();
  Serial.printf("Bikeputer v%s  BME280:%d  SD:%d\n", FW_VERSION, bmeOk, sdOk);
  delay(900);
}

void loop() {
  static uint32_t tSensors = 0, tDraw = 0;
  uint32_t now = millis();

  while (Serial1.available()) {
    char c = Serial1.read();
    if (Dev::simOn) continue;          // simulator owns the GPS while it's on
    gps.encode(c);
    gpsInfo.feed(c);
    Dev::onGpsChar(c);
  }
  Dev::tick(now);
  if (gps.location.isUpdated()) {
    double lat = gps.location.lat(), lon = gps.location.lng();
    float hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99;
    int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    ride.onFix(lat, lon, gps.speed.isValid() ? gps.speed.kmph() : 0, hdop, sats);
    static uint32_t lastLogged = 0xFFFFFFFF;
    uint32_t tv = gps.time.isValid() ? gps.time.value() / 100 : 0;      // hhmmss: RMC and GGA both update the fix
    if (ride.active && !ride.paused && !ride.autoPaused && gpsGood() && tv != lastLogged) {
      lastLogged = tv;
      char iso[24]; isoTime(iso, sizeof(iso));
      gpx.point(lat, lon, currentAltitude(), iso, tempC, tempRaw);
      MapView::addTrail(lat, lon);
    }
    if (gps.speed.isValid() && gps.speed.kmph() > 4 && gps.course.isValid()) heading = gps.course.deg();
    if (gpsGood() && (lastPosSave == 0 || millis() - lastPosSave > 600000)) {   // remember position every 10 min
      cfg.lastLat = lat; cfg.lastLon = lon; cfg.save(); lastPosSave = millis();
    }
  }

  // set the ESP32 clock from GPS once, so files on the SD card get the right date
  static bool clockSet = false;
  if (!clockSet && gps.date.isValid() && gps.time.isValid() && gps.date.year() >= 2025 && gps.time.age() < 2000) {
    int64_t e = TimeUtil::toEpoch(gps.date.year(), gps.date.month(), gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second());
    struct timeval tvs = {(time_t)e, 0};
    settimeofday(&tvs, nullptr);
    clockSet = true;
  }

  if (now - tSensors >= 1000) {
    tSensors = now;
    readSensors();
    ride.onAltitude(currentAltitude(), !ride.autoPaused && altCalibrated);   // climb only counts on the calibrated barometer
  }

  ride.tick(cfg.autoPause);
  PhoneLink::service();
  handleInput();

  uint32_t period = (state == ST_RIDE || state == ST_WAITFIX || state == ST_GPS || state == ST_MAP || state == ST_PHONE || (state == ST_DEV && Dev::wantsFastRedraw())) ? 250 : 500;
  if (dirty || now - tDraw >= period) {
    tDraw = now; dirty = false;
    uint32_t t0 = millis();
    render();
    Dev::lastRenderMs = millis() - t0;
  }

  digitalWrite(PIN_LED, ride.active && !ride.paused && (now % 2000) < 80);
}
