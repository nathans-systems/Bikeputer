// Developer menu: battery tests, live readouts, GPS simulator, NMEA console, button/screen/SD tests.
// Included by main.cpp after its drawing helpers, so it can use them directly.
#pragma once
#include <esp_sleep.h>
#include <driver/gpio.h>

namespace Dev {

// ------------------------------------------------------------------ shared state
bool simOn = false;           // GPS simulator replaces the real receiver
bool showTiming = false;      // draw render time in the corner
uint32_t lastRenderMs = 0;

const char *const ITEMS[] = {"Battery test", "Live readouts", "GPS simulator", "NMEA console", "Button test",
                             "Screen test", "SD speed test", "Render timer", "Back"};
const int N_ITEMS = 9;
int devSel = 0;

// generic list (same look as Settings)
void drawList(const char *title, const char *const *items, String *vals, int n, int s) {
  cv->fillScreen(BG);
  statusBar(title);
  const int h = 43, visible = 5;
  int first = s - 2; if (first < 0) first = 0; if (first > n - visible) first = n - visible; if (first < 0) first = 0;
  for (int i = first; i < first + visible && i < n; i++) {
    int y = 25 + (i - first) * h;
    bool on = i == s;
    if (on) cv->fillRect(0, y, 236, h, ACCENT); else cv->drawFastHLine(12, y + h - 1, 212, RULE);
    text(items[i], 14, y + 29, &FreeSansBold12pt7b, on ? INK : (i == n - 1 ? MUTED : TXT));
    if (vals && vals[i].length()) {
      int w = textW(vals[i].c_str(), &FreeSansBold9pt7b);
      if (on) cv->fillRoundRect(222 - w - 14, y + 11, w + 16, 22, 11, INK);
      else cv->drawRoundRect(222 - w - 14, y + 11, w + 16, 22, 11, FAINT);
      text(vals[i].c_str(), 216, y + 27, &FreeSansBold9pt7b, on ? ACCENT : TXT, 2);
    }
  }
  if (n > visible) {
    int trackH = 215, barH = trackH * visible / n, barY = 25 + (trackH - barH) * first / (n - visible);
    cv->fillRect(237, 25, 3, trackH, PANEL);
    cv->fillRect(237, barY, 3, barH, ACCENT);
  }
}

// precise battery reading: 64 ADC samples, mean and spread
float measureVbat(float *noiseMv = nullptr) {
  const int N = 64;
  float s = 0, s2 = 0;
  for (int i = 0; i < N; i++) { float v = analogReadMilliVolts(PIN_VBAT) * VBAT_RATIO; s += v; s2 += v * v; delayMicroseconds(200); }
  float m = s / N;
  if (noiseMv) *noiseMv = sqrtf(fmaxf(0, s2 / N - m * m));
  return m / 1000.0f;
}
bool onUsb() { return analogReadMilliVolts(PIN_VBUS) * VBUS_RATIO > 4000; }

void setBacklight(int duty) { ledcWrite(0, 255 - constrain(duty, 0, 255)); }   // P-FET: low = on
void gpsPower(bool on) { digitalWrite(PIN_GPS_EN, on ? LOW : HIGH); }

String clockStamp() {
  time_t t = time(nullptr);
  if (t < 1700000000) return String("uptime ") + String(millis() / 1000) + " s";
  int64_t e = t;
  TimeUtil::Local l = TimeUtil::toLocal(e, cfg.tzOffset, cfg.euDst, 2026);
  char b[24]; snprintf(b, sizeof(b), "%04d-%02d-%02d %02d:%02d", l.year, l.month, l.day, l.hour, l.minute);
  return String(b);
}
String fileStamp() {
  time_t t = time(nullptr);
  char b[24];
  if (t < 1700000000) { snprintf(b, sizeof(b), "t%lu", (unsigned long)(millis() / 1000)); return String(b); }
  TimeUtil::Local l = TimeUtil::toLocal((int64_t)t, cfg.tzOffset, cfg.euDst, 2026);
  snprintf(b, sizeof(b), "%04d%02d%02d-%02d%02d", l.year, l.month, l.day, l.hour, l.minute);
  return String(b);
}
String hms(uint32_t s) { char b[16]; snprintf(b, sizeof(b), "%lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60)); return String(b); }

// ------------------------------------------------------------------ battery test
enum Kind { QUICK, DISCHARGE, CHARGE };
struct Batt {
  Kind kind = QUICK;
  bool running = false, finished = false, cutoff = false;
  uint32_t t0 = 0, lastSample = 0, interval = 1000;
  float *v = nullptr; uint32_t *ts = nullptr; int n = 0, cap = 0;
  int phase = 0;                 // quick check: 0 rest, 1 backlight, 2 backlight+GPS, 3 recover
  float pm[4] = {0}, pn[4] = {0}; int pc[4] = {0};
  float noise = 0;
  int lowCount = 0;
  bool usbAtStart = false;
  String csv, txt;
  String report;                 // last report text
  uint16_t curve[11] = {0};      // learned voltage (mV) at 0,10..100 %
  bool curveReady = false;
  uint32_t sleepAt = 0;
} B;

const char *const BATT_ITEMS[] = {"Quick check", "Discharge test", "Charge test", "Last report", "Back"};
int battSel = 0;
String battMsg;                  // shown when a test can't start

void logRow(uint32_t s, float v) {
  if (!sdOk) return;
  File f = SD.open(B.csv, FILE_APPEND);
  if (!f) return;
  f.printf("%lu,%.3f,%d,%d,%.1f\n", (unsigned long)s, v, batteryPct(v), onUsb() ? 1 : 0, tempRaw);
  f.close();
}

bool startTest(Kind k) {
  bool usb = onUsb();
  if (k == DISCHARGE && usb) { battMsg = "Unplug USB first - the charger would keep the battery full."; return false; }
  if (k == CHARGE && !usb) { battMsg = "Plug in USB first - this test times a charge."; return false; }
  battMsg = "";
  if (!B.v) { B.cap = 30000; B.v = (float *)ps_malloc(B.cap * 4); B.ts = (uint32_t *)ps_malloc(B.cap * 4); }
  B.kind = k; B.running = true; B.finished = false; B.cutoff = false; B.n = 0; B.phase = 0; B.lowCount = 0;
  for (int i = 0; i < 4; i++) { B.pm[i] = 0; B.pn[i] = 0; B.pc[i] = 0; }
  B.t0 = millis(); B.lastSample = 0; B.usbAtStart = usb; B.curveReady = false; B.sleepAt = 0;
  B.interval = k == QUICK ? 1000 : 10000;
  const char *tag = k == QUICK ? "quick" : k == DISCHARGE ? "discharge" : "charge";
  if (sdOk) SD.mkdir("/battery");
  String base = String("/battery/") + fileStamp() + "-" + tag;
  B.csv = base + ".csv"; B.txt = base + ".txt";
  if (sdOk) { File f = SD.open(B.csv, FILE_WRITE); if (f) { f.println("seconds,volts,pct_est,usb,temp_c"); f.close(); } }
  if (k == QUICK) { setBacklight(15); gpsPower(false); }
  else { applyBrightness(); gpsPower(true); }      // ride-like load
  Serial.printf("[batt] %s test started, %s\n", tag, usb ? "on USB" : "on battery");
  return true;
}

void saveReport() {
  Serial.println("----- battery report -----");
  Serial.print(B.report);
  Serial.println("--------------------------");
  if (!sdOk) return;
  File f = SD.open(B.txt, FILE_WRITE);
  if (f) { f.print(B.report); f.close(); }
  f = SD.open("/battery/last.txt", FILE_WRITE);
  if (f) { f.print(B.report); f.close(); }
}

void finishQuick() {
  float rest = B.pm[0], bl = B.pm[1], full = B.pm[2], rec = B.pm[3];
  float sagBl = (rest - bl) * 1000, sagFull = (rest - full) * 1000, recov = (rest - rec) * 1000;
  String verdict;
  if (B.usbAtStart) verdict = "On USB: the charger hides sag, so this can't judge the battery. Unplug and run again.";
  else if (sagFull < 80) verdict = "GOOD - voltage holds well under load.";
  else if (sagFull < 150) verdict = "FAIR - some sag under load; fine for riding.";
  else verdict = "WEAK - big sag under load: worn cell, high resistance or a loose connection.";
  char b[700];
  snprintf(b, sizeof(b),
           "BATTERY QUICK CHECK\n%s\nFirmware v%s\nPower: %s\n\n"
           "Resting:      %.3f V (%d%%)\n"
           "ADC noise:    %.1f mV\n"
           "Backlight on: %.3f V (-%.0f mV)\n"
           "+ GPS on:     %.3f V (-%.0f mV)\n"
           "Recovered:    %.3f V (%+.0f mV)\n\n"
           "Verdict: %s\n",
           clockStamp().c_str(), FW_VERSION, B.usbAtStart ? "USB connected" : "battery only",
           rest, batteryPct(rest), B.noise, bl, sagBl, full, sagFull, rec, -recov, verdict.c_str());
  B.report = b;
}

// voltage at a given fraction of the run, from the sample list (median of nearby samples)
float vAtTime(uint32_t s) {
  int best = 0;
  for (int i = 0; i < B.n; i++) if (B.ts[i] <= s) best = i;
  float w[7]; int c = 0;
  for (int i = best - 3; i <= best + 3; i++) if (i >= 0 && i < B.n) w[c++] = B.v[i];
  for (int i = 1; i < c; i++) { float x = w[i]; int j = i; while (j > 0 && w[j - 1] > x) { w[j] = w[j - 1]; j--; } w[j] = x; }
  return c ? w[c / 2] : 0;
}

void finishDischarge(const char *why) {
  uint32_t T = B.n ? B.ts[B.n - 1] : 0;
  String s = "BATTERY DISCHARGE TEST\n" + clockStamp() + "\nFirmware v" FW_VERSION "\nLoad: ride (screen " +
             String(cfg.brightness * 25) + "%, GPS on)\nEnded: " + why + "\n\n";
  if (B.n < 2) { B.report = s + "Not enough samples.\n"; return; }
  char b[96];
  snprintf(b, sizeof(b), "Start:   %.3f V\nEnd:     %.3f V\nRuntime: %s\n", B.v[0], B.v[B.n - 1], hms(T).c_str());
  s += b;
  if (B.cutoff) {
    // learn the curve: with a steady load, time left is proportional to charge left
    for (int k = 0; k <= 10; k++) B.curve[k] = (uint16_t)(vAtTime((uint32_t)(T * (1.0f - k / 10.0f))) * 1000);
    B.curve[0] = (uint16_t)(B.v[B.n - 1] * 1000);
    for (int k = 1; k <= 10; k++) if (B.curve[k] < B.curve[k - 1]) B.curve[k] = B.curve[k - 1];
    B.curveReady = true;
    s += "\nVoltage at charge left:\n";
    for (int k = 10; k >= 0; k -= 2) { snprintf(b, sizeof(b), "  %3d%%  %.2f V  (%s in)\n", k * 10, B.curve[k] / 1000.0f, hms((uint32_t)(T * (1 - k / 10.0f))).c_str()); s += b; }
    snprintf(b, sizeof(b), "\nRide time on a full charge\nat this load: about %.1f h\n", T / 3600.0f);
    s += b;
    s += "\nOK on the report screen\nsaves this curve for the\nbattery % shown everywhere.\n";
  } else {
    float hrs = T / 3600.0f, dv = B.v[0] - B.v[B.n - 1];
    snprintf(b, sizeof(b), "Dropped %.0f mV in %.1f h\n(stopped before empty,\nno curve learned)\n", dv * 1000, hrs);
    s += b;
  }
  B.report = s;
}

void finishCharge(const char *why) {
  uint32_t T = B.n ? B.ts[B.n - 1] : 0;
  String s = "BATTERY CHARGE TEST\n" + clockStamp() + "\nFirmware v" FW_VERSION "\nEnded: " + why + "\n\n";
  if (B.n < 2) { B.report = s + "Not enough samples.\n"; return; }
  char b[96];
  snprintf(b, sizeof(b), "Start:   %.3f V (%d%%)\nEnd:     %.3f V\nTotal:   %s\n\n", B.v[0], batteryPct(B.v[0]), B.v[B.n - 1], hms(T).c_str());
  s += b;
  const float marks[] = {3.8f, 4.0f, 4.1f, 4.15f};
  for (float m : marks) {
    int i = 0; while (i < B.n && B.v[i] < m) i++;
    if (i < B.n) { snprintf(b, sizeof(b), "Reached %.2f V after %s\n", m, hms(B.ts[i]).c_str()); s += b; }
  }
  B.report = s;
}

void stopTest(const char *why) {
  if (!B.running) return;
  B.running = false; B.finished = true;
  if (B.kind == QUICK) finishQuick();
  else if (B.kind == DISCHARGE) finishDischarge(why);
  else finishCharge(why);
  applyBrightness(); gpsPower(true);
  saveReport();
}

void sleepToProtect() {
  setBacklight(0); gpsPower(false);
  gpio_hold_en((gpio_num_t)PIN_TFT_BL); gpio_hold_en((gpio_num_t)PIN_GPS_EN);
  gpio_deep_sleep_hold_en();
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BTN_OK, 0);
  Serial.println("[batt] battery empty: deep sleep, press OK to wake");
  Serial.flush();
  esp_deep_sleep_start();
}

void battTick(uint32_t now) {
  if (B.sleepAt && now > B.sleepAt && !onUsb()) sleepToProtect();
  if (!B.running || now - B.lastSample < B.interval) return;
  B.lastSample = now;
  uint32_t s = (now - B.t0) / 1000;
  float nz; float v = measureVbat(&nz);
  if (B.n < B.cap) { B.v[B.n] = v; B.ts[B.n] = s; B.n++; }
  logRow(s, v);
  if (B.kind == QUICK) {
    int ph = s / 20;                                // 20 s per phase
    if (ph != B.phase && ph < 4) {
      B.phase = ph;
      if (ph == 1) setBacklight(255);
      if (ph == 2) gpsPower(true);
      if (ph == 3) { setBacklight(15); gpsPower(false); }
    }
    if (ph >= 4) { stopTest("done"); return; }
    if (s % 20 >= 10) { B.pm[ph] = (B.pm[ph] * B.pc[ph] + v) / (B.pc[ph] + 1); B.pc[ph]++; if (ph == 0) B.noise = nz; }
  } else if (B.kind == DISCHARGE) {
    if (onUsb()) { stopTest("USB plugged in"); return; }
    B.lowCount = v < 3.30f ? B.lowCount + 1 : 0;
    if (B.lowCount >= 3) { B.cutoff = true; stopTest("reached 3.30 V (empty)"); B.sleepAt = now + 120000; }
  } else {
    if (!onUsb()) { stopTest("USB unplugged"); return; }
    if (B.n > 60 && v > 4.15f) {
      float mn = 9, mx = 0;
      for (int i = B.n - 60; i < B.n; i++) { mn = fminf(mn, B.v[i]); mx = fmaxf(mx, B.v[i]); }
      if (mx - mn < 0.008f) stopTest("full (voltage flat for 10 min)");
    }
    if (s > 8 * 3600) stopTest("8 h limit");
  }
}

void drawGraph(int x, int y, int w, int h) {
  cv->drawRect(x, y, w, h, RULE);
  if (B.n < 2) return;
  float mn = 9, mx = 0;
  for (int i = 0; i < B.n; i++) { mn = fminf(mn, B.v[i]); mx = fmaxf(mx, B.v[i]); }
  if (mx - mn < 0.05f) { float c = (mx + mn) / 2; mn = c - 0.025f; mx = c + 0.025f; }
  uint32_t T = B.ts[B.n - 1] ? B.ts[B.n - 1] : 1;
  int px = -1, py = -1;
  for (int i = 0; i < B.n; i++) {
    int X = x + 1 + (int)((w - 3) * (float)B.ts[i] / T), Y = y + h - 2 - (int)((h - 3) * (B.v[i] - mn) / (mx - mn));
    if (px >= 0) cv->drawLine(px, py, X, Y, ACCENT);
    px = X; py = Y;
  }
  char b[16];
  snprintf(b, sizeof(b), "%.2f", mx); tiny(b, x + 3, y + 3, MUTED);
  snprintf(b, sizeof(b), "%.2f", mn); tiny(b, x + 3, y + h - 10, MUTED);
}

void drawBattRun() {
  cv->fillScreen(BG);
  const char *title = B.kind == QUICK ? "QUICK" : B.kind == DISCHARGE ? "DRAIN" : "CHARGE";
  statusBar(title);
  char b[48];
  float v = B.n ? B.v[B.n - 1] : measureVbat();
  snprintf(b, sizeof(b), "%.3f", v);
  SevenSeg::draw(*cv, 200, 34, 46, b, TXT, SevenSeg::RIGHT);
  text("V", 232, 78, &FreeSansBold12pt7b, ACCENT, 2);
  uint32_t s = (millis() - B.t0) / 1000;
  if (B.kind == QUICK) {
    static const char *const ph[] = {"Resting (screen dim, GPS off)", "Backlight 100%", "Backlight + GPS", "Recovering", "Done"};
    snprintf(b, sizeof(b), "Step %d/4  %lus", B.phase + 1, (unsigned long)(80 - (s > 80 ? 80 : s)));
    text(b, 8, 108, &FreeSansBold9pt7b, ACCENT);
    text(ph[B.phase > 4 ? 4 : B.phase], 8, 128, &FreeSans9pt7b, TXT);
  } else {
    snprintf(b, sizeof(b), "%d%%   %s", batteryPct(v), hms(s).c_str());
    text(b, 8, 108, &FreeSansBold9pt7b, ACCENT);
    text(B.kind == DISCHARGE ? "Ride load until 3.30 V" : "Charging until full", 8, 128, &FreeSans9pt7b, MUTED);
  }
  drawGraph(6, 138, 228, 72);
  tiny(sdOk ? ("Logging " + B.csv.substring(9)).c_str() : "No SD card: report on screen only", 6, 216, FAINT);
  tiny("Hold OK or BACK to stop", 6, 228, MUTED);
}

// ------------------------------------------------------------------ text viewer
String viewText; int viewTop = 0;
void drawViewer(const char *title) {
  cv->fillScreen(BG);
  statusBar(title);
  int y = 42, line = 0;
  int start = 0;
  cv->setFont(nullptr); cv->setTextSize(1);
  while (start < (int)viewText.length()) {
    int e = viewText.indexOf('\n', start); if (e < 0) e = viewText.length();
    String L = viewText.substring(start, e);
    // wrap at 38 chars
    while (L.length() > 38) {
      if (line >= viewTop && y < 232) { cv->setTextColor(TXT); cv->setCursor(4, y); cv->print(L.substring(0, 38)); y += 11; }
      line++; L = L.substring(38);
    }
    if (line >= viewTop && y < 232) {
      cv->setTextColor(L.startsWith("BATTERY") || L.startsWith("Verdict") ? ACCENT : TXT);
      cv->setCursor(4, y); cv->print(L); y += 11;
    }
    line++; start = e + 1;
  }
  if (B.curveReady && viewText == B.report) { cv->fillRect(0, 226, 240, 14, ACCENT); tiny("OK: use this curve for battery %", 6, 229, INK); }
}

// ------------------------------------------------------------------ other dev pages
const int NMEA_LINES = 16;
char nmea[NMEA_LINES][84]; int nmeaHead = 0, nmeaPos = 0;
char nmeaCur[84];
void onGpsChar(char c) {
  if (c == '\n' || nmeaPos >= 83) {
    nmeaCur[nmeaPos] = 0;
    if (nmeaPos > 3) { strcpy(nmea[nmeaHead], nmeaCur); nmeaHead = (nmeaHead + 1) % NMEA_LINES; }
    nmeaPos = 0; return;
  }
  if (c != '\r') nmeaCur[nmeaPos++] = c;
}

void drawNmea() {
  cv->fillScreen(BG);
  statusBar(simOn ? "NMEA (SIM)" : "NMEA");
  cv->setFont(nullptr); cv->setTextSize(1);
  for (int i = 0; i < NMEA_LINES; i++) {
    const char *l = nmea[(nmeaHead + i) % NMEA_LINES];
    cv->setTextColor(l[3] == 'G' && l[4] == 'S' ? MUTED : TXT);
    char b[40]; strncpy(b, l, 39); b[39] = 0;
    cv->setCursor(2, 32 + i * 12); cv->print(b);
  }
}

void drawLive() {
  cv->fillScreen(BG);
  statusBar("LIVE");
  char b[48]; int y = 44;
  float nz; float v = measureVbat(&nz);
  snprintf(b, sizeof(b), "%.3fV %d%% +-%.0fmV", v, batteryPct(v), nz); kv(y, "Batt", b, TXT, 19);
  snprintf(b, sizeof(b), "%.2f V", analogReadMilliVolts(PIN_VBUS) * VBUS_RATIO / 1000.0f); kv(y, "USB", b, TXT, 19);
  snprintf(b, sizeof(b), "%.1f C", temperatureRead()); kv(y, "Chip", b, TXT, 19);
  if (bmeOk) snprintf(b, sizeof(b), "%.1f air / %.1f raw", tempC, tempRaw); else strcpy(b, "-");
  kv(y, "BME", b, TXT, 19);
  snprintf(b, sizeof(b), "%uK / %uK", (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getFreePsram() / 1024)); kv(y, "Memory", b, TXT, 19);
  snprintf(b, sizeof(b), "%lu B %s", (unsigned long)gpsInfo.bytes, simOn ? "SIM" : digitalRead(PIN_GPS_EN) == LOW ? "on" : "off"); kv(y, "GPS", b, TXT, 19);
  kv(y, "Map", MapTiles::ok ? "street map" : "none", TXT, 19);
  snprintf(b, sizeof(b), "%dMHz %lums", getCpuFrequencyMhz(), (unsigned long)lastRenderMs); kv(y, "CPU", b, TXT, 19);
  kv(y, "Uptime", hms(millis() / 1000).c_str(), TXT, 19);
  const char *rr[] = {"?", "power on", "ext", "software", "panic", "int wdt", "task wdt", "wdt", "deep sleep", "brownout", "sdio"};
  int r = (int)esp_reset_reason(); kv(y, "Last reset", r >= 0 && r <= 10 ? rr[r] : "?", r == 4 || r == 9 ? ALERT : TXT, 19);
}

char btnLog[6][20]; int btnLogN = 0;
void logBtn(const char *name, BtnEvent e) {
  for (int i = 5; i > 0; i--) strcpy(btnLog[i], btnLog[i - 1]);
  snprintf(btnLog[0], 20, "%s %s", name, e == BTN_LONG ? "LONG" : "short");
  if (btnLogN < 6) btnLogN++;
}
void drawButtons() {
  cv->fillScreen(BG);
  statusBar("BUTTONS");
  const int pins[] = {PIN_BTN_UP, PIN_BTN_OK, PIN_BTN_DOWN, PIN_BTN_BACK};
  const char *nm[] = {"UP", "OK", "DOWN", "BACK"};
  for (int i = 0; i < 4; i++) {
    bool down = digitalRead(pins[i]) == LOW;
    int x = 8 + i * 58;
    cv->fillRoundRect(x, 34, 52, 40, 8, down ? ACCENT : PANEL);
    text(nm[i], x + 26, 60, &FreeSansBold9pt7b, down ? INK : TXT, 1);
  }
  for (int i = 0; i < btnLogN; i++) text(btnLog[i], 12, 104 + i * 20, &FreeSansBold9pt7b, i ? MUTED : TXT);
  tiny("Hold OK or BACK to leave", 6, 228, MUTED);
}

int screenPat = 0;
void drawScreenTest() {
  const uint16_t cols[] = {rgb(255, 0, 0), rgb(0, 255, 0), rgb(0, 0, 255), rgb(255, 255, 255), rgb(0, 0, 0)};
  if (screenPat < 5) cv->fillScreen(cols[screenPat]);
  else if (screenPat == 5) { for (int x = 0; x < 240; x++) { int g = x * 255 / 239; cv->drawFastVLine(x, 0, 80, rgb(g, 0, 0)); cv->drawFastVLine(x, 80, 80, rgb(0, g, 0)); cv->drawFastVLine(x, 160, 80, rgb(0, 0, g)); } }
  else { for (int y = 0; y < 240; y += 8) for (int x = 0; x < 240; x += 8) cv->fillRect(x, y, 8, 8, ((x + y) / 8) & 1 ? 0xFFFF : 0x0000); }
}

String sdResult;
void runSdTest() {
  if (!sdOk) { sdResult = "No SD card"; return; }
  static uint8_t buf[4096];
  for (int i = 0; i < 4096; i++) buf[i] = i * 31;
  const int KB = 1024;
  File f = SD.open("/devtest.bin", FILE_WRITE);
  if (!f) { sdResult = "Write failed"; return; }
  uint32_t t = millis();
  for (int i = 0; i < KB / 4; i++) f.write(buf, 4096);
  f.close();
  uint32_t tw = millis() - t;
  f = SD.open("/devtest.bin", FILE_READ);
  t = millis();
  while (f.read(buf, 4096) > 0) {}
  f.close();
  uint32_t tr = millis() - t;
  SD.remove("/devtest.bin");
  // random 4 KB reads from the map pack, like the map does
  String mapLine = "";
  if (MapTiles::ok && MapTiles::packSize > 1000000) {
    t = millis();
    for (int i = 0; i < 50; i++) { MapTiles::pack.seek((esp_random() % (MapTiles::packSize - 8192))); MapTiles::pack.read(buf, 4096); }
    mapLine = "\nMap random 4K: " + String((millis() - t) / 50.0f, 1) + " ms each";
  }
  char b[160];
  snprintf(b, sizeof(b), "1 MB write: %lu ms (%.0f KB/s)\n1 MB read:  %lu ms (%.0f KB/s)", (unsigned long)tw, 1024000.0f / tw, (unsigned long)tr, 1024000.0f / tr);
  sdResult = String(b) + mapLine;
  Serial.println("[dev] SD test: " + sdResult);
}

// ------------------------------------------------------------------ GPS simulator
double simLat0 = NAN, simLon0 = NAN; float simAng = 0;
uint32_t simLast = 0;
void nmeaFeed(const char *body) {
  uint8_t cs = 0; for (const char *p = body; *p; p++) cs ^= *p;
  char line[120]; snprintf(line, sizeof(line), "$%s*%02X\r\n", body, cs);
  for (const char *p = line; *p; p++) { gps.encode(*p); gpsInfo.feed(*p); onGpsChar(*p); }
}
void simTick(uint32_t now) {
  if (!simOn || now - simLast < 1000) return;
  simLast = now;
  if (isnan(simLat0)) { simLat0 = isnan(cfg.lastLat) ? 53.35 : cfg.lastLat; simLon0 = isnan(cfg.lastLon) ? -6.26 : cfg.lastLon; }
  const float R = 300, v = 6.1f;               // 300 m circle at 22 km/h
  simAng += v / R;
  double lat = simLat0 + (R * cosf(simAng)) / 111320.0, lon = simLon0 + (R * sinf(simAng)) / (111320.0 * cos(simLat0 * DEG_TO_RAD));
  float course = fmodf(simAng * RAD_TO_DEG + 90, 360);
  time_t t = time(nullptr); if (t < 1700000000) t = 1796400000 + millis() / 1000;
  struct tm g; gmtime_r(&t, &g);
  char la[20], lo[20], body[110];
  double alat = fabs(lat), alon = fabs(lon);
  snprintf(la, sizeof(la), "%02d%08.5f,%c", (int)alat, (alat - (int)alat) * 60, lat >= 0 ? 'N' : 'S');
  snprintf(lo, sizeof(lo), "%03d%08.5f,%c", (int)alon, (alon - (int)alon) * 60, lon >= 0 ? 'E' : 'W');
  snprintf(body, sizeof(body), "GNRMC,%02d%02d%02d.00,A,%s,%s,%.2f,%.1f,%02d%02d%02d,,,A", g.tm_hour, g.tm_min, g.tm_sec, la, lo, v * 1.94384f, course, g.tm_mday, g.tm_mon + 1, g.tm_year % 100);
  nmeaFeed(body);
  snprintf(body, sizeof(body), "GNGGA,%02d%02d%02d.00,%s,%s,1,12,0.7,%.1f,M,52.0,M,,", g.tm_hour, g.tm_min, g.tm_sec, la, lo, 60 + 5 * sinf(simAng));
  nmeaFeed(body);
}

// ------------------------------------------------------------------ dispatch
// pages: 0 menu, 1 battery menu, 2 battery run, 3 viewer, 4 live, 5 nmea, 6 buttons, 7 screen, 8 sd
int pageId = 0;
uint32_t backHeldSince = 0;

void render() {
  switch (pageId) {
    case 0: {
      String vals[N_ITEMS];
      vals[0] = B.running ? "Running" : "";
      vals[2] = simOn ? "On" : "Off";
      vals[7] = showTiming ? "On" : "Off";
      drawList("DEVELOPER", ITEMS, vals, N_ITEMS, devSel);
      break;
    }
    case 1: {
      String vals[5];
      vals[0] = "80 s";
      drawList("BATTERY", BATT_ITEMS, vals, 5, battSel);
      if (battMsg.length()) {
        cv->fillRoundRect(8, 150, 224, 60, 8, PANEL);
        cv->setFont(nullptr); cv->setTextColor(WARN);
        int y = 160; String m = battMsg;
        while (m.length()) { cv->setCursor(16, y); cv->print(m.substring(0, 34)); m = m.length() > 34 ? m.substring(34) : ""; y += 12; }
      }
      break;
    }
    case 2: drawBattRun(); break;
    case 3: drawViewer("REPORT"); break;
    case 4: drawLive(); break;
    case 5: drawNmea(); break;
    case 6: drawButtons(); break;
    case 7: drawScreenTest(); break;
    case 8: {
      cv->fillScreen(BG); statusBar("SD TEST");
      viewText = sdResult.length() ? sdResult : "Press OK to run (about 2 s)";
      cv->setFont(nullptr); cv->setTextSize(1); cv->setTextColor(TXT);
      int y = 50, st = 0;
      while (st < (int)viewText.length()) { int e = viewText.indexOf('\n', st); if (e < 0) e = viewText.length(); cv->setCursor(8, y); cv->print(viewText.substring(st, e)); y += 14; st = e + 1; }
      tiny("OK = run again   hold OK = leave", 6, 228, MUTED);
      break;
    }
  }
}

// returns the state main should switch to: 0 stay in dev, 1 leave to settings
int input(BtnEvent up, BtnEvent ok, BtnEvent down, BtnEvent back) {
  // holding the middle button always goes back a level (works even if BACK isn't reachable)
  if (ok == BTN_LONG && pageId != 6) {
    if (pageId == 0) return 1;
    if (pageId == 2) { if (B.running) stopTest("stopped by you"); viewText = B.report; viewTop = 0; pageId = 3; return 0; }
    pageId = pageId == 3 ? 1 : 0;
    return 0;
  }
  if (pageId == 6) {             // button test: everything is logged, hold BACK to leave
    if (up) logBtn("UP", up); if (ok) logBtn("OK", ok); if (down) logBtn("DOWN", down); if (back) logBtn("BACK", back);
    if (back == BTN_LONG || ok == BTN_LONG) { pageId = 0; }
    return 0;
  }
  switch (pageId) {
    case 0:
      if (up == BTN_SHORT) devSel = (devSel + N_ITEMS - 1) % N_ITEMS;
      if (down == BTN_SHORT) devSel = (devSel + 1) % N_ITEMS;
      if (back == BTN_SHORT) return 1;
      if (ok == BTN_SHORT) {
        switch (devSel) {
          case 0: pageId = B.running ? 2 : 1; battMsg = ""; break;
          case 1: pageId = 4; break;
          case 2: simOn = !simOn; simLat0 = NAN; break;
          case 3: pageId = 5; break;
          case 4: pageId = 6; btnLogN = 0; break;
          case 5: pageId = 7; screenPat = 0; break;
          case 6: pageId = 8; sdResult = ""; break;
          case 7: showTiming = !showTiming; break;
          case 8: return 1;
        }
      }
      break;
    case 1:
      if (up == BTN_SHORT) battSel = (battSel + 4) % 5;
      if (down == BTN_SHORT) battSel = (battSel + 1) % 5;
      if (back == BTN_SHORT) { pageId = 0; break; }
      if (ok == BTN_SHORT) {
        if (battSel <= 2) { if (startTest((Kind)battSel)) pageId = 2; }
        else if (battSel == 3) {
          viewText = B.report;
          if (!viewText.length() && sdOk) { File f = SD.open("/battery/last.txt"); if (f) { viewText = f.readString(); f.close(); } }
          if (!viewText.length()) viewText = "No report yet.";
          viewTop = 0; pageId = 3;
        } else pageId = 0;
      }
      break;
    case 2:
      if (back == BTN_LONG && B.running) stopTest("stopped by you");
      if (!B.running && B.finished && (ok == BTN_SHORT || back == BTN_SHORT)) { viewText = B.report; viewTop = 0; pageId = 3; }
      break;
    case 3:
      if (up == BTN_SHORT && viewTop > 0) viewTop -= 4;
      if (down == BTN_SHORT) viewTop += 4;
      if (ok == BTN_SHORT && B.curveReady && viewText == B.report) {
        cfg.setCurve(B.curve); cfg.save(); B.curveReady = false;
        viewText += "\nSaved: battery % now uses\nthis curve.\n";
      }
      if (back == BTN_SHORT) pageId = 1;
      break;
    case 7:
      if (ok == BTN_SHORT || down == BTN_SHORT) screenPat = (screenPat + 1) % 7;
      if (up == BTN_SHORT) screenPat = (screenPat + 6) % 7;
      if (back == BTN_SHORT) pageId = 0;
      break;
    case 8:
      if (ok == BTN_SHORT) { cv->fillScreen(BG); text("Testing...", 120, 128, &FreeSansBold12pt7b, ACCENT, 1); push(); runSdTest(); }
      if (back == BTN_SHORT) pageId = 0;
      break;
    default:
      if (back == BTN_SHORT || ok == BTN_SHORT) pageId = 0;
  }
  return 0;
}

// while a battery test runs, show its page when the battery page was left
void tick(uint32_t now) { battTick(now); simTick(now); }
bool wantsFastRedraw() { return pageId == 2 || pageId == 4 || pageId == 5 || pageId == 6; }

}  // namespace Dev
