// Phone link: Bluetooth LE file service so the Bikeputer app can list and download rides.
//
// One service, two characteristics:
//   CTRL (phone writes text commands)     DATA (bikeputer notifies replies)
//
// Commands                        Replies (first byte = packet type)
//   INFO                            'I' text  "fw=..;rides=N;free=MB"
//   LIST                            'L' "name\tsize" per ride, then 'E'
//   GET name offset len pkt gap     'D' u32 offset + bytes ... then 'W' u32 next offset
//   CRC name                        'C' u32 size + u32 crc32
//   DEL name                        'K' name
//   (errors)                        'X' text
// The phone drives the transfer one window at a time and re-requests anything it missed,
// so dropped notifications only cost a retry.
#pragma once
#include <Arduino.h>
#include <SD.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <esp_bt.h>

namespace PhoneLink {

#define PL_SVC  "6b1e0001-8f3a-4c2e-9d5b-b1ce0b1ce000"
#define PL_CTRL "6b1e0002-8f3a-4c2e-9d5b-b1ce0b1ce000"
#define PL_DATA "6b1e0003-8f3a-4c2e-9d5b-b1ce0b1ce000"

enum Phase { OFF, ADVERTISING, CONNECTED };

BLEServer *srv = nullptr;
BLECharacteristic *cData = nullptr, *cCtrl = nullptr;
bool inited = false;
volatile bool connected = false, wantAdvert = false;
volatile uint32_t connectedAt = 0;
bool active = false;
const char *fwVersion = "";

// pending command from the BLE task, handled in loop()
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
const int QN = 6;                         // small queue: the phone may send commands back to back
char queue[QN][160];
volatile int qHead = 0, qTail = 0;

// transfer state (shown on screen)
char curName[48] = "";
uint32_t curSize = 0, curOffset = 0, bytesSent = 0;
uint32_t lastActivity = 0;
int filesSent = 0;
char status[40] = "";

// ---------------------------------------------------------------- BLE callbacks (BLE task)
class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { connected = true; connectedAt = millis(); Serial.println("[link] phone connected"); }
  void onDisconnect(BLEServer *) override { connected = false; wantAdvert = true; Serial.println("[link] phone disconnected"); }
};
class CtrlCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    std::string v = c->getValue();
    portENTER_CRITICAL(&mux);
    int nx = (qTail + 1) % QN;
    if (nx != qHead) {
      size_t n = v.size() < 159 ? v.size() : 159;
      memcpy(queue[qTail], v.data(), n); queue[qTail][n] = 0;
      qTail = nx;
    }
    portEXIT_CRITICAL(&mux);
  }
};

// ---------------------------------------------------------------- helpers
uint8_t pkt[520];
void send(const uint8_t *b, size_t n) {
  if (!connected) return;
  cData->setValue((uint8_t *)b, n);
  cData->notify();
}
void sendText(char type, const char *s) {
  size_t n = strlen(s); if (n > 500) n = 500;
  pkt[0] = type; memcpy(pkt + 1, s, n);
  send(pkt, n + 1);
}
void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

bool safeName(const char *n) {             // only plain file names inside /rides
  if (!*n || strlen(n) > 40) return false;
  for (const char *p = n; *p; p++) if (*p == '/' || *p == '\\' || (*p == '.' && p[1] == '.')) return false;
  return true;
}

uint32_t crc32Update(uint32_t c, const uint8_t *b, size_t n) {
  c = ~c;
  while (n--) { c ^= *b++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320 & (0 - (c & 1))); }
  return ~c;
}

// ---------------------------------------------------------------- commands
void cmdList() {
  File dir = SD.open("/rides");
  int n = 0;
  if (dir) {
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
      if (!f.isDirectory()) {
        const char *nm = f.name();
        const char *slash = strrchr(nm, '/'); if (slash) nm = slash + 1;
        size_t L = strlen(nm);
        if (L > 4 && strcasecmp(nm + L - 4, ".gpx") == 0) {
          char line[80]; snprintf(line, sizeof(line), "%s\t%u", nm, (unsigned)f.size());
          sendText('L', line); n++;
          delay(4);
        }
      }
      f.close();
    }
    dir.close();
  }
  pkt[0] = 'E'; put32(pkt + 1, n); send(pkt, 5);
  snprintf(status, sizeof(status), "Listed %d rides", n);
}

void cmdGet(const char *name, uint32_t off, uint32_t len, int psize, int gapMs) {
  if (!safeName(name)) { sendText('X', "bad name"); return; }
  char path[64]; snprintf(path, sizeof(path), "/rides/%s", name);
  File f = SD.open(path, FILE_READ);
  if (!f) { sendText('X', "not found"); return; }
  uint32_t size = f.size();
  if (psize < 20) psize = 20;
  if (psize > 500) psize = 500;
  if (gapMs < 1) gapMs = 1;
  if (gapMs > 50) gapMs = 50;
  if (strcmp(curName, name)) { strncpy(curName, name, sizeof(curName) - 1); filesSent++; }
  curSize = size;
  if (off > size) off = size;
  f.seek(off);
  uint32_t end = off + len > size ? size : off + len;
  while (off < end && connected) {
    int n = min((uint32_t)psize, end - off);
    pkt[0] = 'D'; put32(pkt + 1, off);
    n = f.read(pkt + 5, n);
    if (n <= 0) break;
    send(pkt, n + 5);
    off += n; bytesSent += n; curOffset = off;
    delay(gapMs);
  }
  f.close();
  pkt[0] = 'W'; put32(pkt + 1, off); send(pkt, 5);
  lastActivity = millis();
  snprintf(status, sizeof(status), "Sending %s", name);
}

void cmdCrc(const char *name) {
  if (!safeName(name)) { sendText('X', "bad name"); return; }
  char path[64]; snprintf(path, sizeof(path), "/rides/%s", name);
  File f = SD.open(path, FILE_READ);
  if (!f) { sendText('X', "not found"); return; }
  static uint8_t buf[2048];
  uint32_t c = 0, size = f.size();
  int n;
  while ((n = f.read(buf, sizeof(buf))) > 0) c = crc32Update(c, buf, n);
  f.close();
  pkt[0] = 'C'; put32(pkt + 1, size); put32(pkt + 5, c); send(pkt, 9);
  snprintf(status, sizeof(status), "Sent %s", name);
}

void cmdDel(const char *name) {
  if (!safeName(name)) { sendText('X', "bad name"); return; }
  char path[64]; snprintf(path, sizeof(path), "/rides/%s", name);
  if (SD.remove(path)) { sendText('K', name); snprintf(status, sizeof(status), "Deleted %s", name); }
  else sendText('X', "delete failed");
}

void cmdInfo() {
  int n = 0;
  File dir = SD.open("/rides");
  if (dir) { for (File f = dir.openNextFile(); f; f = dir.openNextFile()) { if (!f.isDirectory()) n++; f.close(); } dir.close(); }
  uint64_t freeB = SD.totalBytes() - SD.usedBytes();
  char b[96]; snprintf(b, sizeof(b), "fw=%s;rides=%d;free=%u", fwVersion, n, (unsigned)(freeB >> 20));
  sendText('I', b);
}

void handle(char *cmd) {
  lastActivity = millis();
  Serial.printf("[link] cmd: %s\n", cmd);
  char *save = nullptr;
  char *op = strtok_r(cmd, " ", &save);
  if (!op) return;
  if (!strcmp(op, "INFO")) cmdInfo();
  else if (!strcmp(op, "LIST")) cmdList();
  else if (!strcmp(op, "GET")) {
    char *nm = strtok_r(nullptr, " ", &save), *o = strtok_r(nullptr, " ", &save), *l = strtok_r(nullptr, " ", &save);
    char *ps = strtok_r(nullptr, " ", &save), *gp = strtok_r(nullptr, " ", &save);
    if (!nm || !o || !l) { sendText('X', "bad GET"); return; }
    cmdGet(nm, strtoul(o, 0, 10), strtoul(l, 0, 10), ps ? atoi(ps) : 180, gp ? atoi(gp) : 6);
  } else if (!strcmp(op, "CRC")) { char *nm = strtok_r(nullptr, " ", &save); if (nm) cmdCrc(nm); }
  else if (!strcmp(op, "DEL")) { char *nm = strtok_r(nullptr, " ", &save); if (nm) cmdDel(nm); }
  else sendText('X', "unknown command");
}

// ---------------------------------------------------------------- public API
void initStack() {
  if (inited) return;
  BLEDevice::init("Bikeputer");
  BLEDevice::setMTU(517);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P9);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);
  srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService *svc = srv->createService(PL_SVC);
  cCtrl = svc->createCharacteristic(PL_CTRL, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cCtrl->setCallbacks(new CtrlCb());
  cData = svc->createCharacteristic(PL_DATA, BLECharacteristic::PROPERTY_NOTIFY);
  cData->addDescriptor(new BLE2902());
  svc->start();
  // Advertising packets max out at 31 bytes. The 128-bit service UUID (18 bytes) and the name
  // (11 bytes) don't fit together with the library's defaults, so build the packets by hand:
  //   advert:        flags + service UUID   (21 bytes)  <- what the app scans for
  //   scan response: "Bikeputer"            (11 bytes)
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  BLEAdvertisementData ad, sr;
  ad.setFlags(0x06);                                    // general discoverable, BLE only
  ad.setCompleteServices(BLEUUID(PL_SVC));
  sr.setName("Bikeputer");
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  adv->setScanResponse(true);
  inited = true;
}

void start(const char *fw) {
  fwVersion = fw;
  qHead = qTail = 0;
  initStack();
  active = true;
  filesSent = 0; bytesSent = 0; curName[0] = 0; curSize = curOffset = 0;
  strcpy(status, "Waiting for phone");
  BLEDevice::startAdvertising();
  Serial.printf("[link] advertising as Bikeputer, address %s\n", BLEDevice::getAddress().toString().c_str());
}

void stop() {
  if (!inited) return;
  active = false;
  BLEDevice::getAdvertising()->stop();
  if (connected && srv) srv->disconnect(srv->getConnId());
}

// call from loop(): runs queued commands
void service() {
  if (!active) return;
  if (wantAdvert) { wantAdvert = false; delay(50); BLEDevice::startAdvertising(); strcpy(status, "Waiting for phone"); }
  while (qHead != qTail) {
    char cmd[160];
    portENTER_CRITICAL(&mux);
    strcpy(cmd, queue[qHead]); qHead = (qHead + 1) % QN;
    portEXIT_CRITICAL(&mux);
    handle(cmd);
  }
  static bool wasConn = false;
  if (connected != wasConn) { wasConn = connected; strcpy(status, connected ? "Phone connected" : "Waiting for phone"); }
}

Phase phase() { return !active ? OFF : connected ? CONNECTED : ADVERTISING; }

}  // namespace PhoneLink
