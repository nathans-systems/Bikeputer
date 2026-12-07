// Offline map: spinning-globe view, regional coastline view, and street-level "satnav" view.
// Street detail comes from optional map tiles on the SD card: /tiles/{z}/{x}/{y}.png (256 px,
// standard slippy-map layout). Without tiles you still get coastlines, a grid and your trail.
#pragma once
#include <Arduino.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <PNGdec.h>
#include "Coast.h"
#include "Features.h"
#include "MapTiles.h"

namespace MapView {

constexpr uint16_t c565(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
const uint16_t MAP_BG = c565(14, 18, 22);
const uint16_t OCEAN  = c565(12, 30, 52);
const uint16_t GRID   = c565(34, 40, 46);
const uint16_t COAST  = c565(150, 200, 120);
const uint16_t RIM    = c565(90, 120, 150);
// minimap palette
const uint16_t SEA    = c565(10, 28, 48);
const uint16_t LAND   = c565(24, 26, 28);
const uint16_t URBAN  = c565(46, 44, 42);
const uint16_t WATER  = c565(40, 96, 150);
const uint16_t RIVER  = c565(56, 120, 180);
const uint16_t BORDER = c565(130, 100, 150);
const uint16_t ROAD1  = c565(210, 175, 110);
const uint16_t ROAD2  = c565(120, 108, 92);
const uint16_t SHORE  = c565(60, 100, 130);

const int LEVELS = 6;
const char *const LEVEL_NAMES[LEVELS] = {"GLOBE", "REGION", "AREA", "CITY", "STREET", "CLOSE"};
const int LEVEL_Z[LEVELS] = {0, 6, 9, 12, 15, 17};

const int BGS = 400;                 // off-screen map buffer (bigger than the screen so it can rotate)
GFXcanvas16 *bg = nullptr;
PNG *png = nullptr;
bool tilesOnSd = false, tilesShown = false;
float mPerPx = 0;                    // metres per pixel of the last flat view (for the scale bar)

// cache
int cLevel = -1;
double cLat = 0, cLon = 0, bgCx = 0, bgCy = 0;

// ride trail (PSRAM), stored pre-projected: normalised Web Mercator (0..1)
double *tMx = nullptr, *tMy = nullptr;
float tLastLat = 0, tLastLon = 0;
uint32_t tN = 0, tCap = 0;

// coastline pre-projected once at boot (PSRAM, single-precision so the FPU does the work)
float *cUx = nullptr, *cUy = nullptr, *cUz = nullptr;   // unit sphere, for the globe
float *cMx = nullptr, *cMy = nullptr;                   // normalised Mercator, for flat maps
float *sBox = nullptr;                                  // per-segment Mercator bounding box (x0,y0,x1,y1)
bool coastReady = false;

inline void mercN(double lat, double lon, double &x, double &y) {   // normalised 0..1
  if (lat > 85.05) lat = 85.05;
  if (lat < -85.05) lat = -85.05;
  double s = sin(lat * DEG_TO_RAD);
  x = (lon + 180.0) / 360.0;
  y = 0.5 - log((1 + s) / (1 - s)) / (4 * PI);
}

// ---- Natural Earth feature layers (Europe), pre-projected into PSRAM at boot ----
struct FxLayer {
  uint32_t n; const uint32_t *off; const uint8_t *rank; const uint16_t *xy;
  float *mx, *my, *box;
};
FxLayer fxLand{FX_LAND_N, FX_LAND_OFF, FX_LAND_RANK, FX_LAND_XY, nullptr, nullptr, nullptr};
FxLayer fxLakes{FX_LAKES_N, FX_LAKES_OFF, FX_LAKES_RANK, FX_LAKES_XY, nullptr, nullptr, nullptr};
FxLayer fxUrban{FX_URBAN_N, FX_URBAN_OFF, FX_URBAN_RANK, FX_URBAN_XY, nullptr, nullptr, nullptr};
FxLayer fxRivers{FX_RIVERS_N, FX_RIVERS_OFF, FX_RIVERS_RANK, FX_RIVERS_XY, nullptr, nullptr, nullptr};
FxLayer fxBorders{FX_BORDERS_N, FX_BORDERS_OFF, FX_BORDERS_RANK, FX_BORDERS_XY, nullptr, nullptr, nullptr};
FxLayer fxRoads{FX_ROADS_N, FX_ROADS_OFF, FX_ROADS_RANK, FX_ROADS_XY, nullptr, nullptr, nullptr};
float *plMx = nullptr, *plMy = nullptr;
bool fxReady = false;

inline void mercF(float lat, float lon, float &x, float &y) {
  if (lat > 85.05f) lat = 85.05f;
  if (lat < -85.05f) lat = -85.05f;
  float sn = sinf(lat * DEG_TO_RAD);
  x = (lon + 180.0f) / 360.0f;
  y = 0.5f - logf((1 + sn) / (1 - sn)) / (4 * PI);
}

inline bool prepLayer(FxLayer &L) {
  uint32_t np = L.off[L.n];
  L.mx = (float *)ps_malloc(np * 4); L.my = (float *)ps_malloc(np * 4); L.box = (float *)ps_malloc(L.n * 16);
  if (!L.mx || !L.my || !L.box) return false;
  const float kx = (FX_LON1 - FX_LON0) / 65535.0f, ky = (FX_LAT1 - FX_LAT0) / 65535.0f;
  for (uint32_t s = 0; s < L.n; s++) {
    float x0 = 2, y0 = 2, x1 = -1, y1 = -1;
    for (uint32_t i = L.off[s]; i < L.off[s + 1]; i++) {
      mercF(FX_LAT0 + L.xy[2 * i + 1] * ky, FX_LON0 + L.xy[2 * i] * kx, L.mx[i], L.my[i]);
      x0 = fminf(x0, L.mx[i]); x1 = fmaxf(x1, L.mx[i]); y0 = fminf(y0, L.my[i]); y1 = fmaxf(y1, L.my[i]);
    }
    L.box[4 * s] = x0; L.box[4 * s + 1] = y0; L.box[4 * s + 2] = x1; L.box[4 * s + 3] = y1;
  }
  return true;
}

// scanline polygon fill (even-odd), used for land, lakes and towns
struct Edge { float x, dx; int16_t y0, y1; };
Edge *edges = nullptr;
int32_t *rowHead = nullptr, *nextE = nullptr;
const uint32_t EDGE_CAP = 60000;

inline void prepFeatures() {
  edges = (Edge *)ps_malloc(EDGE_CAP * sizeof(Edge));
  nextE = (int32_t *)ps_malloc(EDGE_CAP * 4);
  rowHead = (int32_t *)ps_malloc((BGS + 1) * 4);
  plMx = (float *)ps_malloc(FX_PLACES_N * 4); plMy = (float *)ps_malloc(FX_PLACES_N * 4);
  if (!edges || !nextE || !rowHead || !plMx || !plMy) return;
  for (uint32_t i = 0; i < FX_PLACES_N; i++) mercF(FX_PLACES[i].lat, FX_PLACES[i].lon, plMx[i], plMy[i]);
  fxReady = prepLayer(fxLand) && prepLayer(fxLakes) && prepLayer(fxUrban) && prepLayer(fxRivers) && prepLayer(fxBorders) && prepLayer(fxRoads);
}

inline void fillLayer(const FxLayer &L, uint16_t col, float n, float ox, float oy) {
  float vx0 = ox / n, vy0 = oy / n, vx1 = (ox + BGS) / n, vy1 = (oy + BGS) / n;
  uint32_t ne = 0;
  for (uint32_t s = 0; s < L.n && ne < EDGE_CAP; s++) {
    const float *b = &L.box[4 * s];
    // rings wholly above, below, left or right of the view can't change what's inside it
    if (b[3] < vy0 || b[1] > vy1 || b[0] > vx1 || b[2] < vx0) continue;
    for (uint32_t i = L.off[s]; i + 1 < L.off[s + 1] && ne < EDGE_CAP; i++) {
      float xa = L.mx[i] * n - ox, ya = L.my[i] * n - oy, xb = L.mx[i + 1] * n - ox, yb = L.my[i + 1] * n - oy;
      if (ya == yb) continue;
      if (ya > yb) { float t = ya; ya = yb; yb = t; t = xa; xa = xb; xb = t; }
      int r0 = (int)ceilf(ya - 0.5f), r1 = (int)ceilf(yb - 0.5f);
      if (r0 < 0) r0 = 0;
      if (r1 > BGS) r1 = BGS;
      if (r0 >= r1) continue;
      if (xa >= BGS && xb >= BGS) continue;          // crossings to the right never start a span
      float dx = (xb - xa) / (yb - ya);
      edges[ne] = {xa + (r0 + 0.5f - ya) * dx, dx, (int16_t)r0, (int16_t)r1};
      ne++;
    }
  }
  if (!ne) return;
  for (int r = 0; r <= BGS; r++) rowHead[r] = -1;
  for (uint32_t e = 0; e < ne; e++) { nextE[e] = rowHead[edges[e].y0]; rowHead[edges[e].y0] = e; }
  static int32_t act[3000];
  static float xs[3000];
  int na = 0;
  for (int r = 0; r < BGS; r++) {
    for (int32_t e = rowHead[r]; e >= 0; e = nextE[e]) if (na < 3000) act[na++] = e;
    int k = 0, nx = 0;
    for (int a = 0; a < na; a++) {               // drop finished edges, collect crossings
      Edge &E = edges[act[a]];
      if (E.y1 <= r) continue;
      act[k++] = act[a];
      float x = E.x;
      int j = nx++;
      while (j > 0 && xs[j - 1] > x) { xs[j] = xs[j - 1]; j--; }
      xs[j] = x;
      E.x += E.dx;
    }
    na = k;
    for (int j = 0; j < nx; j += 2) {
      int a = (int)ceilf(xs[j] - 0.5f), b = j + 1 < nx ? (int)ceilf(xs[j + 1] - 0.5f) : BGS;
      if (a < 0) a = 0;
      if (b > BGS) b = BGS;
      if (b > a) bg->drawFastHLine(a, r, b - a, col);
    }
  }
}

inline void lineLayer(const FxLayer &L, uint16_t col, int width, int maxRank, float n, float ox, float oy) {
  float m = 4.0f / n;
  float vx0 = ox / n - m, vy0 = oy / n - m, vx1 = (ox + BGS) / n + m, vy1 = (oy + BGS) / n + m;
  for (uint32_t s = 0; s < L.n; s++) {
    if (L.rank[s] > maxRank) continue;
    const float *b = &L.box[4 * s];
    if (b[3] < vy0 || b[1] > vy1 || b[0] > vx1 || b[2] < vx0) continue;
    int px = 0, py = 0; bool pv = false;
    for (uint32_t i = L.off[s]; i < L.off[s + 1]; i++) {
      int x = (int)lroundf(L.mx[i] * n - ox), y = (int)lroundf(L.my[i] * n - oy);
      bool v = x > -2000 && x < BGS + 2000 && y > -2000 && y < BGS + 2000;
      if (v && pv) {
        bg->drawLine(px, py, x, y, col);
        if (width > 1) { bg->drawLine(px + 1, py, x + 1, y, col); bg->drawLine(px, py + 1, x, y + 1, col); }
      }
      px = x; py = y; pv = v;
    }
  }
}

inline void prepCoast() {
  size_t n = COAST_PTS;
  cUx = (float *)ps_malloc(n * 4); cUy = (float *)ps_malloc(n * 4); cUz = (float *)ps_malloc(n * 4);
  cMx = (float *)ps_malloc(n * 4); cMy = (float *)ps_malloc(n * 4);
  sBox = (float *)ps_malloc(COAST_SEGS * 4 * sizeof(float));
  if (!cUx || !cUy || !cUz || !cMx || !cMy || !sBox) return;
  uint32_t k = 0;
  for (uint32_t s = 0; s < COAST_SEGS; s++) {
    float x0 = 2, y0 = 2, x1 = -1, y1 = -1;
    for (uint32_t i = 0; i < COAST_LEN[s]; i++, k++) {
      float lat = COAST_XY[2 * k + 1] / 100.0f, lon = COAST_XY[2 * k] / 100.0f;
      float p = lat * DEG_TO_RAD, l = lon * DEG_TO_RAD, cp = cosf(p);
      cUx[k] = cp * cosf(l); cUy[k] = cp * sinf(l); cUz[k] = sinf(p);
      float la = lat > 85.05f ? 85.05f : lat < -85.05f ? -85.05f : lat;
      float sn = sinf(la * DEG_TO_RAD);
      cMx[k] = (lon + 180.0f) / 360.0f;
      cMy[k] = 0.5f - logf((1 + sn) / (1 - sn)) / (4 * PI);
      x0 = min(x0, cMx[k]); x1 = max(x1, cMx[k]); y0 = min(y0, cMy[k]); y1 = max(y1, cMy[k]);
    }
    sBox[4 * s] = x0; sBox[4 * s + 1] = y0; sBox[4 * s + 2] = x1; sBox[4 * s + 3] = y1;
  }
  coastReady = true;
}

// ---------------------------------------------------------------- setup / trail
inline void begin(bool sdOk) {
  bg = new GFXcanvas16(BGS, BGS);
  png = new PNG();
  tCap = 100000;
  tMx = (double *)ps_malloc(tCap * sizeof(double));
  tMy = (double *)ps_malloc(tCap * sizeof(double));
  if (!tMx || !tMy) tCap = 0;
  tilesOnSd = sdOk && SD.exists("/tiles");
  prepCoast();
  prepFeatures();
  if (sdOk) MapTiles::begin();
}
inline void clearTrail() { tN = 0; }
inline void addTrail(double lat, double lon) {
  if (tN >= tCap) return;
  if (tN) {
    float dn = (lat - tLastLat) * 111320.0f, de = (lon - tLastLon) * 111320.0f * cosf(lat * DEG_TO_RAD);
    if (dn * dn + de * de < 25) return;          // only store every ~5 m
  }
  mercN(lat, lon, tMx[tN], tMy[tN]);
  tLastLat = lat; tLastLon = lon; tN++;
}

// ---------------------------------------------------------------- projections
inline void merc(double lat, double lon, int z, double &x, double &y) {   // world pixels at zoom z
  double n = 256.0 * (double)(1UL << z);
  mercN(lat, lon, x, y);
  x *= n; y *= n;
}

// ---------------------------------------------------------------- tiles (PNGdec callbacks)
File tileFile;
struct TileCtx { int ox, oy; };
void *pOpen(const char *fn, int32_t *size) {
  tileFile = SD.open(fn);
  if (!tileFile) return nullptr;
  *size = tileFile.size();
  return &tileFile;
}
void pClose(void *h) { if (h) ((File *)h)->close(); }
int32_t pRead(PNGFILE *f, uint8_t *buf, int32_t len) { return ((File *)f->fHandle)->read(buf, len); }
int32_t pSeek(PNGFILE *f, int32_t pos) { return ((File *)f->fHandle)->seek(pos) ? pos : -1; }
int pDraw(PNGDRAW *d) {
  TileCtx *ctx = (TileCtx *)d->pUser;
  int y = ctx->oy + d->y;
  if (y < 0 || y >= BGS) return 1;
  uint16_t line[256];
  int w = d->iWidth > 256 ? 256 : d->iWidth;
  png->getLineAsRGB565(d, line, PNG_RGB565_LITTLE_ENDIAN, 0xffffffff);
  uint16_t *row = bg->getBuffer() + y * BGS;
  for (int x = 0; x < w; x++) {
    int bx = ctx->ox + x;
    if (bx >= 0 && bx < BGS) row[bx] = line[x];
  }
  return 1;
}

// ---------------------------------------------------------------- renderers (into bg)
inline void renderGlobe(double lat0, double lon0) {
  bg->fillScreen(MAP_BG);
  const int R = 104, cx = BGS / 2, cy = BGS / 2;
  bg->fillCircle(cx, cy, R, OCEAN);
  double p0 = lat0 * DEG_TO_RAD, l0 = lon0 * DEG_TO_RAD, sp0 = sin(p0), cp0 = cos(p0);
  auto proj = [&](double latd, double lond, int &x, int &y) -> bool {
    double p = latd * DEG_TO_RAD, dl = lond * DEG_TO_RAD - l0;
    double cp = cos(p), sp = sin(p), cdl = cos(dl);
    if (sp0 * sp + cp0 * cp * cdl < 0) return false;    // far side of the globe
    x = cx + (int)lround(R * cp * sin(dl));
    y = cy - (int)lround(R * (cp0 * sp - sp0 * cp * cdl));
    return true;
  };
  // graticule every 30 degrees
  for (int lat = -60; lat <= 60; lat += 30) {
    int px = 0, py = 0; bool pv = false;
    for (int lon = -180; lon <= 180; lon += 5) { int x, y; bool v = proj(lat, lon, x, y); if (v && pv) bg->drawLine(px, py, x, y, GRID); px = x; py = y; pv = v; }
  }
  for (int lon = -180; lon < 180; lon += 30) {
    int px = 0, py = 0; bool pv = false;
    for (int lat = -90; lat <= 90; lat += 5) { int x, y; bool v = proj(lat, lon, x, y); if (v && pv) bg->drawLine(px, py, x, y, GRID); px = x; py = y; pv = v; }
  }
  // coastlines (pre-projected unit vectors, rotated with float maths)
  if (coastReady) {
    float sl = sinf(l0), cl = cosf(l0), fs = sp0, fc = cp0;
    uint32_t k = 0;
    for (uint32_t s = 0; s < COAST_SEGS; s++) {
      int px = 0, py = 0; bool pv = false;
      for (uint32_t i = 0; i < COAST_LEN[s]; i++, k++) {
        float e = cUx[k] * cl + cUy[k] * sl;            // cos(lat)·cos(dlon)
        float w = cUy[k] * cl - cUx[k] * sl;            // cos(lat)·sin(dlon)
        bool v = fs * cUz[k] + fc * e >= 0;
        int x = cx + (int)lroundf(R * w), y = cy - (int)lroundf(R * (fc * cUz[k] - fs * e));
        if (v && pv) bg->drawLine(px, py, x, y, COAST);
        px = x; py = y; pv = v;
      }
    }
  }
  bg->drawCircle(cx, cy, R, RIM);
  bg->drawCircle(cx, cy, R + 1, RIM);
}

// ---------------------------------------------------------------- OpenStreetMap vector tiles (SD card)
enum { C_LAND, C_RESID, C_INDUS, C_PARK, C_FOREST, C_WATER, C_BUILDING, C_RIVER, C_STREAM, C_RAIL, C_PATH, C_SERVICE,
       C_MINOR, C_TERTIARY, C_SECONDARY, C_PRIMARY, C_TRUNK, C_MOTORWAY, C_CITY = 20, C_TOWN, C_VILLAGE, C_SUBURB, C_HAMLET, C_MAX };
const uint16_t TCOL[C_MAX] = {
  c565(30, 32, 34),   c565(38, 38, 41),   c565(46, 41, 48),   c565(32, 62, 38),   c565(26, 50, 32),   c565(40, 98, 155),
  c565(86, 80, 74),   c565(64, 136, 200), c565(56, 116, 172), c565(120, 120, 132), c565(150, 140, 108), c565(96, 94, 90),
  c565(158, 154, 148), c565(205, 200, 190), c565(236, 214, 140), c565(240, 196, 92), c565(250, 160, 130), c565(236, 140, 200),
  0, 0, 0, 0, 0, 0, 0};
const uint16_t T_SEA = c565(18, 42, 70), T_LAND = c565(30, 32, 34);
bool vectorShown = false;

struct Lbl { double wx, wy; char name[24]; uint8_t pri; };
const int LBL_CAP = 160;
Lbl lbls[LBL_CAP];
int nLbl = 0;

inline int tileLevelFor(int z) { return z <= 9 ? 8 : z <= 12 ? 11 : 14; }

inline int lineWidth(int cls, int z) {
  // widths at STREET (z15); CLOSE is wider, CITY/AREA thinner
  static const uint8_t w15[C_MAX] = {0, 0, 0, 0, 0, 0, 0, 3, 1, 1, 1, 1, 2, 3, 4, 4, 5, 5};
  int w = cls < C_MAX ? w15[cls] : 1;
  if (z >= 17) w = w * 2 - (w > 2 ? 1 : 0);
  else if (z <= 12) w = (w + 1) / 2;
  if (z <= 9) w = w > 1 ? w - 1 : 1;
  return w < 1 ? 1 : w;
}

inline void thickLine(float x0, float y0, float x1, float y1, int w, uint16_t col) {
  int a = (int)lroundf(x0), b = (int)lroundf(y0), c = (int)lroundf(x1), d = (int)lroundf(y1);
  if (w <= 1) { bg->drawLine(a, b, c, d, col); return; }
  int h = w / 2;
  if (abs(c - a) >= abs(d - b)) for (int k = -h; k < w - h; k++) bg->drawLine(a, b + k, c, d + k, col);
  else for (int k = -h; k < w - h; k++) bg->drawLine(a + k, b, c + k, d, col);
  if (w >= 3) bg->fillCircle(c, d, h, col);
}

inline void dashedLine(float x0, float y0, float x1, float y1, uint16_t col, float &phase) {
  float dx = x1 - x0, dy = y1 - y0, L = sqrtf(dx * dx + dy * dy);
  if (!(L >= 0.5f) || L > 4000) return;
  float t = 0;
  for (int guard = 0; t < L && guard < 1200; guard++) {     // 4 px on, 3 px off
    bool on = phase < 4;
    float seg = on ? 4 - phase : 7 - phase;
    if (seg < 0.5f) seg = 0.5f;
    float t2 = t + seg < L ? t + seg : L;
    if (on) bg->drawLine((int)lroundf(x0 + dx * t / L), (int)lroundf(y0 + dy * t / L), (int)lroundf(x0 + dx * t2 / L), (int)lroundf(y0 + dy * t2 / L), col);
    phase += t2 - t;
    if (phase >= 7) phase = 0;
    t = t2;
  }
}

// even-odd fill of a set of rings already in canvas pixels
float pxBuf[8192], pyBuf[8192];
int ringStart[600];
inline void fillRings(int nRings, int total, uint16_t col) {
  uint32_t ne = 0;
  int rmin = BGS, rmax = 0;
  for (int r = 0; r < nRings; r++) {
    int s0 = ringStart[r], s1 = r + 1 < nRings ? ringStart[r + 1] : total;
    for (int i = s0; i < s1; i++) {
      int j = i + 1 < s1 ? i + 1 : s0;
      float xa = pxBuf[i], ya = pyBuf[i], xb = pxBuf[j], yb = pyBuf[j];
      if (ya == yb) continue;
      if (ya > yb) { float t = ya; ya = yb; yb = t; t = xa; xa = xb; xb = t; }
      int r0 = (int)ceilf(ya - 0.5f), r1 = (int)ceilf(yb - 0.5f);
      if (r0 < 0) r0 = 0;
      if (r1 > BGS) r1 = BGS;
      if (r0 >= r1 || ne >= EDGE_CAP) continue;
      if (xa >= BGS && xb >= BGS) continue;
      float dx = (xb - xa) / (yb - ya);
      edges[ne++] = {xa + (r0 + 0.5f - ya) * dx, dx, (int16_t)r0, (int16_t)r1};
      if (r0 < rmin) rmin = r0;
      if (r1 > rmax) rmax = r1;
    }
  }
  if (!ne) return;
  for (int r = rmin; r <= rmax; r++) rowHead[r] = -1;
  for (uint32_t e = 0; e < ne; e++) { nextE[e] = rowHead[edges[e].y0]; rowHead[edges[e].y0] = e; }
  static int32_t act[2000];
  static float xs[2000];
  int na = 0;
  for (int r = rmin; r < rmax; r++) {
    for (int32_t e = rowHead[r]; e >= 0; e = nextE[e]) if (na < 2000) act[na++] = e;
    int k = 0, nx = 0;
    for (int a = 0; a < na; a++) {
      Edge &E = edges[act[a]];
      if (E.y1 <= r) continue;
      act[k++] = act[a];
      float x = E.x; int j = nx++;
      while (j > 0 && xs[j - 1] > x) { xs[j] = xs[j - 1]; j--; }
      xs[j] = x;
      E.x += E.dx;
    }
    na = k;
    for (int j = 0; j < nx; j += 2) {
      int a = (int)ceilf(xs[j] - 0.5f), b = j + 1 < nx ? (int)ceilf(xs[j + 1] - 0.5f) : BGS;
      if (a < 0) a = 0;
      if (b > BGS) b = BGS;
      if (b > a) bg->drawFastHLine(a, r, b - a, col);
    }
  }
}

inline void addLabel(double wx, double wy, const uint8_t *nm, int len, int pri) {
  if (len <= 0) return;
  if (len > 23) len = 23;
  for (int i = 0; i < nLbl; i++)        // one label per name nearby
    if ((int)strlen(lbls[i].name) == len && !memcmp(lbls[i].name, nm, len) && fabs(lbls[i].wx - wx) < 150 && fabs(lbls[i].wy - wy) < 150) {
      if (pri > lbls[i].pri) lbls[i].pri = pri;
      return;
    }
  int slot = nLbl < LBL_CAP ? nLbl++ : -1;
  if (slot < 0) {                       // full: replace the least important
    int lo = 0; for (int i = 1; i < LBL_CAP; i++) if (lbls[i].pri < lbls[lo].pri) lo = i;
    if (lbls[lo].pri >= pri) return;
    slot = lo;
  }
  Lbl &L = lbls[slot];
  L.wx = wx; L.wy = wy; L.pri = pri;
  memcpy(L.name, nm, len); L.name[len] = 0;
}

struct TileCur { MapTiles::Reader r; double bx, by; uint32_t left; int strBase, nStr; };
const uint8_t *strPtr[6000];
uint8_t strLen[6000];

// draws every pack tile under the canvas; returns false if the pack has nothing here
inline bool renderTiles(int z, double ox, double oy) {
  int tz = tileLevelFor(z);
  if (!MapTiles::hasLevel(tz)) return false;
  double tilePx = 256.0 * (double)(1UL << (z - tz));
  float sc = (float)(tilePx / 4096.0);
  long tx0 = (long)floor(ox / tilePx), tx1 = (long)floor((ox + BGS - 1) / tilePx);
  long ty0 = (long)floor(oy / tilePx), ty1 = (long)floor((oy + BGS - 1) / tilePx);
  TileCur cur[9]; int nt = 0, ns = 0;
  for (long ty = ty0; ty <= ty1; ty++)
    for (long tx = tx0; tx <= tx1 && nt < 9; tx++) {
      uint32_t len;
      const uint8_t *d = MapTiles::get(tz, tx, ty, len);
      double bx = tx * tilePx - ox, by = ty * tilePx - oy;
      if (!d) continue;
      // base colour for this tile
      int x0 = (int)floor(bx), y0 = (int)floor(by), w = (int)ceil(tilePx) + 1;
      bg->fillRect(x0, y0, w, w, (d[0] & 2) ? T_LAND : T_SEA);
      TileCur &c = cur[nt];
      c.r = {d + 1, d + len}; c.bx = bx; c.by = by;
      uint32_t nStr = c.r.var();
      c.strBase = ns; c.nStr = 0;
      for (uint32_t i = 0; i < nStr; i++) {
        uint32_t L = c.r.var();
        if (ns < 6000) { strPtr[ns] = c.r.p; strLen[ns] = L > 255 ? 255 : L; ns++; c.nStr++; }
        c.r.p += L;
      }
      c.left = c.r.var();
      nt++;
    }
  if (!nt) return false;
  // draw class by class across all tiles so layers stack correctly at tile edges
  for (int cls = 0; cls < C_MAX; cls++) {
    bool poly = cls <= C_BUILDING, point = cls >= C_CITY;
    for (int t = 0; t < nt; t++) {
      TileCur &c = cur[t];
      while (c.left && c.r.more() && *c.r.p == cls) {
        c.r.p++; c.left--;
        uint32_t nameIdx = c.r.var();
        const uint8_t *nm = nullptr; int nl = 0;
        if (nameIdx && (int)nameIdx <= c.nStr) { nm = strPtr[c.strBase + nameIdx - 1]; nl = strLen[c.strBase + nameIdx - 1]; }
        if (point) {
          float x = c.bx + c.r.zz() * sc, y = c.by + c.r.zz() * sc;
          if (nm && x > -20 && x < BGS + 20 && y > -20 && y < BGS + 20)
            addLabel(ox + x, oy + y, nm, nl, 200 - (cls - C_CITY) * 20);
          continue;
        }
        if (poly) {
          uint32_t nr = c.r.var();
          int total = 0, rings = 0;
          bool okp = true;
          float mnx = 1e9, mxx = -1e9, mny = 1e9, mxy = -1e9;
          for (uint32_t r = 0; r < nr; r++) {
            uint32_t np = c.r.var();
            int32_t x = 0, y = 0;
            if (rings < 600) ringStart[rings++] = total; else okp = false;
            for (uint32_t i = 0; i < np; i++) {
              x += c.r.zz(); y += c.r.zz();
              if (total < 8192) {
                float X = c.bx + x * sc, Y = c.by + y * sc;
                pxBuf[total] = X; pyBuf[total] = Y; total++;
                if (X < mnx) mnx = X; if (X > mxx) mxx = X; if (Y < mny) mny = Y; if (Y > mxy) mxy = Y;
              } else okp = false;
            }
          }
          if (okp && total > 2 && mxx >= 0 && mnx < BGS && mxy >= 0 && mny < BGS) {
            if (mxx - mnx < 1.2f && mxy - mny < 1.2f) bg->drawPixel((int)mnx, (int)mny, TCOL[cls]);
            else fillRings(rings, total, TCOL[cls]);
          }
          continue;
        }
        // lines
        uint32_t np = c.r.var();
        int32_t x = 0, y = 0;
        float px = 0, py = 0, phase = 0, best = 0, lx = 0, ly = 0;
        int w = lineWidth(cls, z);
        bool dashed = cls == C_PATH || cls == C_RAIL;
        for (uint32_t i = 0; i < np; i++) {
          x += c.r.zz(); y += c.r.zz();
          float X = c.bx + x * sc, Y = c.by + y * sc;
          if (i) {
            bool vis = !((X < -8 && px < -8) || (X > BGS + 8 && px > BGS + 8) || (Y < -8 && py < -8) || (Y > BGS + 8 && py > BGS + 8));
            if (vis) {
              if (dashed) dashedLine(px, py, X, Y, TCOL[cls], phase);
              else thickLine(px, py, X, Y, w, TCOL[cls]);
              float L2 = (X - px) * (X - px) + (Y - py) * (Y - py);
              if (L2 > best) { best = L2; lx = (X + px) / 2; ly = (Y + py) / 2; }
            }
          }
          px = X; py = Y;
        }
        if (nm && best > 900 && lx > 0 && lx < BGS && ly > 0 && ly < BGS)     // segment >30 px on screen
          addLabel(ox + lx, oy + ly, nm, nl, cls >= C_MINOR ? 40 + (cls - C_MINOR) * 10 : 30);
      }
    }
  }
  return true;
}

inline void renderFlat(double lat, double lon, int z) {
  merc(lat, lon, z, bgCx, bgCy);
  bg->fillScreen(MAP_BG);
  tilesShown = false;
  // map tiles from SD
  if (tilesOnSd && png) {
    long n = 1L << z;
    long tx0 = (long)floor((bgCx - BGS / 2) / 256.0), tx1 = (long)floor((bgCx + BGS / 2 - 1) / 256.0);
    long ty0 = (long)floor((bgCy - BGS / 2) / 256.0), ty1 = (long)floor((bgCy + BGS / 2 - 1) / 256.0);
    for (long ty = ty0; ty <= ty1; ty++) {
      if (ty < 0 || ty >= n) continue;
      for (long tx = tx0; tx <= tx1; tx++) {
        long txw = ((tx % n) + n) % n;
        char path[64];
        snprintf(path, sizeof(path), "/tiles/%d/%ld/%ld.png", z, txw, ty);
        if (!SD.exists(path)) continue;
        TileCtx ctx = {(int)lround(tx * 256.0 - bgCx + BGS / 2), (int)lround(ty * 256.0 - bgCy + BGS / 2)};
        if (png->open(path, pOpen, pClose, pRead, pSeek, pDraw) == PNG_SUCCESS) {
          png->decode(&ctx, 0);
          png->close();
          tilesShown = true;
        }
      }
    }
  }
  if (tilesShown) return;
  float n = 256.0f * (float)(1UL << z);
  float ox = (float)(bgCx - BGS / 2), oy = (float)(bgCy - BGS / 2);
  vectorShown = false;
  nLbl = 0;
  if (MapTiles::ok && z >= 9) {
    // built-in coarse land/sea first, so anything outside the SD map still looks right
    if (fxReady) { bg->fillScreen(SEA); fillLayer(fxLand, LAND, n, ox, oy); }
    if (renderTiles(z, bgCx - BGS / 2, bgCy - BGS / 2)) { vectorShown = true; return; }
  }
  // minimap from the built-in Natural Earth data (good down to town level)
  if (fxReady && z <= 12) {
    bg->fillScreen(SEA);
    fillLayer(fxLand, LAND, n, ox, oy);
    fillLayer(fxUrban, URBAN, n, ox, oy);
    fillLayer(fxLakes, WATER, n, ox, oy);
    lineLayer(fxRivers, RIVER, z >= 9 ? 2 : 1, z <= 6 ? 8 : 12, n, ox, oy);
    lineLayer(fxBorders, BORDER, 1, 255, n, ox, oy);
    lineLayer(fxRoads, ROAD2, 1, 1, n, ox, oy);
    lineLayer(fxRoads, ROAD1, z >= 9 ? 2 : 1, 0, n, ox, oy);
    return;
  }
  // closer in (or no feature data): a world-aligned grid so movement is still visible
  const int sp = 64;
  long gx0 = (long)ceil((bgCx - BGS / 2) / sp), gy0 = (long)ceil((bgCy - BGS / 2) / sp);
  for (long g = gx0; g * sp < bgCx + BGS / 2; g++) bg->drawFastVLine((int)lround(g * sp - bgCx + BGS / 2), 0, BGS, GRID);
  for (long g = gy0; g * sp < bgCy + BGS / 2; g++) bg->drawFastHLine(0, (int)lround(g * sp - bgCy + BGS / 2), BGS, GRID);
  // coastlines (only accurate enough when zoomed out)
  if (z <= 9 && coastReady) {
    float bx0 = ox / n, by0 = oy / n, bx1 = (ox + BGS) / n, by1 = (oy + BGS) / n;
    uint32_t k = 0;
    for (uint32_t s = 0; s < COAST_SEGS; s++) {
      uint32_t len = COAST_LEN[s];
      const float *bb = &sBox[4 * s];
      if (bb[2] < bx0 || bb[0] > bx1 || bb[3] < by0 || bb[1] > by1) { k += len; continue; }   // off-screen
      int px = 0, py = 0; bool pv = false;
      for (uint32_t i = 0; i < len; i++, k++) {
        int x = (int)lroundf(cMx[k] * n - ox), y = (int)lroundf(cMy[k] * n - oy);
        bool v = x > -300 && x < BGS + 300 && y > -300 && y < BGS + 300;
        if (v && pv) bg->drawLine(px, py, x, y, COAST);
        px = x; py = y; pv = v;
      }
    }
  }
}

// ---------------------------------------------------------------- compose onto the screen
inline void compose(GFXcanvas16 &dst, float bx, float by, float headDeg, int ax, int ay, int top) {
  uint16_t *d = dst.getBuffer();
  const uint16_t *s = bg->getBuffer();
  float th = headDeg * DEG_TO_RAD, c = cosf(th), sn = sinf(th);
  for (int y = top; y < 240; y++) {
    float dy = y - ay;
    float sx = bx + (0 - ax) * c - dy * sn, sy = by + (0 - ax) * sn + dy * c;
    for (int x = 0; x < 240; x++, sx += c, sy += sn) {
      int ix = (int)sx, iy = (int)sy;
      d[y * 240 + x] = (ix >= 0 && ix < BGS && iy >= 0 && iy < BGS) ? s[iy * BGS + ix] : MAP_BG;
    }
  }
}

// Draw the whole map view. lat/lon = where you are; heading in degrees (clockwise from north).
inline void draw(GFXcanvas16 &dst, int level, double lat, double lon, float heading, bool moving,
                 bool headingUp, int top, uint16_t trailCol, uint16_t markCol) {
  bool flat = level > 0;
  int z = LEVEL_Z[level];
  double px = 0, py = 0;
  if (flat) merc(lat, lon, z, px, py);

  // rebuild the off-screen map when needed
  bool rebuild = level != cLevel;
  if (!rebuild && !flat) rebuild = fabs(lat - cLat) > 0.5 || fabs(lon - cLon) > 0.5;
  if (!rebuild && flat) rebuild = fabs(px - bgCx) > 40 || fabs(py - bgCy) > 40;
  if (rebuild) {
    if (flat) renderFlat(lat, lon, z); else renderGlobe(lat, lon);
    cLevel = level; cLat = lat; cLon = lon;
  }

  float rot = (flat && headingUp) ? heading : 0;
  int ax = 120, ay = (flat && headingUp) ? 168 : (top + 240) / 2;
  float bx = flat ? (float)(BGS / 2 + px - bgCx) : BGS / 2, by = flat ? (float)(BGS / 2 + py - bgCy) : BGS / 2;
  compose(dst, bx, by, rot, ax, ay, top);
  mPerPx = flat ? (float)(156543.03392 * cos(lat * DEG_TO_RAD) / (double)(1UL << z)) : 0;

  float c = cosf(rot * DEG_TO_RAD), sn = sinf(rot * DEG_TO_RAD);
  auto toScr = [&](double X, double Y, int &sx, int &sy) {
    double wx = X - px, wy = Y - py;
    sx = ax + (int)lround(wx * c + wy * sn);
    sy = ay + (int)lround(-wx * sn + wy * c);
  };

  // place names (drawn upright even when the map is rotated)
  if (flat && vectorShown && nLbl) {
    // most important first: towns, then bigger roads
    static int order[LBL_CAP];
    for (int i = 0; i < nLbl; i++) order[i] = i;
    for (int i = 1; i < nLbl; i++) { int v = order[i], j = i; while (j > 0 && lbls[order[j - 1]].pri < lbls[v].pri) { order[j] = order[j - 1]; j--; } order[j] = v; }
    int16_t rx[40], ry[40], rw[40], rh[40]; int nr = 0;
    for (int k = 0; k < nLbl && nr < 40; k++) {
      Lbl &L = lbls[order[k]];
      int sx, sy; toScr(L.wx, L.wy, sx, sy);
      bool place = L.pri >= 100, big = L.pri >= 180;
      int w, h;
      if (big) { int16_t a, b; uint16_t ww, hh; dst.setFont(&FreeSansBold9pt7b); dst.getTextBounds(L.name, 0, 0, &a, &b, &ww, &hh); w = ww; h = 13; }
      else { w = strlen(L.name) * 6; h = 8; }
      int lx = sx - w / 2, ly = sy - h / 2;
      if (lx < 1 || lx + w > 239 || ly < top + 4 || ly + h > 238) continue;
      if (abs(sx - ax) < 14 + w / 2 && abs(sy - ay) < 14) continue;      // not over your marker
      if (ly < top + 34 && (lx < 112 || lx + w > 196)) continue;           // zoom pill and compass
      if (ly + h > 204) continue;                                           // scale bar / speed box
      bool hit = false;
      for (int q = 0; q < nr && !hit; q++) hit = lx < rx[q] + rw[q] + 3 && lx + w + 3 > rx[q] && ly < ry[q] + rh[q] + 2 && ly + h + 2 > ry[q];
      if (hit) continue;
      rx[nr] = lx; ry[nr] = ly; rw[nr] = w; rh[nr] = h; nr++;
      uint16_t fg = place ? 0xFFFF : c565(226, 222, 210);
      if (big) {
        dst.setFont(&FreeSansBold9pt7b);
        dst.setTextColor(0x0000);
        for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) if (dx || dy) { dst.setCursor(lx + dx, ly + 12 + dy); dst.print(L.name); }
        dst.setTextColor(fg); dst.setCursor(lx, ly + 12); dst.print(L.name);
        dst.setFont(nullptr);
      } else {
        dst.setFont(nullptr); dst.setTextSize(1);
        dst.setTextColor(0x0000);
        for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) if (dx || dy) { dst.setCursor(lx + dx, ly + dy); dst.print(L.name); }
        dst.setTextColor(place ? c565(255, 230, 170) : fg); dst.setCursor(lx, ly); dst.print(L.name);
      }
    }
  }
  if (flat && fxReady && z <= 12 && !tilesShown && !vectorShown) {
    uint32_t minPop = z <= 6 ? 150000 : z <= 9 ? 12000 : 0;
    double n = 256.0 * (double)(1UL << z);
    int16_t rx[24], ry[24], rw[24]; int nr = 0;
    dst.setFont(nullptr); dst.setTextSize(1);
    for (uint32_t i = 0; i < FX_PLACES_N && nr < 24; i++) {
      const FxPlace &P = FX_PLACES[i];
      if (P.pop < minPop && !(P.cap && z <= 6)) continue;
      int sx, sy; toScr(plMx[i] * n, plMy[i] * n, sx, sy);
      if (sx < 2 || sx > 238 || sy < top + 8 || sy > 236) continue;
      int w = strlen(P.name) * 6, lx = sx + 5, ly = sy - 4;
      bool nearMe = abs(sx - ax) < 14 && abs(sy - ay) < 14;
      if (nearMe) { lx = ax + 15; ly = ay - 4; }          // keep the name clear of your position marker
      if (lx + w > 238) lx = (nearMe ? ax - 15 : sx - 5) - w;
      if (lx < 2) continue;
      bool hit = false;
      for (int k = 0; k < nr && !hit; k++)
        hit = lx < rx[k] + rw[k] + 4 && lx + w + 4 > rx[k] && ly < ry[k] + 10 && ly + 10 > ry[k];
      if (hit) continue;
      rx[nr] = lx; ry[nr] = ly; rw[nr] = w; nr++;
      if (!nearMe) { dst.fillCircle(sx, sy, 3, 0x0000); dst.fillCircle(sx, sy, 2, P.cap ? 0xFFFF : c565(236, 232, 224)); }
      dst.setTextColor(0x0000);
      for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) if (dx || dy) { dst.setCursor(lx + dx, ly + dy); dst.print(P.name); }
      dst.setTextColor(P.cap ? 0xFFFF : c565(236, 232, 224));
      dst.setCursor(lx, ly); dst.print(P.name);
    }
  }

  // trail
  if (flat && tN > 1) {
    uint32_t step = tN > 3000 ? tN / 3000 : 1;
    int lx = 0, ly = 0; bool lv = false;
    for (uint32_t i = 0; i < tN; i += (i + 300 < tN ? step : 1)) {
      double n = 256.0 * (double)(1UL << z), X = tMx[i] * n, Y = tMy[i] * n;
      int sx, sy; toScr(X, Y, sx, sy);
      bool v = sx > -400 && sx < 640 && sy > -400 && sy < 640;
      if (v && lv) {
        dst.drawLine(lx, ly, sx, sy, trailCol);
        dst.drawLine(lx + 1, ly, sx + 1, sy, trailCol);
        dst.drawLine(lx, ly + 1, sx, sy + 1, trailCol);
      }
      lx = sx; ly = sy; lv = v;
    }
  }

  // position marker
  if (moving) {
    float a = (flat && headingUp ? 0 : heading) * DEG_TO_RAD;
    auto pt = [&](float ang, float r, int &x, int &y) { x = ax + (int)lround(r * sinf(ang)); y = ay - (int)lround(r * cosf(ang)); };
    int x0, y0, x1, y1, x2, y2, x3, y3;
    pt(a, 14, x0, y0); pt(a + 2.5f, 11, x1, y1); pt(a - 2.5f, 11, x2, y2); pt(a + PI, 4, x3, y3);
    dst.fillTriangle(x0, y0, x1, y1, x3, y3, markCol);
    dst.fillTriangle(x0, y0, x2, y2, x3, y3, markCol);
    dst.drawLine(x0, y0, x1, y1, 0xFFFF); dst.drawLine(x0, y0, x2, y2, 0xFFFF);
    dst.drawLine(x1, y1, x3, y3, 0xFFFF); dst.drawLine(x2, y2, x3, y3, 0xFFFF);
  } else {
    dst.fillCircle(ax, ay, 9, 0xFFFF);
    dst.fillCircle(ax, ay, 6, markCol);
  }
}

}  // namespace MapView
