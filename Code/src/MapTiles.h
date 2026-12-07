// Street-level map from the SD card: /map/ireland.bpm, built from OpenStreetMap by build_map.py.
// One pack file with an index per zoom level; tiles are read on demand and kept in a PSRAM cache.
#pragma once
#include <Arduino.h>
#include <SD.h>

namespace MapTiles {

struct Level { uint8_t z; uint32_t n; uint32_t *idx; };   // idx: n x {key, offset, length}
File pack;
bool ok = false;
Level lv[4];
int nLv = 0;
uint32_t packSize = 0;

struct Slot { uint8_t z; uint32_t key; uint8_t *data; uint32_t len; uint32_t used; };
const int SLOTS = 16;
Slot cache[SLOTS];
uint32_t useClock = 0;

inline uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

inline bool begin(const char *path = "/map/ireland.bpm") {
  ok = false;
  pack = SD.open(path, FILE_READ);
  if (!pack) return false;
  packSize = pack.size();
  uint8_t h[8];
  if (pack.read(h, 8) != 8 || memcmp(h, "BPM1", 4)) { pack.close(); return false; }
  nLv = h[4] > 4 ? 4 : h[4];
  uint8_t lh[48];
  pack.read(lh, 12 * nLv);
  for (int i = 0; i < nLv; i++) {
    lv[i].z = lh[12 * i];
    lv[i].n = rd32(lh + 12 * i + 4);
    uint32_t off = rd32(lh + 12 * i + 8);
    lv[i].idx = (uint32_t *)ps_malloc(lv[i].n * 12);
    if (!lv[i].idx) { pack.close(); return false; }
    pack.seek(off);
    if (pack.read((uint8_t *)lv[i].idx, lv[i].n * 12) != (int)(lv[i].n * 12)) { pack.close(); return false; }
  }
  for (int i = 0; i < SLOTS; i++) cache[i] = {0, 0, nullptr, 0, 0};
  ok = true;
  return true;
}

inline bool hasLevel(int z) { for (int i = 0; i < nLv; i++) if (lv[i].z == z) return true; return false; }

// returns the tile's bytes (cached), or nullptr if the pack has no such tile
inline const uint8_t *get(int z, uint32_t x, uint32_t y, uint32_t &len) {
  if (!ok || x > 0xFFFF || y > 0xFFFF) return nullptr;
  uint32_t key = x << 16 | y;
  for (int i = 0; i < SLOTS; i++)
    if (cache[i].data && cache[i].z == z && cache[i].key == key) { cache[i].used = ++useClock; len = cache[i].len; return cache[i].data; }
  Level *L = nullptr;
  for (int i = 0; i < nLv; i++) if (lv[i].z == z) L = &lv[i];
  if (!L) return nullptr;
  int32_t lo = 0, hi = (int32_t)L->n - 1, found = -1;
  while (lo <= hi) {
    int32_t m = (lo + hi) / 2;
    uint32_t k = L->idx[3 * m];
    if (k == key) { found = m; break; }
    if (k < key) lo = m + 1; else hi = m - 1;
  }
  if (found < 0) return nullptr;
  uint32_t off = L->idx[3 * found + 1], n = L->idx[3 * found + 2];
  if (n == 0 || n > 4000000 || off + n > packSize) return nullptr;
  // evict the least recently used slot
  int v = 0;
  for (int i = 1; i < SLOTS; i++) if (!cache[i].data || (cache[v].data && cache[i].used < cache[v].used)) v = i;
  if (cache[v].data) { free(cache[v].data); cache[v].data = nullptr; }
  uint8_t *buf = (uint8_t *)ps_malloc(n);
  if (!buf) return nullptr;
  pack.seek(off);
  if (pack.read(buf, n) != (int)n) { free(buf); return nullptr; }
  cache[v] = {(uint8_t)z, key, buf, n, ++useClock};
  len = n;
  return buf;
}

// ---- tile reader
struct Reader {
  const uint8_t *p, *end;
  bool more() const { return p < end; }
  uint32_t var() { uint32_t v = 0; int s = 0; while (p < end) { uint8_t b = *p++; v |= (uint32_t)(b & 0x7F) << s; if (!(b & 0x80)) break; s += 7; } return v; }
  int32_t zz() { uint32_t v = var(); return (int32_t)(v >> 1) ^ -(int32_t)(v & 1); }
  uint8_t u8() { return p < end ? *p++ : 0; }
};

}  // namespace MapTiles
