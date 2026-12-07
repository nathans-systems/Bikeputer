// Big, crisp seven-segment digits drawn with rectangles (any height)
#pragma once
#include <Adafruit_GFX.h>

namespace SevenSeg {

enum Align { LEFT, CENTER, RIGHT };

// segment bits: a b c d e f g
static const uint8_t DIGITS[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};

struct Metrics { int w, t, gap; };
inline Metrics metrics(int h) {
  Metrics m;
  m.w = h * 60 / 100;
  m.t = h / 8 < 2 ? 2 : h / 8;
  m.gap = m.t * 3 / 4;
  return m;
}

inline int charWidth(char c, const Metrics &m) {
  if (c == ':') return m.t * 2 + m.gap;
  if (c == '.') return m.t + m.gap;
  return m.w + m.gap;
}

inline int textWidth(const char *s, int h) {
  Metrics m = metrics(h);
  int w = 0;
  for (; *s; s++) w += charWidth(*s, m);
  return w > 0 ? w - m.gap : 0;
}

inline void drawSegments(Adafruit_GFX &g, int x, int y, int h, uint8_t bits, uint16_t col, const Metrics &m) {
  int w = m.w, t = m.t, half = h / 2, ht = t / 2;
  int vTop = half - t - ht - 2;          // height of upper vertical segments
  int vBot = h - half - ht - t - 2;      // height of lower vertical segments
  if (bits & 0x01) g.fillRect(x + t + 1, y, w - 2 * t - 2, t, col);                     // a
  if (bits & 0x02) g.fillRect(x + w - t, y + t + 1, t, vTop, col);                      // b
  if (bits & 0x04) g.fillRect(x + w - t, y + half + ht + 1, t, vBot, col);              // c
  if (bits & 0x08) g.fillRect(x + t + 1, y + h - t, w - 2 * t - 2, t, col);             // d
  if (bits & 0x10) g.fillRect(x, y + half + ht + 1, t, vBot, col);                      // e
  if (bits & 0x20) g.fillRect(x, y + t + 1, t, vTop, col);                              // f
  if (bits & 0x40) g.fillRect(x + t + 1, y + half - ht, w - 2 * t - 2, t, col);         // g
}

// Draw a string of digits, ':', '.', '-' and ' '. x is the left/centre/right edge per align.
inline int draw(Adafruit_GFX &g, int x, int y, int h, const char *s, uint16_t col, Align align = LEFT) {
  Metrics m = metrics(h);
  int tw = textWidth(s, h);
  if (align == CENTER) x -= tw / 2;
  else if (align == RIGHT) x -= tw;
  int cx = x;
  for (; *s; s++) {
    char c = *s;
    if (c >= '0' && c <= '9') drawSegments(g, cx, y, h, DIGITS[c - '0'], col, m);
    else if (c == '-') drawSegments(g, cx, y, h, 0x40, col, m);
    else if (c == ':') {
      g.fillRect(cx + m.t / 2, y + h / 3 - m.t / 2, m.t, m.t, col);
      g.fillRect(cx + m.t / 2, y + 2 * h / 3 - m.t / 2, m.t, m.t, col);
    } else if (c == '.') g.fillRect(cx, y + h - m.t, m.t, m.t, col);
    cx += charWidth(c, m);
  }
  return tw;
}

}  // namespace SevenSeg
