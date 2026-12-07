// UTC date/time -> local time with fixed offset + optional EU summer time
#pragma once
#include <stdint.h>

namespace TimeUtil {

// days since 1970-01-01 (Howard Hinnant's algorithm)
inline int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int64_t)doe - 719468;
}

inline void civilFromDays(int64_t z, int &y, unsigned &m, unsigned &d) {
  z += 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = (unsigned)(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const int64_t yy = (int64_t)yoe + era * 400;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp < 10 ? mp + 3 : mp - 9;
  y = (int)(yy + (m <= 2));
}

inline int64_t toEpoch(int y, int mo, int d, int h, int mi, int s) {
  return daysFromCivil(y, mo, d) * 86400LL + h * 3600 + mi * 60 + s;
}

// epoch of the last Sunday of a month at 01:00 UTC
inline int64_t lastSunday0100(int y, int mo) {
  int64_t firstNext = mo == 12 ? daysFromCivil(y + 1, 1, 1) : daysFromCivil(y, mo + 1, 1);
  int64_t last = firstNext - 1;
  int wd = (int)((last + 4) % 7);          // 1970-01-01 was a Thursday (4); 0 = Sunday
  if (wd < 0) wd += 7;
  return (last - wd) * 86400LL + 3600;
}

inline bool euSummer(int64_t utc, int year) {
  return utc >= lastSunday0100(year, 3) && utc < lastSunday0100(year, 10);
}

struct Local { int year, month, day, hour, minute, second; };

inline Local toLocal(int64_t utc, int tzHours, bool euDst, int year) {
  int64_t t = utc + tzHours * 3600LL + ((euDst && euSummer(utc, year)) ? 3600 : 0);
  int64_t days = t / 86400; int64_t rem = t % 86400;
  if (rem < 0) { rem += 86400; days--; }
  Local l; unsigned m, d;
  civilFromDays(days, l.year, m, d);
  l.month = m; l.day = d;
  l.hour = rem / 3600; l.minute = (rem % 3600) / 60; l.second = rem % 60;
  return l;
}

}  // namespace TimeUtil
