#include "../EpaperHistory.h"

using namespace epaper_history;

constexpr bool rollingWindow() {
  State s = {};
  beginWake(s, false);
  for (uint16_t i = 0; i < 75; ++i) append(s, i * 600, 400 + i);
  beginWake(s, true);
  uint16_t out[kSlots] = {};
  averages(s, out);
  if (!valid(s) || s.count != 48 || out[0] != 428 || out[15] != 473) return false;
  append(s, 74 * 600 + 3600, 900);
  averages(s, out);
  if (out[15] != 900 || out[14] != 0 || out[13] != 473) return false;
  beginWake(s, false);
  if (s.count) return false;
  s.next = 255;
  beginWake(s, true);
  return valid(s) && !s.count;
}

constexpr bool warningLevels() {
  State s = {};
  beginWake(s, false);
  append(s, 0, 1000);
  append(s, 630, 1100);
  if (warning(s)) return false;
  append(s, 1260, 1000);
  if (warning(s) != 1) return false;
  append(s, 1890, 999);
  if (warning(s)) return false;
  append(s, 2520, 1500);
  if (warning(s) != 1) return false;
  append(s, 3150, 1600);
  append(s, 3780, 1500);
  if (warning(s) != 2) return false;
  append(s, 6000, 1500);
  if (warning(s) != 1) return false;
  append(s, 6100, 2000);
  if (warning(s) != 2) return false;
  append(s, 0, 1300);
  append(s, 30, 1300);
  append(s, 60, 1300);
  return s.count == 3 && !warning(s);
}

static_assert(rollingWindow());
static_assert(warningLevels());
