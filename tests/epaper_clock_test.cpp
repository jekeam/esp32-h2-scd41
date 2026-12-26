#include "../EpaperClock.h"

using namespace epaper_clock;

// 19:37 UTC corresponds to 00:37 the next day.
constexpr Anchor midnight = {10, 631152000UL + 19 * 3600 + 37 * 60};
static_assert(minuteOfDay(midnight, 10, 0) == 37);
static_assert(minuteOfDay(midnight, 10, 4) == 20 * 60 + 37);
static_assert(minuteOfDay(midnight, 10, 8) == 16 * 60 + 37);
static_assert(minuteOfDay(midnight, 10 + day + 600, 0) == 47);
static_assert(!usable({}, 10, day));
static_assert(!usable({10, UINT32_MAX}, 10, day));
static_assert(!usable(midnight, 9, day));
static_assert(!usable(midnight, 10 + day, day));
static_assert(usable(midnight, 10 + day, 3 * day));
static_assert(!usable(midnight, 10 + 3 * day, 3 * day));
