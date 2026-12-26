#pragma once

#include <stdint.h>

namespace epaper_clock {
constexpr uint32_t day = 86400;
constexpr uint32_t localOffset = 5 * 3600;  // UTC+05:00

struct Anchor {
  uint32_t rtc;
  uint32_t utc;
};

constexpr bool usable(Anchor a, uint32_t now, uint32_t maxAge) {
  return a.utc >= 631152000UL && a.utc != UINT32_MAX && now - a.rtc < maxAge;
}

// Zigbee UTC starts at midnight on 2000-01-01. Only time of day is needed.
constexpr uint32_t minuteOfDay(Anchor a, uint32_t now, uint8_t hoursAgo) {
  return (a.utc % day + (now - a.rtc) % day + localOffset + day - hoursAgo * 3600UL) % day / 60;
}
}  // namespace epaper_clock
