#pragma once

#include <stdint.h>

namespace epaper_history {
constexpr uint32_t kMagic = 0x48495331;
constexpr uint16_t kVersion = 6;
constexpr uint8_t kCapacity = 48;
constexpr uint8_t kSlots = 16;
constexpr uint32_t kBinSeconds = 1800;

struct Sample {
  uint32_t seconds;
  uint16_t ppm;
};

struct State {
  uint32_t magic;
  uint16_t version;
  uint8_t count;
  uint8_t next;
  Sample values[kCapacity];
};

constexpr bool valid(const State &state) {
  return state.magic == kMagic && state.version == kVersion &&
         state.count <= kCapacity && state.next < kCapacity &&
         (state.count == kCapacity || state.next == state.count);
}

constexpr void beginWake(State &state, bool deepWake) {
  if (!deepWake || !valid(state)) {
    state = {};
    state.magic = kMagic;
    state.version = kVersion;
  }
}

// Age zero is the most recent valid measurement, not the last displayed frame.
constexpr Sample recent(const State &s, uint8_t age) {
  return s.values[(s.next + kCapacity - 1 - age) % kCapacity];
}

constexpr void append(State &s, uint32_t seconds, uint16_t ppm) {
  if (s.count && seconds < recent(s, 0).seconds) beginWake(s, false);
  s.values[s.next] = {seconds, ppm};
  s.next = (s.next + 1) % kCapacity;
  if (s.count < kCapacity) ++s.count;
}

constexpr bool sustained(const State &s, uint16_t threshold) {
  if (s.count < 3) return false;
  const Sample a = recent(s, 2), b = recent(s, 1), c = recent(s, 0);
  // Exclude rapid button wakes and gaps longer than a normal measurement cycle.
  return c.seconds - a.seconds >= 1200 && b.seconds - a.seconds <= 900 &&
         c.seconds - b.seconds <= 900 &&
         a.ppm >= threshold && b.ppm >= threshold && c.ppm >= threshold;
}

constexpr uint8_t warning(const State &s) {
  if (!s.count) return 0;
  const uint16_t ppm = recent(s, 0).ppm;
  if (ppm >= 2000 || sustained(s, 1500)) return 2;
  if (ppm >= 1500 || sustained(s, 1000)) return 1;
  return 0;
}

// Right-align the rolling eight-hour window on the newest sample. Zero means a gap.
constexpr void averages(const State &s, uint16_t (&out)[kSlots]) {
  uint32_t sum[kSlots] = {};
  uint8_t count[kSlots] = {};
  for (uint8_t i = 0; i < s.count; ++i) {
    const Sample sample = recent(s, i);
    const uint32_t age = (recent(s, 0).seconds - sample.seconds) / kBinSeconds;
    if (age >= kSlots) break;
    const uint8_t slot = kSlots - 1 - age;
    sum[slot] += sample.ppm;
    ++count[slot];
  }
  for (uint8_t i = 0; i < kSlots; ++i) {
    out[i] = count[i] ? (sum[i] + count[i] / 2) / count[i] : 0;
  }
}
}  // namespace epaper_history
