#pragma once

#include <stdint.h>

namespace epaper_history {
constexpr uint32_t kMagic = 0x48495331;
constexpr uint16_t kVersion = 5;
constexpr uint8_t kCapacity = 30;

struct State {
  uint32_t magic;
  uint16_t version;
  uint8_t count;
  uint8_t next;
  uint16_t values[kCapacity];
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

constexpr void append(State &state, uint16_t co2) {
  state.values[state.next] = co2;
  state.next = (state.next + 1) % kCapacity;
  if (state.count < kCapacity) ++state.count;
}

constexpr uint16_t at(const State &state, uint8_t index) {
  const uint8_t oldest = state.count == kCapacity ? state.next : 0;
  return state.values[(oldest + index) % kCapacity];
}
}  // namespace epaper_history
