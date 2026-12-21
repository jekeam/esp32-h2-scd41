#include "../EpaperHistory.h"

constexpr bool historyWrapsAndSurvivesSleep() {
  epaper_history::State state = {};
  epaper_history::beginWake(state, false);
  for (uint16_t i = 0; i < 75; ++i) epaper_history::append(state, 400 + i);
  epaper_history::beginWake(state, true);
  if (!epaper_history::valid(state) || state.count != epaper_history::kCapacity) return false;
  for (uint8_t i = 0; i < epaper_history::kCapacity; ++i) {
    if (epaper_history::at(state, i) != 475 - epaper_history::kCapacity + i) return false;
  }
  epaper_history::beginWake(state, false);
  if (state.count != 0) return false;
  state.next = 255;
  epaper_history::beginWake(state, true);
  return epaper_history::valid(state) && state.count == 0;
}

static_assert(historyWrapsAndSurvivesSleep(), "RTC history must retain the newest frames in order");
