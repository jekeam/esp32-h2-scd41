#include "../EpaperRefreshPolicy.h"

using namespace epaper_policy;

constexpr bool nineSleepCycles() {
  State state = defaultState();
  recordSuccess(state, 650, 24.0f, 45.0f, 0);
  for (int i = 1; i <= 9; ++i) {
    beginWake(state, true, true);
    if (shouldRefresh(state, 0, state.lastDisplayedCo2, 0) != (i == 9)) return false;
    if (state.lastDisplayedCo2 != 650) return false;
  }
  recordSuccess(state, 700, 25.0f, 46.0f, 0);
  return state.cyclesSinceEpd == 0 && !shouldRefresh(state, 0, state.lastDisplayedCo2, 0) &&
         state.lastDisplayedCo2 == 700;
}

constexpr bool coldBootAndCorruption() {
  State state = defaultState();
  recordSuccess(state, 650, 24.0f, 45.0f, 0);
  beginWake(state, false, false);
  if (!shouldRefresh(state, 0, state.lastDisplayedCo2, 0)) return false;
  recordSuccess(state, 650, 24.0f, 45.0f, 0);
  state.magic = 0;
  beginWake(state, true, true);
  if (state.hasFrame || state.cyclesSinceEpd != 0) return false;
  recordSuccess(state, 650, 24.0f, 45.0f, 0);
  state.version = 99;
  beginWake(state, true, true);
  return !state.hasFrame && valid(state);
}

constexpr bool buttonWakeAndOffline() {
  State state = defaultState();
  recordSuccess(state, 650, 24.0f, 45.0f, 0);
  for (int i = 0; i < 10; ++i) beginWake(state, true, false);
  if (state.cyclesSinceEpd != 0 || shouldRefresh(state, 0, state.lastDisplayedCo2, 0)) return false;
  for (int i = 0; i < 8; ++i) beginWake(state, true, true);
  return !shouldRefresh(state, 0, state.lastDisplayedCo2, kCycleMs - 1) && shouldRefresh(state, 0, state.lastDisplayedCo2, kCycleMs);
}

constexpr bool zoneAndFailure() {
  State state = defaultState();
  recordSuccess(state, 650, 24.0f, 45.0f, 0);
  if (!shouldRefresh(state, 1, state.lastDisplayedCo2, 0) || shouldRefresh(state, 0, state.lastDisplayedCo2, 0)) return false;
  state.retryNeeded = true;
  beginWake(state, true, true);
  if (!shouldRefresh(state, 0, state.lastDisplayedCo2, 0) || state.lastDisplayedCo2 != 650) return false;
  for (int i = 0; i < 300; ++i) beginWake(state, true, true);
  if (state.cyclesSinceEpd != kRefreshCycles || !valid(state)) return false;
  recordSuccess(state, 1300, 26.0f, 47.0f, 2);
  return !state.retryNeeded && !shouldRefresh(state, 2, state.lastDisplayedCo2, 0);
}

constexpr bool thresholds() {
  State s = defaultState();
  recordSuccess(s, 550, 18, 46, 0);
  if (!shouldRefresh(s, 0, 399, 0) || shouldRefresh(s, 0, 400, 0)) return false;
  if (!shouldRefresh(s, 0, 750, 0) || shouldRefresh(s, 0, 749, 0)) return false;
  recordSuccess(s, 1850, 18, 46, 2);
  if (!shouldRefresh(s, 2, 2000, 0) || !shouldRefresh(s, 2, 1650, 0)) return false;
  for (int i = 1; i <= 3; ++i) {
    beginWake(s, true, true);
    if (shouldRefresh(s, 2, 1850, 0) != (i == 3)) return false;
  }
  return true;
}

static_assert(thresholds());
static_assert(nineSleepCycles());
static_assert(coldBootAndCorruption());
static_assert(buttonWakeAndOffline());
static_assert(zoneAndFailure());
