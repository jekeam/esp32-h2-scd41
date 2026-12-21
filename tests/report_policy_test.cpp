#include "../ReportPolicy.h"

using namespace report_policy;
constexpr auto co2 = ackBit(0x0A, 0x040D, true);
constexpr auto temp = ackBit(0x0A, 0x0402, false);
constexpr auto rh = ackBit(0x0A, 0x0405, false);
static_assert((co2 | temp | rh) == all);
static_assert((co2 | co2 | rh) != all && (co2 | temp) != all && (temp | rh) != all);
static_assert(!ackBit(0x01, 0x040D, true) && !ackBit(0x0A, 0x040D, false));
static_assert(!ackBit(0x0A, 0x0405, true) && !ackBit(0x0A, 0x0008, false));
static_assert(due(0, 0) && !due(1, 2999) && due(1, 3000) && due(2, 3000));
static_assert(!due(3, timeoutMs));
