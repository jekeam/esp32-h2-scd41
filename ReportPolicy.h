#pragma once

#include <stdint.h>

namespace report_policy {
constexpr uint8_t all = 7;
constexpr uint8_t attempts = 3;
constexpr uint32_t retryMs = 3000;
constexpr uint32_t timeoutMs = 12000;

constexpr uint8_t ackBit(uint8_t command, uint16_t cluster, bool co2Endpoint) {
  if (command != 0x0A) return 0;  // ZCL Report Attributes
  if (co2Endpoint) return cluster == 0x040D ? 1 : 0;
  return cluster == 0x0402 ? 2 : cluster == 0x0405 ? 4 : 0;
}

constexpr bool due(uint8_t sent, uint32_t sinceAttempt) {
  return sent < attempts && (sent == 0 || sinceAttempt >= retryMs);
}
}
