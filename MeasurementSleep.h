#pragma once

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_sleep.h>

// Only before Zigbee starts. Restore normal GPIO handling even on sleep rejection.
inline bool sleepUntilReady(uint32_t timeoutMs, int readyPin = -1) {
  if (!timeoutMs || digitalRead(BOOT_PIN) == LOW) return false;
  const auto boot = static_cast<gpio_num_t>(BOOT_PIN);
  const auto ready = static_cast<gpio_num_t>(readyPin);
  if (gpio_wakeup_enable(boot, GPIO_INTR_LOW_LEVEL) != ESP_OK) return false;
  const bool pinOk = readyPin < 0 || gpio_wakeup_enable(ready, GPIO_INTR_HIGH_LEVEL) == ESP_OK;
  const bool slept = pinOk && esp_sleep_enable_gpio_wakeup() == ESP_OK &&
                     esp_sleep_enable_timer_wakeup(uint64_t(timeoutMs) * 1000) == ESP_OK &&
                     esp_light_sleep_start() == ESP_OK;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
  if (readyPin >= 0) gpio_wakeup_disable(ready);
  gpio_wakeup_disable(boot);
  return slept;
}
