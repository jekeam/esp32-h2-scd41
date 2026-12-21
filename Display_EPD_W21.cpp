#include "Display_EPD_W21.h"

#include "Display_EPD_W21_spi.h"
#include "MeasurementSleep.h"

static constexpr uint32_t EPD_BUSY_ACTIVE_TIMEOUT_MS = 1000;
static constexpr uint32_t EPD_BUSY_READY_TIMEOUT_MS = 60000;

bool EPD_waitReady(const char *phase, uint32_t timeoutMs) {
  const uint32_t start = millis();
  const int startBusy = digitalRead(EPD_BUSY_PIN);
  Serial.printf("[EPD] BUSY wait begin: %s, pin=%d, timeout=%lu ms\n", phase, startBusy, (unsigned long)timeoutMs);
  Serial.flush();
  while (digitalRead(EPD_BUSY_PIN) == LOW) {
    delay(10);
    yield();
    if (millis() - start > timeoutMs) {
      Serial.printf("[EPD] BUSY wait TIMEOUT: %s, elapsed=%lu ms, pin=%d\n", phase, (unsigned long)(millis() - start), digitalRead(EPD_BUSY_PIN));
      Serial.flush();
      return false;
    }
  }
  Serial.printf("[EPD] BUSY wait done: %s, elapsed=%lu ms\n", phase, (unsigned long)(millis() - start));
  Serial.flush();
  return true;
}

static bool EPD_waitBusyCycle(const char *phase, bool lightSleep = false) {
  const uint32_t start = millis();
  Serial.printf("[EPD] BUSY cycle wait begin: %s, pin=%d, active_timeout=%lu ms, ready_timeout=%lu ms\n",
                phase, digitalRead(EPD_BUSY_PIN), (unsigned long)EPD_BUSY_ACTIVE_TIMEOUT_MS,
                (unsigned long)EPD_BUSY_READY_TIMEOUT_MS);
  Serial.flush();

  while (digitalRead(EPD_BUSY_PIN) != LOW) {
    delay(2);
    yield();
    if (millis() - start > EPD_BUSY_ACTIVE_TIMEOUT_MS) {
      Serial.printf("[EPD] BUSY cycle TIMEOUT: %s never became active, elapsed=%lu ms, pin=%d\n",
                    phase, (unsigned long)(millis() - start), digitalRead(EPD_BUSY_PIN));
      Serial.flush();
      return false;
    }
  }

  if (!lightSleep) return EPD_waitReady(phase, EPD_BUSY_READY_TIMEOUT_MS);
  const uint32_t busyStart = millis();
  Serial.flush();
  const bool slept = sleepUntilReady(EPD_BUSY_READY_TIMEOUT_MS, EPD_BUSY_PIN);
  const uint32_t elapsed = millis() - busyStart;
  Serial.printf("[EPD] light sleep=%u, elapsed=%lu ms\n", slept, (unsigned long)elapsed);
  if (elapsed >= EPD_BUSY_READY_TIMEOUT_MS) return digitalRead(EPD_BUSY_PIN) == HIGH;
  return EPD_waitReady(phase, EPD_BUSY_READY_TIMEOUT_MS - elapsed);
}

bool EPD_init(void) {
  const uint32_t start = millis();
  Serial.println("[EPD] init begin");
  Serial.flush();
  digitalWrite(EPD_CS_PIN, HIGH);
  digitalWrite(EPD_DC_PIN, HIGH);
  digitalWrite(EPD_RST_PIN, LOW);
  delay(200);
  digitalWrite(EPD_RST_PIN, HIGH);
  delay(200);

  if (!EPD_waitReady("after reset")) {
    Serial.println("[EPD] init warning: BUSY stuck after reset; continuing like legacy driver");
    Serial.flush();
  }

  Serial.println("[EPD] init commands begin");
  Serial.flush();
  EPD_W21_WriteCMD(0x4D);
  EPD_W21_WriteDATA(0x78);

  EPD_W21_WriteCMD(0x00);
  EPD_W21_WriteDATA(0x0F);
  EPD_W21_WriteDATA(0x29);

  EPD_W21_WriteCMD(0x01);
  EPD_W21_WriteDATA(0x07);
  EPD_W21_WriteDATA(0x00);

  EPD_W21_WriteCMD(0x03);
  EPD_W21_WriteDATA(0x10);
  EPD_W21_WriteDATA(0x54);
  EPD_W21_WriteDATA(0x44);

  EPD_W21_WriteCMD(0x06);
  EPD_W21_WriteDATA(0x05);
  EPD_W21_WriteDATA(0x00);
  EPD_W21_WriteDATA(0x3F);
  EPD_W21_WriteDATA(0x0A);
  EPD_W21_WriteDATA(0x25);
  EPD_W21_WriteDATA(0x12);
  EPD_W21_WriteDATA(0x1A);

  EPD_W21_WriteCMD(0x50);
  EPD_W21_WriteDATA(0x37);

  EPD_W21_WriteCMD(0x60);
  EPD_W21_WriteDATA(0x02);
  EPD_W21_WriteDATA(0x02);

  EPD_W21_WriteCMD(0x61);
  EPD_W21_WriteDATA(EPD_WIDTH / 256);
  EPD_W21_WriteDATA(EPD_WIDTH % 256);
  EPD_W21_WriteDATA(EPD_HEIGHT / 256);
  EPD_W21_WriteDATA(EPD_HEIGHT % 256);

  EPD_W21_WriteCMD(0xE7);
  EPD_W21_WriteDATA(0x1C);

  EPD_W21_WriteCMD(0xE3);
  EPD_W21_WriteDATA(0x22);

  EPD_W21_WriteCMD(0xB4);
  EPD_W21_WriteDATA(0xD0);
  EPD_W21_WriteCMD(0xB5);
  EPD_W21_WriteDATA(0x03);

  EPD_W21_WriteCMD(0xE9);
  EPD_W21_WriteDATA(0x01);

  EPD_W21_WriteCMD(0x30);
  EPD_W21_WriteDATA(0x08);

  EPD_W21_WriteCMD(0x04);
  if (!EPD_waitBusyCycle("power on")) {
    Serial.println("[EPD] init abort: BUSY cycle failed during power on");
    Serial.flush();
    return false;
  }
  Serial.printf("[EPD] init done, elapsed=%lu ms\n", (unsigned long)(millis() - start));
  Serial.flush();
  return true;
}

void EPD_sleep(void) {
  const uint32_t start = millis();
  Serial.println("[EPD] sleep begin");
  Serial.flush();
  EPD_W21_WriteCMD(0x02);
  EPD_waitReady("power off");
  delay(100);

  EPD_W21_WriteCMD(0x07);
  EPD_W21_WriteDATA(0xA5);
  Serial.printf("[EPD] sleep done, elapsed=%lu ms\n", (unsigned long)(millis() - start));
  Serial.flush();
}

bool EPD_refresh(bool lightSleep) {
  const uint32_t start = millis();
  Serial.println("[EPD] refresh command begin");
  Serial.flush();
  EPD_W21_WriteCMD(0x12);
  EPD_W21_WriteDATA(0x00);
  if (!EPD_waitBusyCycle("display refresh", lightSleep)) {
    Serial.println("[EPD] refresh failed: BUSY cycle failed during display refresh");
    Serial.flush();
    return false;
  }
  Serial.printf("[EPD] refresh command done, elapsed=%lu ms\n", (unsigned long)(millis() - start));
  Serial.flush();
  return true;
}

bool EPD_displayNative(const uint8_t *frame, bool lightSleep) {
  const uint32_t start = millis();
  Serial.printf("[EPD] frame write begin, bytes=%u\n", EPD_FRAME_BYTES);
  Serial.flush();
  EPD_W21_WriteCMD(0x10);
  EPD_W21_WriteDATA_Bulk(frame, EPD_FRAME_BYTES);
  Serial.printf("[EPD] frame write done, elapsed=%lu ms\n", (unsigned long)(millis() - start));
  Serial.flush();
  return EPD_refresh(lightSleep);
}
