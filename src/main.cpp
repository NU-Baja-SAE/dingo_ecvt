#ifndef DIAGNOSTICS

#include <Arduino.h>
#include "controller.h"
#include "config.h"

/**
 * @brief Global controller instance.
 */
Controller controller;

/**
 * @brief Arduino setup entry point.
 */
void setup() {
  Serial.begin(115200);
  controller.init();
}

/**
 * @brief Arduino loop for periodic telemetry.
 */
void loop() {
  static uint32_t frame = 0;
  delay(TELEMETRY_RATE_MS);
  controller.printTelemetry(frame++ % TELEMETRY_SLOW_DIVIDER == 0);
}

#endif // DIAGNOSTICS
