#include <Arduino.h>
#include "controller.h"
#include "config.h"

/**
 * @brief Global controller instance.
 */
Controller controller;

namespace {
constexpr unsigned long LOGGER_BAUD = 115200;
constexpr unsigned long TELEMETRY_PERIOD_MS = 50;

unsigned long lastTelemetryMs = 0;
}

/**
 * @brief Arduino setup entry point.
 */
void setup() {
  Serial.begin(115200);
  controller.init();
  Serial1.begin(LOGGER_BAUD, SERIAL_8N1, -1, LOGGER_UART_TX_PIN);
  lastTelemetryMs = millis();
  Serial.println("Streaming CSV to the logger.");
}

/**
 * @brief Arduino loop for periodic telemetry.
 */
void loop() {
  const unsigned long now = millis();
  if (now - lastTelemetryMs < TELEMETRY_PERIOD_MS) {
    delay(1);
    return;
  }
  lastTelemetryMs = now;

  const Controller::Telemetry sample = controller.telemetrySnapshot();
  Serial1.printf("%.2f,%d,%d\n", sample.engineRPM, sample.motorSetpoint,
                 sample.motorPosition);

  Serial.println(controller.rpmSetpointLog().c_str());
}
