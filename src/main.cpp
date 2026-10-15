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
  delay(50);
  Serial.println(controller.rpmSetpointLog().c_str());
}
