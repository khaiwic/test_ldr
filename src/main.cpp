#include <Arduino.h>
#include "Config.h"
#include "Motor.h"
#include "Encoder.h"
#include "LineSensor.h"
#include "PIDController.h"

// ======================================================
// SETUP
// ======================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Initialize all modules
  Motor::init();
  Encoder::init();
  LineSensor::init();
  PIDController::init();

  // Calibrate line sensor
  LineSensor::calibrate();

  // Start PID task on Core 1
  PIDController::startPIDTask();

  Serial.println("\n=== SYSTEM READY ===\n");
}

// ======================================================
// LOOP (Core 0) - Read sensor and update PID error
// ======================================================
void loop() {
  float error = LineSensor::readSensor();
  PIDController::setGlobalError(error);
  PIDController::setLostLineFlag(LineSensor::isLostLine());
  delay(10);
}
