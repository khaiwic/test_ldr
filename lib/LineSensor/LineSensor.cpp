#include <Arduino.h>
#include "LineSensor.h"

// Static variable initialization
int LineSensor::values[SENSOR_COUNT];
int LineSensor::Kmax[SENSOR_COUNT];
int LineSensor::Kmin[SENSOR_COUNT];
int LineSensor::threshold[SENSOR_COUNT];
float LineSensor::last_valid_error = 0.0f;
bool LineSensor::is_lost_line = false;

void LineSensor::init() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }
  Serial.println("[LINESENSOR] Initialized");
}

void LineSensor::calibrate() {
  // Reset arrays
  for (int i = 0; i < SENSOR_COUNT; i++) {
    Kmax[i] = 0;
    Kmin[i] = 0;
  }

  Serial.println("=== CALIBRATION ===");
  Serial.println("Bước 1: Đặt xe trên NỀN TRẮNG, nhấn Enter...");
  while (!Serial.available()) delay(10);
  while (Serial.available()) Serial.read();  // flush \r\n

  for (int m = 0; m < 100; m++)
    for (int n = 0; n < SENSOR_COUNT; n++)
      Kmax[n] += analogRead(SENSOR_PINS[n]);
  for (int p = 0; p < SENSOR_COUNT; p++) Kmax[p] /= 100;
  Serial.println("Đã xong Kmax (nền trắng)");

  Serial.println("Bước 2: Đặt xe trên VẠCH ĐEN, nhấn Enter...");
  while (!Serial.available()) delay(10);
  while (Serial.available()) Serial.read();  // flush \r\n

  for (int m = 0; m < 100; m++)
    for (int n = 0; n < SENSOR_COUNT; n++)
      Kmin[n] += analogRead(SENSOR_PINS[n]);
  for (int p = 0; p < SENSOR_COUNT; p++) Kmin[p] /= 100;
  Serial.println("Đã xong Kmin (vạch đen)");

  // Calculate thresholds (60% toward black, 40% toward white)
  for (int i = 0; i < SENSOR_COUNT; i++)
    threshold[i] = (Kmax[i] * 2 + Kmin[i] * 3) / 5;

  Serial.println("Hoàn tất! Hệ thống sẵn sàng.");
  printThresholds();
}

void LineSensor::printThresholds() {
  Serial.println("=== NGƯỠNG PHÁT HIỆN ===");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    Serial.printf("S%d: Kmax=%d, Kmin=%d, Threshold=%d\n", 
      i, Kmax[i], Kmin[i], threshold[i]);
  }
}

float LineSensor::readSensor() {
  float sumweight = 0.0f;
  int   act       = 0;
  int   bitmask   = 0;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    values[i] = analogRead(SENSOR_PINS[i]);
    Serial.print(values[i]);
    Serial.print(" || ");

    int isBlack  = (values[i] > threshold[i]) ? 1 : 0;
    bitmask     |= (isBlack << (SENSOR_COUNT - 1 - i));
    sumweight   += SENSOR_WEIGHT[i] * isBlack;
    act         += isBlack;
  }
  Serial.println();

  // CASE 1: Lost line completely
  if (act == 0) {
    is_lost_line = true;
    return last_valid_error;
  }
  is_lost_line = false;

  // CASE 2: Narrow line (1-3 sensors lit)
  if (act <= 3) {
    float result = sumweight / (float)act;
    last_valid_error = result;
    Serial.printf("  [NARROW LINE] act=%d, error=%.2f\n", act, result);
    return result;
  }

  // CASE 2.5: Medium line (4 sensors lit)
  if (act == 4) {
    float result = sumweight / (float)act;
    last_valid_error = result;
    Serial.printf("  [MEDIUM LINE] act=%d, error=%.2f\n", act, result);
    return result;
  }

  // CASE 3: Intersection / crossline (act >= 5)
  int left_count  = 0;
  int right_count = 0;
  for (int i = 0; i <= 2; i++)
    if ((bitmask >> (SENSOR_COUNT - 1 - i)) & 1) left_count++;
  for (int i = 4; i <= 6; i++)
    if ((bitmask >> (SENSOR_COUNT - 1 - i)) & 1) right_count++;

  // Determine turn direction based on last valid error
  if (last_valid_error < -0.5f) {
    last_valid_error = -2.5f;
    Serial.println("  [INTERSECTION] Turn LEFT");
    return -2.5f;
  }
  else if (last_valid_error > 0.5f) {
    last_valid_error = 2.5f;
    Serial.println("  [INTERSECTION] Turn RIGHT");
    return 2.5f;
  }
  else {
    last_valid_error = 0.0f;
    Serial.println("  [INTERSECTION] Go STRAIGHT");
    return 0.0f;
  }
}

bool LineSensor::isLostLine() {
  return is_lost_line;
}
