#ifndef CONFIG_H
#define CONFIG_H

// ======================================================
// PWM CONFIG
// ======================================================
#define FREQ    20000
#define RESOLUTION 10   // 0–1023
#define L1 0
#define L2 1

// ======================================================
// TB6612 PINS  (tránh GPIO 35-37 = Octal PSRAM N8R8)
// ======================================================
const int PWMA  = 36;
const int INA_1 = 38;
const int INA_2 = 37;
const int PWMB  = 12;
const int INB_1 = 14;
const int INB_2 = 13;
const int STBY  = 21;

// ======================================================
// ENCODER PINS
// ======================================================
const int ENCODERA = 48;
const int ENCODERB = 35;
const int ENCODERC = 1;
const int ENCODERD = 2;

// ======================================================
// LINE SENSOR PINS (7 mắt, trái → phải)
// ======================================================
const int SENSOR_PINS[7] = {8, 18, 17, 16, 15, 7, 6};
const int SENSOR_WEIGHT[7] = {-3, -2, -1, 0, 1, 2, 3};
const int SENSOR_COUNT = 7;

// ======================================================
// PID LINE COEFFICIENTS
// ======================================================
const float KP_LINE = 5.0f;
const float KI_LINE = 0.01f;
const float KD_LINE = 0.5f;

// ======================================================
// PI ENCODER COEFFICIENTS
// ======================================================
const float KP_EC_A = 3.0f;
const float KI_EC_A = 0.01f;
const float KP_EC_B = 3.0f;
const float KI_EC_B = 0.01f;

// ======================================================
// CONTROL PARAMETERS
// ======================================================
const float BASE_SPEED = 100.0f;
const float INTERSECTION_THRESHOLD = 2.0f;
const long MOTOR_PWM_MIN = -1023;
const long MOTOR_PWM_MAX = 1023;

#endif // CONFIG_H
