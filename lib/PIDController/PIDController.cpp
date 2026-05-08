#include <Arduino.h>
#include "PIDController.h"
#include "../Motor/Motor.h"
#include "../Encoder/Encoder.h"

// Static variable initialization
volatile float PIDController::global_error = 0.0f;
volatile bool PIDController::is_lost_line = false;

// PID state variables
static float err_pre_line   = 0.0f;
static float sum_error_line = 0.0f;
static float sum_error_ec_a = 0.0f;
static float sum_error_ec_b = 0.0f;

void PIDController::init() {
  Serial.println("[PIDCONTROLLER] Initialized");
}

void PIDController::setGlobalError(float error) {
  global_error = error;
}

void PIDController::setLostLineFlag(bool lost) {
  is_lost_line = lost;
}

int PIDController::getEncoderValueA() {
  return Encoder::getEncoderA();
}

int PIDController::getEncoderValueB() {
  return Encoder::getEncoderB();
}

// Static PID task
void PIDController::pidTask(void* parameter) {
  const TickType_t xFrequency = pdMS_TO_TICKS(10);
  TickType_t xLastWakeTime    = xTaskGetTickCount();

  static long current_pwm_a   = 0;
  static long current_pwm_b   = 0;
  static int  pre_enc_a       = 0;
  static int  pre_enc_b       = 0;
  static int  debug_counter   = 0;
  static bool was_intersection = false;

  for (;;) {
    if (is_lost_line) {
      Motor::stop();
      sum_error_line = 0;
      sum_error_ec_a = 0;
      sum_error_ec_b = 0;
      current_pwm_a  = 0;
      current_pwm_b  = 0;
      if (debug_counter++ % 10 == 0)
        Serial.println("[PID] LOST LINE - Motors stopped");
    }
    else {
      float cur_err = global_error;

      // Detect intersection (sharp error change)
      bool is_intersection = (abs(cur_err) >= INTERSECTION_THRESHOLD);
      if (is_intersection && !was_intersection) {
        // Entering intersection: reset integral + PWM for fast response
        sum_error_line = 0;
        sum_error_ec_a = 0;
        sum_error_ec_b = 0;
        current_pwm_a  = 60;
        current_pwm_b  = 60;
        Serial.println("[PID] INTERSECTION DETECTED - Reset PWM");
      }
      was_intersection = is_intersection;

      // --- PID line ---
      float P      = KP_LINE * cur_err;
      sum_error_line += cur_err;
      float I      = KI_LINE * sum_error_line;
      float D      = KD_LINE * (cur_err - err_pre_line);
      err_pre_line = cur_err;
      float O_line = P + I + D;

      float target_spd_a = BASE_SPEED + O_line;
      float target_spd_b = BASE_SPEED - O_line;

      // --- PI encoder A ---
      int delta_a    = Encoder::getEncoderA() - pre_enc_a;
      pre_enc_a      = Encoder::getEncoderA();
      float err_ec_a = target_spd_a - delta_a;
      sum_error_ec_a += err_ec_a;
      long out_a = (long)(KP_EC_A * err_ec_a + KI_EC_A * sum_error_ec_a);

      // --- PI encoder B ---
      int delta_b    = Encoder::getEncoderB() - pre_enc_b;
      pre_enc_b      = Encoder::getEncoderB();
      float err_ec_b = target_spd_b - delta_b;
      sum_error_ec_b += err_ec_b;
      long out_b = (long)(KP_EC_B * err_ec_b + KI_EC_B * sum_error_ec_b);

      current_pwm_a = constrain(current_pwm_a + out_a, MOTOR_PWM_MIN, MOTOR_PWM_MAX);
      current_pwm_b = constrain(current_pwm_b + out_b, MOTOR_PWM_MIN, MOTOR_PWM_MAX);

      if (debug_counter++ % 10 == 0) {
        Serial.printf("[ENC] A:%d(Δ%d) B:%d(Δ%d) | err:%.2f O:%.2f | PWM A:%ld B:%ld\n",
          Encoder::getEncoderA(), delta_a, Encoder::getEncoderB(), delta_b,
          cur_err, O_line, current_pwm_a, current_pwm_b);
      }

      Motor::control(current_pwm_a, current_pwm_b);
    }
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Wrapper for FreeRTOS (C-style callback)
extern "C" void pidTaskWrapper(void* parameter) {
  PIDController::pidTask(parameter);
}

void PIDController::startPIDTask() {
  xTaskCreatePinnedToCore(pidTaskWrapper, "pid", 8192, NULL, 1, NULL, 1);
  Serial.println("[PIDCONTROLLER] PID Task started on Core 1");
}
