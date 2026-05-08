#include <Arduino.h>
#include "Motor.h"

void Motor::init() {
  pinMode(INA_1, OUTPUT);
  pinMode(INA_2, OUTPUT);
  pinMode(INB_1, OUTPUT);
  pinMode(INB_2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  // PWM setup
  ledcSetup(L1, FREQ, RESOLUTION);
  ledcAttachPin(PWMA, L1);
  ledcSetup(L2, FREQ, RESOLUTION);
  ledcAttachPin(PWMB, L2);

  Serial.println("[MOTOR] Initialized");
}

void Motor::control(long speedA, long speedB) {
  int pwmA_val = (int)constrain(abs(speedA), 0, 1023);
  int pwmB_val = (int)constrain(abs(speedB), 0, 1023);

  // Motor A
  if      (speedA > 0) { digitalWrite(INA_1, HIGH); digitalWrite(INA_2, LOW);  }
  else if (speedA < 0) { digitalWrite(INA_1, LOW);  digitalWrite(INA_2, HIGH); }
  else                 { digitalWrite(INA_1, LOW);  digitalWrite(INA_2, LOW);  }

  // Motor B
  if      (speedB > 0) { digitalWrite(INB_1, HIGH); digitalWrite(INB_2, LOW);  }
  else if (speedB < 0) { digitalWrite(INB_1, LOW);  digitalWrite(INB_2, HIGH); }
  else                 { digitalWrite(INB_1, LOW);  digitalWrite(INB_2, LOW);  }

  ledcWrite(L1, pwmA_val);
  ledcWrite(L2, pwmB_val);

  Serial.printf("[MOTOR] PWM_A: %d, PWM_B: %d\n", pwmA_val, pwmB_val);
}

void Motor::stop() {
  Motor::control(0, 0);
}
