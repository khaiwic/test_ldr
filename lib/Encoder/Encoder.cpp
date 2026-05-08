#include <Arduino.h>
#include "Encoder.h"

// Static variable initialization
volatile int Encoder::encoder_val_a = 0;
volatile int Encoder::encoder_val_b = 0;

// Standalone ISR functions (required for attachInterrupt)
void IRAM_ATTR encoderISR_A() {
  int a = digitalRead(ENCODERA);
  int b = digitalRead(ENCODERB);
  Encoder::encoder_val_a += ((a == HIGH) != (b == LOW)) ? 1 : -1;
}

void IRAM_ATTR encoderISR_B() {
  int a = digitalRead(ENCODERC);
  int b = digitalRead(ENCODERD);
  Encoder::encoder_val_b += ((a == HIGH) != (b == LOW)) ? -1 : 1;
}

void Encoder::init() {
  pinMode(ENCODERA, INPUT_PULLUP);
  pinMode(ENCODERB, INPUT_PULLUP);
  pinMode(ENCODERC, INPUT_PULLUP);
  pinMode(ENCODERD, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(ENCODERA), encoderISR_A, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODERC), encoderISR_B, RISING);
  
  Serial.println("[ENCODER] Initialized");
}

int Encoder::getEncoderA() {
  return encoder_val_a;
}

int Encoder::getEncoderB() {
  return encoder_val_b;
}

void Encoder::resetEncoders() {
  encoder_val_a = 0;
  encoder_val_b = 0;
}
