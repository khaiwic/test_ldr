#ifndef ENCODER_H
#define ENCODER_H

#include "Config.h"

class Encoder {
public:
  static void init();
  static int getEncoderA();
  static int getEncoderB();
  static void resetEncoders();
  
private:
  static volatile int encoder_val_a;
  static volatile int encoder_val_b;
  
  friend void IRAM_ATTR encoderISR_A();
  friend void IRAM_ATTR encoderISR_B();
};

// Standalone ISR functions (required for attachInterrupt)
void IRAM_ATTR encoderISR_A();
void IRAM_ATTR encoderISR_B();

#endif // ENCODER_H
