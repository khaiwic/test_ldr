#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

#include "Config.h"

class PIDController {
public:
  static void init();
  static void startPIDTask();
  static void setGlobalError(float error);
  static void setLostLineFlag(bool lost);
  static int getEncoderValueA();
  static int getEncoderValueB();
  static void pidTask(void* parameter);  // Must be public for wrapper
  
private:
  static volatile float global_error;
  static volatile bool is_lost_line;
};

// Wrapper for FreeRTOS
extern "C" void pidTaskWrapper(void* parameter);

#endif // PIDCONTROLLER_H
