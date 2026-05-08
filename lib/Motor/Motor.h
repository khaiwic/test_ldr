#ifndef MOTOR_H
#define MOTOR_H

#include "Config.h"

class Motor {
public:
  static void init();
  static void control(long speedA, long speedB);
  static void stop();
  
private:
  Motor();  // Không cho phép khởi tạo instance
};

#endif // MOTOR_H
