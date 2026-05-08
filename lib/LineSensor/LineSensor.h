#ifndef LINESENSOR_H
#define LINESENSOR_H

#include "Config.h"

class LineSensor {
public:
  static void init();
  static void calibrate();
  static float readSensor();
  static void printThresholds();
  static bool isLostLine();
  
private:
  static int values[SENSOR_COUNT];
  static int Kmax[SENSOR_COUNT];
  static int Kmin[SENSOR_COUNT];
  static int threshold[SENSOR_COUNT];
  static float last_valid_error;
  static bool is_lost_line;
};

#endif // LINESENSOR_H
