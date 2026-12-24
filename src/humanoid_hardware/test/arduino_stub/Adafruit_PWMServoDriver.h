#pragma once
#include "arduino_stub.h"
struct Adafruit_PWMServoDriver {
  explicit Adafruit_PWMServoDriver(int) {}
  void begin() {}
  void setPWMFreq(float) {}
  void setPWM(int, int, int) {}
  void writeMicroseconds(int c, int us) { printf("PWM %d %d\n", c, us); }
};
