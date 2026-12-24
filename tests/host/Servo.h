#pragma once
#include "Arduino.h"
struct Servo {
  void attach(int, int, int) {}
  void writeMicroseconds(int us) { ::printf("%llu SERVO %d\n", (unsigned long long)simUs, us); }
};
