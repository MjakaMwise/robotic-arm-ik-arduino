// A stand-in for the Servo library: it remembers the last angle it was given.
#pragma once

#include "Arduino.h"

class Servo {
 public:
  void attach(int pinNumber) { pin = pinNumber; }
  void write(int angle);              // in simulated_uno.cpp

 private:
  int pin = -1;
};
