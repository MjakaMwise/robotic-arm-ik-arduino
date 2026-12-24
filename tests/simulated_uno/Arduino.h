// A stand-in for the Arduino core, so that the sketch runs on a computer.
// It has only what the sketch uses. The clock is not real: it moves on when
// the sketch waits, so a test of several minutes takes a moment.
#pragma once

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>

typedef uint8_t byte;

#define PI 3.1415926535897932384626433832795
#define constrain(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))
#undef abs
#define abs(x) ((x) > 0 ? (x) : -(x))
#define F(text) (text)

extern unsigned long simulatedMillis;
void letTimePass(unsigned long ms);   // in simulated_uno.cpp

inline unsigned long millis() { letTimePass(1); return simulatedMillis; }
inline void delay(unsigned long ms) { letTimePass(ms); }

class SerialPort {
 public:
  std::deque<char> typed;             // what the person typed, not read yet

  void begin(long) {}
  int available() { return (int)typed.size(); }
  int read() {
    if (typed.empty()) return -1;
    char c = typed.front();
    typed.pop_front();
    return (unsigned char)c;
  }

  void print(const char* text) { fputs(text, stdout); }
  void print(char c) { fputc(c, stdout); }
  void print(int n) { printf("%d", n); }
  void print(unsigned long n) { printf("%lu", n); }
  void print(double number, int digits = 2);   // rounds the way the Uno does
  void println() { fputs("\n", stdout); }
  template <typename T> void println(T value) { print(value); println(); }
  void println(double number, int digits) { print(number, digits); println(); }
};

extern SerialPort Serial;
