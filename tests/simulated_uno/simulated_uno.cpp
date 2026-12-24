// Runs the sketch on a computer: a pretend Serial Monitor and two pretend servos.
//
// Instructions come in on standard input, one per line:
//   type TEXT      type TEXT in the Serial Monitor and press Enter
//   keys TEXT      type TEXT without pressing Enter
//   wait MS        let the sketch run for MS milliseconds
//
// Everything the sketch prints goes to standard output. After each instruction a line
//   @ MS SHOULDER ELBOW FASTEST
// tells the time, the two servo angles, and the biggest jump of a servo in one step
// since the line before.

#include "Arduino.h"
#include "Servo.h"

#include <iostream>

unsigned long simulatedMillis = 0;
SerialPort Serial;

static int servoAngle[20];
static int biggestJump = 0;
static unsigned long resumeAt = 0;
static bool waitingForReader = false;   // the last instruction was typing

static void report() {
  printf("\n@ %lu %d %d %d\n", simulatedMillis, servoAngle[9], servoAngle[10], biggestJump);
  biggestJump = 0;
}

static void nextInstruction() {
  std::string line;
  if (!std::getline(std::cin, line)) {
    fflush(stdout);
    exit(0);
  }
  std::string word = line.substr(0, line.find(' '));
  std::string rest = line.size() > word.size() ? line.substr(word.size() + 1) : "";
  if (word == "wait") {
    resumeAt = simulatedMillis + strtoul(rest.c_str(), nullptr, 10);
  } else {
    if (word == "type") rest += '\n';
    for (char c : rest) Serial.typed.push_back(c);
    waitingForReader = true;
  }
}

void letTimePass(unsigned long ms) {
  static unsigned long unreadFor = 0;
  for (unsigned long i = 0; i < ms; i++) {
    simulatedMillis++;
    unreadFor = Serial.typed.empty() ? 0 : unreadFor + 1;
    if (unreadFor > 60000) {
      puts("\nThe sketch has not read what was typed for a whole minute.");
      fflush(stdout);
      exit(3);
    }
    if (!waitingForReader && resumeAt != 0 && simulatedMillis >= resumeAt) {
      resumeAt = 0;
      report();
      nextInstruction();
    }
  }
}

void Servo::write(int angle) {
  angle = constrain(angle, 0, 180);     // the real library does this too
  static bool placed[20];
  if (placed[pin]) biggestJump = std::max(biggestJump, abs(angle - servoAngle[pin]));
  placed[pin] = true;
  servoAngle[pin] = angle;
}

void SerialPort::print(double value, int digits) {
  float number = (float)value;          // the Uno has no 64-bit numbers
  if (isnan(number)) { print("nan"); return; }
  if (isinf(number)) { print("inf"); return; }
  if (number < 0) { print('-'); number = -number; }
  float rounding = 0.5f;
  for (int i = 0; i < digits; i++) rounding /= 10.0f;
  number += rounding;
  unsigned long whole = (unsigned long)number;
  float rest = number - whole;
  print(whole);
  if (digits > 0) print('.');
  while (digits-- > 0) {
    rest *= 10.0f;
    int digit = (int)rest;
    print(digit);
    rest -= digit;
  }
}

#include SKETCH

int main() {
  setup();
  nextInstruction();
  while (true) {
    loop();
    // Typed text counts as handled once the sketch has read it and finished its turn
    if (waitingForReader && Serial.typed.empty()) {
      waitingForReader = false;
      report();
      nextInstruction();
    }
  }
}
