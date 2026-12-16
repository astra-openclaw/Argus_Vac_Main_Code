#pragma once
#include <algorithm>
#include <cstdint>

using byte = uint8_t;
inline unsigned long millis() { return 100; }
inline int constrain(int v, int low, int high) { return std::clamp(v, low, high); }
struct Stream {
  void begin(int) {}
  int available() { return 0; }
  int read() { return -1; }
  void print(const char*) {}
  void println(const char*) {}
  void print(float, int) {}
};
inline Stream Serial, Serial1;

class AccelStepper {
  float current = 0;
 public:
  enum { DRIVER = 1 };
  AccelStepper(int, int, int) {}
  void setMaxSpeed(float) {}
  void setPinsInverted(bool, bool, bool) {}
  void setMinPulseWidth(int) {}
  void runSpeed() {}
  float speed() const { return current; }
  void setSpeed(float v) { current = v; }
};
