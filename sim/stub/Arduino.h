// Host stand-in for the Arduino core: only what src/ uses. Simulator build only
// (env:sim puts sim/stub on the include path); the firmware never sees this.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.1415926535897932384626433832795
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

// F("...") keeps strings in flash on the AVR; here it is just a cast.
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

unsigned long millis();   // simulated clock, defined in sim.cpp
unsigned long micros();

// Serial: output goes to stdout unless muted; input comes from a queue that
// the simulator fills, so commands go through the real parser in main.cpp.
class SimSerial {
 public:
  bool muted = false;

  void begin(long) {}
  void feed(const char* text) {
    if (head_ == tail_) head_ = tail_ = 0;
    while (*text && tail_ < sizeof(in_)) in_[tail_++] = *text++;
  }
  int available() { return (int)(tail_ - head_); }
  int read() { return head_ < tail_ ? in_[head_++] : -1; }

  void print(const __FlashStringHelper* s) { print(reinterpret_cast<const char*>(s)); }
  void print(const char* s) { if (!muted) fputs(s, stdout); }
  void print(char c) { if (!muted) putchar(c); }
  void print(int v) { if (!muted) printf("%d", v); }
  void print(unsigned v) { if (!muted) printf("%u", v); }
  void print(long v) { if (!muted) printf("%ld", v); }
  void print(unsigned long v) { if (!muted) printf("%lu", v); }
  void print(double v, int digits = 2) { if (!muted) printf("%.*f", digits, v); }
  template <class T> void println(T v) { print(v); print('\n'); }
  template <class T> void println(T v, int digits) { print(v, digits); print('\n'); }
  void println() { print('\n'); }

 private:
  char in_[256] = {0};
  size_t head_ = 0, tail_ = 0;
};
extern SimSerial Serial;
