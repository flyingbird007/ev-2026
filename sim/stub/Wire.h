// Host stand-in for the Wire (I2C) library (simulator build only).
#pragma once
#include <stdint.h>

class TwoWire {
 public:
  void setWireTimeout(uint32_t = 25000, bool = false) {}
};
extern TwoWire Wire;
