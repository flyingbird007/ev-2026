// Host stand-in for EEPROM (simulator build only). It starts empty and keeps
// nothing, so the firmware loads its defaults; the simulator then sets the
// competition values through the serial commands, like a team would.
#pragma once

class EEPROMClass {
 public:
  template <class T> T& get(int, T& value) { return value; }
  template <class T> const T& put(int, const T& value) { return value; }
};
extern EEPROMClass EEPROM;
