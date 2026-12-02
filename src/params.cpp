#include "params.h"
#include "config.h"
#include <EEPROM.h>

static const uint16_t PARAMS_MAGIC = 0xE726;
static const int ADDR_MAGIC = 0;
static const int ADDR_PARAMS = 2;

void paramsDefaults(RunParams& p) {
  p.targetDistCm = DEFAULT_TARGET_DIST_CM;
  p.targetTimeS = DEFAULT_TARGET_TIME_S;
  p.bottleLineCm = DEFAULT_BOTTLE_LINE_CM;
  p.bottlePosCm = DEFAULT_BOTTLE_POS_CM;
}

static bool inRange(float v, float lo, float hi) { return v >= lo && v <= hi; }   // false for NaN

bool paramsValid(const RunParams& p) {
  return inRange(p.targetDistCm, 500.0f, 900.0f) &&
         inRange(p.targetTimeS, 10.0f, 20.0f) &&
         inRange(p.bottleLineCm, 100.0f, 300.0f) &&
         inRange(p.bottlePosCm, 200.0f, 400.0f);
}

void paramsLoad(RunParams& p) {
  uint16_t magic = 0;
  EEPROM.get(ADDR_MAGIC, magic);
  if (magic == PARAMS_MAGIC) {
    EEPROM.get(ADDR_PARAMS, p);
    if (paramsValid(p)) return;
  }
  paramsDefaults(p);
}

void paramsSave(const RunParams& p) {
  EEPROM.put(ADDR_MAGIC, PARAMS_MAGIC);
  EEPROM.put(ADDR_PARAMS, p);
}

void paramsPrint(const RunParams& p) {
  Serial.print(F("Target Distance  td ")); Serial.print(p.targetDistCm / 100.0f, 2); Serial.println(F(" m"));
  Serial.print(F("Target Time      tt ")); Serial.print(p.targetTimeS, 1); Serial.println(F(" s"));
  Serial.print(F("Bottle Line Dist bl ")); Serial.print(p.bottleLineCm / 100.0f, 2); Serial.println(F(" m"));
  Serial.print(F("Bottle position  bp ")); Serial.print(p.bottlePosCm / 100.0f, 2); Serial.println(F(" m"));
}
