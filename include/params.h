#ifndef PARAMS_H
#define PARAMS_H

// Competition values, announced after impound (rule 4.b). Set over USB
// serial (rule 3.c.i) and kept in EEPROM across power cycles.
struct RunParams {
  float targetDistCm;   // Target Distance, 500-900 cm (rule 8.h)
  float targetTimeS;    // Target Time, 10-20 s (rule 8.i)
  float bottleLineCm;   // Bottle Line Distance beyond the Target Point, 100-300 cm (rule 8.j)
  float bottlePosCm;    // Water Bottle location from the Start Point: 200/300/400 cm (rule 7.c.ii.5)
};

void paramsDefaults(RunParams& p);
bool paramsValid(const RunParams& p);
void paramsLoad(RunParams& p);         // EEPROM, or defaults if empty/invalid
void paramsSave(const RunParams& p);
void paramsPrint(const RunParams& p);

#endif
