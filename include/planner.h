#ifndef PLANNER_H
#define PLANNER_H

#include "config.h"
#include "params.h"

// The run as a fixed sequence of phases. Positions are the travel of the
// Measurement Point from the Start Point (cm, + toward the Target Point).
enum PhaseId : uint8_t {
  PH_APPROACH,      // start -> just before the bottle (flexible cruise)
  PH_CONTACT,       // touch the bottle slowly
  PH_PUSH,          // push the bottle with gentle accel (flexible cruise)
  PH_LINE_CRAWL,    // crawl the bottle just past the Bottle Line, stop
  PH_SETTLE,        // braked pause (< 3 s): the planner's exact time buffer
  PH_REVERSE,       // back toward the Target Point (flexible cruise)
  PH_TARGET_CRAWL,  // crawl onto the Target Point, stop
  PH_COUNT
};

struct Phase {
  float endPos;        // cm
  float vMaxFlex;      // > 0: cruise = k * vMaxFlex (chosen by the planner); 0: fixed
  float vCruise;       // cm/s
  float vEnd;          // cm/s when leaving the phase (0 = stop here)
  float accel, decel;  // cm/s^2
  float stopEarly;     // cm, stop phases only: brake this far before endPos
  uint16_t holdMs;     // > 0: stand still (braked) for this long instead of moving
  int8_t dir;          // +1 toward the Target Point, -1 back, 0 for a hold
  const MotorModel* model;
};

struct Plan {
  Phase ph[PH_COUNT];
  float k;             // speed scale in [K_MIN, 1]
  float startDelayS;   // trigger -> first motion
  float predictedS;    // predicted Run Time, trigger -> stop
  bool late;           // can't make the Target Time even at k = 1
  bool valid;          // every move progresses in its own direction
};

const __FlashStringHelper* phaseName(uint8_t id);

// Lay out the phases from the competition values and pick speeds plus the
// start delay so the predicted Run Time equals the Target Time.
void buildPlan(Plan& plan, const RunParams& p);

// Called on entering phase `from` with the time left until the Target Time.
// Re-balances at APPROACH and PUSH (speeds), SETTLE (pause length first,
// then reverse speed) and REVERSE; does nothing at the other phases.
void replan(Plan& plan, uint8_t from, float timeLeftS, float v0, float pos);

// Predicted time (s) for phases [from..] at speed scale k.
float predictFrom(const Plan& plan, uint8_t from, float k, float v0, float pos);

// Predicted duration of each phase at the plan's current speeds.
void predictPhaseTimes(const Plan& plan, float out[PH_COUNT]);

#endif
