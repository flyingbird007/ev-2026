#ifndef MOTION_H
#define MOTION_H

#include "config.h"

// Closed-loop speed control: feed-forward from the calibrated motor model
// plus a PI correction on measured encoder speed.
class SpeedController {
 public:
  void reset() { integ_ = 0.0f; }
  // vCmd, vMeas: cm/s along the direction of travel.
  // Returns PWM along the direction of travel (negative = active braking).
  int update(float vCmd, float vMeas, const MotorModel& model, float dt);

 private:
  float integ_ = 0.0f;
};

// Speed command for one control tick: cruise-limited, slew-limited on the
// way up, and decelerating so that it reaches vEnd at remaining = 0.
float profileSpeed(float remaining, float vPrevCmd, float vCruise, float vEnd,
                   float accel, float decel, float dt);

// Predicted time (s) to cover d cm, entering at v0, cruising at vCruise and
// leaving at vEnd (trapezoid, or triangle when d is too short).
float profileTime(float d, float v0, float vCruise, float vEnd, float accel, float decel);

#endif
