#include "motion.h"

int SpeedController::update(float vCmd, float vMeas, const MotorModel& model, float dt) {
  if (vCmd <= 0.5f) {
    integ_ = 0.0f;
    return 0;
  }
  float err = vCmd - vMeas;
  float base = model.kV * vCmd + model.kS + SPEED_KP * err;
  float next = constrain(integ_ + SPEED_KI * err * dt, -SPEED_I_LIMIT, SPEED_I_LIMIT);
  // Anti-windup: while the output is saturated, don't integrate further into
  // the saturation, or the car overshoots when the command later drops.
  float out = base + next;
  if ((out > PWM_MAX && err > 0.0f) || (out < PWM_MIN && err < 0.0f)) next = integ_;
  integ_ = next;
  return (int)constrain(base + integ_, (float)PWM_MIN, (float)PWM_MAX);
}

float profileSpeed(float remaining, float vPrevCmd, float vCruise, float vEnd,
                   float accel, float decel, float dt) {
  if (remaining < 0.0f) remaining = 0.0f;
  float vDecel = sqrtf(vEnd * vEnd + 2.0f * decel * remaining);
  float v = fminf(vCruise, vDecel);
  return fminf(v, vPrevCmd + accel * dt);
}

float profileTime(float d, float v0, float vCruise, float vEnd, float accel, float decel) {
  if (d <= 0.0f) return 0.0f;
  float vc = fmaxf(fmaxf(vCruise, 1.0f), fmaxf(v0, vEnd));
  float dAcc = (vc * vc - v0 * v0) / (2.0f * accel);
  float dDec = (vc * vc - vEnd * vEnd) / (2.0f * decel);
  if (dAcc + dDec <= d) {
    return (vc - v0) / accel + (vc - vEnd) / decel + (d - dAcc - dDec) / vc;
  }
  // Too short to reach cruise: peak speed of the triangular profile.
  float vp = sqrtf((2.0f * accel * decel * d + decel * v0 * v0 + accel * vEnd * vEnd) /
                   (accel + decel));
  vp = fmaxf(vp, fmaxf(v0, vEnd));
  return fmaxf((vp - v0) / accel + (vp - vEnd) / decel, d / fmaxf(vp, 1.0f));
}
