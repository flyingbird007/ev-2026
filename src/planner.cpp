#include "planner.h"
#include "motion.h"

const __FlashStringHelper* phaseName(uint8_t id) {
  switch (id) {
    case PH_APPROACH:     return F("APPROACH");
    case PH_CONTACT:      return F("CONTACT");
    case PH_PUSH:         return F("PUSH");
    case PH_LINE_CRAWL:   return F("LINE_CRAWL");
    case PH_SETTLE:       return F("SETTLE");
    case PH_REVERSE:      return F("REVERSE");
    case PH_TARGET_CRAWL: return F("TARGET_CRAWL");
    default:              return F("FINISH");
  }
}

static Phase makeMove(int8_t dir, float endPos, float vMaxFlex, float vCruise, float vEnd,
                      float accel, float decel, float stopEarly, const MotorModel* model) {
  Phase ph;
  ph.endPos = endPos;
  ph.vMaxFlex = vMaxFlex;
  ph.vCruise = vCruise;
  ph.vEnd = vEnd;
  ph.accel = accel;
  ph.decel = decel;
  ph.stopEarly = stopEarly;
  ph.holdMs = 0;
  ph.dir = dir;
  ph.model = model;
  return ph;
}

// Cruise speed for a phase at scale k, never below its entry or exit speed.
static float cruiseFor(const Phase& ph, float k, float v0) {
  float vc = ph.vMaxFlex > 0.0f ? k * ph.vMaxFlex : ph.vCruise;
  return fmaxf(vc, fmaxf(v0, ph.vEnd));
}

static float moveTime(const Phase& ph, float dist, float v0, float k) {
  return profileTime(dist, v0, cruiseFor(ph, k, v0), ph.vEnd, ph.accel, ph.decel);
}

// The rest of the run from phase `from`, split into the time that doesn't
// depend on k and the flexible phases that do. Distances and entry speeds
// don't depend on k, so a bisection only re-evaluates the flexible phases.
// (No FPU on the AVR: every profileTime() costs roughly 0.3 ms, and replan()
// runs inside the control loop.)
constexpr uint8_t MAX_FLEX = 3;   // APPROACH, PUSH, REVERSE; sized small: this lives on the stack
struct Outlook {
  float fixedS;
  uint8_t n;
  uint8_t idx[MAX_FLEX];
  float dist[MAX_FLEX];
  float v0[MAX_FLEX];
};

static void makeOutlook(const Plan& plan, uint8_t from, float v0, float pos, Outlook& o) {
  o.fixedS = FINAL_STOP_S;
  o.n = 0;
  for (uint8_t i = from; i < PH_COUNT; i++) {
    const Phase& ph = plan.ph[i];
    if (ph.holdMs > 0) {
      o.fixedS += ph.holdMs / 1000.0f;
      v0 = 0.0f;
      continue;
    }
    float dist = fmaxf(0.0f, (ph.endPos - pos) * ph.dir);   // 0 if already passed
    if (ph.vMaxFlex > 0.0f && o.n < MAX_FLEX) {
      o.idx[o.n] = i;
      o.dist[o.n] = dist;
      o.v0[o.n] = v0;
      o.n++;
    } else {
      o.fixedS += moveTime(ph, dist, v0, 0.0f);
    }
    pos = ph.endPos;
    v0 = ph.vEnd;
  }
}

static float outlookTime(const Plan& plan, const Outlook& o, float k) {
  float t = o.fixedS;
  for (uint8_t j = 0; j < o.n; j++) t += moveTime(plan.ph[o.idx[j]], o.dist[j], o.v0[j], k);
  return t;
}

float predictFrom(const Plan& plan, uint8_t from, float k, float v0, float pos) {
  Outlook o;
  makeOutlook(plan, from, v0, pos, o);
  return outlookTime(plan, o, k);
}

// Smallest k in [K_MIN, 1] whose predicted time fits in timeAvailS.
static float solveK(const Plan& plan, uint8_t from, float timeAvailS, float v0, float pos) {
  Outlook o;
  makeOutlook(plan, from, v0, pos, o);
  if (o.n == 0) return plan.k;                                    // nothing flexible left
  if (outlookTime(plan, o, 1.0f) >= timeAvailS) return 1.0f;      // late: go flat out
  if (outlookTime(plan, o, K_MIN) <= timeAvailS) return K_MIN;    // early: slowest allowed
  float lo = K_MIN, hi = 1.0f;
  for (uint8_t i = 0; i < 12; i++) {   // k to ~0.0002, a few ms of run time
    float mid = 0.5f * (lo + hi);
    if (outlookTime(plan, o, mid) > timeAvailS) lo = mid;
    else hi = mid;
  }
  return hi;
}

static void applyK(Plan& plan, uint8_t from, float k) {
  plan.k = k;
  float v0 = from > 0 ? plan.ph[from - 1].vEnd : 0.0f;
  for (uint8_t i = from; i < PH_COUNT; i++) {
    Phase& ph = plan.ph[i];
    if (ph.holdMs > 0) {
      v0 = 0.0f;
      continue;
    }
    ph.vCruise = cruiseFor(ph, k, v0);
    v0 = ph.vEnd;
  }
}

void buildPlan(Plan& plan, const RunParams& p) {
  // MP -> point where the bottle touches the pusher.
  const float contactOffset = VEHICLE_LENGTH_CM - PUSHER_CONTACT_DEPTH_CM;
  // Travel at first contact: bottle center - radius, minus the pusher's head start.
  const float contactPos = p.bottlePosCm - BOTTLE_RADIUS_CM - contactOffset;
  // Travel that leaves the bottle's near side LINE_MARGIN_CM past the line.
  const float linePos = p.targetDistCm + p.bottleLineCm + LINE_MARGIN_CM - contactOffset;
  const float targetPos = p.targetDistCm;

  Phase* ph = plan.ph;
  ph[PH_APPROACH] = makeMove(1, contactPos - CONTACT_SLOW_CM, V_MAX_APPROACH, 0, V_CONTACT,
                             A_FREE, D_FREE, 0, &MODEL_FWD);
  ph[PH_CONTACT] = makeMove(1, contactPos + CONTACT_PAST_CM, 0, V_CONTACT, V_CONTACT,
                            A_PUSH, D_PUSH, 0, &MODEL_PUSH);
  ph[PH_PUSH] = makeMove(1, linePos - LINE_CRAWL_CM, V_MAX_PUSH, 0, V_LINE_CRAWL,
                         A_PUSH, D_PUSH, 0, &MODEL_PUSH);
  ph[PH_LINE_CRAWL] = makeMove(1, linePos, 0, V_LINE_CRAWL, 0,
                               A_PUSH, D_STOP_PUSH, STOP_EARLY_LINE_CM, &MODEL_PUSH);
  ph[PH_SETTLE] = makeMove(0, linePos, 0, 0, 0, 1, 1, 0, &MODEL_PUSH);
  ph[PH_SETTLE].holdMs = SETTLE_MS;
  ph[PH_REVERSE] = makeMove(-1, targetPos + TARGET_CRAWL_CM, V_MAX_REVERSE, 0, V_TARGET_CRAWL,
                            A_FREE, D_FREE, 0, &MODEL_REV);
  ph[PH_TARGET_CRAWL] = makeMove(-1, targetPos, 0, V_TARGET_CRAWL, 0,
                                 A_FREE, D_STOP_FREE, STOP_EARLY_TARGET_CM, &MODEL_REV);

  // Every move must progress in its own direction (catches bad geometry).
  plan.valid = true;
  float prev = 0.0f;
  for (uint8_t i = 0; i < PH_COUNT; i++) {
    if (ph[i].dir == 0) continue;
    if ((ph[i].endPos - prev) * ph[i].dir <= 0.0f) plan.valid = false;
    prev = ph[i].endPos;
  }

  plan.k = 1.0f;
  float k = solveK(plan, 0, p.targetTimeS - START_DELAY_MIN_S, 0.0f, 0.0f);
  if (k >= 1.0f) ph[PH_SETTLE].holdMs = SETTLE_MIN_MS;   // late: plan the shortest pause
  applyK(plan, 0, k);
  float motionS = predictFrom(plan, 0, k, 0.0f, 0.0f);
  plan.startDelayS = fmaxf(START_DELAY_MIN_S, p.targetTimeS - motionS);
  plan.predictedS = plan.startDelayS + motionS;
  plan.late = plan.predictedS > p.targetTimeS + 0.05f;
}

void replan(Plan& plan, uint8_t from, float timeLeftS, float v0, float pos) {
  Phase& settle = plan.ph[PH_SETTLE];
  switch (from) {
    case PH_APPROACH:
    case PH_PUSH: {
      // Forward leg: re-solve speeds with the planned pause, so the pause keeps
      // room to absorb error in both directions when the car reaches the line.
      settle.holdMs = SETTLE_MS;
      float k = solveK(plan, from, timeLeftS, v0, pos);
      if (k >= 1.0f) settle.holdMs = SETTLE_MIN_MS;
      applyK(plan, from, k);
      break;
    }
    case PH_SETTLE: {
      // At the line: cancel the forward leg's error with the pause (exact),
      // then re-solve the reverse speed for whatever the pause can't absorb.
      float moveS = predictFrom(plan, PH_REVERSE, plan.k, 0.0f, pos);
      float holdMs = constrain((timeLeftS - moveS) * 1000.0f,
                               (float)SETTLE_MIN_MS, (float)SETTLE_MAX_MS);
      settle.holdMs = (uint16_t)holdMs;
      applyK(plan, PH_REVERSE,
             solveK(plan, PH_REVERSE, timeLeftS - holdMs / 1000.0f, 0.0f, pos));
      break;
    }
    case PH_REVERSE:
      applyK(plan, from, solveK(plan, from, timeLeftS, v0, pos));
      break;
    default:
      break;   // fixed phases: nothing to re-balance, so no control-loop stall
  }
}

void predictPhaseTimes(const Plan& plan, float out[PH_COUNT]) {
  float pos = 0.0f, v0 = 0.0f;
  for (uint8_t i = 0; i < PH_COUNT; i++) {
    const Phase& ph = plan.ph[i];
    if (ph.holdMs > 0) {
      out[i] = ph.holdMs / 1000.0f;
      v0 = 0.0f;
      continue;
    }
    out[i] = moveTime(ph, fmaxf(0.0f, (ph.endPos - pos) * ph.dir), v0, plan.k);
    pos = ph.endPos;
    v0 = ph.vEnd;
  }
}
