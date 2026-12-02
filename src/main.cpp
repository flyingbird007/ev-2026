/**********************************************
EV-2026: ELECTRIC VEHICLE CONTROL CODE 2026-2027

Phase-based run: approach -> soft bottle contact -> push -> crawl past the
Bottle Line -> settle -> reverse -> crawl onto the Target Point.
A time planner picks the cruise speeds and start delay so the Run Time
matches the Target Time; the pause at the line absorbs the remaining error.

Serial (115200): td <m>  tt <s>  bl <m>  bp <m>  show  log  help
*********************************************/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#include "config.h"
#include "hw.h"
#include "motion.h"
#include "params.h"
#include "planner.h"

LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);

enum RunState : uint8_t { ST_IDLE, ST_COUNTDOWN, ST_RUN, ST_FINISH, ST_DONE, ST_ABORT };

RunParams params;
Plan plan;
SpeedController speedCtl;
RunState state = ST_IDLE;

// ------------------------------ Run state ---------------------------
uint8_t phase = 0;
int8_t dir = 1;                   // direction of the current move
bool motionStarted = false;
unsigned long triggerMs = 0;      // Run Time starts here (rule 8.o)
unsigned long motionStartMs = 0;
unsigned long phaseStartMs = 0;
unsigned long finishStartMs = 0;
unsigned long lastMoveMs = 0;
unsigned long stallSinceMs = 0;
unsigned long blockedSinceMs = 0;   // slow AND PWM >= STALL_PWM
unsigned long lastTickUs = 0;
long lastMoveTicks = 0;
float pos = 0, lastPos = 0, vMeas = 0, vCmd = 0;
int lastPwm = 0;
const __FlashStringHelper* abortReason = nullptr;
const __FlashStringHelper* runNote = nullptr;   // something unusual that didn't abort

// ----------------------------- Tuning data --------------------------
// Snapshot on entering each phase; [PH_COUNT] = brake at the Target Point.
struct PhaseMark {
  uint16_t tMs;   // after the trigger
  int16_t posMm;
  int16_t vMmS;
};
constexpr uint16_t MARK_UNSET = 0xFFFF;
PhaseMark marks[PH_COUNT + 1];

struct LogEntry {
  int16_t posMm;
  int16_t vMmS;
  uint8_t vCmdCmS;
  int8_t pwmHalf;
  uint8_t phase;
};
LogEntry logBuf[LOG_SIZE];
uint8_t logCount = 0;
unsigned long nextLogMs = 0;

// ============================== Output ==============================

void showIdle() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("TD")); lcd.print(params.targetDistCm / 100.0f, 2);
  lcd.print(F(" BL")); lcd.print(params.bottleLineCm / 100.0f, 2);
  lcd.print(F(" b")); lcd.print((int)(params.bottlePosCm / 100.0f + 0.5f));
  lcd.setCursor(0, 1);
  if (!plan.valid) {
    lcd.print(F("BAD PLAN: config"));
    return;
  }
  lcd.print(F("TT")); lcd.print(params.targetTimeS, 1);
  lcd.print(F(" P")); lcd.print(plan.predictedS, 1);
  if (plan.late) {
    lcd.print(F(" !!"));
  } else {
    int kPct = (int)(plan.k * 100.0f + 0.5f);
    lcd.print(F(" k")); lcd.print(kPct > 99 ? 99 : kPct);
  }
}

void printPlan() {
  if (!plan.valid) Serial.println(F("** BAD PLAN: phase end points out of order - check geometry in config.h **"));
  Serial.print(F("Plan: k=")); Serial.print(plan.k, 2);
  Serial.print(F("  start delay ")); Serial.print(plan.startDelayS, 2);
  Serial.print(F(" s  predicted ")); Serial.print(plan.predictedS, 2);
  Serial.print(F(" s  target ")); Serial.print(params.targetTimeS, 1);
  Serial.println(plan.late ? F(" s  ** LATE: raise V_MAX_* if the car allows **") : F(" s"));
  float t[PH_COUNT];
  predictPhaseTimes(plan, t);
  Serial.println(F("  phase         end_cm  cruise  v_end  hold_ms  t_s"));
  for (uint8_t i = 0; i < PH_COUNT; i++) {
    const Phase& ph = plan.ph[i];
    Serial.print(F("  ")); Serial.print(phaseName(i));
    Serial.print('\t'); Serial.print(ph.endPos, 1);
    Serial.print('\t'); Serial.print(ph.vCruise, 1);
    Serial.print('\t'); Serial.print(ph.vEnd, 1);
    Serial.print('\t'); Serial.print(ph.holdMs);
    Serial.print('\t'); Serial.println(t[i], 2);
  }
}

void printHelp() {
  Serial.println(F("Commands: td <m>  tt <s>  bl <m>  bp <m>  show  log  help"));
  Serial.println(F("  e.g. 'td 6.60'  'tt 14.5'  'bl 2.00'  'bp 3'. Changes are saved to EEPROM."));
}

void printLog() {
  Serial.println(F("t_s,pos_cm,v_cms,vcmd_cms,pwm,phase"));
  float t0 = (motionStartMs - triggerMs) / 1000.0f;   // log starts when the car starts moving
  for (uint8_t i = 0; i < logCount; i++) {
    const LogEntry& e = logBuf[i];
    Serial.print(t0 + i * (LOG_INTERVAL_MS / 1000.0f), 2); Serial.print(',');
    Serial.print(e.posMm / 10.0f, 1); Serial.print(',');
    Serial.print(e.vMmS / 10.0f, 1); Serial.print(',');
    Serial.print(e.vCmdCmS); Serial.print(',');
    Serial.print(e.pwmHalf * 2); Serial.print(',');
    Serial.println(e.phase);
  }
}

// Overshoot past each stop point and the STOP_EARLY value that would have
// cancelled it. Average a few runs before changing config.h.
void printStopTuning() {
  if (marks[PH_SETTLE].tMs == MARK_UNSET || marks[PH_REVERSE].tMs == MARK_UNSET ||
      marks[PH_COUNT].tMs == MARK_UNSET) return;
  float lineRest = marks[PH_REVERSE].posMm / 10.0f;   // at rest, just before reversing
  float lineOver = lineRest - plan.ph[PH_LINE_CRAWL].endPos;
  float targetOver = plan.ph[PH_TARGET_CRAWL].endPos - pos;   // moving back: past = below
  Serial.print(F("Line stop:   coast ")); Serial.print(lineRest - marks[PH_SETTLE].posMm / 10.0f, 1);
  Serial.print(F(" cm, overshoot ")); Serial.print(lineOver, 1);
  Serial.print(F(" cm -> STOP_EARLY_LINE_CM ~ ")); Serial.println(STOP_EARLY_LINE_CM + lineOver, 1);
  Serial.print(F("Target stop: coast ")); Serial.print(marks[PH_COUNT].posMm / 10.0f - pos, 1);
  Serial.print(F(" cm, overshoot ")); Serial.print(targetOver, 1);
  Serial.print(F(" cm -> STOP_EARLY_TARGET_CM ~ ")); Serial.println(STOP_EARLY_TARGET_CM + targetOver, 1);
}

void printResult() {
  float runS = (lastMoveMs - triggerMs) / 1000.0f;
  Serial.println(state == ST_ABORT ? F("==== RUN ABORTED ====") : F("==== RUN COMPLETE ===="));
  if (state == ST_ABORT) {
    Serial.print(F("Reason: ")); Serial.print(abortReason);
    if (motionStarted) { Serial.print(F(" in ")); Serial.println(phaseName(phase)); }
    else Serial.println(F(" before moving (no run, rule 4.d.vii.4.a)"));
  }
  if (runNote) { Serial.print(F("Note: ")); Serial.println(runNote); }
  if (!motionStarted) return;
  Serial.print(F("Run time (trigger->stop) s: ")); Serial.println(runS, 3);
  Serial.print(F("Target time s:              ")); Serial.println(params.targetTimeS, 1);
  Serial.print(F("Final MP travel cm:         ")); Serial.println(pos, 1);
  Serial.print(F("Error vs Target cm:         ")); Serial.println(pos - params.targetDistCm, 1);
  Serial.println(F("Phase marks: t_s  pos_cm  v_cms"));
  for (uint8_t i = 0; i <= PH_COUNT; i++) {
    if (marks[i].tMs == MARK_UNSET) continue;
    Serial.print(F("  ")); Serial.print(phaseName(i));
    Serial.print('\t'); Serial.print(marks[i].tMs / 1000.0f, 2);
    Serial.print('\t'); Serial.print(marks[i].posMm / 10.0f, 1);
    Serial.print('\t'); Serial.println(marks[i].vMmS / 10.0f, 1);
  }
  if (state == ST_DONE && !runNote) printStopTuning();   // a stall skews the stop numbers
  printLog();
}

void showResultLcd() {
  // Re-init: motor noise can corrupt the LCD during the run.
  lcd.init();
  Wire.setWireTimeout(3000, true);
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  if (state == ST_ABORT) {
    lcd.print(F("ABORT ")); lcd.print(abortReason);
    lcd.setCursor(0, 1);
    if (motionStarted) lcd.print(phaseName(phase));
    else lcd.print(F("not started"));
    return;
  }
  float runS = (lastMoveMs - triggerMs) / 1000.0f;
  lcd.print(F("T")); lcd.print(runS, 2);
  lcd.print(F(" e")); lcd.print(runS - params.targetTimeS, 2);
  lcd.setCursor(0, 1);
  lcd.print(F("D")); lcd.print(pos, 1);
  lcd.print(F(" e")); lcd.print(pos - params.targetDistCm, 1);
}

void finishRun(RunState s) {
  state = s;
  printResult();     // serial first: the data gets out even if the LCD misbehaves
  showResultLcd();
}

// ============================== Serial ==============================

void runCommand(char* line) {
  char* cmd = strtok(line, " ");
  char* arg = strtok(nullptr, " ");
  if (!cmd) return;
  float v = arg ? atof(arg) : NAN;
  RunParams np = params;

  if (!strcmp(cmd, "td")) np.targetDistCm = v * 100.0f;
  else if (!strcmp(cmd, "tt")) np.targetTimeS = v;
  else if (!strcmp(cmd, "bl")) np.bottleLineCm = v * 100.0f;
  else if (!strcmp(cmd, "bp")) np.bottlePosCm = v * 100.0f;
  else if (!strcmp(cmd, "show")) { paramsPrint(params); printPlan(); return; }
  else if (!strcmp(cmd, "log")) { printLog(); return; }
  else { printHelp(); return; }

  if (!paramsValid(np)) {
    Serial.println(F("Out of range: td 5-9 m, tt 10-20 s, bl 1-3 m, bp 2-4 m"));
    return;
  }
  params = np;
  paramsSave(params);
  buildPlan(plan, params);
  state = ST_IDLE;
  showIdle();
  paramsPrint(params);
  printPlan();
}

void handleSerial() {
  static char buf[24];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf[len] = '\0';
      if (len) runCommand(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// =============================== Run ================================

void brake() {
  motorBrake();
  lastPwm = 0;
}

// cm -> rounded tenths (mm) for the compact log/marks.
int16_t toTenths(float cm) { return (int16_t)(cm * 10.0f + (cm >= 0.0f ? 0.5f : -0.5f)); }

void recordMark(uint8_t i, unsigned long now) {
  marks[i].tMs = (uint16_t)(now - triggerMs);
  marks[i].posMm = toTenths(pos);
  marks[i].vMmS = toTenths(vMeas);
}

void abortRun(const __FlashStringHelper* reason) {
  brake();
  abortReason = reason;
  lastMoveMs = millis();
  finishRun(ST_ABORT);
}

void enterPhase(uint8_t i, unsigned long now) {
  if (i > PH_COUNT) i = PH_COUNT;
  phase = i;
  recordMark(i, now);
  if (i == PH_COUNT) {
    brake();
    finishStartMs = lastMoveMs = now;
    lastMoveTicks = encoderTicks();
    state = ST_FINISH;
    return;
  }

  const Phase& ph = plan.ph[i];
  int8_t newDir = ph.dir ? ph.dir : dir;
  float timeLeftS = params.targetTimeS - (now - triggerMs) / 1000.0f;
  replan(plan, i, timeLeftS, fmaxf(0.0f, vMeas * newDir), pos);

  if (newDir != dir || ph.holdMs) {
    speedCtl.reset();
    vCmd = 0;
  }
  dir = newDir;
  if (ph.holdMs) brake();
  // After replan(): its compute time must not count toward the hold or a stall.
  phaseStartMs = stallSinceMs = blockedSinceMs = millis();
}

// End the current move; stop phases brake first.
void endMove(bool stopsHere, unsigned long now) {
  if (stopsHere) {
    brake();
    speedCtl.reset();
    vCmd = 0;
  }
  enterPhase(phase + 1, now);
}

void startRun(unsigned long pressMs) {
  buildPlan(plan, params);
  if (!plan.valid) {
    Serial.println(F("Run refused: BAD PLAN (check geometry in config.h)"));
    showIdle();
    return;
  }
  triggerMs = pressMs;
  encoderReset();
  pos = lastPos = vMeas = vCmd = 0;
  dir = 1;
  phase = 0;
  logCount = 0;
  motionStarted = false;
  runNote = nullptr;
  for (uint8_t i = 0; i <= PH_COUNT; i++) marks[i].tMs = MARK_UNSET;
  speedCtl.reset();
  brake();                            // hold still until the start delay ends
  state = ST_COUNTDOWN;

  // One LCD write while parked: confirms the trigger registered (the delay can
  // be several seconds). No LCD traffic once moving: I2C would stall control.
  lcd.clear();
  lcd.print(F("ARMED  go ")); lcd.print(plan.startDelayS, 1); lcd.print('s');
  if (BUTTON_STOPS_RUN) {
    lcd.setCursor(0, 1);
    lcd.print(F("press = cancel"));
  }
  lastTickUs = micros();
}

void countdownTick(unsigned long now) {
  if (now - triggerMs >= (unsigned long)(plan.startDelayS * 1000.0f)) {
    motionStartMs = nextLogMs = now;
    motionStarted = true;
    state = ST_RUN;
    enterPhase(PH_APPROACH, now);
  }
}

void runTick(unsigned long now, float dt) {
  if (now - triggerMs > RUN_TIMEOUT_MS) return abortRun(F("timeout"));
  if (pos < -WRONG_WAY_CM) return abortRun(F("wrong way"));

  const Phase& ph = plan.ph[phase];
  if (ph.holdMs) {
    brake();
    if (now - phaseStartMs >= ph.holdMs) enterPhase(phase + 1, now);
    return;
  }

  float remaining = (ph.endPos - pos) * ph.dir;   // <= 0 once passed
  bool stopsHere = ph.vEnd <= 0.0f;
  if (remaining <= (stopsHere ? ph.stopEarly : 0.0f)) return endMove(stopsHere, now);

  // Stall: commanded to move but not moving. Blocked = the same at high PWM,
  // detected sooner to cut the stall current.
  if (fabsf(vMeas) > STALL_SPEED || abs(lastPwm) < STALL_PWM) blockedSinceMs = now;
  if (fabsf(vMeas) > STALL_SPEED) {
    stallSinceMs = now;
  } else if (stopsHere && remaining < ARRIVE_TOL_CM && now - stallSinceMs > ARRIVE_STALL_MS) {
    runNote = F("stalled within ARRIVE_TOL_CM of a stop point (treated as arrived)");
    return endMove(true, now);
  } else if (now - stallSinceMs > STALL_MS || now - blockedSinceMs > STALL_PWM_MS) {
    if (ph.dir < 0) return abortRun(F("stall"));
    // Can't go further forward: salvage the Vehicle Distance by skipping to
    // the pause and driving back to the Target Point.
    runNote = F("forward stall, skipped to SETTLE/REVERSE");
    brake();
    speedCtl.reset();
    vCmd = 0;
    return enterPhase(PH_SETTLE, now);
  }

  vCmd = profileSpeed(remaining, vCmd, ph.vCruise, ph.vEnd, ph.accel, ph.decel, dt);
  if (stopsHere && vCmd < V_CREEP) vCmd = V_CREEP;
  int pwm = speedCtl.update(vCmd, vMeas * dir, *ph.model, dt);
  lastPwm = pwm * dir;
  motorSet(lastPwm);
}

void finishTick(unsigned long now, long ticks) {
  brake();
  if (labs(ticks - lastMoveTicks) >= STOPPED_TICKS) {
    lastMoveTicks = ticks;
    lastMoveMs = now;
  }
  if (now - lastMoveMs >= STOPPED_MS || now - finishStartMs >= FINISH_TIMEOUT_MS) finishRun(ST_DONE);
}

void logTick(unsigned long now) {
  if ((state != ST_RUN && state != ST_FINISH) || logCount >= LOG_SIZE || now < nextLogMs) return;
  LogEntry& e = logBuf[logCount++];
  e.posMm = toTenths(pos);
  e.vMmS = toTenths(vMeas);
  e.vCmdCmS = (uint8_t)constrain(vCmd + 0.5f, 0.0f, 255.0f);
  e.pwmHalf = (int8_t)(lastPwm / 2);
  e.phase = phase;
  nextLogMs += LOG_INTERVAL_MS;
}

// ============================ Arduino entry ============================

void setup() {
  Serial.begin(SERIAL_BAUD);
  hwBegin();
  lcd.init();
  Wire.setWireTimeout(3000, true);   // a noisy I2C bus must never hang the program
  lcd.backlight();

  paramsLoad(params);
  buildPlan(plan, params);
  showIdle();

  Serial.println(F("EV-2026 ready. Press the start button to run."));
  printHelp();
  paramsPrint(params);
  printPlan();
}

void loop() {
  unsigned long pressMs = 0;
  bool pressed = buttonPressedEvent(&pressMs);   // polled every pass for clean debouncing

  if (state == ST_IDLE || state == ST_DONE || state == ST_ABORT) {
    handleSerial();
    if (pressed) startRun(pressMs);
    return;
  }

  // A new press after the trigger press: cancel the countdown or stop the car.
  if (pressed && BUTTON_STOPS_RUN && (state == ST_COUNTDOWN || state == ST_RUN)) {
    return abortRun(state == ST_COUNTDOWN ? F("cancelled") : F("button"));
  }

  unsigned long nowUs = micros();
  if (nowUs - lastTickUs < CONTROL_PERIOD_US) return;
  float dt = (nowUs - lastTickUs) * 1e-6f;
  lastTickUs = nowUs;
  unsigned long now = millis();

  long ticks = encoderTicks();
  pos = ticksToCm(ticks);
  vMeas += SPEED_FILTER * ((pos - lastPos) / dt - vMeas);
  lastPos = pos;

  switch (state) {
    case ST_COUNTDOWN: countdownTick(now); break;
    case ST_RUN:       runTick(now, dt); break;
    case ST_FINISH:    finishTick(now, ticks); break;
    default: break;
  }
  logTick(now);
}
