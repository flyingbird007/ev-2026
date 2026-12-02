/**********************************************
SpeedCalibration: measures speed vs PWM and fits the feed-forward model
  PWM = kV * speed(cm/s) + kS
for config.h (MODEL_FWD / MODEL_PUSH / MODEL_REV). Also measures CM_PER_TICK.

Build/upload:  pio run -e SpeedCalibration -t upload
Works without a computer: everything shows on the LCD (and also prints over
serial at 115200 if one is connected).

Start button:  LONG press (~1 s) = next mode,  SHORT press = start the mode.
  f  forward steps (no bottle)          -> MODEL_FWD
  p  forward steps pushing a bottle     -> MODEL_PUSH  (start with the bottle seated on the pusher)
  r  reverse steps                      -> MODEL_REV
  c  count mode: push the car by hand along exactly 500 cm -> CM_PER_TICK
     (long press = zero the count, short press = finish)
After a run: SHORT press = next result page, LONG press = back to the menu.
With a computer you can also type f / p / r / c + Enter to pick the mode.

Run f/p/r on the competition-like floor with fresh batteries and at least
CAL_MAX_DIST_CM of clear track. Calibrate CM_PER_TICK ('c') first: the
speeds below are computed with it. The models depend on MOTOR_SLOW_DECAY and
MOTOR_PWM_31KHZ (shown at start-up): re-calibrate if you change either.
*********************************************/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "config.h"
#include "hw.h"

const int CAL_PWM_STEPS[] = {50, 70, 90, 120, 150, 180, 210, 240, 255};
const uint8_t CAL_N = sizeof(CAL_PWM_STEPS) / sizeof(CAL_PWM_STEPS[0]);
const unsigned long CAL_SETTLE_MS = 600;   // let speed stabilise after each step
const unsigned long CAL_MEASURE_MS = 500;  // measurement window
const float CAL_MAX_DIST_CM = 750.0f;      // the car must be STOPPED by this distance
// Braking estimate used to stop by CAL_MAX_DIST_CM: brake when
// distance + speed^2 / (2 * CAL_BRAKE_DECEL) + CAL_STOP_MARGIN_CM reaches the limit.
// Each run prints the measured braking; lower CAL_BRAKE_DECEL if it stops late.
const float CAL_BRAKE_DECEL = 150.0f;      // cm/s^2, deliberately cautious
const float CAL_STOP_MARGIN_CM = 5.0f;
const unsigned long CAL_RAMP_MS_PER_PWM = 3;   // ramp between steps (~330 PWM/s)
const float CAL_MIN_SPEED = 1.0f;          // below this the wheel is stalled
// Stall cut-off: PWM at least CAL_STALL_PWM but slower than STALL_SPEED for
// CAL_STALL_MS (car blocked by a wall/pillow) = motor off. Protects the motor,
// the driver and the battery from stall current.
const int CAL_STALL_PWM = 100;
const unsigned long CAL_STALL_MS = 500;
const unsigned long START_DELAY_S = 3;     // countdown after the button: hands off
const unsigned long LONG_PRESS_MS = 800;

LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);

const char MODES[] = {'f', 'p', 'r', 'c'};
uint8_t modeIdx = 0;
char mode = 'f';
bool tooFar = false;
bool stalled = false;
int drivePwm = 0;                 // PWM magnitude currently applied (for the stall check)
unsigned long slowSinceMs = 0;
float liveSpeed = 0;              // cm/s, measured while driving (for the distance guard)
long guardTicks = 0;
unsigned long guardUs = 0;
float brakeCm = 0, brakeSpeed = 0, stopCm = 0;

// Last results, kept for paging through on the LCD.
char lastMode = 'f';
float speeds[CAL_N];
int pwms[CAL_N];
uint8_t nPoints = 0;
bool haveFit = false;
float fitKV = 0, fitKS = 0, topSpeed = 0;
long countTicks = 0;
const __FlashStringHelper* errLine1 = nullptr;
const __FlashStringHelper* errLine2 = nullptr;
bool showingResults = false;
uint8_t page = 0;

// ------------------------------ Button --------------------------------
enum Press { NO_PRESS, SHORT_PRESS, LONG_PRESS };

// Short press is reported on release; long press as soon as it's held long enough.
Press readPress() {
  static bool raw = false, stable = false, longSent = false;
  static unsigned long changeMs = 0, downMs = 0;
  bool r = digitalRead(PIN_START_BUTTON) == LOW;
  unsigned long now = millis();
  if (r != raw) {
    raw = r;
    changeMs = now;
  }
  if (raw != stable && now - changeMs >= BUTTON_DEBOUNCE_MS) {
    stable = raw;
    if (stable) {
      downMs = now;
      longSent = false;
    } else if (!longSent) {
      return SHORT_PRESS;
    }
  }
  if (stable && !longSent && now - downMs >= LONG_PRESS_MS) {
    longSent = true;
    return LONG_PRESS;
  }
  return NO_PRESS;
}

// ------------------------------- LCD ----------------------------------
void lcdLines(const __FlashStringHelper* l1, const __FlashStringHelper* l2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(l1);
  lcd.setCursor(0, 1);
  if (l2) lcd.print(l2);
}

const __FlashStringHelper* modeTitle(char m) {
  switch (m) {
    case 'f': return F("FORWARD (f)");
    case 'p': return F("PUSH BOTTLE (p)");
    case 'r': return F("REVERSE (r)");
    default:  return F("COUNT 500cm (c)");
  }
}

const __FlashStringHelper* modelShort(char m) {
  if (m == 'p') return F("PUSH");
  if (m == 'r') return F("REV");
  return F("FWD");
}

const __FlashStringHelper* modelName(char m) {
  if (m == 'p') return F("MODEL_PUSH");
  if (m == 'r') return F("MODEL_REV");
  return F("MODEL_FWD");
}

void showMenu() {
  lcdLines(modeTitle(mode), F("short=go long=>"));
  Serial.print(F("Mode: ")); Serial.print(mode);
  Serial.println(F("   (long press = next mode, short press = start; or type f/p/r/c)"));
}

uint8_t pageCount() {
  if (lastMode == 'c' || !haveFit) return 1;
  return 2 + (nPoints + 1) / 2;
}

void showPage() {
  lcd.clear();
  lcd.setCursor(0, 0);
  if (lastMode == 'c') {
    lcd.print(F("ticks ")); lcd.print(countTicks);
    lcd.setCursor(0, 1);
    if (labs(countTicks) > 100) { lcd.print(F("CPT ")); lcd.print(500.0f / labs(countTicks), 6); }
    else lcd.print(F("no movement"));
    return;
  }
  if (!haveFit) {
    lcd.print(errLine1);
    lcd.setCursor(0, 1);
    lcd.print(errLine2);
    return;
  }
  if (page == 0) {   // the numbers to copy into config.h
    lcd.print(modelShort(lastMode)); lcd.print(F(" kV=")); lcd.print(fitKV, 3);
    lcd.setCursor(0, 1);
    lcd.print(F("kS=")); lcd.print(fitKS, 1); lcd.print(F(" top")); lcd.print(topSpeed, 0);
    return;
  }
  if (page == 1) {   // where it braked and stopped (encoder): compare with a tape
    lcd.print(tooFar ? F("LIM brk") : F("brake ")); lcd.print(brakeCm, 0);
    lcd.print(F(" v")); lcd.print(brakeSpeed, 0);
    lcd.setCursor(0, 1);
    lcd.print(F("stop ")); lcd.print(stopCm, 0); lcd.print(F("cm /")); lcd.print(CAL_MAX_DIST_CM, 0);
    return;
  }
  uint8_t p = page - 2;
  for (uint8_t row = 0; row < 2; row++) {   // the measured table, two steps per page
    uint8_t i = p * 2 + row;
    if (i >= nPoints) break;
    lcd.setCursor(0, row);
    lcd.print(F("PWM")); lcd.print(pwms[i]); lcd.print(F(" v")); lcd.print(speeds[i], 1);
  }
}

// Motor noise can corrupt the LCD while driving: re-initialise, then show results.
void showResults() {
  lcd.init();
  Wire.setWireTimeout(3000, true);
  lcd.backlight();
  showingResults = true;
  page = 0;
  showPage();
}

// ----------------------------- Measuring ------------------------------
void resetGuard() {
  tooFar = false;
  stalled = false;
  drivePwm = 0;
  slowSinceMs = millis();
  liveSpeed = 0;
  guardTicks = encoderTicks();
  guardUs = micros();
}

// True once the car must brake: to be stopped by CAL_MAX_DIST_CM, or because
// it is stalled against something.
bool distanceExceeded() {
  if (tooFar || stalled) return true;
  long t = encoderTicks();
  unsigned long now = micros();
  if (now - guardUs >= 20000) {   // speed sample every 20 ms
    float v = fabsf((t - guardTicks) * CM_PER_TICK) / ((now - guardUs) * 1e-6f);
    liveSpeed += 0.5f * (v - liveSpeed);
    guardTicks = t;
    guardUs = now;
  }
  float stopDist = liveSpeed * liveSpeed / (2.0f * CAL_BRAKE_DECEL) + CAL_STOP_MARGIN_CM;
  if (fabsf(ticksToCm(t)) + stopDist >= CAL_MAX_DIST_CM) tooFar = true;
  if (drivePwm < CAL_STALL_PWM || liveSpeed > STALL_SPEED) slowSinceMs = millis();
  else if (millis() - slowSinceMs > CAL_STALL_MS) stalled = true;
  return tooFar || stalled;
}

// Brake, wait until the car has stopped, and record where.
void brakeAndWait() {
  brakeCm = fabsf(ticksToCm(encoderTicks()));
  brakeSpeed = liveSpeed;
  motorBrake();
  unsigned long startMs = millis(), lastMoveMs = startMs;
  long last = encoderTicks();
  while (millis() - lastMoveMs < 200 && millis() - startMs < 3000) {
    long t = encoderTicks();
    if (labs(t - last) >= 3) {
      last = t;
      lastMoveMs = millis();
    }
  }
  stopCm = fabsf(ticksToCm(encoderTicks()));
  motorCoast();
}

// Wait ms while checking the distance guard. Returns false if it tripped.
bool waitGuarded(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (distanceExceeded()) return false;
    delay(5);
  }
  return true;
}

// Ramp the motor from pwm `from` to `to` (magnitudes) in direction d,
// one PWM step every msPerPwm milliseconds.
bool rampTo(int from, int to, int8_t d, unsigned long msPerPwm) {
  int cur = from;
  while (cur != to) {
    cur += (to > cur) ? 1 : -1;
    drivePwm = cur;
    motorSet(d * cur);
    if (!waitGuarded(msPerPwm)) return false;
  }
  return true;
}

void countdown() {
  for (unsigned long s = START_DELAY_S; s > 0; s--) {
    lcd.clear();
    lcd.print(F("Starting in ")); lcd.print((int)s);
    lcd.setCursor(0, 1);
    lcd.print(F("hands off!"));
    delay(1000);
  }
  lcd.clear();
}

void runSteps(char m) {
  int8_t d = (m == 'r') ? -1 : 1;
  int cur = 0;

  lastMode = m;
  haveFit = false;
  nPoints = 0;
  encoderReset();
  resetGuard();
  Serial.println(F("pwm\tspeed_cm_s"));

  for (uint8_t i = 0; i < CAL_N; i++) {
    int pwm = CAL_PWM_STEPS[i];
    lcd.setCursor(0, 0);
    lcd.print(modelShort(m)); lcd.print(F(" PWM ")); lcd.print(pwm); lcd.print(F("    "));
    if (!rampTo(cur, pwm, d, CAL_RAMP_MS_PER_PWM)) break;
    cur = pwm;
    if (!waitGuarded(CAL_SETTLE_MS)) break;

    long c0 = encoderTicks();
    unsigned long t0 = micros();
    if (!waitGuarded(CAL_MEASURE_MS)) break;
    long c1 = encoderTicks();
    float dtS = (micros() - t0) / 1e6f;
    float v = (c1 - c0) * CM_PER_TICK / dtS * d;   // + = the intended direction

    // Checked at every step: the lowest PWMs may not move the car at all.
    if (v < -CAL_MIN_SPEED) {
      motorBrake();
      Serial.println(F("Speed is negative: the car moved the wrong way or the encoder"));
      Serial.println(F("counts backward. Fix MOTOR_POLARITY / ENCODER_POLARITY first."));
      errLine1 = F("WRONG DIRECTION");
      errLine2 = F("fix POLARITY");
      showResults();
      return;
    }
    pwms[nPoints] = pwm;
    speeds[nPoints] = v;
    nPoints++;
    Serial.print(pwm); Serial.print('\t'); Serial.println(v, 1);
    lcd.setCursor(0, 1);
    lcd.print(F("v ")); lcd.print(v, 1); lcd.print(F(" cm/s    "));
  }
  rampTo(cur, 0, d, CAL_RAMP_MS_PER_PWM);   // returns at once if the guard tripped
  brakeAndWait();
  drivePwm = 0;

  if (stalled) {
    Serial.print(F("STALL: PWM ")); Serial.print(CAL_STALL_PWM);
    Serial.print(F("+ but not moving for ")); Serial.print(CAL_STALL_MS);
    Serial.print(F(" ms at ")); Serial.print(stopCm, 1);
    Serial.println(F(" cm. Motor cut off. Clear the path and run again."));
    errLine1 = F("STALL motor off");
    errLine2 = F("clear path,retry");
    haveFit = false;
    showResults();
    return;
  }
  if (tooFar) {
    Serial.print(F("Distance limit: braked at ")); Serial.print(brakeCm, 1);
    Serial.print(F(" cm from ")); Serial.print(brakeSpeed, 0);
    Serial.print(F(" cm/s, stopped at ")); Serial.print(stopCm, 1);
    Serial.print(F(" cm (limit ")); Serial.print(CAL_MAX_DIST_CM, 0);
    Serial.println(F(" cm). Higher steps not measured."));
    float slide = stopCm - brakeCm;
    if (slide > 0.5f && brakeSpeed > 20.0f) {
      Serial.print(F("Measured braking ~")); Serial.print(brakeSpeed * brakeSpeed / (2.0f * slide), 0);
      Serial.print(F(" cm/s^2 (CAL_BRAKE_DECEL is ")); Serial.print(CAL_BRAKE_DECEL, 0);
      Serial.println(F("; keep it below the measured value)."));
    }
  }
  Serial.print(F("Travelled cm: ")); Serial.println(stopCm, 1);

  // Least squares fit of PWM on speed, using points where the car moved.
  float sv = 0, sp = 0, svv = 0, svp = 0;
  uint8_t k = 0;
  int firstMoving = -1;
  for (uint8_t i = 0; i < nPoints; i++) {
    if (speeds[i] < CAL_MIN_SPEED) continue;
    if (firstMoving < 0) firstMoving = pwms[i];
    sv += speeds[i]; sp += pwms[i]; svv += speeds[i] * speeds[i]; svp += speeds[i] * pwms[i];
    k++;
  }
  if (k < 2) {
    Serial.println(F("Not enough moving points to fit. Check wiring and battery."));
    errLine1 = F("NO MOVEMENT");
    errLine2 = F("check wiring");
    showResults();
    return;
  }
  fitKV = (k * svp - sv * sp) / (k * svv - sv * sv);
  fitKS = (sp - fitKV * sv) / k;
  topSpeed = speeds[nPoints - 1];
  haveFit = true;

  Serial.print(F("Lowest PWM that moved: ")); Serial.println(firstMoving);
  Serial.print(F("Top measured speed cm/s: ")); Serial.println(topSpeed, 1);
  Serial.println(F("Paste into include/config.h:"));
  Serial.print(F("const MotorModel ")); Serial.print(modelName(m));
  Serial.print(F(" = {")); Serial.print(fitKV, 3); Serial.print(F("f, "));
  Serial.print(fitKS, 1); Serial.println(F("f};"));
  Serial.println(F("If the table bends a lot at low PWM, fit over the speeds you actually use."));
  showResults();
}

void runCount() {
  lastMode = 'c';
  encoderReset();
  Serial.println(F("Count mode: push the car along exactly 500 cm. Long press or 'z' = zero, short press = finish"));
  lcd.clear();
  unsigned long lastPrint = 0;
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'z') encoderReset();
      else if (c != '\n' && c != '\r') break;
    }
    Press p = readPress();
    if (p == LONG_PRESS) encoderReset();
    else if (p == SHORT_PRESS) break;

    if (millis() - lastPrint >= 250) {
      lastPrint = millis();
      long t = encoderTicks();
      Serial.print(F("ticks ")); Serial.print(t);
      Serial.print(F("  cm ")); Serial.print(ticksToCm(t), 1);
      lcd.setCursor(0, 0);
      lcd.print(F("ticks ")); lcd.print(t); lcd.print(F("      "));
      lcd.setCursor(0, 1);
      if (labs(t) > 100) {
        Serial.print(F("  | if 500 cm: CM_PER_TICK = 500.0f / "));
        Serial.print(labs(t));
        Serial.print(F(" = ")); Serial.print(500.0f / labs(t), 6);
        lcd.print(F("CPT ")); lcd.print(500.0f / labs(t), 6); lcd.print(F("    "));
      } else {
        lcd.print(F("long=0 short=end"));
      }
      Serial.println();
    }
  }
  countTicks = encoderTicks();
  Serial.println(F("Count mode ended."));
  showResults();
}

// ------------------------------ Arduino -------------------------------
void selectMode(uint8_t idx) {
  modeIdx = idx;
  mode = MODES[idx];
  showingResults = false;
  showMenu();
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  hwBegin();
  lcd.init();
  Wire.setWireTimeout(3000, true);   // a noisy I2C bus must never hang the sketch
  lcd.backlight();

  Serial.println(F("== EV-2026 SpeedCalibration =="));
  Serial.print(F("Drive: "));
  Serial.print(MOTOR_SLOW_DECAY ? F("slow decay") : F("fast decay"));
  Serial.println(MOTOR_PWM_31KHZ ? F(", 31 kHz PWM") : F(", 490 Hz PWM"));
  lcdLines(F("SpeedCalibration"), MOTOR_SLOW_DECAY ? F("slow decay") : F("fast decay"));
  delay(1500);
  showMenu();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    for (uint8_t i = 0; i < sizeof(MODES); i++) {
      if (c == MODES[i]) selectMode(i);
    }
  }

  Press p = readPress();
  if (p == NO_PRESS) return;

  if (showingResults) {
    if (p == SHORT_PRESS) {
      page = (page + 1) % pageCount();
      showPage();
    } else {
      selectMode(modeIdx);
    }
    return;
  }

  if (p == LONG_PRESS) {
    selectMode((modeIdx + 1) % sizeof(MODES));
  } else if (mode == 'c') {
    runCount();
  } else {
    countdown();
    runSteps(mode);
  }
}
