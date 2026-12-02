/**********************************************
DistanceTest: drives forward 8 m under the same speed control as the main
program (cruise, slow to a crawl, brake), then shows how far the encoder says
it went. Measure the real distance with a tape to check CM_PER_TICK over a
competition-length run, and to see how far the car coasts after braking.

Build/upload:  pio run -e DistanceTest -t upload
Works without a computer (LCD + start button); also prints over serial.

1. Mark the floor under the MP. Need ~8.5 m of clear straight track.
2. SHORT press: 3 s countdown, then the car drives TEST_DIST_CM and stops.
   Any press while it drives stops it.
3. Tape-measure how far the MP moved (along the direction of travel).
   New CM_PER_TICK = tape cm / ticks (both on the LCD).
Results: SHORT press = next page, LONG press = back to the start screen.
Uses MODEL_FWD, CM_PER_TICK and the speed/crawl settings from config.h.
*********************************************/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "config.h"
#include "hw.h"
#include "motion.h"

const float TEST_DIST_CM = 800.0f;   // how far to drive
const float CRUISE_CMS = 60.0f;      // cruise speed for the test
const float CRAWL_CM = TARGET_CRAWL_CM;
const float V_CRAWL = V_TARGET_CRAWL;
const float STOP_EARLY_CM = 0.0f;    // brake this far before the end (coast compensation)
const unsigned long START_DELAY_S = 3;
const unsigned long LONG_PRESS_MS = 800;
const unsigned long TEST_TIMEOUT_MS = 60000;
// Stall cut-off: PWM at least TEST_STALL_PWM but slower than STALL_SPEED for
// TEST_STALL_MS (blocked by a wall/pillow) = brake. Protects motor, driver, battery.
const int TEST_STALL_PWM = 100;
const unsigned long TEST_STALL_MS = 500;

LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);

// Results
bool haveResult = false;
const __FlashStringHelper* abortReason = nullptr;
long finalTicks = 0;
float finalCm = 0, brakeCm = 0, runS = 0;
bool showingResults = false;
uint8_t page = 0;
const uint8_t PAGES = 3;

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
void showStart() {
  showingResults = false;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("DIST TEST ")); lcd.print(TEST_DIST_CM / 100.0f, 2); lcd.print('m');
  lcd.setCursor(0, 1);
  lcd.print(F("short=go"));
}

void showPage() {
  lcd.clear();
  lcd.setCursor(0, 0);
  switch (page) {
    case 0:
      if (abortReason) { lcd.print(F("STOP ")); lcd.print(abortReason); }
      else { lcd.print(F("enc ")); lcd.print(finalCm, 1); lcd.print(F("cm")); }
      lcd.setCursor(0, 1);
      lcd.print(F("ticks ")); lcd.print(finalTicks);
      break;
    case 1:
      lcd.print(F("coast ")); lcd.print(finalCm - brakeCm, 1); lcd.print(F("cm"));
      lcd.setCursor(0, 1);
      lcd.print(F("time ")); lcd.print(runS, 1); lcd.print('s');
      break;
    default:
      lcd.print(F("new CPT ="));
      lcd.setCursor(0, 1);
      lcd.print(F("tape cm / ticks"));
      break;
  }
}

// ------------------------------- Test ---------------------------------
void countdown() {
  for (unsigned long s = START_DELAY_S; s > 0; s--) {
    lcd.clear();
    lcd.print(F("Starting in ")); lcd.print((int)s);
    lcd.setCursor(0, 1);
    lcd.print(F("hands off!"));
    delay(1000);
  }
  lcd.clear();
  lcd.print(F("driving..."));
  lcd.setCursor(0, 1);
  lcd.print(F("press = stop"));
}

void runTest() {
  SpeedController ctl;
  ctl.reset();
  encoderReset();
  abortReason = nullptr;
  float pos = 0, lastPos = 0, vMeas = 0, vCmd = 0;
  unsigned long lastUs = micros(), startMs = millis(), stallSinceMs = startMs;

  // Control loop: same profile and speed controller as the main program.
  while (true) {
    if (readPress() != NO_PRESS) { abortReason = F("button"); break; }
    unsigned long nowUs = micros();
    if (nowUs - lastUs < CONTROL_PERIOD_US) continue;
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    unsigned long now = millis();

    pos = ticksToCm(encoderTicks());
    vMeas += SPEED_FILTER * ((pos - lastPos) / dt - vMeas);
    lastPos = pos;

    if (pos < -WRONG_WAY_CM) { abortReason = F("wrong way"); break; }
    if (now - startMs > TEST_TIMEOUT_MS) { abortReason = F("timeout"); break; }

    float remaining = TEST_DIST_CM - pos;
    if (remaining <= STOP_EARLY_CM) break;

    bool crawling = remaining <= CRAWL_CM;
    if (crawling) vCmd = profileSpeed(remaining, vCmd, V_CRAWL, 0.0f, A_FREE, D_STOP_FREE, dt);
    else vCmd = profileSpeed(remaining - CRAWL_CM, vCmd, CRUISE_CMS, V_CRAWL, A_FREE, D_FREE, dt);
    if (crawling && vCmd < V_CREEP) vCmd = V_CREEP;
    int pwm = ctl.update(vCmd, vMeas, MODEL_FWD, dt);
    motorSet(pwm);

    if (fabsf(vMeas) > STALL_SPEED || abs(pwm) < TEST_STALL_PWM) {
      stallSinceMs = now;
    } else if (now - stallSinceMs > TEST_STALL_MS) {
      if (remaining >= ARRIVE_TOL_CM) abortReason = F("stall");
      break;
    }
  }

  // Brake and wait until the car has stopped.
  motorBrake();
  brakeCm = pos;
  unsigned long brakeMs = millis(), lastMoveMs = brakeMs;
  long lastTicks = encoderTicks();
  while (millis() - lastMoveMs < STOPPED_MS && millis() - brakeMs < 3000) {
    long t = encoderTicks();
    if (labs(t - lastTicks) >= STOPPED_TICKS) {
      lastTicks = t;
      lastMoveMs = millis();
    }
  }
  finalTicks = encoderTicks();
  finalCm = ticksToCm(finalTicks);
  runS = (lastMoveMs - startMs) / 1000.0f;
  delay(300);
  motorCoast();

  Serial.println(abortReason ? F("==== TEST STOPPED ====") : F("==== TEST COMPLETE ===="));
  if (abortReason) { Serial.print(F("Reason: ")); Serial.println(abortReason); }
  Serial.print(F("Encoder distance cm: ")); Serial.println(finalCm, 1);
  Serial.print(F("Ticks:               ")); Serial.println(finalTicks);
  Serial.print(F("Coast after brake cm:")); Serial.println(finalCm - brakeCm, 1);
  Serial.print(F("Time s:              ")); Serial.println(runS, 2);
  Serial.println(F("Tape-measure the MP's real travel, then in config.h:"));
  Serial.print(F("  CM_PER_TICK = <tape cm>.0f / ")); Serial.print(finalTicks); Serial.println(F(";"));

  // Re-init: motor noise can corrupt the LCD while driving.
  lcd.init();
  Wire.setWireTimeout(3000, true);
  lcd.backlight();
  haveResult = true;
  showingResults = true;
  page = 0;
  showPage();
}

// ------------------------------ Arduino -------------------------------
void setup() {
  Serial.begin(SERIAL_BAUD);
  hwBegin();
  lcd.init();
  Wire.setWireTimeout(3000, true);
  lcd.backlight();
  Serial.print(F("== EV-2026 DistanceTest: ")); Serial.print(TEST_DIST_CM, 0);
  Serial.println(F(" cm. Short press = start, any press while driving = stop."));
  showStart();
}

void loop() {
  Press p = readPress();
  if (p == NO_PRESS) return;

  if (showingResults) {
    if (p == SHORT_PRESS) {
      page = (page + 1) % PAGES;
      showPage();
    } else {
      showStart();
    }
    return;
  }

  if (p == SHORT_PRESS) {
    countdown();
    runTest();
  }
}
