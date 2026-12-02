/**********************************************
EV-2026 simulator (env:sim, runs on your computer)

Runs the real control code from src/ (main.cpp, planner.cpp, motion.cpp,
params.cpp) against a simulated car and bottle, so a change to the code or to
include/config.h can be tried before using the vehicle. src/hw.cpp is
replaced by the simulated motor, encoder and button below; sim/stub/ stands
in for the Arduino, Wire, EEPROM and LCD libraries.

  pio run -e sim && .pio/build/sim/program --help

What it models and what it doesn't: sim/README.md.
*********************************************/

#include "Arduino.h"
#include "EEPROM.h"
#include "LiquidCrystal_I2C.h"
#include "Wire.h"
#include "config.h"
#include "hw.h"
#include "params.h"
#include "planner.h"

// Firmware globals the simulator reads (defined in src/main.cpp).
extern LiquidCrystal_I2C lcd;
extern RunParams params;
extern uint8_t phase;
extern bool motionStarted;
extern const __FlashStringHelper* abortReason;
extern const __FlashStringHelper* runNote;
void setup();
void loop();

SimSerial Serial;
TwoWire Wire;
EEPROMClass EEPROM;

namespace {

// ---------------------------- Simulated car ----------------------------
// Motor: PWM = kV * speed + kS like config.h's models, but deliberately off,
// because a real calibration never matches exactly.
constexpr double PLANT_KV_FACTOR = 1.10;   // needs 10% more PWM per cm/s than the model says
constexpr double PLANT_KS_FACTOR = 1.20;   // and 20% more to start moving
constexpr double TAU_S = 0.08;             // speed response time constant (motor + car inertia)
constexpr double TAU_BRAKE_S = 0.03;       // short-brake stop time constant
constexpr double COAST_DECEL = 40.0;       // cm/s^2 rolling friction when not driven
constexpr double BOTTLE_DECEL = 290.0;     // cm/s^2 floor friction on a sliding bottle (mu ~ 0.3)
constexpr double STEP_S = 50e-6;           // integration step
constexpr double TRIGGER_AT_S = 0.5;       // pencil press (the serial commands come first)
constexpr double SIM_END_S = 35.0;         // past RUN_TIMEOUT_MS: every run has ended

struct Options {
  const char* td = "6.60";   // Target Distance, m
  const char* tt = "18";     // Target Time, s
  const char* bl = "2.00";   // Bottle Line Distance, m
  const char* bp = "2";      // bottle position, m
  double motor = 1.0;        // motor/battery strength vs the model: 1.25 = 25% weaker
  double friction = 0.0;     // extra PWM the motor needs to move at all
  double calError = 0.0;     // % error in CM_PER_TICK
  double jamCm = 0.0;        // the bottle jams at this distance from the start (0 = off)
  double press2 = -1.0;      // second button press, s after the trigger (< 0 = off)
  const char* name = "run";
  bool quiet = false;
};
Options opt;

double simT = 0.0;
enum class Drive { COAST, PWM, BRAKE };
Drive drive = Drive::COAST;
int drivePwm = 0;
double carX = 0.0, carV = 0.0, encZero = 0.0;   // MP travel from the start (cm), speed (cm/s)
double bottleX = 0.0, bottleV = 0.0;            // bottle's near side (cm from the start)
bool touching = false, touched = false, jammed = false;
double contactSpeed = 0.0, maxPushAccel = 0.0, maxAccelAt = 0.0;
uint8_t maxAccelPhase = 0;
double accWinV = 0.0, accWinT = 0.0;
double triggerT = 0.0, lastMoveT = 0.0;
bool pressed1 = false, pressed2 = false;

double steadySpeed(int pwm) {
  const MotorModel& m = touching ? MODEL_PUSH : (pwm >= 0 ? MODEL_FWD : MODEL_REV);
  double kV = m.kV * PLANT_KV_FACTOR * opt.motor;
  double kS = m.kS * PLANT_KS_FACTOR * opt.motor + opt.friction;
  double s = fmax(0.0, fabs((double)pwm) - kS) / kV;
  return pwm >= 0 ? s : -s;
}

void stepPlant(double dt) {
  double a = 0.0;
  if (drive == Drive::PWM) {
    double vss = steadySpeed(drivePwm);
    bool sameDir = (vss >= 0.0) == (carV >= 0.0);
    if (!MOTOR_SLOW_DECAY && sameDir && fabs(carV) > fabs(vss))
      a = -copysign(COAST_DECEL, carV);   // fast decay can't hold speed down: it only coasts
    else
      a = (vss - carV) / TAU_S;
  } else if (drive == Drive::BRAKE) {
    a = -carV / TAU_BRAKE_S;
  } else if (carV != 0.0) {
    a = -copysign(COAST_DECEL, carV);
  }
  double v = carV + a * dt;
  if (drive != Drive::PWM && v * carV <= 0.0) v = 0.0;   // braking/coasting never reverses
  if (drive == Drive::BRAKE && fabs(v) < 0.3) v = 0.0;
  carV = v;
  carX += carV * dt;
  if (fabs(carV) > 0.05) lastMoveT = simT;

  // Bottle: pushed while the pusher is on it and not slower, else slides to a stop.
  const double reach = VEHICLE_LENGTH_CM - PUSHER_CONTACT_DEPTH_CM;
  if (carX + reach >= bottleX && carV >= bottleV) {
    if (!touched) {
      touched = true;
      contactSpeed = carV;
    }
    touching = true;
    bottleX = carX + reach;
    bottleV = carV;
  } else {
    touching = false;
    if (bottleV > 0.0) {
      bottleV = fmax(0.0, bottleV - BOTTLE_DECEL * dt);
      bottleX += bottleV * dt;
    }
  }
  if (opt.jamCm > 0.0) {   // the bottle's far side can't pass jamCm: it and the car stop
    double maxNear = opt.jamCm - 2.0 * BOTTLE_RADIUS_CM;
    if (bottleX > maxNear) {
      bottleX = maxNear;
      bottleV = 0.0;
    }
    if (touched && carX + reach > maxNear) {
      carX = maxNear - reach;
      if (carV > 0.0) carV = 0.0;
      jammed = true;
    }
  }

  // Peak 50 ms-average acceleration while pushing: the bottle-sway risk.
  // (Not counted once jammed: hitting the jam is the obstacle, not the driving.)
  if (simT - accWinT >= 0.05) {
    double acc = fabs(carV - accWinV) / (simT - accWinT);
    if (touching && !jammed && acc > maxPushAccel) {
      maxPushAccel = acc;
      maxAccelPhase = phase;
      maxAccelAt = simT - triggerT;
    }
    accWinV = carV;
    accWinT = simT;
  }
}

// ------------------------------ Scoring --------------------------------
struct Result {
  bool ran;            // the car started moving
  double mpErrCm;      // MP minus Target Point (+ = stopped before reaching it on the way back)
  double bottleCm;     // bottle's near side minus the Bottle Line (+ = past)
  double bottleDist;   // Bottle Distance as scored
  double runS;
  double score;        // rule 5, without the pusher bonus
};

Result evaluate(double tdCm, double ttS, double blCm) {
  Result r;
  const double line = tdCm + blCm, front = bottleX + 2.0 * BOTTLE_RADIUS_CM;
  r.ran = motionStarted;
  r.mpErrCm = carX - tdCm;
  r.bottleCm = bottleX - line;
  r.runS = lastMoveT - triggerT;
  if (bottleX <= tdCm) r.bottleDist = 400.0;                                   // rule 5.d.ii
  else if (bottleX > line) r.bottleDist = bottleX - line;
  else if (front > line) r.bottleDist = fmin(line - bottleX, front - line);   // on the line (8.n)
  else r.bottleDist = line - front;
  r.score = 100.0 + 2.0 * fabs(r.mpErrCm) + r.bottleDist + 0.5 * fabs(ttS - r.runS) +
            (bottleX > line ? -20.0 : 0.0);
  return r;
}

// ------------------------------- Output --------------------------------
const char* text(const __FlashStringHelper* s) { return reinterpret_cast<const char*>(s); }

void printLcd(const char* title) {
  char r0[41], r1[41];
  lcd.visibleRow(0, r0);
  lcd.visibleRow(1, r1);
  printf("%s: [%s] [%s]\n", title, r0, r1);
}

void printTruth(const Result& r, double ttS) {
  printLcd("LCD after the run");
  if (lcd.overflowText()) printf("WARNING: LCD text ran past column 16: \"%s\"\n", lcd.overflowText());
  printf("\n==== SIMULATION TRUTH (where things physically ended up) ====\n");
  if (abortReason) printf("Run:     ABORTED (%s)\n", text(abortReason));
  if (!r.ran) {
    printf("The car never moved: no run.\n");
    return;
  }
  if (runNote) printf("Note:    %s\n", text(runNote));
  printf("Vehicle: MP %+.2f cm from the Target Point\n", r.mpErrCm);
  printf("Bottle:  near side %+.2f cm from the Bottle Line (%s)\n", r.bottleCm,
         r.bottleCm > 0.0 ? "fully past: -20 bonus" : "NOT past");
  printf("Time:    %.2f s vs %.1f s target (%+.2f s)\n", r.runS, ttS, r.runS - ttS);
  printf("Bottle handling: contact at %.0f cm/s, peak push accel %.0f cm/s^2 (%s, %.1f s after trigger)\n",
         contactSpeed, maxPushAccel, text(phaseName(maxAccelPhase)), maxAccelAt);
  printf("Score:   %.1f = 100 + 2 x %.2f + %.2f + 0.5 x %.2f%s (rule 5, pusher bonus not included)\n",
         r.score, fabs(r.mpErrCm), r.bottleDist, fabs(ttS - r.runS), r.bottleCm > 0.0 ? " - 20" : "");
}

void printSummary(const Result& r, double ttS) {
  char status[32];
  snprintf(status, sizeof(status), "%s%s", abortReason ? "ABORT:" : "done", abortReason ? text(abortReason) : "");
  printf("%-18s %-14s", opt.name, status);
  if (!r.ran) {
    printf(" no run\n");
    return;
  }
  printf(" MP %+6.2f cm | bottle %+7.2f cm | time %5.2f s (%+5.2f) | contact %2.0f cm/s, accel %3.0f | score %6.1f%s%s\n",
         r.mpErrCm, r.bottleCm, r.runS, r.runS - ttS, contactSpeed, maxPushAccel, r.score,
         runNote ? "  * " : "", runNote ? text(runNote) : "");
}

// ------------------------------ Options --------------------------------
void usage() {
  printf(
      "Usage: .pio/build/sim/program [options]\n"
      "  --td M         Target Distance in m          (default 6.60)\n"
      "  --tt S         Target Time in s              (default 18)\n"
      "  --bl M         Bottle Line Distance in m     (default 2.00)\n"
      "  --bp M         bottle position in m: 2/3/4   (default 2)\n"
      "  --motor X      motor/battery strength vs config.h's model; 1.25 = 25%% weaker (default 1)\n"
      "  --friction P   extra PWM the motor needs to move at all (default 0)\n"
      "  --cal-error E  %% error in CM_PER_TICK, e.g. 0.5 (default 0)\n"
      "  --jam CM       the bottle jams at CM from the start line (default off)\n"
      "  --press2 S     a second button press S seconds after the trigger (default off)\n"
      "  --name TEXT    label for the summary line\n"
      "  --quiet        one summary line instead of the full serial output\n");
}

bool parse(int argc, char** argv) {
  for (int i = 1; i < argc; i++) {
    const char* a = argv[i];
    if (!strcmp(a, "--quiet")) { opt.quiet = true; continue; }
    if (i + 1 >= argc) return false;
    const char* v = argv[++i];
    if (!strcmp(a, "--td")) opt.td = v;
    else if (!strcmp(a, "--tt")) opt.tt = v;
    else if (!strcmp(a, "--bl")) opt.bl = v;
    else if (!strcmp(a, "--bp")) opt.bp = v;
    else if (!strcmp(a, "--motor")) opt.motor = atof(v);
    else if (!strcmp(a, "--friction")) opt.friction = atof(v);
    else if (!strcmp(a, "--cal-error")) opt.calError = atof(v);
    else if (!strcmp(a, "--jam")) opt.jamCm = atof(v);
    else if (!strcmp(a, "--press2")) opt.press2 = atof(v);
    else if (!strcmp(a, "--name")) opt.name = v;
    else return false;
  }
  return opt.motor > 0.0;
}

// Queue serial input and let main.cpp's loop() consume it.
void sendCommands(const char* cmds) {
  Serial.feed(cmds);
  for (int i = 0; i < 100 && Serial.available(); i++) loop();
}

}  // namespace

// ------------------------- hw.h on the simulated car -------------------------
unsigned long millis() { return (unsigned long)(simT * 1000.0); }
unsigned long micros() { return (unsigned long)(simT * 1e6); }

void hwBegin() {}
void motorSet(int pwm) {
  drive = Drive::PWM;
  drivePwm = constrain(pwm, -PWM_MAX, PWM_MAX);
}
void motorBrake() { drive = Drive::BRAKE; }
void motorCoast() { drive = Drive::COAST; }
long encoderTicks() {
  double trueCmPerTick = CM_PER_TICK * (1.0 + opt.calError / 100.0);
  return (long)floor((carX - encZero) / trueCmPerTick);
}
void encoderReset() { encZero = carX; }
float ticksToCm(long ticks) { return ticks * CM_PER_TICK; }

bool buttonPressedEvent(unsigned long* pressMs) {
  bool fire = false;
  if (!pressed1 && simT >= TRIGGER_AT_S) {
    pressed1 = fire = true;
    triggerT = simT;
  } else if (opt.press2 >= 0.0 && pressed1 && !pressed2 && simT >= triggerT + opt.press2) {
    pressed2 = fire = true;
  }
  if (fire && pressMs) *pressMs = millis();
  return fire;
}

// ---------------------------------- Main -------------------------------------
int main(int argc, char** argv) {
  if (!parse(argc, argv)) {
    usage();
    return 2;
  }
  const double tdCm = atof(opt.td) * 100.0, ttS = atof(opt.tt), blCm = atof(opt.bl) * 100.0,
               bpCm = atof(opt.bp) * 100.0;

  // Power up quietly, then set the competition values over serial like a team would.
  Serial.muted = true;
  setup();
  char cmds[96];
  snprintf(cmds, sizeof(cmds), "td %s\ntt %s\nbl %s\nbp %s\n", opt.td, opt.tt, opt.bl, opt.bp);
  sendCommands(cmds);
  if (fabs(params.targetDistCm - tdCm) > 0.01 || fabs(params.targetTimeS - ttS) > 0.01 ||
      fabs(params.bottleLineCm - blCm) > 0.01 || fabs(params.bottlePosCm - bpCm) > 0.01) {
    fprintf(stderr, "The firmware rejected these values (td 5-9 m, tt 10-20 s, bl 1-3 m, bp 2-4 m).\n");
    return 2;
  }
  if (opt.jamCm > 0.0 && opt.jamCm <= bpCm + BOTTLE_RADIUS_CM) {
    fprintf(stderr, "--jam must be beyond the bottle's starting position.\n");
    return 2;
  }

  Serial.muted = opt.quiet;
  if (!opt.quiet) {
    printf("==== EV-2026 simulator: td %s m, tt %s s, bl %s m, bp %s m ====\n", opt.td, opt.tt, opt.bl, opt.bp);
    sendCommands("show\n");
    printLcd("LCD before the run");
    printf("\n");
  }

  bottleX = bpCm - BOTTLE_RADIUS_CM;
  for (; simT < SIM_END_S; simT += STEP_S) {
    loop();
    stepPlant(STEP_S);
  }

  Result r = evaluate(tdCm, ttS, blCm);
  if (opt.quiet) printSummary(r, ttS);
  else printTruth(r, ttS);
  return 0;
}
