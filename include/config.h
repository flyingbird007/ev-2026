#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =====================================================================
// EV-2026 configuration: pins, geometry, calibration and tuning.
// Units: cm, s, cm/s, cm/s^2 unless the name says otherwise.
// Values marked CALIBRATE must be measured on the real vehicle.
// =====================================================================

// ---------------------------- Pins ----------------------------------
constexpr uint8_t PIN_MOTOR_IN1 = 9;      // DRV8833 IN1 (Timer1 OC1A)
constexpr uint8_t PIN_MOTOR_IN2 = 10;     // DRV8833 IN2 (Timer1 OC1B)
constexpr uint8_t PIN_ENC_A = 2;          // must stay on D2 (PD2/INT0): the ISR reads PIND directly
constexpr uint8_t PIN_ENC_B = 3;          // must stay on D3 (PD3/INT1)
constexpr uint8_t PIN_START_BUTTON = 6;   // button to GND, internal pull-up
constexpr uint8_t LCD_I2C_ADDR = 0x27;

// Defaults match the kit wiring: forward = IN2 driven, and encoder channel A
// leads B when rolling forward. Flip to -1 if the car drives / counts backward.
constexpr int8_t MOTOR_POLARITY = 1;
constexpr int8_t ENCODER_POLARITY = 1;

// Motor drive. Slow decay (drive/brake each PWM cycle instead of drive/coast)
// plus 31 kHz PWM gives a near-linear speed-vs-PWM curve and firm control at
// crawl speeds. Changing either changes the motor model: re-run SpeedCalibration.
constexpr bool MOTOR_SLOW_DECAY = true;
constexpr bool MOTOR_PWM_31KHZ = true;    // Timer1 only (D9/D10); millis() is on Timer0

constexpr long SERIAL_BAUD = 115200;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 20;
// A new press while armed cancels the countdown, or stops the car mid-run.
constexpr bool BUTTON_STOPS_RUN = true;

// ------------------------- Calibration ------------------------------
// 4x quadrature decoding. The kit assumed 1200 counts/rev at 2x decoding,
// i.e. 2400 at 4x. CALIBRATE with SpeedCalibration mode 'c':
// push the car along exactly 500 cm, then CM_PER_TICK = 500 / ticks.
// constexpr float CM_PER_TICK = 7.30f * PI / 2400.0f;
// 500.0f / 51788, 51803, 51798, average = 51796
constexpr float CM_PER_TICK = 500.0f / 51796.0f;

// Feed-forward motor model: PWM = kV * speed(cm/s) + kS.
// CALIBRATE with SpeedCalibration modes 'f', 'p', 'r' and paste the
// printed lines here. The PI loop corrects whatever the model misses.
struct MotorModel {
  float kV;   // PWM per cm/s
  float kS;   // PWM needed to start moving (static friction)
};
constexpr MotorModel MODEL_FWD  = {1.228f, 35.5f};   // forward, no bottle      (placeholder)
constexpr MotorModel MODEL_PUSH = {1.269f, 46.6f};   // forward, pushing bottle (placeholder)
constexpr MotorModel MODEL_REV  = {1.196f, 45.4f};   // reverse                 (placeholder)

// --------------------------- Geometry -------------------------------
// MP (rear) to the pusher's foremost edge.
constexpr float VEHICLE_LENGTH_CM = 74.25f;
// How far behind the foremost edge the bottle actually touches the pusher
// (depth of the cup). Measure with a bottle seated in the pusher.
constexpr float PUSHER_CONTACT_DEPTH_CM = 0.0f;
// Bottle diameter is 6-7 cm (rule 8.k).
constexpr float BOTTLE_RADIUS_CM = 3.25f;
// Aim the bottle's near side this far PAST the Bottle Line. Being fully past
// earns -20; each cm of distance costs 1 point. About 2x your stop spread.
// constexpr float LINE_MARGIN_CM = 1.5f;
constexpr float LINE_MARGIN_CM = 1.5f;

// Coast compensation: brake this far before the stop point. Each run prints
// the overshoot and a suggested value; average a few runs, then set these.
constexpr float STOP_EARLY_LINE_CM = 0.0f;
constexpr float STOP_EARLY_TARGET_CM = 0.0f;

static_assert(VEHICLE_LENGTH_CM > 0.0f && VEHICLE_LENGTH_CM <= 80.0f,
              "rule 3.d: the whole vehicle must be <= 80.0 cm long");
static_assert(PUSHER_CONTACT_DEPTH_CM >= 0.0f && PUSHER_CONTACT_DEPTH_CM < VEHICLE_LENGTH_CM,
              "contact depth must be inside the vehicle");

// ------------------------ Motion profile ----------------------------
// Flexible cruise speeds: the time planner runs each at k * max, k in [K_MIN, 1].
// constexpr float V_MAX_APPROACH = 120.0f;   // start -> bottle
// constexpr float V_MAX_PUSH = 100.0f;        // with the bottle: the fastest that keeps it upright
// constexpr float V_MAX_REVERSE = 110.0f;    // back to the Target Point
constexpr float V_MAX_APPROACH = 140.0f;   // start -> bottle
constexpr float V_MAX_PUSH = 120.0f;        // with the bottle: the fastest that keeps it upright
constexpr float V_MAX_REVERSE = 130.0f;    // back to the Target Point
constexpr float K_MIN = 0.35f;             // never cruise slower than this fraction

// Bottle contact: arrive slowly so the bottle doesn't rock.
// constexpr float V_CONTACT = 20.0f;
constexpr float V_CONTACT = 50.0f;
constexpr float CONTACT_SLOW_CM = 10.0f;   // be at V_CONTACT this far before contact
constexpr float CONTACT_PAST_CM = 5.0f;    // stay at V_CONTACT this far after contact

// Bottle Line: crawl in so the bottle doesn't slide on after the stop.
constexpr float V_LINE_CRAWL = 15.0f;
// constexpr float LINE_CRAWL_CM = 15.0f;
constexpr float LINE_CRAWL_CM = 8.0f;

// Target Point: crawl in for an accurate final stop.
constexpr float V_TARGET_CRAWL = 15.0f;
constexpr float TARGET_CRAWL_CM = 10.0f;

constexpr float V_CREEP = 6.0f;            // minimum command while finishing a stop phase

// Acceleration limits (cm/s^2). While pushing, decelerate more gently than
// floor friction slows the bottle (~300 cm/s^2) so it stays on the pusher.
constexpr float A_FREE = 100.0f;
constexpr float D_FREE = 100.0f;
// constexpr float A_PUSH = 40.0f;
// constexpr float D_PUSH = 60.0f;
constexpr float A_PUSH = 80.0f;
constexpr float D_PUSH = 100.0f;
constexpr float D_STOP_PUSH = 50.0f;       // final stop at the line
constexpr float D_STOP_FREE = 60.0f;       // final stop at the Target Point

static_assert(K_MIN > 0.0f && K_MIN <= 1.0f, "K_MIN must be in (0, 1]");
static_assert(V_CREEP < V_LINE_CRAWL && V_CREEP < V_TARGET_CRAWL, "creep must be below crawl");

// --------------------------- Timing ---------------------------------
// Rule 8.o.i: time between the trigger and first motion counts toward the
// Run Time, even past 3 s, so the start delay absorbs spare time.
constexpr float START_DELAY_MIN_S = 0.0f;
// Braked pause at the line before reversing. This is the planner's exact time
// buffer: on arrival it is set anywhere in [MIN, MAX] to cancel the forward
// leg's timing error. MIN lets the bottle stop rocking; MAX stays well under
// the 3 s of standing still that counts as a complete stop (rule 8.p).
constexpr uint16_t SETTLE_MIN_MS = 500;
constexpr uint16_t SETTLE_MS = 1000;       // planned pause
constexpr uint16_t SETTLE_MAX_MS = 2000;
constexpr float FINAL_STOP_S = 0.15f;      // brake -> wheels stationary

static_assert(SETTLE_MIN_MS <= SETTLE_MS && SETTLE_MS <= SETTLE_MAX_MS, "settle range");
static_assert(SETTLE_MAX_MS <= 2200, "3 s standing still ends the run (rule 8.p)");

// -------------------------- Controller ------------------------------
constexpr unsigned long CONTROL_PERIOD_US = 10000;   // 100 Hz, timed with micros()
constexpr float SPEED_FILTER = 0.5f;       // EMA weight of the newest speed sample
constexpr float SPEED_KP = 0.8f;           // PWM per cm/s of error
constexpr float SPEED_KI = 4.0f;           // PWM per cm of accumulated error
constexpr float SPEED_I_LIMIT = 60.0f;     // PWM
constexpr int PWM_MAX = 255;
constexpr int PWM_MIN = -80;               // limit active braking through reverse drive

// --------------------------- Safety ---------------------------------
constexpr unsigned long STALL_MS = 1500;   // commanded to move, but not moving
constexpr float STALL_SPEED = 2.0f;
// Blocked (wall, pillow, jammed bottle): PWM at least STALL_PWM but slower than
// STALL_SPEED for STALL_PWM_MS. Cuts stall current fast; same response as a stall.
constexpr int STALL_PWM = 100;
constexpr unsigned long STALL_PWM_MS = 500;
// Stuck this close to a stop point counts as arrived (not a stall).
constexpr float ARRIVE_TOL_CM = 1.0f;
constexpr unsigned long ARRIVE_STALL_MS = 300;
constexpr unsigned long RUN_TIMEOUT_MS = 30000;
constexpr unsigned long FINISH_TIMEOUT_MS = 3000;
constexpr float WRONG_WAY_CM = 5.0f;       // abort if the car backs off the start
constexpr unsigned long STOPPED_MS = 300;  // no encoder change for this long = stopped
constexpr long STOPPED_TICKS = 3;

static_assert(ARRIVE_TOL_CM <= LINE_MARGIN_CM, "an 'arrived' stall must still clear the line");

// -------------------------- Run logging -----------------------------
constexpr uint8_t LOG_SIZE = 80;                 // 7 bytes each
constexpr unsigned long LOG_INTERVAL_MS = 250;   // 80 * 250 ms = 20 s of motion
static_assert(LOG_SIZE * LOG_INTERVAL_MS >= 20000UL, "log should cover a 20 s run");

// ----------------------- Default run values -------------------------
// Announced on competition day (rule 4.b); set over serial, kept in EEPROM.
constexpr float DEFAULT_TARGET_DIST_CM = 562.0f;
constexpr float DEFAULT_TARGET_TIME_S = 10.0f;
constexpr float DEFAULT_BOTTLE_LINE_CM = 300.0f;
constexpr float DEFAULT_BOTTLE_POS_CM = 200.0f;  // Regionals 2 m, States 3 m, Nationals 4 m

#endif
