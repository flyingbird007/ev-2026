# ev-2026

Science Olympiad Electric Vehicle C (2027 rules), Arduino Uno + DRV8833 + quadrature encoder + I2C LCD.

## Layout
| Path | What |
|---|---|
| `include/config.h` | Pins, drive mode, geometry, calibration, speeds, gains, safety limits — all tuning lives here |
| `src/main.cpp` | Run state machine, serial commands, LCD, run log and tuning printout |
| `src/planner.cpp` | Phases and the time planner (speed selection, re-balancing at phase boundaries) |
| `src/motion.cpp` | Speed PI controller (with anti-windup) and motion profile |
| `src/hw.cpp` | Motor (slow-decay, 31 kHz), 4x encoder, start button — shared with test sketches |
| `src/params.cpp` | Competition values in EEPROM |
| `test/SpeedCalibration.cpp` | Speed-vs-PWM fit and CM_PER_TICK measurement |
| `test/DistanceTest.cpp` | Drives a set distance under speed control: check CM_PER_TICK with a tape |
| `sim/` | Simulator: the real `src/` code driving a simulated car on your computer (`env:sim`) |
| `reference/kit_main.cpp` | Original kit code, not built |

## Run phases
`APPROACH → CONTACT (slow) → PUSH (gentle accel) → LINE_CRAWL → SETTLE (<3 s) → REVERSE → TARGET_CRAWL`

Timing: speeds and the start delay are chosen so the predicted Run Time equals the Target Time
(the delay counts toward Run Time, rule 8.o.i). Speeds are re-solved when the push starts; at the
line the SETTLE pause (0.5–2.0 s) cancels the forward leg's timing error exactly; the reverse speed
takes whatever is left.

Safety and recovery:
- A new button press cancels the countdown (no run) or stops the car mid-run (`BUTTON_STOPS_RUN`).
- Stall within `ARRIVE_TOL_CM` of a stop point = arrived; stall while going forward = skip to the
  pause and reverse to the Target Point (saves the Vehicle Distance score); abort on wrong direction,
  stall in reverse, or timeout.
- The LCD shows `ARMED go N s` when triggered, and `BAD PLAN` if the geometry constants are inconsistent.

## Calibration order
1. Check `MOTOR_SLOW_DECAY` / `MOTOR_PWM_31KHZ` first — the models depend on them.
2. `pio run -e SpeedCalibration -t upload && pio device monitor`
3. Mode `c`: push the car along 500 cm → set `CM_PER_TICK`.
4. Re-upload, modes `f`, `p` (with a bottle), `r` → paste `MODEL_FWD/PUSH/REV`.
   If the speeds print negative, fix `MOTOR_POLARITY` / `ENCODER_POLARITY` first.
5. Set `V_MAX_APPROACH/PUSH/REVERSE` to the fastest speeds that keep the bottle upright.
6. Upload `app` and run. Each run prints phase marks, the overshoot at both stops with suggested
   `STOP_EARLY_*_CM` values (average a few runs), and a CSV log (`t, pos, v, v_cmd, pwm, phase`).

## Simulator
Try a code or `config.h` change before using the car — details in [sim/README.md](sim/README.md):
```sh
pio run -e sim && .pio/build/sim/program --td 6.60 --tt 18 --bl 2.00 --bp 2
sim/scenarios.sh        # table: every tournament level, weak/strong motor, jams, stalls
```

## Competition day (serial, 115200)
`td 6.60` `tt 14.5` `bl 2.00` `bp 2` (meters/seconds) — saved to EEPROM. `show` prints the plan with
predicted phase times, `log` re-prints the last run. The LCD shows the values and the predicted time
(`!!` = can't make the Target Time even at full speed).
