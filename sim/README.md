# EV-2026 simulator

Runs the real control code from `src/` (main, planner, motion, params) on your computer against a
simulated car and bottle, so you can try a change to the code or to `include/config.h` before
spending battery and track time. `src/hw.cpp` is replaced by the simulated motor, encoder and button
in `sim.cpp`; `sim/stub/` stands in for the Arduino, Wire, EEPROM and LCD libraries.

## Run it
```sh
pio run -e sim                                        # build (needs a C++ compiler)
.pio/build/sim/program                                # default scenario, full output
.pio/build/sim/program --td 7.50 --tt 17 --bl 1.50 --bp 3
.pio/build/sim/program --help                         # all options
sim/scenarios.sh                                      # rebuild + table of scenarios
```
`pio` not found? Use the PlatformIO terminal in VS Code, or `~/.platformio/penv/bin/pio`.
A compiler comes with Xcode Command Line Tools on macOS, gcc on Linux, MinGW on Windows.

The full output is what the car itself would print over serial — the plan, phase marks, stop
tuning, CSV log — then the LCD screens and a **SIMULATION TRUTH** block: where the car and bottle
physically ended up, the run time, and the score from rule 5 (without the pusher bonus).
The values are set through the firmware's own serial commands, so out-of-range values are
rejected exactly as on the car.

## Options for testing robustness
| Option | Simulates |
|---|---|
| `--motor 1.25` | motor/battery 25% weaker than `config.h`'s model (`0.8` = stronger) |
| `--friction 70` | a sticky gearbox: 70 more PWM needed before it moves |
| `--cal-error 0.5` | `CM_PER_TICK` off by 0.5% |
| `--jam 810` | the bottle jams 810 cm from the start line |
| `--press2 7` | a second button press 7 s after the trigger |

## What it models
- Motor: `config.h`'s model made deliberately wrong (10% more PWM per cm/s, 20% more to start
  moving), with an 80 ms speed response. Constants at the top of `sim.cpp`.
- Slow-decay drive brakes when the PWM drops; with `MOTOR_SLOW_DECAY = false` it can only coast.
- Short-brake stops, rolling friction, encoder resolution.
- The bottle: pushed while the pusher is on it; otherwise it slides to a stop on floor friction
  (it separates if the car slows down faster than about 290 cm/s²).

## What it doesn't
- Bottle tipping or sway. Watch `contact` (impact speed) and `accel` (peak acceleration while
  pushing) instead, and compare them with what tipped the bottle on the real track.
- Steering drift, wheel slip, battery sag during a run, noise.
- Uno timing: the computer runs the planner instantly; on the Uno a re-plan takes about 15 ms.

Use it to catch logic mistakes and compare settings; tune the real numbers on the car.

## Editing these files in VS Code
PlatformIO sets up IntelliSense for one environment at a time. With `app` selected (the default),
files in `sim/` show false errors; switch to `env:sim` in the PlatformIO toolbar while editing them.
