#!/bin/sh
# Runs a table of scenarios through the simulator, one summary line each.
#   sim/scenarios.sh
# Rebuilds env:sim first, so changes to src/ or include/config.h are picked up.
# Edit the list at the bottom to match your tournament.
set -e
cd "$(dirname "$0")/.."
PIO="${PIO:-$(command -v pio || echo "$HOME/.platformio/penv/bin/pio")}"
"$PIO" run -e sim -s
BIN=.pio/build/sim/program

while read -r name args; do
  case "$name" in '' | '#'*) continue ;; esac
  # $args is split on purpose: it holds the options.
  # shellcheck disable=SC2086
  "$BIN" --quiet --name "$name" $args
done <<'EOF'
# name            options (all of them: .pio/build/sim/program --help)
# one per tournament level
regional          --td 6.60 --tt 18   --bl 2.00 --bp 2
state             --td 7.50 --tt 17   --bl 1.50 --bp 3
national          --td 8.25 --tt 19.5 --bl 2.75 --bp 4
# corners of the rules: 5-9 m, 10-20 s, 1-3 m
short-slow        --td 5.00 --tt 20   --bl 1.00 --bp 2
short-fast        --td 5.00 --tt 10   --bl 1.00 --bp 2
long-slow         --td 9.00 --tt 20   --bl 3.00 --bp 4
long-fast         --td 9.00 --tt 10   --bl 3.00 --bp 4
# the car differs from config.h
weak-motor        --td 6.60 --tt 18   --bl 2.00 --bp 2 --motor 1.25
strong-motor      --td 6.60 --tt 18   --bl 2.00 --bp 2 --motor 0.80
cal-off-0.5%      --td 6.60 --tt 18   --bl 2.00 --bp 2 --cal-error 0.5
# failure paths
jam-past-target   --td 6.60 --tt 18   --bl 2.00 --bp 2 --jam 810
sticky-motor      --td 6.60 --tt 18   --bl 2.00 --bp 2 --friction 70
stop-button       --td 6.60 --tt 18   --bl 2.00 --bp 2 --press2 7
EOF
