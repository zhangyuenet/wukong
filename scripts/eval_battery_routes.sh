#!/usr/bin/env bash
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
# Fly and score the ways home a short battery can take (sim/battery_routes.py).
#
#   ./scripts/eval_battery_routes.sh              # loop hover home away hold turns blind early ground
#   ./scripts/eval_battery_routes.sh loop hold    # just these
#
# Each case gets a fresh simulation of `basic` (started and stopped here), so no
# other simulation may be running. No model is asked anything. About two minutes
# a case. Results in log/eval_battery/<time>/<case>: run.log, truth_poses.jsonl,
# flight_trace.jsonl, score.txt.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/env.sh"
set -u

OUT="$ROOT/log/eval_battery/$(date +%Y%m%d-%H%M%S)"
[ $# -gt 0 ] && cases=("$@") || cases=(loop hover home away hold turns blind early ground)
if pidof px4 >/dev/null || pgrep -f '^gz sim' >/dev/null; then
    echo "[eval] a simulation is already running; stop it first" >&2
    exit 1
fi
stop_sim() {
    local pid
    pid=$(pgrep -f "bash $ROOT/scripts/sim.sh" | head -1 || true)
    [ -n "$pid" ] && kill -INT -- "-$pid" 2>/dev/null || true
    for _ in $(seq 1 30); do
        pidof px4 >/dev/null || pgrep -f '^gz sim' >/dev/null || return 0
        sleep 1
    done
}
trap stop_sim EXIT INT TERM

fail=0
declare -A result
for c in "${cases[@]}"; do
    echo "[eval] === $c ==="
    log="$OUT/$c"
    mkdir -p "$log"
    (SCENARIO=basic HEADLESS=1 SIM_BAT_DRAIN=1500 setsid "$ROOT/scripts/sim.sh" \
        < /dev/null > "$log/sim.log" 2>&1 &)
    for _ in $(seq 1 180); do
        grep -q 'logger restarted' "$log/sim.log" 2>/dev/null && break
        sleep 1
    done
    if ! grep -q 'logger restarted' "$log/sim.log"; then
        echo "[eval] $c: simulation did not start (see $log/sim.log)"
        result[$c]="sim failed"; fail=1
        stop_sim
        continue
    fi
    sleep 3
    python3 "$ROOT/sim/truth_pose.py" "$log/truth_poses.jsonl" > "$log/truth_pose.log" 2>&1 &
    recorder=$!
    timeout 600 python3 "$ROOT/sim/battery_routes.py" fly "$c" "$log" > "$log/run.log" 2>&1 || true
    sleep 2
    kill -TERM "$recorder" 2>/dev/null || true
    wait "$recorder" 2>/dev/null || true
    if python3 "$ROOT/sim/battery_routes.py" score "$c" "$log" > "$log/score.txt" 2>&1; then
        result[$c]="PASS"
    else
        result[$c]="FAIL"; fail=1
    fi
    grep -q 'Battery unhealthy' "$log/sim.log" 2>/dev/null \
        && result[$c]="${result[$c]} (PX4's simulated battery stopped: environment)"
    cat "$log/score.txt"
    stop_sim
done
echo
echo "[eval] summary (details in $OUT):"
for c in "${cases[@]}"; do echo "  $c: ${result[$c]}"; done
"$ROOT/scripts/clean_logs.sh" || true
exit $fail
