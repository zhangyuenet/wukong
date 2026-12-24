#!/usr/bin/env bash
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
# Run the M2 gutter inspection on several scenarios and score each report.
# 在多个场景上运行 M2 水槽检查，逐个给报告打分。
#
#   ./scripts/eval_m2.sh                    # every sim/scenarios/*.yaml
#   ./scripts/eval_m2.sh basic rotated      # just these
#   OFFLINE=1 ./scripts/eval_m2.sh basic    # no Claude: checks flight and perception only
#   FLY_UNSEEN=1 ./scripts/eval_m2.sh       # plan as M3 did (by default only through space seen free)
#   DEPTH_RANGE=18.5 ./scripts/eval_m2.sh   # depth readings beyond 18.5 m dropped (default 10)
#   HOUSE_ANSWER=sim/answers/row_end_judged_middle.json ./scripts/eval_m2.sh row_end
#                                           # the house type as once answered, not asked again
#   HOLD_AT=12 ./scripts/eval_m2.sh owner_home  # hold at the 12th decision as if refused:
#                                           # flies the hold for the pilot and what follows it
#   TIMEOUT_AT=20 ./scripts/eval_m2.sh owner_home  # time the 20th leg of 2 m or more
#                                           # out once halfway along: flies what follows
#   PAUSE_AT="150 400" ./scripts/eval_m2.sh owner_home  # pause the whole simulation 150
#                                           # and 400 s after takeoff, PAUSE_FOR s each
#                                           # (default 15), as the virtual machine stalls
#   BATTERY=600 ./scripts/eval_m2.sh basic  # a battery that lasts 600 s of flight (default
#                                           # 3600): too small for the job, the drone must
#                                           # come home early; scored by sim/fault_check.py
#   BATTERY=1500 BATTERY_STEP='survey done>>skill .* go to' ./scripts/eval_m2.sh basic
#                                           # and at the first log line matching the last
#                                           # pattern, after lines matching those before it,
#                                           # the charge falls fast (a full charge in
#                                           # BATTERY_FAST s, default 150: a drain, no
#                                           # sudden drop) until the drone turns for home:
#                                           # picks the moment it does
#   BATTERY_DROP=0.4 BATTERY_STEP='survey done>>skill .* go to' ./scripts/eval_m2.sh basic
#                                           # and there the charge falls by 0.4 of a full
#                                           # one, 20% a second (a pack's fault): the drone
#                                           # must come down where it safely can; scored by
#                                           # sim/fault_check.py drop
#   BATTERY=1500 BATTERY_DROP=0.4 BATTERY_STEP=turnabout ./scripts/eval_m2.sh basic
#                                           # and there as the drone flies away on a long
#                                           # leg among the photos: it turns about for home
#                                           # as the drop is confirmed (sim/turnabout.py)
#   KEEPER_STOP=descent BATTERY_DROP=0.4 ...   # and the thread that checks the ways down
#                                           # falls silent as the descent begins
#
# Each scenario gets a fresh simulation (started and stopped here), so no
# other simulation may be running. Uses the Claude API unless OFFLINE=1:
# about 10 requests per scenario (more for a townhouse unit, whose photos
# along the row are also asked where one home ends).
# The vehicle's true pose is recorded alongside (sim/truth_pose.py), so the
# score checks what each photo really showed, not what the report claims.
# 每个场景都重新启动仿真；运行前不能有别的仿真在运行。同时记录飞机的真实位姿，
# 打分时按照片实际拍到的范围核对，而不是按报告声明的范围。
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/env.sh"
set -u

INSTRUCTION="${INSTRUCTION:-Check all the gutters on this house and tell me which sections need cleaning}"
OUT="$ROOT/log/eval_m2/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$OUT"
if [ $# -gt 0 ]; then
    scenarios=("$@")
else
    scenarios=()
    for f in "$ROOT"/sim/scenarios/*.yaml; do scenarios+=("$(basename "$f" .yaml)"); done
fi
flags=()
[ -n "${OFFLINE:-}" ] && flags=(--offline)
[ -n "${FLY_UNSEEN:-}" ] && flags+=(--fly-unseen)
[ -n "${HOUSE_ANSWER:-}" ] && flags+=(--house-answer "$(realpath "$HOUSE_ANSWER")")
[ -n "${DEPTH_RANGE:-}" ] && export WUKONG_DEPTH_RANGE="$DEPTH_RANGE"
[ -n "${HOLD_AT:-}" ] && flags+=(--hold-at-decision "$HOLD_AT")
[ -n "${TIMEOUT_AT:-}" ] && flags+=(--time-out-at-leg "$TIMEOUT_AT")
[ -n "${BATTERY:-}" ] && export SIM_BAT_DRAIN="$BATTERY"
[ -n "${KEEPER_STOP:-}" ] && flags+=(--keeper-stop "$KEEPER_STOP")
if [ -n "${BATTERY_DROP:-}" ] && [ -z "${BATTERY_STEP:-}" ]; then
    echo "[eval] BATTERY_DROP needs BATTERY_STEP, the moment of the drop" >&2
    exit 2
fi
if [ -z "${BATTERY_DROP:-}" ] && { [ -n "${KEEPER_STOP:-}" ] || [ "${BATTERY_STEP:-}" = turnabout ]; }; then
    echo "[eval] KEEPER_STOP and BATTERY_STEP=turnabout need BATTERY_DROP: only a drop is scored for them" >&2
    exit 2
fi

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

# A run in which a survey station was skipped is kept, with its recorded
# decisions, to replay them (sim/decision_replay.py): such a skip is rare (2 of
# 160 scenario runs by 2026-12-01), and row_middle's far low ring, skipped once,
# could not be reproduced offline. Prints what the log says of it. Sets
# note[sc]. Stations a scene's trees stand in the way of, skipped every run
# (truth skipped_stations), are not counted; no scene names any since
# 2026-12-09 (driveway's two were the narrow open column's, not the trees').
# 跳过测绘站点的运行连同记录的决策一起保留，以便重放：这种情况很少见
# （到 2026-12-01 为止 160 次场景运行中 2 次），row_middle 远侧低圈被跳过的那一次
# 也无法离线复现。打印日志中相关的几行，并设置 note[sc]。场景里的树挡住、每次都会
# 跳过的站点（真值 skipped_stations）不算；2026-12-09 起没有场景需要（driveway 的两个
# 是窄竖直通道造成的，不是树）。
keep_if_skipped() {  # keep_if_skipped <scenario> <log dir>
    local sc=$1 log=$2 n expected
    n=$(grep -c '\[house\] skipping .* station' "$log/run_task.log" 2>/dev/null || true)
    expected=$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1])).get("skipped_stations", 0))' \
        "$log/truth.json" 2>/dev/null || echo 0)
    [ "${n:-0}" -gt "${expected:-0}" ] || return 0
    grep -E '\[house\] (no slope from|skipping .* station)' "$log/run_task.log" \
        | cut -c1-400 || true
    echo "$sc: $n survey station(s) skipped; replay: python3 sim/decision_replay.py $log -v" \
        >> "$OUT/KEEP"
    note[$sc]="${note[$sc]:-} ($n survey station(s) skipped: run kept for replay)"
}

# The VM's disk at times loses a completion and the kernel waits its whole I/O
# timeout (30 s) for it: "nvme ... timeout, completion polled". All that waits on
# the disk stops meanwhile; on 2026-12-07 the mission node stopped 30 s and PX4
# left offboard. Prints such lines since the scenario started, and sets note[sc].
disk_stalls() {  # disk_stalls <scenario> <start, s since the epoch>
    local sc=$1 n
    n=$(journalctl -k --since "@$2" --no-pager 2>/dev/null | grep -cE 'nvme.*timeout' || true)
    [ "${n:-0}" -gt 0 ] || return 0
    journalctl -k --since "@$2" --no-pager 2>/dev/null | grep -E 'nvme.*timeout' | cut -c1-200
    note[$sc]="${note[$sc]:-} (the disk stalled $n time(s): environment)"
}

# PAUSE_AT: pause Gazebo, and PX4 in lockstep with it, these many seconds after
# takeoff, PAUSE_FOR s each, as the virtual machine stalling does: the mission node,
# still running, hears nothing meanwhile (MissionConfig.lost_wait). The pauses are
# logged to pauses.txt.
world_control() {  # world_control <scenario> true|false
    gz service -s "/world/wukong_$1/control" --reqtype gz.msgs.WorldControl \
        --reptype gz.msgs.Boolean --timeout 5000 --req "pause: $2" > /dev/null
}
pause_sim() {  # pause_sim <scenario> <log dir>
    local sc=$1 log=$2 at up
    for _ in $(seq 1 900); do
        grep -q -- '-> running' "$log/run_task.log" 2>/dev/null && break
        sleep 1
    done
    up=$(date +%s)
    for at in $PAUSE_AT; do
        while [ $(( $(date +%s) - up )) -lt "$at" ]; do sleep 1; done
        world_control "$sc" true && echo "paused $(date +%s.%N)" >> "$log/pauses.txt"
        sleep "${PAUSE_FOR:-15}"
        world_control "$sc" false && echo "resumed $(date +%s.%N)" >> "$log/pauses.txt"
    done
}

# BATTERY_STEP: once the log has shown its patterns in order ('>>' between them), let
# the simulated charge fall fast until the drone says it turns for home (or 60 s),
# then at the flight's rate again. The times are logged to battery.txt. For turnabout
# sim/turnabout.py finds the moment: the leg's length and heading are no pattern.
step_battery() {  # step_battery <log dir>
    local log=$1 seen
    for _ in $(seq 1 3600); do
        if [ "$BATTERY_STEP" = turnabout ]; then
            seen=0
            python3 "$ROOT/sim/turnabout.py" "$log/run_task.log" 2> /dev/null && seen=1
        else
            seen=$(awk -v pats="$BATTERY_STEP" 'BEGIN { n = split(pats, p, ">>"); i = 1 }
                i <= n && $0 ~ p[i] { i++ } END { print (i > n) ? 1 : 0 }' \
                "$log/run_task.log" 2>/dev/null || echo 0)
        fi
        [ "$seen" = 1 ] && break
        sleep 0.5
    done
    [ "$seen" = 1 ] || return 0
    if [ -n "${BATTERY_DROP:-}" ]; then
        # 20% of a full charge a second, for as long as that much of it takes. Written
        # down as asked for; what fell is told by the readings (sim/fault_check.py).
        timeout 5 "$ROOT/scripts/px4cmd.sh" param set SIM_BAT_DRAIN 5 \
            > /dev/null 2>&1 && echo "drop $BATTERY_DROP $(date +%s.%N)" >> "$log/battery.txt"
        sleep "$(awk -v part="$BATTERY_DROP" 'BEGIN { print 5 * part }')"
        timeout 5 "$ROOT/scripts/px4cmd.sh" param set SIM_BAT_DRAIN "${BATTERY:-3600}" \
            > /dev/null 2>&1 && echo "as before $(date +%s.%N)" >> "$log/battery.txt"
        return 0
    fi
    timeout 5 "$ROOT/scripts/px4cmd.sh" param set SIM_BAT_DRAIN "${BATTERY_FAST:-150}" \
        > /dev/null 2>&1 && echo "fast $(date +%s.%N)" >> "$log/battery.txt"
    for _ in $(seq 1 600); do
        grep -q 'battery at .*way home' "$log/run_task.log" 2>/dev/null && break
        sleep 0.1
    done
    timeout 5 "$ROOT/scripts/px4cmd.sh" param set SIM_BAT_DRAIN "${BATTERY:-3600}" \
        > /dev/null 2>&1 && echo "as before $(date +%s.%N)" >> "$log/battery.txt"
}

start_sim() {  # start_sim <scenario> <log dir>: 0 once PX4 is up
    (SCENARIO="$1" HEADLESS=1 setsid "$ROOT/scripts/sim.sh" < /dev/null > "$2/sim.log" 2>&1 &)
    for _ in $(seq 1 180); do
        grep -q 'logger restarted' "$2/sim.log" 2>/dev/null && break
        grep -qE 'Aborted|already running' "$2/sim.log" 2>/dev/null && break
        sleep 1
    done
    grep -q 'logger restarted' "$2/sim.log" 2>/dev/null || return 1
    sleep 3
}
battery_stamp() {
    timeout 5 "$ROOT/scripts/px4cmd.sh" listener battery_status -n 1 2>/dev/null \
        | awk '/timestamp:/ { print $2; exit }'
}
battery_alive() {  # whether battery_status has a new timestamp after 2 s
    local a b
    a=$(battery_stamp); sleep 2; b=$(battery_stamp)
    [ -n "$b" ] && [ "$a" != "$b" ]
}

declare -A result note
for sc in "${scenarios[@]}"; do
    echo "[eval] === $sc ==="
    log="$OUT/$sc"
    mkdir -p "$log"
    # PX4 SITL's battery simulator at times stops before takeoff (docs/DEV_SETUP.md,
    # "Battery unhealthy"; 4 of 46 flights on 2026-12-20): the charge is then no longer
    # heard and the drone comes home for that. Start again, once, when its status
    # does not move.
    for try in 1 2; do
        start_sim "$sc" "$log" || break
        battery_alive && break
        echo "[eval] $sc: PX4's simulated battery does not publish; starting again"
        stop_sim
        mv "$log/sim.log" "$log/sim_battery_stopped.log"
    done
    if ! grep -q 'logger restarted' "$log/sim.log" 2>/dev/null; then
        echo "[eval] $sc: simulation did not start (see $log)"
        result[$sc]="sim failed"
        stop_sim
        continue
    fi
    # The truth this run is scored against, kept with it. 本次打分用的真值，与结果放在一起。
    cp "$ROOT/sim/generated/$sc/truth.json" "$log/truth.json"
    python3 "$ROOT/sim/truth_pose.py" "$log/truth_poses.jsonl" > "$log/truth_pose.log" 2>&1 &
    recorder=$!
    # How the machine stalled meanwhile, to tell its faults from the mission's.
    python3 "$ROOT/sim/system_sampler.py" "$log/system.jsonl" > "$log/system.log" 2>&1 &
    sampler=$!
    started=$(date +%s)
    pauser=
    if [ -n "${PAUSE_AT:-}" ]; then
        pause_sim "$sc" "$log" &
        pauser=$!
    fi
    if [ -n "${BATTERY_STEP:-}" ]; then
        step_battery "$log" &
        pauser="$pauser $!"
    fi
    ros2 run wukong_mission run_task "${flags[@]}" --scenario "$sc" --out "$log/mission" \
        "$INSTRUCTION" > "$log/run_task.log" 2>&1 || true
    kill -TERM "$recorder" "$sampler" $pauser 2>/dev/null || true
    wait "$recorder" "$sampler" $pauser 2>/dev/null || true
    disk_stalls "$sc" "$started"
    # PX4 SITL's battery simulator at times stops (docs/DEV_SETUP.md, "Battery
    # unhealthy"): the charge is no longer heard and the drone comes home for that.
    if grep -q 'Battery unhealthy' "$log/sim.log" 2>/dev/null; then
        note[$sc]="${note[$sc]:-} (PX4's simulated battery stopped: environment)"
    fi
    grep -E '^\[run_task\] (Needs|No |Could)' "$log/run_task.log" || true
    # Class A (SIM_MODEL=gz_x500_depth, no gimbal camera) is excused what only a view
    # from above shows. A 级（没有云台相机）可以不拍只能从上方拍到的段。
    class_a=()
    [ "${SIM_MODEL:-gz_x500_wukong}" = gz_x500_depth ] && class_a=(--class-a)
    if python3 "$ROOT/sim/evaluate.py" "$log/mission/report.json" "$log/truth.json" \
            --poses "$log/truth_poses.jsonl" "${class_a[@]}" > "$log/score.txt" 2>&1; then
        result[$sc]="PASS"
    else
        result[$sc]="FAIL"
    fi
    tail -1 "$log/score.txt"
    # A battery too small for the job: the flight is meant to end early, and passes by
    # the fault's own standard (sim/fault_check.py), not by a whole inspection.
    if [ -n "${BATTERY:-}${BATTERY_DROP:-}" ]; then
        fault=battery
        [ -n "${BATTERY_DROP:-}" ] && fault=drop
        how=()
        [ "${BATTERY_STEP:-}" = turnabout ] && how+=(--turnabout)
        [ -n "${KEEPER_STOP:-}" ] && how+=(--keeper-stop)
        if python3 "$ROOT/sim/fault_check.py" "$fault" "$log" "${how[@]}" > "$log/fault.txt" 2>&1; then
            result[$sc]="PASS"
        else
            result[$sc]="FAIL"
        fi
        note[$sc]="${note[$sc]:-} ($fault, battery of ${BATTERY:-3600} s: fault.txt)"
        cat "$log/fault.txt"
    fi
    # The target marked from above, if the flight did (HouseTask, outline.json): how
    # far from the truth, by the pose the drone believed and by its true pose.
    if [ -f "$log/mission/outline.json" ]; then
        python3 "$ROOT/sim/outline_check.py" "$sc" --flight "$log/mission" \
            --poses "$log/truth_poses.jsonl" > "$log/outline_score.txt" 2>&1 || true
        tail -1 "$log/outline_score.txt"
    fi
    keep_if_skipped "$sc" "$log"
    stop_sim
done

echo
echo "[eval] summary (details in $OUT):"
fail=0
for sc in "${scenarios[@]}"; do
    echo "  $sc: ${result[$sc]}${note[$sc]:-}"
    [ "${result[$sc]}" = PASS ] || fail=1
done
# Keep the newest runs only; mark a run worth keeping with a KEEP file.
# 只保留最近几次；值得长期保留的运行请在目录里放 KEEP 文件。
"$ROOT/scripts/clean_logs.sh" || true
exit $fail
