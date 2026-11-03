#!/usr/bin/env bash
# Collect per-tick diagnosis data for PIBT path-quality / livelock /
# rotation analysis. Four configurations x 3000 ticks at production-equivalent
# timing, tickdump binary (per-tick agent states incl. del/GO-STOP), seed fixed for
# cross-config comparability. Outputs preserved under results/diag/.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

# Host-global experiment mutex: concurrent suites have repeatedly
# contaminated wall-clock-budgeted measurements (three incidents on
# 2026-06-10). Client-side serialization failed every time; the host
# enforces it now. Waits up to 2h for the lock.
exec 9>/tmp/lorr_exp.lock
if ! flock -w 7200 9; then
    echo "ERROR: could not acquire /tmp/lorr_exp.lock" >&2
    exit 1
fi

OUT="$PROJECT_DIR/results/diag"
mkdir -p "$OUT"

run_cfg() {
    local name="$1" profile="$2" envs="$3"
    echo "==> [$(date +%H:%M:%S)] diag run: $name"
    local args=(--tickdump --problem random --ticks 3000 --seed 1 --no-compile)
    if [ "$profile" = "hd" ]; then args+=(--delay-profile high); fi
    if [ -n "$envs" ]; then
        # shellcheck disable=SC2086
        env $envs bash "$SCRIPT_DIR/bench.sh" "${args[@]}" < /dev/null > /dev/null 2>&1
    else
        bash "$SCRIPT_DIR/bench.sh" "${args[@]}" < /dev/null > /dev/null 2>&1
    fi
    mkdir -p "$OUT/$name"
    cp "$PROJECT_DIR"/results/latest/random*.json "$OUT/$name/" 2>/dev/null
    cp "$PROJECT_DIR"/results/latest/random*.log "$OUT/$name/" 2>/dev/null
    ls -la "$OUT/$name/"
}

# Build the tickdump binary once.
bash "$SCRIPT_DIR/bench.sh" --tickdump --compile-only < /dev/null

run_cfg std_full ""  ""
run_cfg std_norot "" "LORR_ROT_RANK=off"
run_cfg hd_full "hd" ""
run_cfg hd_noi3 "hd" "LORR_PLANNER_DELAY=off LORR_ROT_RANK=off"

echo "DIAG_COMPLETE"
