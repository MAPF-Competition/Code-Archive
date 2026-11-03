#!/usr/bin/env bash
# exec_bypass_param_space.sh -- PARAM-SPACE repro for the safe congestion-bypass
# (LORR_EXEC_BYPASS). Asserts ZERO invalid actions across the maxCounter values
# {1,3,4,10} that the 2026-06-11 production incident was never exercised on
# (submission 34e1bff ship-checked only random/maxCounter=3).
#
# WHY THIS EXISTS: the original I1 bypass (LORR_DELAY_AWARE) emitted
# [Invalid Actions] on all 11 eval instances because its TPG order mutation
# produced vertex/edge/swap conflicts on the untested maxCounter 3-10 space.
# maxCounter=1 in particular surfaced a TPG-desync the geometric gate alone did
# not catch (a thawing frozen head moving into a cell a bypass agent already
# occupied) -- this harness is the regression that proves both halves of the
# fix (action_check.h geometric gate + TPG front-promotion) hold across the
# whole space.
#
# Requires a built lifelong binary (build/lifelong). Run from the repo root:
#   bash tests/exec_bypass_param_space.sh
# Exits nonzero if ANY map/maxCounter/minComm arm emits an action/planner/
# scheduler error, or if bypass median throughput falls below the paired
# baseline by more than LORR_PARAM_MIN_RATIO. This is a no-drop SAFETY gate,
# not the significant-positive multi-seed A/B required before default-ON.
#
# Full iron_harvest/iron-example_10000.json is part of the default 7-map gate
# surface and requires a prod-like host. On a small dev machine, either run on
# the remote/prod host or pass a subset via LORR_PARAM_PROBLEMS.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

BIN="${LORR_LIFELONG_BIN:-./build/lifelong}"
PROBLEMS="${LORR_PARAM_PROBLEMS:-example_problems/random.domain/random-example_400.json example_problems/warehouse.domain/fulfill-example_2500.json example_problems/game.domain/orz-example_1800.json example_problems/maze.domain/maze-example_40.json example_problems/city.domain/bos-example_600.json example_problems/room.domain/room-example_150.json example_problems/iron_harvest.domain/iron-example_10000.json}"
TICKS="${LORR_PARAM_TICKS:-1000}"
MAXCOUNTERS="${LORR_PARAM_MAXCOUNTERS:-1 3 4 10}"
MIN_COMMS="${LORR_PARAM_MIN_COMMS:-100 300 1000}"
SEEDS="${LORR_PARAM_SEEDS:-1 2 3}"
MIN_RATIO="${LORR_PARAM_MIN_RATIO:-0.98}"

if [ ! -x "$BIN" ]; then
    echo "SKIP: lifelong binary not found at $BIN (build it: make -C build lifelong)" >&2
    exit 0
fi

echo "=== exec-bypass default-ON gate (maps, maxCounter {$MAXCOUNTERS}, minComm {$MIN_COMMS}, high-delay) ==="
echo "=== seeds {$SEEDS}, median no-drop ratio >= $MIN_RATIO (safety gate, not significance A/B) ==="
fail=0
tmp_instances=()

cleanup() {
    for f in "${tmp_instances[@]:-}"; do [ -n "$f" ] && rm -f "$f"; done
}
trap cleanup EXIT

host_mem_kb() {
    local kb=""
    if [ -r /proc/meminfo ]; then
        kb="$(grep MemTotal /proc/meminfo 2>/dev/null | awk '{print $2}')"
    fi
    if [ -z "$kb" ]; then
        kb="$(( $(sysctl -n hw.memsize 2>/dev/null || echo 0) / 1024 ))"
    fi
    echo "${kb:-0}"
}

if printf '%s\n' "$PROBLEMS" | grep -q 'iron_harvest.domain/iron-example_10000.json'; then
    mem_kb="$(host_mem_kb)"
    if [ "${LORR_PARAM_ALLOW_BIG:-0}" != "1" ] && [ "$mem_kb" -lt 48000000 ]; then
        echo "ERROR: full iron 10k is in the default 7-map gate and needs a prod-like >=48GB host." >&2
        echo "       This host reports $((mem_kb / 1024 / 1024))GB. Run remotely/prod-like, set LORR_PARAM_ALLOW_BIG=1," >&2
        echo "       or pass a dev subset via LORR_PARAM_PROBLEMS without iron-example_10000.json." >&2
        exit 1
    fi
fi

read_json_metrics() {
    python3 - "$1" <<'PY'
import json
import sys

try:
    with open(sys.argv[1]) as f:
        data = json.load(f)
except Exception:
    print("NA NA NA NA NA")
    raise SystemExit(0)

errors = data.get("errors", [])
if not isinstance(errors, list):
    errors = []
print(
    data.get("numTaskFinished", "NA"),
    data.get("numPlannerErrors", "NA"),
    data.get("numScheduleErrors", "NA"),
    data.get("numEntryTimeouts", 0),
    len(errors),
)
PY
}

run_arm() {
    local inst="$1"
    local min_comm="$2"
    local bypass="$3"
    local log="$4"
    local json_out="$5"
    local exit_status=0
    if LORR_EXEC_BYPASS="$bypass" "$BIN" --inputFile "$inst" \
            -o "$json_out" -s "$TICKS" -t "$min_comm" >"$log" 2>&1; then
        exit_status=0
    else
        exit_status=$?
    fi
    local warns
    warns="$(grep -ciE 'waits instead of|invalid action' "$log" || true)"
    local tasks perr serr entry_err action_err
    read -r tasks perr serr entry_err action_err < <(read_json_metrics "$json_out")
    printf "%s %s %s %s %s %s" \
        "$tasks" "$perr" "$serr" "$entry_err" "$action_err" "$exit_status:$warns"
}

median_value() {
    python3 - "$@" <<'PY'
import statistics
import sys

vals = [float(v) for v in sys.argv[1:] if v != "NA"]
if not vals:
    print("NA")
else:
    m = statistics.median(vals)
    print(int(m) if float(m).is_integer() else f"{m:.3f}")
PY
}

ratio_ok() {
    python3 - "$1" "$2" "$3" <<'PY'
import sys

base = sys.argv[1]
byp = sys.argv[2]
min_ratio = float(sys.argv[3])
if base == "NA" or byp == "NA":
    raise SystemExit(1)
base = float(base)
byp = float(byp)
if base <= 0:
    raise SystemExit(0 if byp >= base else 1)
raise SystemExit(0 if byp >= base * min_ratio else 1)
PY
}

for base in $PROBLEMS; do
    if [ ! -f "$base" ]; then
        echo "MISSING: input problem not found: $base" >&2
        fail=1
        continue
    fi
    domain_dir="$(dirname "$base")"
    stem="$(basename "$base" .json)"
    for mc in $MAXCOUNTERS; do
        for min_comm in $MIN_COMMS; do
            base_tasks_list=()
            byp_tasks_list=()
            arm_fail=0
            detail=""
            for seed in $SEEDS; do
                inst="$domain_dir/_pspace_bypass_${stem}_mc_${mc}_t_${min_comm}_seed_${seed}.json"
                tmp_instances+=("$inst")
                # Generate a maxCounter variant in a HIGH-delay regime so the
                # congestion bypass actually fires (pDelay=0.02, long freezes
                # 15-60) -- the regime where the original incident's order
                # mutation broke.
                python3 - "$base" "$inst" "$mc" "$seed" <<'PY'
import json, sys
base, out, mc, seed = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
d = json.load(open(base))
d["agentCounter"] = mc
dc = d.setdefault("delayConfig", {})
dc["seed"] = seed
dc["pDelay"] = 0.02
dc["minDelay"] = 15
dc["maxDelay"] = 60
dc["eventModel"] = "bernoulli"
dc["durationModel"] = "uniform"
json.dump(d, open(out, "w"))
PY

                base_log="$(mktemp)"
                base_json="$(mktemp)"
                byp_log="$(mktemp)"
                byp_json="$(mktemp)"
                read -r base_tasks base_perr base_serr base_entry base_action base_status \
                    < <(run_arm "$inst" "$min_comm" off "$base_log" "$base_json")
                read -r byp_tasks byp_perr byp_serr byp_entry byp_action byp_status \
                    < <(run_arm "$inst" "$min_comm" on "$byp_log" "$byp_json")

                base_exit="${base_status%%:*}"
                base_warns="${base_status#*:}"
                byp_exit="${byp_status%%:*}"
                byp_warns="${byp_status#*:}"
                if [ "$base_exit" != "0" ] || [ "$byp_exit" != "0" ] ||
                   [ "$base_warns" != "0" ] || [ "$byp_warns" != "0" ] ||
                   [ "$base_perr" != "0" ] || [ "$byp_perr" != "0" ] ||
                   [ "$base_serr" != "0" ] || [ "$byp_serr" != "0" ] ||
                   [ "$base_entry" != "0" ] || [ "$byp_entry" != "0" ] ||
                   [ "$base_action" != "0" ] || [ "$byp_action" != "0" ] ||
                   [ "$base_tasks" = "NA" ] || [ "$byp_tasks" = "NA" ]; then
                    arm_fail=1
                fi
                base_tasks_list+=("$base_tasks")
                byp_tasks_list+=("$byp_tasks")
                detail="${detail} seed=${seed}:${base_tasks}/${byp_tasks}(p=${base_perr}/${byp_perr},s=${base_serr}/${byp_serr},e=${base_entry}/${byp_entry},a=${base_action}/${byp_action},w=${base_warns}/${byp_warns})"
                rm -f "$base_log" "$base_json" "$byp_log" "$byp_json"
            done

            base_med="$(median_value "${base_tasks_list[@]}")"
            byp_med="$(median_value "${byp_tasks_list[@]}")"
            status="OK"
            if [ "$arm_fail" -ne 0 ]; then
                status="FAIL"
                fail=1
            elif ! ratio_ok "$base_med" "$byp_med" "$MIN_RATIO"; then
                status="FAIL"
                fail=1
            fi

            printf "  %-24s maxCounter=%-2s minComm=%-4s : base_med=%-6s bypass_med=%-6s min_ratio=%s [%s]%s\n" \
                "$stem" "$mc" "$min_comm" "$base_med" "$byp_med" "$MIN_RATIO" "$status" "$detail"
        done
    done
done

if [ "$fail" -ne 0 ]; then
    echo "PARAM-SPACE FAIL: bypass default-ON gate rejected this binary "\
"(invalid action/error/throughput regression). Ship-blocked." >&2
    exit 1
fi
echo "exec-bypass param-space: OK (0 errors and median no-drop across safety gate)"
