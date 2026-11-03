#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONDA_ENV="${CONDA_ENV:-vllm}"
SIM_TIME="${SIM_TIME:-1000}"
TREND_INTERVAL="${TREND_INTERVAL:-100}"
OUT_DIR="${OUT_DIR:-${ROOT_DIR}/validation_full_best_family_room_macro_${SIM_TIME}}"
BUILD="${BUILD:-1}"

mkdir -p "${OUT_DIR}"
cd "${ROOT_DIR}"

if [[ "${BUILD}" == "1" ]]; then
  echo "Building current C++ scheduler..."
  conda run -n "${CONDA_ENV}" cmake --build build -j
  echo
fi

samples=(
  "maze:small:maze-example_40:example_problems/maze.domain/maze-example_40.json"
  "room:small:room-example_150:example_problems/room.domain/room-example_150.json"
  "bos:mid:bos-example_600:example_problems/city.domain/bos-example_600.json"
  "random:mid:random-example_400:example_problems/random.domain/random-example_400.json"
  "fulfill:mid:fulfill-example_2500:example_problems/warehouse.domain/fulfill-example_2500.json"
  "orz:mid:orz-example_1800:example_problems/game.domain/orz-example_1800.json"
  "iron:large:iron-example_10000:example_problems/iron_harvest.domain/iron-example_10000.json"
)

variant="best_family_room_macro"
summary="${OUT_DIR}/summary_${SIM_TIME}.csv"
totals="${OUT_DIR}/totals_${SIM_TIME}.csv"
echo "variant,family,size,name,numTaskFinished,numPlannerErrors,numScheduleErrors,numEntryTimeouts,finished_500,finished_1000,calls,sched_ms_sum,sched_ms_max,candidate_pairs,assignments,bfs_runs,bfs_fallbacks,output_json,stats_csv,trend_file" > "${summary}"
echo "variant,total,finished_500,total_errors,planner_errors,schedule_errors,entry_timeouts,sched_ms_max,candidate_pairs,assignments,summary_csv" > "${totals}"

base_disable_env=(
  LORR_TARGET_CONGESTION_ANY_MAP=0
  LORR_FULFILL_SHORT_TASK_PRIORITY=0
  LORR_FULFILL_AISLE_CONGESTION=0
  LORR_FULFILL_REGION_FIRST=0
  LORR_FULFILL_STRUCTURAL_DIST=0
  LORR_FULFILL_HORIZONTAL_BIAS=0
  LORR_ROOM_DOORWAY_AWARE=0
  LORR_MAZE_CRITICAL_GROUPS=0
)

fulfill_skip4_soft_env=(
  LORR_TARGET_CONGESTION_ANY_MAP=0
  LORR_ROOM_DOORWAY_AWARE=0
  LORR_MAZE_CRITICAL_GROUPS=0
  LORR_FULFILL_SHORT_TASK_PRIORITY=1
  LORR_FULFILL_SHORT_STARTUP_ONLY=1
  LORR_FULFILL_SHORT_STARTUP_CALLS=4
  LORR_FULFILL_SHORT_INTERNAL_W=100
  LORR_FULFILL_SHORT_OVER_LIMIT=250
  LORR_FULFILL_SHORT_OVER_W=4
  LORR_FULFILL_SHORT_HARD_LIMIT=300
  LORR_FULFILL_SHORT_HARD_PENALTY=1000000
  LORR_FULFILL_AISLE_CONGESTION=1
  LORR_FULFILL_AISLE_SKIP_CALLS=1
  LORR_FULFILL_AISLE_REGION_WIDTH=48
  LORR_FULFILL_AISLE_LOAD_FREE=5
  LORR_FULFILL_AISLE_LOAD_W=8
  LORR_FULFILL_REGION_LOAD_FREE=18
  LORR_FULFILL_REGION_LOAD_W=2
  LORR_FULFILL_PORTAL_LOAD_FREE=3
  LORR_FULFILL_PORTAL_LOAD_W=12
  LORR_FULFILL_AISLE_HARD_CAP=14
  LORR_FULFILL_PORTAL_HARD_CAP=8
  LORR_FULFILL_HARD_CAP_SKIP_CALLS=4
  LORR_FULFILL_REGION_FIRST=0
  LORR_FULFILL_STRUCTURAL_DIST=0
  LORR_FULFILL_HORIZONTAL_BIAS=0
)

room_macro_hard_env=(
  LORR_TARGET_CONGESTION_ANY_MAP=0
  LORR_FULFILL_SHORT_TASK_PRIORITY=0
  LORR_FULFILL_AISLE_CONGESTION=0
  LORR_FULFILL_REGION_FIRST=0
  LORR_FULFILL_STRUCTURAL_DIST=0
  LORR_FULFILL_HORIZONTAL_BIAS=0
  LORR_MAZE_GROUP625=0
  LORR_MAZE_CRITICAL_GROUPS=0
  LORR_ROOM_DOORWAY_AWARE=1
  LORR_ROOM_MACRO_GRAPH=1
  LORR_ROOM_GRID_ROWS=4
  LORR_ROOM_GRID_COLS=4
  LORR_ROOM_DOOR_W=8
  LORR_ROOM_HOP_W=3
  LORR_ROOM_SAME_BONUS=6
  LORR_ROOM_RISK_CAP=100
  LORR_ROOM_RISK_THRESHOLD10=0
  LORR_ROOM_RECENT_W=0
  LORR_ROOM_HARD_WAIT_THRESHOLD=6
  LORR_ROOM_HARD_CURRENT_THRESHOLD=8
  LORR_ROOM_HARD_PENALTY=1000000
  LORR_ROOM_MACRO_AVOID_BLOCKED=1
)

maze_group625_env=(
  LORR_TARGET_CONGESTION_ANY_MAP=0
  LORR_FULFILL_SHORT_TASK_PRIORITY=0
  LORR_FULFILL_AISLE_CONGESTION=0
  LORR_FULFILL_REGION_FIRST=0
  LORR_FULFILL_STRUCTURAL_DIST=0
  LORR_FULFILL_HORIZONTAL_BIAS=0
  LORR_ROOM_DOORWAY_AWARE=0
  LORR_MAZE_GROUP625=1
  LORR_MAZE_GROUP625_WEIGHT=2
  LORR_MAZE_C625_GROUP_HALF_WIDTH=8
  LORR_MAZE_C625_GROUP_RECENT_W=1
  LORR_MAZE_RECENT_WAIT_DECAY10=8
  LORR_MAZE_CRITICAL_GROUPS=0
)

# Keep the previously useful target-congestion profile for Iron only.
iron_target_env=(
  LORR_TARGET_CONGESTION_ANY_MAP=1
  LORR_ROOM_DOORWAY_AWARE=0
  LORR_MAZE_GROUP625=0
  LORR_MAZE_CRITICAL_GROUPS=0
  LORR_FULFILL_SHORT_TASK_PRIORITY=0
  LORR_FULFILL_AISLE_CONGESTION=1
  LORR_FULFILL_AISLE_SKIP_CALLS=1
  LORR_FULFILL_AISLE_REGION_WIDTH=48
  LORR_FULFILL_AISLE_LOAD_FREE=5
  LORR_FULFILL_AISLE_LOAD_W=8
  LORR_FULFILL_REGION_LOAD_FREE=18
  LORR_FULFILL_REGION_LOAD_W=2
  LORR_FULFILL_PORTAL_LOAD_FREE=3
  LORR_FULFILL_PORTAL_LOAD_W=12
  LORR_FULFILL_AISLE_HARD_CAP=14
  LORR_FULFILL_PORTAL_HARD_CAP=8
  LORR_FULFILL_HARD_CAP_SKIP_CALLS=4
  LORR_FULFILL_REGION_FIRST=0
  LORR_FULFILL_STRUCTURAL_DIST=0
  LORR_FULFILL_HORIZONTAL_BIAS=0
)

select_env() {
  local family="$1"
  case "${family}" in
    fulfill)
      SELECTED_ENV=("${fulfill_skip4_soft_env[@]}")
      ;;
    room)
      SELECTED_ENV=("${room_macro_hard_env[@]}")
      ;;
    maze)
      SELECTED_ENV=("${maze_group625_env[@]}")
      ;;
    iron)
      SELECTED_ENV=("${iron_target_env[@]}")
      ;;
    *)
      SELECTED_ENV=("${base_disable_env[@]}")
      ;;
  esac
}

run_one() {
  local sample="$1"
  IFS=: read -r family size name input <<< "${sample}"
  select_env "${family}"

  local sample_dir="${OUT_DIR}/${variant}/${name}"
  mkdir -p "${sample_dir}"
  local output="${sample_dir}/${name}_${SIM_TIME}.json"
  local trend="${sample_dir}/${name}_${SIM_TIME}.trend"
  local stats="${sample_dir}/${name}_${SIM_TIME}.scheduler.csv"
  rm -f "${output}" "${trend}" "${stats}"

  echo "START ${variant} ${name}"
  echo "ENV ${SELECTED_ENV[*]}"

  env "${SELECTED_ENV[@]}" LORR_SCHEDULER_STATS_FILE="${stats}" \
    conda run -n "${CONDA_ENV}" "${ROOT_DIR}/build/lifelong" \
      --inputFile "${ROOT_DIR}/${input}" \
      -o "${output}" \
      --outputScreen 3 \
      --logDetailLevel 3 \
      --simulationTime "${SIM_TIME}" \
      --taskTrendFile "${trend}" \
      --taskTrendInterval "${TREND_INTERVAL}"

  python - "${variant}" "${family}" "${size}" "${name}" "${output}" "${stats}" "${trend}" "${summary}" <<'PY'
import csv
import json
import os
import sys

variant, family, size, name, output, stats_path, trend_path, summary_path = sys.argv[1:]
data = json.load(open(output))
tasks = int(data.get("numTaskFinished", 0))
trend_vals = {500: 0, 1000: tasks}
if os.path.exists(trend_path):
    with open(trend_path) as f:
        next(f, None)
        for line in f:
            parts = line.split()
            if len(parts) >= 2:
                tick = int(parts[0])
                if tick in trend_vals:
                    trend_vals[tick] = int(parts[1])

stats = dict(calls=0, sched_ms_sum=0, sched_ms_max=0,
             candidate_pairs=0, assignments=0, bfs_runs=0, bfs_fallbacks=0)
if os.path.exists(stats_path):
    with open(stats_path, newline="") as f:
        for row in csv.DictReader(f):
            stats["calls"] += 1
            ms = int(row.get("scheduler_ms") or 0)
            stats["sched_ms_sum"] += ms
            stats["sched_ms_max"] = max(stats["sched_ms_max"], ms)
            for key in ("candidate_pairs", "assignments", "bfs_runs", "bfs_fallbacks"):
                stats[key] += int(row.get(key) or 0)

planner = int(data.get("numPlannerErrors", 0))
schedule = int(data.get("numScheduleErrors", 0))
timeouts = int(data.get("numEntryTimeouts", 0))
errors = planner + schedule + timeouts
with open(summary_path, "a", newline="") as f:
    csv.writer(f).writerow([
        variant, family, size, name, tasks, planner, schedule, timeouts,
        trend_vals.get(500, 0), trend_vals.get(1000, tasks),
        stats["calls"], stats["sched_ms_sum"], stats["sched_ms_max"],
        stats["candidate_pairs"], stats["assignments"],
        stats["bfs_runs"], stats["bfs_fallbacks"],
        output, stats_path, trend_path,
    ])
print(
    f"DONE {name} tasks= {tasks} finished_500= {trend_vals.get(500, 0)} "
    f"errors= {errors} sched_ms_max= {stats['sched_ms_max']} "
    f"candidate_pairs= {stats['candidate_pairs']} assignments= {stats['assignments']}"
)
PY
  echo
}

for sample in "${samples[@]}"; do
  run_one "${sample}"
done

python - "${summary}" "${totals}" "${variant}" <<'PY'
import csv
import sys

summary, totals, variant = sys.argv[1:]
rows = list(csv.DictReader(open(summary, newline="")))
total = total500 = planner = schedule = timeouts = pairs = assigns = max_ms = 0
print(f"SUMMARY_CSV={summary}")
print(f"TOTALS_CSV={totals}")
print()
print(f"SIM_TIME=1000 {variant}")
print("| sample | tasks | finished_500 | errors | sched_ms_max | candidate_pairs | assignments |")
print("|---|---:|---:|---:|---:|---:|---:|")
for r in rows:
    err = int(r["numPlannerErrors"]) + int(r["numScheduleErrors"]) + int(r["numEntryTimeouts"])
    total += int(r["numTaskFinished"])
    total500 += int(r["finished_500"])
    planner += int(r["numPlannerErrors"])
    schedule += int(r["numScheduleErrors"])
    timeouts += int(r["numEntryTimeouts"])
    pairs += int(r["candidate_pairs"])
    assigns += int(r["assignments"])
    max_ms = max(max_ms, int(r["sched_ms_max"]))
    print(f"| {r['name']} | {r['numTaskFinished']} | {r['finished_500']} | {err} | {r['sched_ms_max']} | {r['candidate_pairs']} | {r['assignments']} |")
errors = planner + schedule + timeouts
print(f"| TOTAL | {total} | {total500} | {errors} | {max_ms} | {pairs} | {assigns} |")
with open(totals, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["variant", "total", "finished_500", "total_errors",
                     "planner_errors", "schedule_errors", "entry_timeouts",
                     "sched_ms_max", "candidate_pairs", "assignments", "summary_csv"])
    writer.writerow([variant, total, total500, errors, planner, schedule, timeouts,
                     max_ms, pairs, assigns, summary])
PY
