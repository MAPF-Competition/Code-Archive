#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONDA_ENV="${CONDA_ENV:-vllm}"
SIM_TIME="${SIM_TIME:-1000}"
TREND_INTERVAL="${TREND_INTERVAL:-100}"
OUT_DIR="${OUT_DIR:-${ROOT_DIR}/validation_startup_bucket_direct_${SIM_TIME}}"
BUILD="${BUILD:-1}"
CONFIG_FILTER="${CONFIG_FILTER:-}"

mkdir -p "${OUT_DIR}"
cd "${ROOT_DIR}"

if [[ "${BUILD}" == "1" ]]; then
  echo "Building current C++ scheduler..."
  conda run -n "${CONDA_ENV}" cmake --build build -j
  echo
fi

inputs=(
  "small:maze-example_40:example_problems/maze.domain/maze-example_40.json"
  "small:room-example_150:example_problems/room.domain/room-example_150.json"
  "mid:bos-example_600:example_problems/city.domain/bos-example_600.json"
  "mid:random-example_400:example_problems/random.domain/random-example_400.json"
  "mid:fulfill-example_2500:example_problems/warehouse.domain/fulfill-example_2500.json"
  "mid:orz-example_1800:example_problems/game.domain/orz-example_1800.json"
  "large:iron-example_10000:example_problems/iron_harvest.domain/iron-example_10000.json"
)

variants=(
  "baseline_48719"
  "bucket_global_call1_r1_top4"
  "bucket_global_refill_call1_r1_top4"
  "bucket_global_call3_r1_top4"
  "bucket_global_refill_call3_r1_top4"
  "bucket_global_call1_r2_top8"
  "bucket_global_refill_call1_r2_top8"
  "bucket_global_call3_r2_top8"
  "bucket_global_refill_call3_r2_top8"
  "bucket_call1_r1_top4"
  "bucket_call3_r1_top4"
  "bucket_call3_r2_top8"
)

summary="${OUT_DIR}/summary_${SIM_TIME}.csv"
totals="${OUT_DIR}/startup_bucket_direct_totals_${SIM_TIME}.csv"
echo "variant,size,name,numTaskFinished,numPlannerErrors,numScheduleErrors,numEntryTimeouts,calls,sched_ms_sum,sched_ms_max,candidate_pairs,assignments,bfs_runs,bfs_fallbacks,output_json,stats_csv,trend_file" > "${summary}"
echo "variant,total,planner_errors,schedule_errors,entry_timeouts,sched_ms_max,candidate_pairs,assignments,bfs_runs,bfs_fallbacks,summary_csv" > "${totals}"

run_variant() {
  local variant="$1"
  shift || true

  if [[ -n "${CONFIG_FILTER}" && "${variant}" != *"${CONFIG_FILTER}"* ]]; then
    return 0
  fi

  local variant_dir="${OUT_DIR}/${variant}"
  mkdir -p "${variant_dir}"

  echo "===== CONFIG ${variant} ====="
  case "${variant}" in
    baseline_48719)
      echo "No overrides: original 48719 SYSU-style topK global pair sort."
      ;;
    bucket_global_call1_r1_top4)
      echo "First scheduler call only: bucket-local candidates, then global sort, radius=1, topM=4."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_CALLS=1 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=1 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=2 \
        LORR_STARTUP_BUCKET_TOPM=4 \
        LORR_STARTUP_BUCKET_MAX_TASKS=64
      ;;
    bucket_global_refill_call1_r1_top4)
      echo "First scheduler call only: bucket-local candidates, global sort, then bucket direct refill, radius=1, topM=4."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_REFILL_DIRECT=1 \
        LORR_STARTUP_BUCKET_CALLS=1 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=1 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=2 \
        LORR_STARTUP_BUCKET_TOPM=4 \
        LORR_STARTUP_BUCKET_MAX_TASKS=64
      ;;
    bucket_global_call3_r1_top4)
      echo "First 3 scheduler calls: bucket-local candidates, then global sort, radius=1, topM=4."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_CALLS=3 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=1 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=2 \
        LORR_STARTUP_BUCKET_TOPM=4 \
        LORR_STARTUP_BUCKET_MAX_TASKS=64
      ;;
    bucket_global_refill_call3_r1_top4)
      echo "First 3 scheduler calls: bucket-local candidates, global sort, then bucket direct refill, radius=1, topM=4."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_REFILL_DIRECT=1 \
        LORR_STARTUP_BUCKET_CALLS=3 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=1 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=2 \
        LORR_STARTUP_BUCKET_TOPM=4 \
        LORR_STARTUP_BUCKET_MAX_TASKS=64
      ;;
    bucket_global_call1_r2_top8)
      echo "First scheduler call only: wider bucket-local candidates, then global sort, radius=2, topM=8."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_CALLS=1 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=2 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=3 \
        LORR_STARTUP_BUCKET_TOPM=8 \
        LORR_STARTUP_BUCKET_MAX_TASKS=128
      ;;
    bucket_global_refill_call1_r2_top8)
      echo "First scheduler call only: wider bucket-local candidates, global sort, then bucket direct refill, radius=2, topM=8."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_REFILL_DIRECT=1 \
        LORR_STARTUP_BUCKET_CALLS=1 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=2 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=3 \
        LORR_STARTUP_BUCKET_TOPM=8 \
        LORR_STARTUP_BUCKET_MAX_TASKS=128
      ;;
    bucket_global_call3_r2_top8)
      echo "First 3 scheduler calls: wider bucket-local candidates, then global sort, radius=2, topM=8."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_CALLS=3 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=2 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=3 \
        LORR_STARTUP_BUCKET_TOPM=8 \
        LORR_STARTUP_BUCKET_MAX_TASKS=128
      ;;
    bucket_global_refill_call3_r2_top8)
      echo "First 3 scheduler calls: wider bucket-local candidates, global sort, then bucket direct refill, radius=2, topM=8."
      set -- \
        LORR_STARTUP_BUCKET_GLOBAL=1 \
        LORR_STARTUP_BUCKET_REFILL_DIRECT=1 \
        LORR_STARTUP_BUCKET_CALLS=3 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=2 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=3 \
        LORR_STARTUP_BUCKET_TOPM=8 \
        LORR_STARTUP_BUCKET_MAX_TASKS=128
      ;;
    bucket_call1_r1_top4)
      echo "First scheduler call only: bucket direct claim, radius=1, topM=4."
      set -- \
        LORR_STARTUP_BUCKET_CALLS=1 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=1 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=2 \
        LORR_STARTUP_BUCKET_TOPM=4 \
        LORR_STARTUP_BUCKET_MAX_TASKS=64
      ;;
    bucket_call3_r1_top4)
      echo "First 3 scheduler calls: bucket direct claim, radius=1, topM=4."
      set -- \
        LORR_STARTUP_BUCKET_CALLS=3 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=1 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=2 \
        LORR_STARTUP_BUCKET_TOPM=4 \
        LORR_STARTUP_BUCKET_MAX_TASKS=64
      ;;
    bucket_call3_r2_top8)
      echo "First 3 scheduler calls: wider bucket direct claim, radius=2, topM=8."
      set -- \
        LORR_STARTUP_BUCKET_CALLS=3 \
        LORR_STARTUP_BUCKET_SIZE=16 \
        LORR_STARTUP_BUCKET_RADIUS=2 \
        LORR_STARTUP_BUCKET_EXPAND_RADIUS=3 \
        LORR_STARTUP_BUCKET_TOPM=8 \
        LORR_STARTUP_BUCKET_MAX_TASKS=128
      ;;
    *)
      echo "Unknown variant: ${variant}" >&2
      return 1
      ;;
  esac
  echo "ENV ${*:-<none>}"

  for item in "${inputs[@]}"; do
    IFS=":" read -r size name input <<< "${item}"
    local output="${variant_dir}/${name}_${SIM_TIME}.json"
    local trend="${variant_dir}/${name}_${SIM_TIME}.trend"
    local stats="${variant_dir}/${name}_${SIM_TIME}.scheduler.csv"
    rm -f "${output}" "${trend}" "${stats}"

    echo "START ${variant} ${name}"
    env "$@" LORR_SCHEDULER_STATS_FILE="${stats}" \
      conda run -n "${CONDA_ENV}" ./build/lifelong \
        --inputFile "./${input}" \
        -o "${output}" \
        --outputScreen 3 \
        --logDetailLevel 3 \
        --simulationTime "${SIM_TIME}" \
        --taskTrendFile "${trend}" \
        --taskTrendInterval "${TREND_INTERVAL}"

    python - "${variant}" "${size}" "${name}" "${output}" "${stats}" "${trend}" "${summary}" <<'PY'
import csv
import json
import os
import sys

variant, size, name, output, stats_path, trend_path, summary_path = sys.argv[1:]
with open(output) as f:
    data = json.load(f)

totals = {
    "calls": 0,
    "sched_ms_sum": 0,
    "sched_ms_max": 0,
    "candidate_pairs": 0,
    "assignments": 0,
    "bfs_runs": 0,
    "bfs_fallbacks": 0,
}
if os.path.exists(stats_path):
    with open(stats_path, newline="") as f:
        for row in csv.DictReader(f):
            totals["calls"] += 1
            ms = int(row.get("scheduler_ms") or 0)
            totals["sched_ms_sum"] += ms
            totals["sched_ms_max"] = max(totals["sched_ms_max"], ms)
            for key in ("candidate_pairs", "assignments", "bfs_runs", "bfs_fallbacks"):
                totals[key] += int(row.get(key) or 0)

row = [
    variant,
    size,
    name,
    int(data.get("numTaskFinished", 0)),
    int(data.get("numPlannerErrors", 0)),
    int(data.get("numScheduleErrors", 0)),
    int(data.get("numEntryTimeouts", 0)),
    totals["calls"],
    totals["sched_ms_sum"],
    totals["sched_ms_max"],
    totals["candidate_pairs"],
    totals["assignments"],
    totals["bfs_runs"],
    totals["bfs_fallbacks"],
    output,
    stats_path,
    trend_path,
]
with open(summary_path, "a", newline="") as f:
    csv.writer(f).writerow(row)

print(
    "DONE", variant, name,
    "tasks=", row[3],
    "errors=", row[4] + row[5] + row[6],
    "calls=", row[7],
    "sched_ms_max=", row[9],
    "candidate_pairs=", row[10],
    "assignments=", row[11],
    "bfs_runs=", row[12],
    "bfs_fallbacks=", row[13],
)
PY
    echo
  done

  python - "${variant}" "${summary}" "${totals}" <<'PY'
import csv
import sys

variant, summary_path, totals_path = sys.argv[1:]
total = planner = schedule = timeout = 0
sched_ms_max = candidate_pairs = assignments = bfs_runs = bfs_fallbacks = 0
with open(summary_path, newline="") as f:
    for row in csv.DictReader(f):
        if row["variant"] != variant:
            continue
        total += int(row["numTaskFinished"])
        planner += int(row["numPlannerErrors"])
        schedule += int(row["numScheduleErrors"])
        timeout += int(row["numEntryTimeouts"])
        sched_ms_max = max(sched_ms_max, int(row["sched_ms_max"]))
        candidate_pairs += int(row["candidate_pairs"])
        assignments += int(row["assignments"])
        bfs_runs += int(row["bfs_runs"])
        bfs_fallbacks += int(row["bfs_fallbacks"])

with open(totals_path, "a", newline="") as f:
    csv.writer(f).writerow([
        variant,
        total,
        planner,
        schedule,
        timeout,
        sched_ms_max,
        candidate_pairs,
        assignments,
        bfs_runs,
        bfs_fallbacks,
        summary_path,
    ])

print(
    "TOTAL", variant,
    "tasks=", total,
    "errors=", planner + schedule + timeout,
    "sched_ms_max=", sched_ms_max,
    "candidate_pairs=", candidate_pairs,
    "assignments=", assignments,
    "bfs_runs=", bfs_runs,
    "bfs_fallbacks=", bfs_fallbacks,
)
PY
  echo "===== DONE ${variant} ====="
  echo
}

for variant in "${variants[@]}"; do
  run_variant "${variant}"
done

echo "TOTALS_CSV=${totals}"
python - "${totals}" <<'PY'
import csv
import sys

path = sys.argv[1]
with open(path, newline="") as f:
    rows = list(csv.DictReader(f))
rows.sort(key=lambda r: int(r["total"]), reverse=True)
print()
print("Top startup bucket configs:")
for row in rows:
    errors = int(row["planner_errors"]) + int(row["schedule_errors"]) + int(row["entry_timeouts"])
    print(
        row["variant"],
        "tasks=", row["total"],
        "errors=", errors,
        "sched_ms_max=", row["sched_ms_max"],
        "candidate_pairs=", row["candidate_pairs"],
        "assignments=", row["assignments"],
        "bfs_runs=", row["bfs_runs"],
        "bfs_fallbacks=", row["bfs_fallbacks"],
    )
PY
