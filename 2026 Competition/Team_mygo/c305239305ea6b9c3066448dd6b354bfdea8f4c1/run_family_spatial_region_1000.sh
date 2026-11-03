#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONDA_ENV="${CONDA_ENV:-vllm}"
SIM_TIME="${SIM_TIME:-1000}"
TREND_INTERVAL="${TREND_INTERVAL:-100}"
OUT_DIR="${OUT_DIR:-${ROOT_DIR}/validation_family_spatial_region_${SIM_TIME}}"
BUILD="${BUILD:-1}"
CONFIG_FILTER="${CONFIG_FILTER:-}"
MAP_FILTER="${MAP_FILTER:-}"
BASELINE_COMMIT="${BASELINE_COMMIT:-dd48ae5}"
BASELINE_DIR="${BASELINE_DIR:-$(dirname "${ROOT_DIR}")/lorr_baseline_${BASELINE_COMMIT}}"

mkdir -p "${OUT_DIR}"
cd "${ROOT_DIR}"

if [[ "${BUILD}" == "1" ]]; then
  echo "Building current C++ scheduler..."
  conda run -n "${CONDA_ENV}" cmake --build build -j
  echo
fi

ensure_baseline_worktree() {
  if [[ ! -e "${BASELINE_DIR}/.git" ]]; then
    echo "Creating strict baseline worktree at ${BASELINE_DIR} (${BASELINE_COMMIT})..."
    git worktree add --detach "${BASELINE_DIR}" "${BASELINE_COMMIT}"
  else
    local current
    current="$(git -C "${BASELINE_DIR}" rev-parse --short HEAD)"
    if [[ "${current}" != "${BASELINE_COMMIT}" ]]; then
      echo "Baseline worktree exists at ${BASELINE_DIR} but is ${current}; checking out ${BASELINE_COMMIT}..."
      git -C "${BASELINE_DIR}" checkout --detach "${BASELINE_COMMIT}"
    fi
  fi

  if [[ "${BUILD}" == "1" || ! -x "${BASELINE_DIR}/build/lifelong" ]]; then
    echo "Building strict baseline ${BASELINE_COMMIT}..."
    pushd "${BASELINE_DIR}" >/dev/null
    pybind11_dir="$(
      conda run -n "${CONDA_ENV}" python -m pybind11 --cmakedir 2>/dev/null ||
      python3 -m pybind11 --cmakedir 2>/dev/null ||
      python -m pybind11 --cmakedir 2>/dev/null ||
      true
    )"
    if [[ -n "${pybind11_dir}" ]]; then
      conda run -n "${CONDA_ENV}" cmake -B build ./ -DCMAKE_BUILD_TYPE=Release -Dpybind11_DIR="${pybind11_dir}"
    else
      conda run -n "${CONDA_ENV}" cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
    fi
    conda run -n "${CONDA_ENV}" cmake --build build -j
    popd >/dev/null
    echo
  fi
}

inputs=(
  "maze:small:maze-example_40:example_problems/maze.domain/maze-example_40.json"
  "room:small:room-example_150:example_problems/room.domain/room-example_150.json"
  "bos:mid:bos-example_600:example_problems/city.domain/bos-example_600.json"
  "random:mid:random-example_400:example_problems/random.domain/random-example_400.json"
  "fulfill:mid:fulfill-example_2500:example_problems/warehouse.domain/fulfill-example_2500.json"
  "orz:mid:orz-example_1800:example_problems/game.domain/orz-example_1800.json"
  "iron:large:iron-example_10000:example_problems/iron_harvest.domain/iron-example_10000.json"
)

variants=(
  "baseline_dd48ae5"
  "current_family_default"
  "hybrid_bucket_early_fulfill_base_iron_spatial"
  "safe_combined_region_light"
  "fulfill_region_medium"
  "iron_spatial_no_naive"
)

early_strong_env=(
  LORR_STARTUP_EARLY_FINISH=1
  LORR_STARTUP_EARLY_CALLS=3
  LORR_STARTUP_EARLY_WINDOW=500
  LORR_STARTUP_EARLY_BASE_BONUS=60
  LORR_STARTUP_EARLY_SLOPE_BONUS=180
  LORR_STARTUP_EARLY_MAX_BONUS=260
)

bucket_bos_orz_env=(
  LORR_STARTUP_BUCKET_GLOBAL=1
  LORR_STARTUP_BUCKET_CALLS=3
  LORR_STARTUP_BUCKET_SIZE=16
  LORR_STARTUP_BUCKET_RADIUS=1
  LORR_STARTUP_BUCKET_EXPAND_RADIUS=2
  LORR_STARTUP_BUCKET_TOPM=4
  LORR_STARTUP_BUCKET_MAX_TASKS=64
  LORR_STARTUP_EARLY_FINISH=1
  LORR_STARTUP_EARLY_CALLS=3
  LORR_STARTUP_EARLY_WINDOW=500
  LORR_STARTUP_EARLY_BASE_BONUS=40
  LORR_STARTUP_EARLY_SLOPE_BONUS=120
  LORR_STARTUP_EARLY_MAX_BONUS=180
)

fulfill_baseline_env=(
  LORR_STARTUP_EARLY_FINISH=0
  LORR_STARTUP_BUCKET_CALLS=0
  LORR_FULFILL_HORIZONTAL_BIAS=0
  LORR_FULFILL_REGION_GUIDE=0
)

region_light_env=(
  LORR_FULFILL_REGION_GUIDE=1
  LORR_FULFILL_REGION_WIDTH=48
  LORR_FULFILL_REGION_HEADING_W=2
  LORR_FULFILL_AISLE_HEADING_W=4
  LORR_FULFILL_CROSS_REGION_W=2
)

region_medium_env=(
  LORR_FULFILL_REGION_GUIDE=1
  LORR_FULFILL_REGION_WIDTH=48
  LORR_FULFILL_REGION_HEADING_W=4
  LORR_FULFILL_AISLE_HEADING_W=8
  LORR_FULFILL_CROSS_REGION_W=4
)

iron_spatial_env=(
  LORR_LARGE_BASELINE_FALLBACK=0
  LORR_INITIAL_BLOCK=48
  LORR_INITIAL_KEEP=2
  LORR_INITIAL_RADIUS=3
  LORR_INITIAL_BUCKET_SCAN=32
  LORR_LARGE_BLOCK=48
  LORR_LARGE_KEEP=8
  LORR_LARGE_RADIUS=3
  LORR_REFILL_BLOCK=48
  LORR_REFILL_KEEP=6
  LORR_REFILL_RADIUS=8
  LORR_REFILL_MIN_SEEN_MULT=5
)

summary="${OUT_DIR}/summary_${SIM_TIME}.csv"
totals="${OUT_DIR}/family_spatial_region_totals_${SIM_TIME}.csv"
echo "variant,family,size,name,numTaskFinished,numPlannerErrors,numScheduleErrors,numEntryTimeouts,finished_500,finished_1000,calls,sched_ms_sum,sched_ms_max,candidate_pairs,assignments,bfs_runs,bfs_fallbacks,large_initial_calls,large_calls,large_refill_calls,baseline_calls,large_initial_assignments,large_assignments,large_refill_assignments,baseline_assignments,output_json,stats_csv,trend_file" > "${summary}"
echo "variant,total,finished_500,finished_1000,planner_errors,schedule_errors,entry_timeouts,sched_ms_max,candidate_pairs,assignments,bfs_runs,bfs_fallbacks,baseline_calls,baseline_assignments,summary_csv" > "${totals}"

select_env() {
  local variant="$1"
  local family="$2"
  SELECTED_ENV=()
  case "${variant}" in
    baseline_dd48ae5)
      SELECTED_ENV=()
      ;;
    current_family_default)
      SELECTED_ENV=()
      ;;
    hybrid_bucket_early_fulfill_base_iron_spatial)
      SELECTED_ENV=()
      if [[ "${family}" == "bos" || "${family}" == "orz" ]]; then
        SELECTED_ENV+=("${bucket_bos_orz_env[@]}")
      elif [[ "${family}" == "fulfill" ]]; then
        SELECTED_ENV+=("${fulfill_baseline_env[@]}")
      elif [[ "${family}" == "iron" ]]; then
        SELECTED_ENV+=("${iron_spatial_env[@]}")
      else
        SELECTED_ENV+=("${early_strong_env[@]}")
      fi
      ;;
    safe_combined_region_light)
      SELECTED_ENV=()
      if [[ "${family}" == "fulfill" ]]; then
        SELECTED_ENV+=("${region_light_env[@]}")
      fi
      ;;
    fulfill_region_medium)
      SELECTED_ENV=()
      if [[ "${family}" == "fulfill" ]]; then
        SELECTED_ENV+=("${region_medium_env[@]}")
      fi
      ;;
    iron_spatial_no_naive)
      SELECTED_ENV=()
      if [[ "${family}" == "iron" ]]; then
        SELECTED_ENV+=("${iron_spatial_env[@]}")
      fi
      ;;
    *)
      echo "Unknown variant: ${variant}" >&2
      exit 1
      ;;
  esac
}

run_variant() {
  local variant="$1"
  if [[ -n "${CONFIG_FILTER}" && "${variant}" != *"${CONFIG_FILTER}"* ]]; then
    return 0
  fi

  local variant_dir="${OUT_DIR}/${variant}"
  mkdir -p "${variant_dir}"

  echo "===== CONFIG ${variant} ====="
  local run_root="${ROOT_DIR}"
  if [[ "${variant}" == "baseline_dd48ae5" ]]; then
    ensure_baseline_worktree
    run_root="${BASELINE_DIR}"
  fi

  for item in "${inputs[@]}"; do
    IFS=":" read -r family size name input <<< "${item}"
    if [[ -n "${MAP_FILTER}" && "${family}" != *"${MAP_FILTER}"* && "${name}" != *"${MAP_FILTER}"* ]]; then
      continue
    fi

    select_env "${variant}" "${family}"
    local output="${variant_dir}/${name}_${SIM_TIME}.json"
    local trend="${variant_dir}/${name}_${SIM_TIME}.trend"
    local stats="${variant_dir}/${name}_${SIM_TIME}.scheduler.csv"
    rm -f "${output}" "${trend}" "${stats}"

    echo "START ${variant} ${name}"
    echo "RUN_ROOT ${run_root}"
    echo "ENV ${SELECTED_ENV[*]:-<none>}"
    env "${SELECTED_ENV[@]}" LORR_SCHEDULER_STATS_FILE="${stats}" \
      conda run -n "${CONDA_ENV}" "${run_root}/build/lifelong" \
        --inputFile "${run_root}/${input}" \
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
with open(output) as f:
    data = json.load(f)

trend_vals = {500: 0, 1000: int(data.get("numTaskFinished", 0))}
if os.path.exists(trend_path):
    with open(trend_path) as f:
        next(f, None)
        for line in f:
            parts = line.split()
            if len(parts) >= 2:
                t = int(parts[0])
                if t in trend_vals:
                    trend_vals[t] = int(parts[1])

totals = {
    "calls": 0,
    "sched_ms_sum": 0,
    "sched_ms_max": 0,
    "candidate_pairs": 0,
    "assignments": 0,
    "bfs_runs": 0,
    "bfs_fallbacks": 0,
    "large_initial_calls": 0,
    "large_calls": 0,
    "large_refill_calls": 0,
    "baseline_calls": 0,
    "large_initial_assignments": 0,
    "large_assignments": 0,
    "large_refill_assignments": 0,
    "baseline_assignments": 0,
}
if os.path.exists(stats_path):
    with open(stats_path, newline="") as f:
        for row in csv.DictReader(f):
            totals["calls"] += 1
            ms = int(row.get("scheduler_ms") or 0)
            totals["sched_ms_sum"] += ms
            totals["sched_ms_max"] = max(totals["sched_ms_max"], ms)
            for key in totals:
                if key in ("calls", "sched_ms_sum", "sched_ms_max"):
                    continue
                totals[key] += int(row.get(key) or 0)

row = [
    variant,
    family,
    size,
    name,
    int(data.get("numTaskFinished", 0)),
    int(data.get("numPlannerErrors", 0)),
    int(data.get("numScheduleErrors", 0)),
    int(data.get("numEntryTimeouts", 0)),
    trend_vals[500],
    trend_vals[1000],
    totals["calls"],
    totals["sched_ms_sum"],
    totals["sched_ms_max"],
    totals["candidate_pairs"],
    totals["assignments"],
    totals["bfs_runs"],
    totals["bfs_fallbacks"],
    totals["large_initial_calls"],
    totals["large_calls"],
    totals["large_refill_calls"],
    totals["baseline_calls"],
    totals["large_initial_assignments"],
    totals["large_assignments"],
    totals["large_refill_assignments"],
    totals["baseline_assignments"],
    output,
    stats_path,
    trend_path,
]
with open(summary_path, "a", newline="") as f:
    csv.writer(f).writerow(row)

print(
    "DONE", variant, name,
    "tasks=", row[4],
    "finished_500=", row[8],
    "finished_1000=", row[9],
    "errors=", row[5] + row[6] + row[7],
    "sched_ms_max=", row[12],
    "candidate_pairs=", row[13],
    "assignments=", row[14],
    "baseline_calls=", row[20],
    "baseline_assignments=", row[24],
)
PY
    echo
  done

  python - "${variant}" "${summary}" "${totals}" <<'PY'
import csv
import sys

variant, summary_path, totals_path = sys.argv[1:]
keys = [
    "numTaskFinished", "finished_500", "finished_1000", "numPlannerErrors",
    "numScheduleErrors", "numEntryTimeouts", "candidate_pairs", "assignments",
    "bfs_runs", "bfs_fallbacks", "baseline_calls", "baseline_assignments"
]
sums = {k: 0 for k in keys}
sched_ms_max = 0
with open(summary_path, newline="") as f:
    for row in csv.DictReader(f):
        if row["variant"] != variant:
            continue
        for k in keys:
            sums[k] += int(row[k])
        sched_ms_max = max(sched_ms_max, int(row["sched_ms_max"]))

with open(totals_path, "a", newline="") as f:
    csv.writer(f).writerow([
        variant,
        sums["numTaskFinished"],
        sums["finished_500"],
        sums["finished_1000"],
        sums["numPlannerErrors"],
        sums["numScheduleErrors"],
        sums["numEntryTimeouts"],
        sched_ms_max,
        sums["candidate_pairs"],
        sums["assignments"],
        sums["bfs_runs"],
        sums["bfs_fallbacks"],
        sums["baseline_calls"],
        sums["baseline_assignments"],
        summary_path,
    ])

print(
    "TOTAL", variant,
    "tasks=", sums["numTaskFinished"],
    "finished_500=", sums["finished_500"],
    "finished_1000=", sums["finished_1000"],
    "errors=", sums["numPlannerErrors"] + sums["numScheduleErrors"] + sums["numEntryTimeouts"],
    "sched_ms_max=", sched_ms_max,
    "candidate_pairs=", sums["candidate_pairs"],
    "assignments=", sums["assignments"],
    "baseline_calls=", sums["baseline_calls"],
    "baseline_assignments=", sums["baseline_assignments"],
)
PY
  echo
}

for variant in "${variants[@]}"; do
  run_variant "${variant}"
done

echo "SUMMARY_CSV=${summary}"
echo "TOTALS_CSV=${totals}"
python - "${totals}" <<'PY'
import csv
import sys

path = sys.argv[1]
with open(path, newline="") as f:
    rows = list(csv.DictReader(f))
rows.sort(key=lambda r: (int(r["planner_errors"]) + int(r["schedule_errors"]) + int(r["entry_timeouts"]) != 0, -int(r["total"])))
print()
print("Top family spatial/region configs:")
for row in rows:
    errors = int(row["planner_errors"]) + int(row["schedule_errors"]) + int(row["entry_timeouts"])
    print(
        row["variant"],
        "tasks=", row["total"],
        "finished_500=", row["finished_500"],
        "finished_1000=", row["finished_1000"],
        "errors=", errors,
        "sched_ms_max=", row["sched_ms_max"],
        "candidate_pairs=", row["candidate_pairs"],
        "baseline_assignments=", row["baseline_assignments"],
    )
PY
