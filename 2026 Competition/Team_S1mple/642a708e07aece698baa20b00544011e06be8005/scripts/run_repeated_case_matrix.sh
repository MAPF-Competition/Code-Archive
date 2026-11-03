#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

SOURCE_CASES_FILE="${1:-./scripts/benchmark_public_cases.tsv}"
RUN_TAG="${2:-paris_brc_repeat_matrix}"
shift $(( $# >= 2 ? 2 : $# ))

DEFAULT_CASE_IDS=(
    "paris_1_256_250_s1000"
    "brc202d_500_s1000"
)

if (( $# > 0 )); then
    CASE_IDS=("$@")
else
    CASE_IDS=("${DEFAULT_CASE_IDS[@]}")
fi

HOST_REPEATS="${LORR_HOST_REPEATS:-3}"
CONTAINER_REPEATS="${LORR_CONTAINER_REPEATS:-1}"
RUN_HOST="${LORR_REPEAT_RUN_HOST:-1}"
RUN_CONTAINER="${LORR_REPEAT_RUN_CONTAINER:-1}"
OUTPUT_ROOT="./local/benchmarks/${RUN_TAG}"
FILTERED_CASES_FILE="${OUTPUT_ROOT}/cases.tsv"

mkdir -p "${OUTPUT_ROOT}"

python3 - "${SOURCE_CASES_FILE}" "${FILTERED_CASES_FILE}" "${CASE_IDS[@]}" <<'PY'
import sys
from pathlib import Path

source = Path(sys.argv[1])
target = Path(sys.argv[2])
selected = set(sys.argv[3:])

lines = source.read_text(encoding="utf-8").splitlines()
output_lines = []
seen = set()
for raw_line in lines:
    line = raw_line.strip()
    if not line:
        continue
    if line.startswith("#"):
        output_lines.append(raw_line)
        continue
    case_id = raw_line.split("\t", 1)[0]
    if case_id in selected:
        output_lines.append(raw_line)
        seen.add(case_id)

missing = sorted(selected - seen)
if missing:
    raise SystemExit(f"missing case ids in source cases file: {', '.join(missing)}")

target.write_text("\n".join(output_lines) + "\n", encoding="utf-8")
PY

echo "Repeated benchmark matrix"
echo "Source cases: ${SOURCE_CASES_FILE}"
echo "Filtered cases: ${FILTERED_CASES_FILE}"
echo "Run tag: ${RUN_TAG}"
echo "Host repeats: ${HOST_REPEATS}"
echo "Container repeats: ${CONTAINER_REPEATS}"
echo "Selected cases: ${CASE_IDS[*]}"
echo "Host GPU default: ${LORR_LOCAL_GPU_ID:-2}"
echo "Container-visible GPU default: ${LORR_CONTAINER_VISIBLE_GPU_ID:-0}"

if [[ "${RUN_HOST}" == "1" ]]; then
    for repeat_index in $(seq 1 "${HOST_REPEATS}"); do
        run_name="$(printf 'host_r%02d' "${repeat_index}")"
        run_dir="${OUTPUT_ROOT}/${run_name}"
        echo
        echo "== Running host repeat ${repeat_index}/${HOST_REPEATS}: ${run_name} =="
        ./scripts/run_benchmark_suite.sh "${FILTERED_CASES_FILE}" "${run_dir}"
    done
fi

if [[ "${RUN_CONTAINER}" == "1" ]]; then
    for repeat_index in $(seq 1 "${CONTAINER_REPEATS}"); do
        run_name="$(printf 'container_r%02d' "${repeat_index}")"
        temp_tag="${RUN_TAG}_${run_name}"
        temp_dir="./local/benchmarks/${temp_tag}"
        final_dir="${OUTPUT_ROOT}/${run_name}"
        echo
        echo "== Running container repeat ${repeat_index}/${CONTAINER_REPEATS}: ${run_name} =="
        ./scripts/run_container_benchmarks.sh "${FILTERED_CASES_FILE}" "${temp_tag}"
        rm -rf "${final_dir}"
        mv "${temp_dir}" "${final_dir}"
    done
fi

./scripts/summarize_repeated_benchmarks.py "${FILTERED_CASES_FILE}" "${OUTPUT_ROOT}"

echo
echo "Repeated benchmark matrix complete."
echo "Aggregate MD: ${OUTPUT_ROOT}/aggregate.md"
