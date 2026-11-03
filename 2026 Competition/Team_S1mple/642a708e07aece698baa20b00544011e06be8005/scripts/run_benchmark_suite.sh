#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

CASES_FILE="${1:-./scripts/benchmark_public_cases.tsv}"
OUTPUT_ROOT="${2:-./local/benchmarks/manual_run}"
LOCAL_GPU_ID="${LORR_LOCAL_GPU_ID:-2}"
CLEAN_DEFAULT_MODE="${LORR_BENCH_CLEAN_DEFAULT:-0}"
ASSERT_CLEAN_DEFAULT="${LORR_BENCH_ASSERT_CLEAN_DEFAULT:-${CLEAN_DEFAULT_MODE}}"

case "${CLEAN_DEFAULT_MODE}" in
    1|true|TRUE|yes|YES|on|ON)
        CLEAN_DEFAULT_MODE=1
        ;;
    *)
        CLEAN_DEFAULT_MODE=0
        ;;
esac

case "${ASSERT_CLEAN_DEFAULT}" in
    1|true|TRUE|yes|YES|on|ON)
        ASSERT_CLEAN_DEFAULT=1
        ;;
    *)
        ASSERT_CLEAN_DEFAULT=0
        ;;
esac

mkdir -p "${OUTPUT_ROOT}"
cp "${CASES_FILE}" "${OUTPUT_ROOT}/cases.tsv"
{
    echo "before suite LORR env:"
    env | sort | awk -F= '/^LORR_/ {print}'
    echo "CUDA_VISIBLE_DEVICES=${CUDA_VISIBLE_DEVICES:-}"
} > "${OUTPUT_ROOT}/env.before.txt"

if [[ -z "${CUDA_VISIBLE_DEVICES:-}" ]]; then
    if [[ -n "${LORR_BENCH_DEFAULT_VISIBLE_GPU:-}" ]]; then
        export CUDA_VISIBLE_DEVICES="${LORR_BENCH_DEFAULT_VISIBLE_GPU}"
    else
        export CUDA_VISIBLE_DEVICES="${LOCAL_GPU_ID}"
    fi
fi

echo "Benchmark cases: ${CASES_FILE}"
echo "Output root: ${OUTPUT_ROOT}"
echo "CUDA_VISIBLE_DEVICES: ${CUDA_VISIBLE_DEVICES:-<unset>}"
echo "Clean-default mode: ${CLEAN_DEFAULT_MODE}"
echo "Clean-default assertions: ${ASSERT_CLEAN_DEFAULT}"

{
    echo "suite clean_default_mode=${CLEAN_DEFAULT_MODE}"
    echo "suite assert_clean_default=${ASSERT_CLEAN_DEFAULT}"
    echo "child scrub policy: when clean-default is enabled, run_benchmark_case.sh unsets all LORR_* before launching lifelong and re-enables only LORR_ENTRY_TIMING_STDOUT for diagnostics."
    echo "active suite LORR env:"
    env | sort | awk -F= '/^LORR_/ {print}'
    echo "CUDA_VISIBLE_DEVICES=${CUDA_VISIBLE_DEVICES:-}"
} > "${OUTPUT_ROOT}/env.active.txt"

while IFS=$'\t' read -r case_id input_file simulation_time note; do
    if [[ -z "${case_id}" ]] || [[ "${case_id}" == \#* ]]; then
        continue
    fi
    echo
    echo "Running case: ${case_id}"
    echo "Note: ${note:-<none>}"
    ./scripts/run_benchmark_case.sh "${case_id}" "${input_file}" "${simulation_time}" "${OUTPUT_ROOT}"
done < "${CASES_FILE}"

summary_args=()
if [[ "${ASSERT_CLEAN_DEFAULT}" == "1" ]]; then
    summary_args+=(--assert-clean-default)
fi
./scripts/summarize_benchmarks.py "${CASES_FILE}" "${OUTPUT_ROOT}" "${summary_args[@]}"

echo
echo "Benchmark suite complete."
echo "Summary CSV: ${OUTPUT_ROOT}/summary.csv"
echo "Summary MD: ${OUTPUT_ROOT}/summary.md"
