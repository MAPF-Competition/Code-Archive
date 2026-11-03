#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

CASES_FILE="${1:-./scripts/benchmark_official_default_cases.tsv}"
OUTPUT_ROOT="${2:-./local/benchmarks/clean_default_$(date +%Y%m%d_%H%M%S)}"

export LORR_BENCH_CLEAN_DEFAULT=1
export LORR_BENCH_ASSERT_CLEAN_DEFAULT=1
export LORR_BENCH_ENTRY_TIMING_STDOUT="${LORR_BENCH_ENTRY_TIMING_STDOUT:-1}"

echo "Clean-default benchmark"
echo "Cases file: ${CASES_FILE}"
echo "Output root: ${OUTPUT_ROOT}"
echo "Policy: scrub all LORR_* before launching lifelong; allow only LORR_ENTRY_TIMING_STDOUT for diagnostics."

./scripts/run_benchmark_suite.sh "${CASES_FILE}" "${OUTPUT_ROOT}"
