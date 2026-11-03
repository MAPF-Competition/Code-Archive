#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}"

SIM_TIME="${1:-1000}"
FLOW_CAP_MS="${2:-${LORR_ORZ_FLOW_BUDGET_CAP_MS:-840}}"
STAMP="${LORR_BENCH_STAMP:-$(date +%Y%m%d_%H%M%S)}"
OUTPUT_ROOT="${3:-local/benchmarks/orz_flowcap${FLOW_CAP_MS}_${SIM_TIME}_${STAMP}}"
BASELINE_ROOT="${4:-}"
MODE="${5:-${LORR_ORZ_FLOWCAP_MODE:-budget-only}}"
SKIP_COMPARISON=0

case "${BASELINE_ROOT}" in
    none|skip|-)
        BASELINE_ROOT=""
        SKIP_COMPARISON=1
        ;;
esac

case "${MODE}" in
    fixed)
        ADAPTIVE_ENABLE=0
        MODE_LABEL="fixed"
        ;;
    adaptive)
        ADAPTIVE_ENABLE=1
        MODE_LABEL="adaptive"
        ;;
    budget-only|flow-only|preserve-deadline)
        ADAPTIVE_ENABLE=0
        MODE_LABEL="budget-wrapper"
        ;;
    *)
        echo "usage: $0 [sim_time] [flow_cap_ms] [output_root] [clean_baseline_root|none] [fixed|adaptive|budget-only]" >&2
        exit 2
        ;;
esac

if [[ "${SKIP_COMPARISON}" == "0" && -z "${BASELINE_ROOT}" ]]; then
    BASELINE_ROOT="$(ls -dt "local/benchmarks/orz_clean_default_${SIM_TIME}_"* 2>/dev/null | head -1 || true)"
fi
if [[ "${SKIP_COMPARISON}" == "0" && -z "${BASELINE_ROOT}" && "${SIM_TIME}" == "5000" ]]; then
    BASELINE_ROOT="$(ls -dt local/benchmarks/official7_clean_default_5000_* 2>/dev/null | head -1 || true)"
fi

CASES_FILE="$(mktemp "/tmp/lorr_orz_flowcap_${FLOW_CAP_MS}_${SIM_TIME}.XXXXXX.tsv")"
trap 'rm -f "${CASES_FILE}"' EXIT
printf 'orz\texample_problems/game.domain/orz-example_1800.json\t%s\torz flowcap wrapper %sms %s\n' \
    "${SIM_TIME}" "${FLOW_CAP_MS}" "${MODE_LABEL}" > "${CASES_FILE}"

LORR_ORZ_FLOWCAP_PLANNER_ENABLE=1 \
LORR_ORZ_FLOW_BUDGET_CAP_MS="${FLOW_CAP_MS}" \
LORR_ORZ_FLOWCAP_ADAPTIVE_ENABLE="${ADAPTIVE_ENABLE}" \
LORR_BENCH_WALL_TIMEOUT_SEC="${LORR_BENCH_WALL_TIMEOUT_SEC:-600}" \
./scripts/run_benchmark_suite.sh "${CASES_FILE}" "${OUTPUT_ROOT}"

if [[ "${SKIP_COMPARISON}" == "0" && -n "${BASELINE_ROOT}" ]]; then
    python3 scripts/compare_benchmark_runs.py \
        --require-clean-default-baseline \
        "${CASES_FILE}" \
        "${BASELINE_ROOT}" \
        "${OUTPUT_ROOT}" \
        "${OUTPUT_ROOT}/compare_vs_clean"
elif [[ "${SKIP_COMPARISON}" == "1" ]]; then
    echo "Comparison skipped by request." >&2
else
    echo "No clean-default baseline found for sim time ${SIM_TIME}; skipped comparison." >&2
fi
