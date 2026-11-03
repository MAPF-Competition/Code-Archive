#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

CASE_ID="${1:?usage: run_benchmark_case.sh <case_id> <input_file> <simulation_time> <output_root>}"
INPUT_FILE="${2:?usage: run_benchmark_case.sh <case_id> <input_file> <simulation_time> <output_root>}"
SIM_TIME="${3:?usage: run_benchmark_case.sh <case_id> <input_file> <simulation_time> <output_root>}"
OUTPUT_ROOT="${4:?usage: run_benchmark_case.sh <case_id> <input_file> <simulation_time> <output_root>}"

mkdir -p "${OUTPUT_ROOT}/json" "${OUTPUT_ROOT}/logs" "${OUTPUT_ROOT}/meta" "${OUTPUT_ROOT}/raw" "${OUTPUT_ROOT}/traces"
mkdir -p local/preprocessed

OUTPUT_JSON="${OUTPUT_ROOT}/json/${CASE_ID}.json"
LOG_FILE="${OUTPUT_ROOT}/logs/${CASE_ID}.stdout.log"
TIME_FILE="${OUTPUT_ROOT}/raw/${CASE_ID}.time.txt"
META_JSON="${OUTPUT_ROOT}/meta/${CASE_ID}.meta.json"
TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.short_horizon_subset_primary.trace.log"
LOCAL_CLUSTER_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.local_cluster_pair.trace.log"
CITY_STRICT_BRIDGE_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.city_strict_bridge.trace.log"
OPEN_STRUCTURED_REPAIR_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.open_structured_repair.trace.log"
PROPOSAL_ARBITRATION_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.proposal_arbitration.trace.log"
LIFECYCLE_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.planner_lifecycle.trace.log"
BOUNDED_FRONTIER_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.huge_bounded_frontier.trace.log"
BOUNDED_STEP_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.huge_bounded_step.trace.log"
BOUNDED_PLAN_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.huge_bounded_plan.trace.log"
EXECUTOR_BOUNDARY_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.executor_boundary.trace.log"
ENTRY_BOUNDARY_TRACE_FILE="${OUTPUT_ROOT}/traces/${CASE_ID}.entry_boundary.trace.log"
FILE_STORAGE_PATH="${LORR_BENCH_FILE_STORAGE_PATH:-./local/preprocessed}"
OUTPUT_SCREEN="${LORR_BENCH_OUTPUT_SCREEN:-1}"
WALL_TIMEOUT_SEC="${LORR_BENCH_WALL_TIMEOUT_SEC:-0}"
MEMORY_LIMIT_GIB="${LORR_BENCH_MEMORY_LIMIT_GIB:-${LORR_OFFICIAL_MEMORY_LIMIT_GIB:-128}}"
MEMORY_POLL_INTERVAL_SEC="${LORR_BENCH_MEMORY_POLL_INTERVAL_SEC:-0.25}"
ENTRY_TIMING_STDOUT="${LORR_BENCH_ENTRY_TIMING_STDOUT:-1}"
CLEAN_DEFAULT_MODE="${LORR_BENCH_CLEAN_DEFAULT:-0}"
IRON_RHYTHM_FAIL_ON_FLOOR="${LORR_BENCH_FAIL_ON_IRON_RHYTHM_FLOOR:-0}"
IRON_RHYTHM_FLOOR_0_1000="${LORR_BENCH_IRON_RHYTHM_FLOOR_0_1000:-2500}"
IRON_RHYTHM_FLOOR_1000_2000="${LORR_BENCH_IRON_RHYTHM_FLOOR_1000_2000:-550}"
IRON_RHYTHM_FLOOR_2000_3000="${LORR_BENCH_IRON_RHYTHM_FLOOR_2000_3000:-}"
IRON_RHYTHM_FLOOR_3000_4000="${LORR_BENCH_IRON_RHYTHM_FLOOR_3000_4000:-}"
IRON_RHYTHM_FLOOR_4000_5000="${LORR_BENCH_IRON_RHYTHM_FLOOR_4000_5000:-}"
IRON_RHYTHM_FAIL_ON_TOTAL_FLOOR="${LORR_BENCH_FAIL_ON_IRON_RHYTHM_TOTAL_FLOOR:-0}"
IRON_RHYTHM_TOTAL_ASSIGNED_FLOOR="${LORR_BENCH_IRON_RHYTHM_TOTAL_ASSIGNED_FLOOR:--1}"
IRON_RHYTHM_TOTAL_KEPT_FLOOR="${LORR_BENCH_IRON_RHYTHM_TOTAL_KEPT_FLOOR:--1}"
TASK_FINISHED_FAIL_ON_FLOOR="${LORR_BENCH_FAIL_ON_TASK_FINISHED_FLOOR:-0}"
TASK_FINISHED_FLOOR="${LORR_BENCH_TASK_FINISHED_FLOOR:--1}"
CLEAN_DEFAULT_PRESERVE_PREFIXES=(
    "LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_"
    "LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_"
    "LORR_IRON_AGENT_COUPLED_COMPLETION_"
    "LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_"
    "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_"
    "LORR_IRON_TASK_HANDOFF_DIAGNOSTICS_"
)
declare -A CLEAN_DEFAULT_PRESERVED_LORR_ENV=()

case "${CLEAN_DEFAULT_MODE}" in
    1|true|TRUE|yes|YES|on|ON)
        CLEAN_DEFAULT_MODE=1
        ;;
    *)
        CLEAN_DEFAULT_MODE=0
        ;;
esac

if [[ "${CLEAN_DEFAULT_MODE}" == "1" ]]; then
    for name in ${!LORR_@}; do
        for prefix in "${CLEAN_DEFAULT_PRESERVE_PREFIXES[@]}"; do
            if [[ "${name}" == "${prefix}"* ]]; then
                CLEAN_DEFAULT_PRESERVED_LORR_ENV["${name}"]="${!name}"
                break
            fi
        done
    done
    for name in ${!LORR_@}; do
        unset "${name}"
    done
    for name in "${!CLEAN_DEFAULT_PRESERVED_LORR_ENV[@]}"; do
        export "${name}=${CLEAN_DEFAULT_PRESERVED_LORR_ENV[${name}]}"
    done
fi
export LORR_ENTRY_TIMING_STDOUT="${ENTRY_TIMING_STDOUT}"

ACTIVE_LORR_ENV_FILE="${OUTPUT_ROOT}/raw/${CASE_ID}.active_lorr_env.txt"
{
    if [[ "${CLEAN_DEFAULT_MODE}" == "1" ]]; then
        echo "mode=clean_default"
        echo "scrub=all_LORR_env_before_lifelong"
        echo "allowed_lorr_env=LORR_ENTRY_TIMING_STDOUT,LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_*,LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_*,LORR_IRON_AGENT_COUPLED_COMPLETION_*,LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_*,LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_*,LORR_IRON_TASK_HANDOFF_DIAGNOSTICS_*"
    else
        echo "mode=standard"
        echo "scrub=none"
    fi
    echo "memory_limit_gib=${MEMORY_LIMIT_GIB}"
    echo "memory_poll_interval_sec=${MEMORY_POLL_INTERVAL_SEC}"
    env | sort | awk -F= '/^LORR_/ {print}'
} > "${ACTIVE_LORR_ENV_FILE}"

cmd=(
    ./build/lifelong
    --inputFile "${INPUT_FILE}"
    --output "${OUTPUT_JSON}"
    --prettyPrintJson true
    --outputScreen "${OUTPUT_SCREEN}"
    --fileStoragePath "${FILE_STORAGE_PATH}"
    --simulationTime "${SIM_TIME}"
)

echo "== ${CASE_ID} =="
echo "Input file: ${INPUT_FILE}"
echo "Simulation time: ${SIM_TIME}"
echo "CUDA_VISIBLE_DEVICES: ${CUDA_VISIBLE_DEVICES:-<unset>}"
echo "Clean-default scrub: ${CLEAN_DEFAULT_MODE}"
echo "Memory limit GiB: ${MEMORY_LIMIT_GIB}"
echo "Output JSON: ${OUTPUT_JSON}"
echo "Log file: ${LOG_FILE}"

rm -f "${OUTPUT_JSON}" "${LOG_FILE}" "${TIME_FILE}" "${META_JSON}" \
    "${TRACE_FILE}" "${LOCAL_CLUSTER_TRACE_FILE}" \
    "${CITY_STRICT_BRIDGE_TRACE_FILE}" "${OPEN_STRUCTURED_REPAIR_TRACE_FILE}" \
    "${PROPOSAL_ARBITRATION_TRACE_FILE}" "${LIFECYCLE_TRACE_FILE}" \
    "${BOUNDED_FRONTIER_TRACE_FILE}" "${BOUNDED_STEP_TRACE_FILE}" \
    "${BOUNDED_PLAN_TRACE_FILE}" "${EXECUTOR_BOUNDARY_TRACE_FILE}" \
    "${ENTRY_BOUNDARY_TRACE_FILE}"

set +e
python3 scripts/run_with_resource_limits.py \
    --timeout-sec "${WALL_TIMEOUT_SEC}" \
    --memory-limit-gib "${MEMORY_LIMIT_GIB}" \
    --poll-interval-sec "${MEMORY_POLL_INTERVAL_SEC}" \
    --log-file "${LOG_FILE}" \
    --time-file "${TIME_FILE}" \
    -- "${cmd[@]}"
exit_code=$?
set -e

if [[ -f "${LOG_FILE}" ]]; then
    grep '^\[LORR_SHORT_HORIZON_SUBSET_PRIMARY_TRACE\]' "${LOG_FILE}" > "${TRACE_FILE}" || true
    if [[ ! -s "${TRACE_FILE}" ]]; then
        rm -f "${TRACE_FILE}"
    fi
    grep '^\[LORR_LOCAL_CLUSTER_PAIR_TRACE\]' "${LOG_FILE}" > "${LOCAL_CLUSTER_TRACE_FILE}" || true
    if [[ ! -s "${LOCAL_CLUSTER_TRACE_FILE}" ]]; then
        rm -f "${LOCAL_CLUSTER_TRACE_FILE}"
    fi
    grep '^\[LORR_CITY_STRICT_BRIDGE_TRACE\]' "${LOG_FILE}" > "${CITY_STRICT_BRIDGE_TRACE_FILE}" || true
    if [[ ! -s "${CITY_STRICT_BRIDGE_TRACE_FILE}" ]]; then
        rm -f "${CITY_STRICT_BRIDGE_TRACE_FILE}"
    fi
    grep '^\[LORR_OPEN_STRUCTURED_REPAIR_TRACE\]' "${LOG_FILE}" > "${OPEN_STRUCTURED_REPAIR_TRACE_FILE}" || true
    if [[ ! -s "${OPEN_STRUCTURED_REPAIR_TRACE_FILE}" ]]; then
        rm -f "${OPEN_STRUCTURED_REPAIR_TRACE_FILE}"
    fi
    grep '^\[LORR_PROPOSAL_ARBITRATION\]' "${LOG_FILE}" > "${PROPOSAL_ARBITRATION_TRACE_FILE}" || true
    if [[ ! -s "${PROPOSAL_ARBITRATION_TRACE_FILE}" ]]; then
        rm -f "${PROPOSAL_ARBITRATION_TRACE_FILE}"
    fi
    grep '^\[LORR_PLANNER_LIFECYCLE_TRACE\]' "${LOG_FILE}" > "${LIFECYCLE_TRACE_FILE}" || true
    if [[ ! -s "${LIFECYCLE_TRACE_FILE}" ]]; then
        rm -f "${LIFECYCLE_TRACE_FILE}"
    fi
    grep '^\[LORR_HUGE_BOUNDED_FRONTIER_TRACE\]' "${LOG_FILE}" > "${BOUNDED_FRONTIER_TRACE_FILE}" || true
    if [[ ! -s "${BOUNDED_FRONTIER_TRACE_FILE}" ]]; then
        rm -f "${BOUNDED_FRONTIER_TRACE_FILE}"
    fi
    grep '^\[LORR_HUGE_BOUNDED_STEP_TRACE\]' "${LOG_FILE}" > "${BOUNDED_STEP_TRACE_FILE}" || true
    if [[ ! -s "${BOUNDED_STEP_TRACE_FILE}" ]]; then
        rm -f "${BOUNDED_STEP_TRACE_FILE}"
    fi
    grep '^\[LORR_HUGE_BOUNDED_PLAN_TRACE\]' "${LOG_FILE}" > "${BOUNDED_PLAN_TRACE_FILE}" || true
    if [[ ! -s "${BOUNDED_PLAN_TRACE_FILE}" ]]; then
        rm -f "${BOUNDED_PLAN_TRACE_FILE}"
    fi
    grep '^\[LORR_EXECUTOR_BOUNDARY_TRACE\]' "${LOG_FILE}" > "${EXECUTOR_BOUNDARY_TRACE_FILE}" || true
    if [[ ! -s "${EXECUTOR_BOUNDARY_TRACE_FILE}" ]]; then
        rm -f "${EXECUTOR_BOUNDARY_TRACE_FILE}"
    fi
    grep '^\[LORR_ENTRY_BOUNDARY_TRACE\]' "${LOG_FILE}" > "${ENTRY_BOUNDARY_TRACE_FILE}" || true
    if [[ ! -s "${ENTRY_BOUNDARY_TRACE_FILE}" ]]; then
        rm -f "${ENTRY_BOUNDARY_TRACE_FILE}"
    fi
fi

EXIT_CODE="${exit_code}" \
CASE_ID="${CASE_ID}" \
INPUT_FILE="${INPUT_FILE}" \
SIM_TIME="${SIM_TIME}" \
CLEAN_DEFAULT_MODE="${CLEAN_DEFAULT_MODE}" \
OUTPUT_JSON="${OUTPUT_JSON}" \
LOG_FILE="${LOG_FILE}" \
TIME_FILE="${TIME_FILE}" \
META_JSON="${META_JSON}" \
ACTIVE_LORR_ENV_FILE="${ACTIVE_LORR_ENV_FILE}" \
TRACE_FILE="${TRACE_FILE}" \
LOCAL_CLUSTER_TRACE_FILE="${LOCAL_CLUSTER_TRACE_FILE}" \
CITY_STRICT_BRIDGE_TRACE_FILE="${CITY_STRICT_BRIDGE_TRACE_FILE}" \
OPEN_STRUCTURED_REPAIR_TRACE_FILE="${OPEN_STRUCTURED_REPAIR_TRACE_FILE}" \
PROPOSAL_ARBITRATION_TRACE_FILE="${PROPOSAL_ARBITRATION_TRACE_FILE}" \
LIFECYCLE_TRACE_FILE="${LIFECYCLE_TRACE_FILE}" \
BOUNDED_PLAN_TRACE_FILE="${BOUNDED_PLAN_TRACE_FILE}" \
EXECUTOR_BOUNDARY_TRACE_FILE="${EXECUTOR_BOUNDARY_TRACE_FILE}" \
ENTRY_BOUNDARY_TRACE_FILE="${ENTRY_BOUNDARY_TRACE_FILE}" \
CUDA_VISIBLE_VALUE="${CUDA_VISIBLE_DEVICES:-}" \
MEMORY_LIMIT_GIB_VALUE="${MEMORY_LIMIT_GIB}" \
IRON_RHYTHM_FAIL_ON_FLOOR_VALUE="${IRON_RHYTHM_FAIL_ON_FLOOR}" \
IRON_RHYTHM_FLOOR_0_1000_VALUE="${IRON_RHYTHM_FLOOR_0_1000}" \
IRON_RHYTHM_FLOOR_1000_2000_VALUE="${IRON_RHYTHM_FLOOR_1000_2000}" \
IRON_RHYTHM_FLOOR_2000_3000_VALUE="${IRON_RHYTHM_FLOOR_2000_3000}" \
IRON_RHYTHM_FLOOR_3000_4000_VALUE="${IRON_RHYTHM_FLOOR_3000_4000}" \
IRON_RHYTHM_FLOOR_4000_5000_VALUE="${IRON_RHYTHM_FLOOR_4000_5000}" \
IRON_RHYTHM_FAIL_ON_TOTAL_FLOOR_VALUE="${IRON_RHYTHM_FAIL_ON_TOTAL_FLOOR}" \
IRON_RHYTHM_TOTAL_ASSIGNED_FLOOR_VALUE="${IRON_RHYTHM_TOTAL_ASSIGNED_FLOOR}" \
IRON_RHYTHM_TOTAL_KEPT_FLOOR_VALUE="${IRON_RHYTHM_TOTAL_KEPT_FLOOR}" \
TASK_FINISHED_FAIL_ON_FLOOR_VALUE="${TASK_FINISHED_FAIL_ON_FLOOR}" \
TASK_FINISHED_FLOOR_VALUE="${TASK_FINISHED_FLOOR}" \
python3 - <<'PY'
import collections
import json
import math
import os
import re
from pathlib import Path

exit_code = int(os.environ["EXIT_CODE"])
case_id = os.environ["CASE_ID"]
input_file = os.environ["INPUT_FILE"]
sim_time = int(os.environ["SIM_TIME"])
clean_default_mode = os.environ["CLEAN_DEFAULT_MODE"] == "1"
output_json = Path(os.environ["OUTPUT_JSON"])
log_file = Path(os.environ["LOG_FILE"])
time_file = Path(os.environ["TIME_FILE"])
meta_json = Path(os.environ["META_JSON"])
active_lorr_env_file = Path(os.environ["ACTIVE_LORR_ENV_FILE"])
trace_file = Path(os.environ["TRACE_FILE"])
local_cluster_trace_file = Path(os.environ["LOCAL_CLUSTER_TRACE_FILE"])
city_strict_bridge_trace_file = Path(os.environ["CITY_STRICT_BRIDGE_TRACE_FILE"])
open_structured_repair_trace_file = Path(os.environ["OPEN_STRUCTURED_REPAIR_TRACE_FILE"])
proposal_arbitration_trace_file = Path(os.environ["PROPOSAL_ARBITRATION_TRACE_FILE"])
lifecycle_trace_file = Path(os.environ["LIFECYCLE_TRACE_FILE"])
bounded_plan_trace_file = Path(os.environ["BOUNDED_PLAN_TRACE_FILE"])
executor_boundary_trace_file = Path(os.environ["EXECUTOR_BOUNDARY_TRACE_FILE"])
entry_boundary_trace_file = Path(os.environ["ENTRY_BOUNDARY_TRACE_FILE"])
cuda_visible = os.environ["CUDA_VISIBLE_VALUE"]
memory_limit_gib_value = os.environ["MEMORY_LIMIT_GIB_VALUE"]
active_lorr_env = {
    key: os.environ[key]
    for key in sorted(os.environ)
    if key.startswith("LORR_")
}

def env_flag(name: str, default: bool = False) -> bool:
    value = os.environ.get(name)
    if value is None:
        return default
    return value.strip().lower() in {"1", "true", "yes", "on"}

def env_int(name: str, default: int) -> int:
    value = os.environ.get(name)
    if value is None:
        return default
    try:
        return int(value)
    except ValueError:
        return default

fail_on_iron_rhythm_floor = env_flag(
    "IRON_RHYTHM_FAIL_ON_FLOOR_VALUE",
    False,
)
fail_on_iron_rhythm_total_floor = env_flag(
    "IRON_RHYTHM_FAIL_ON_TOTAL_FLOOR_VALUE",
    False,
)
fail_on_task_finished_floor = env_flag(
    "TASK_FINISHED_FAIL_ON_FLOOR_VALUE",
    False,
)
task_finished_floor = env_int("TASK_FINISHED_FLOOR_VALUE", -1)

wall_sec = None
maxrss_kb = None
peak_rss_kb = None
memory_limit_gib = None
memory_limit_kb = None
memory_exceeded = False
timeout_exceeded = False
if time_file.exists():
    for line in time_file.read_text(encoding="utf-8").splitlines():
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        if key == "WALL_SEC":
            wall_sec = float(value)
        elif key == "MAXRSS_KB":
            maxrss_kb = int(float(value))
        elif key == "PEAK_RSS_KB":
            peak_rss_kb = int(float(value))
        elif key == "MEMORY_LIMIT_GIB":
            memory_limit_gib = float(value)
        elif key == "MEMORY_LIMIT_KB":
            memory_limit_kb = int(float(value))
        elif key == "MEMORY_EXCEEDED":
            memory_exceeded = value.strip() == "1"
        elif key == "TIMEOUT_EXCEEDED":
            timeout_exceeded = value.strip() == "1"

if memory_limit_gib is None:
    try:
        memory_limit_gib = float(memory_limit_gib_value)
    except ValueError:
        memory_limit_gib = None

timed_out = exit_code == 124 or timeout_exceeded
status = "ok"
if memory_exceeded:
    status = "memory_exceeded"
elif timed_out:
    status = "timed_out"
elif exit_code != 0:
    status = "failed"

payload = None
if output_json.exists():
    payload = json.loads(output_json.read_text(encoding="utf-8"))

num_task_finished = payload.get("numTaskFinished") if payload else None
task_finished_floor_margin = 0
task_finished_floor_failed = False
if task_finished_floor >= 0 and num_task_finished is not None:
    task_finished_floor_margin = int(num_task_finished) - task_finished_floor
    task_finished_floor_failed = (
        fail_on_task_finished_floor
        and task_finished_floor_margin < 0
    )
if status == "ok" and task_finished_floor_failed:
    status = "task_finished_floor_failed"

planner_times = []
if payload is not None:
    planner_times = payload.get("plannerTimes") or []

log_text = ""
if log_file.exists():
    log_text = log_file.read_text(encoding="utf-8", errors="replace")

if not planner_times and log_text:
    timing_matches = re.findall(
        r"\[LORR_ENTRY_TIMING\]\s+compute_ms=([0-9]+(?:\.[0-9]+)?)",
        log_text,
    )
    planner_times = [round(float(value) / 1000.0, 6) for value in timing_matches]

relax_totals = {
    "fused_chunks": 0,
    "fallback_chunks": 0,
    "fused_kernel_launches": 0,
    "fallback_kernel_launches": 0,
    "fused_target_batch_hits": 0,
    "fused_target_batch_sum": 0,
    "fused_target_batch_max": 0,
}
if log_text:
    relax_matches = re.findall(
        r"\[LORR_CUDA_RELAX\]\s+fused_chunks=(\d+)\s+fallback_chunks=(\d+)\s+"
        r"fused_kernel_launches=(\d+)\s+fallback_kernel_launches=(\d+)\s+"
        r"fused_target_batch_hits=(\d+)\s+fused_target_batch_sum=(\d+)\s+"
        r"fused_target_batch_max=(\d+)",
        log_text,
    )
    for match in relax_matches:
        values = [int(value) for value in match]
        relax_totals["fused_chunks"] += values[0]
        relax_totals["fallback_chunks"] += values[1]
        relax_totals["fused_kernel_launches"] += values[2]
        relax_totals["fallback_kernel_launches"] += values[3]
        relax_totals["fused_target_batch_hits"] += values[4]
        relax_totals["fused_target_batch_sum"] += values[5]
        relax_totals["fused_target_batch_max"] = max(
            relax_totals["fused_target_batch_max"], values[6]
        )

relax_target_batch_mean = 0.0
if relax_totals["fused_target_batch_hits"] > 0:
    relax_target_batch_mean = round(
        relax_totals["fused_target_batch_sum"] /
        relax_totals["fused_target_batch_hits"],
        6,
    )

huge_bounded_totals = {
    "invocations": 0,
    "profile_generic_invocations": 0,
    "profile_iron_harvest_invocations": 0,
    "selected": 0,
    "actionful": 0,
    "forward": 0,
    "blocked_forward": 0,
    "idle_pushes": 0,
    "idle_rotations": 0,
    "forced_local_moves": 0,
    "active_yields": 0,
    "local_reservations": 0,
    "yield_chain_successes": 0,
    "yield_chain_failures": 0,
    "pre_yield_attempts": 0,
    "pre_yield_successes": 0,
    "pre_yield_failures": 0,
    "critical_requester_attempts": 0,
    "critical_requester_successes": 0,
    "noncritical_yield_skips": 0,
    "noncritical_progress_gate_rejects": 0,
    "noncritical_progress_fallback_uses": 0,
    "window_expired": 0,
    "window_default_fallbacks": 0,
    "quality_rejected": 0,
    "quality_default_fallbacks": 0,
    "requester_corridor_agents": 0,
    "requester_corridor_reservations": 0,
    "requester_corridor_contract_agents": 0,
    "requester_corridor_contract_reservations": 0,
    "requester_corridor_contract_eta_ready_agents": 0,
    "requester_corridor_contract_deadend_agents": 0,
    "requester_corridor_contract_deferred": 0,
    "proactive_requester_candidates": 0,
    "proactive_requester_corridors": 0,
    "proactive_requester_active_limit_skips": 0,
    "task_frontier_simulated_advances": 0,
    "task_frontier_continuation_actions": 0,
    "task_frontier_continuation_guard_checks": 0,
    "task_frontier_continuation_guard_disabled": 0,
    "task_frontier_continuation_guard_active_assignment_sum": 0,
    "task_frontier_continuation_guard_active_assignment_min": 0,
    "task_frontier_continuation_guard_active_assignment_max": 0,
    "task_frontier_continuation_guard_active_assignment_last": 0,
    "task_frontier_continuation_guard_final_leg_assignment_sum": 0,
    "task_frontier_continuation_guard_final_leg_pct_sum": 0,
    "task_frontier_continuation_guard_final_leg_pct_min": 0,
    "task_frontier_continuation_guard_final_leg_pct_max": 0,
    "task_frontier_continuation_guard_final_leg_pct_last": 0,
    "task_frontier_continuation_guard_min_active_required_max": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied": 0,
    "task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side": 0,
    "dynamic_fresh_handoff_critical_requesters": 0,
    "dynamic_fresh_handoff_opened_wait_requesters": 0,
    "dynamic_fresh_handoff_optimistic_reused": 0,
    "dynamic_fresh_handoff_direct_bypass": 0,
    "dynamic_fresh_handoff_direct_opened_bypass": 0,
    "dynamic_fresh_handoff_direct_final_leg_bypass": 0,
    "dynamic_fresh_handoff_frontier_ready": 0,
    "dynamic_fresh_handoff_goal_mismatch": 0,
    "dynamic_fresh_handoff_no_next_leg": 0,
    "dynamic_fresh_handoff_blocked_staged_slack": 0,
    "dynamic_fresh_handoff_blocked_system_eta": 0,
    "dynamic_fresh_handoff_proposals": 0,
    "dynamic_fresh_handoff_admitted": 0,
    "dynamic_fresh_handoff_rejected": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_requesters": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_close_to_next": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_not_at_next": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_frontier_ready": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_blocked_staged_slack": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_blocked_system_eta": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_proposals": 0,
    "dynamic_fresh_handoff_unopened_nonfinal_admitted": 0,
    "opened_frontier_wait_agents": 0,
    "opened_frontier_wait_ready_agents": 0,
    "opened_frontier_wait_selected": 0,
    "opened_frontier_wait_actions": 0,
    "opened_frontier_wait_guided_actions": 0,
    "opened_frontier_wait_guided_deadend_actions": 0,
    "opened_frontier_wait_guided_follow_selected": 0,
    "opened_frontier_wait_guided_follow_actions": 0,
    "opened_frontier_wait_guided_blocked_retry_attempts": 0,
    "opened_frontier_wait_guided_blocked_retry_actions": 0,
    "opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts": 0,
    "opened_frontier_wait_guided_blocked_retry_requester_corridor_actions": 0,
    "opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts": 0,
    "opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions": 0,
    "yield_success_probes": 0,
    "yield_success_requester_task_event_10": 0,
    "yield_success_requester_task_event_50": 0,
    "yield_success_requester_task_event_200": 0,
    "yield_success_requester_task_event_300": 0,
    "yield_success_requester_eta_slack50_task_event": 0,
    "yield_success_requester_delay_adjusted_eta_slack50_task_event": 0,
    "yield_success_requester_eta_due_probes": 0,
    "yield_success_requester_eta_due_task_event_10": 0,
    "yield_success_requester_eta_due_task_event_50": 0,
    "yield_success_requester_eta_due_expired": 0,
    "yield_success_requester_eta_due_delayed": 0,
    "yield_success_requester_eta_due_delay_adjusted_task_event_50": 0,
    "yield_success_requester_eta_due_delay_adjusted_expired": 0,
    "yield_success_requester_eta_due_pending": 0,
    "yield_success_requester_reachable50_probes": 0,
    "yield_success_requester_reachable50_task_event_50": 0,
    "yield_success_requester_reachable50_task_event_50_with_margin": 0,
    "yield_success_requester_reachable50_eta_slack_task_event": 0,
    "yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event": 0,
    "yield_success_requester_reachable50_expired": 0,
    "yield_success_requester_reachable50_delayed": 0,
    "yield_success_any_task_event_10": 0,
    "yield_success_any_task_event_50": 0,
    "yield_success_any_task_event_200": 0,
    "yield_success_any_task_event_300": 0,
    "yield_success_pending": 0,
    "yield_success_duplicate_skips": 0,
}
if log_text:
    snapshot_keys = {
        "yield_success_pending",
        "yield_success_requester_eta_due_pending",
    }
    max_keys = {
        "task_frontier_continuation_guard_min_active_required_max",
        "task_frontier_continuation_guard_active_assignment_max",
        "task_frontier_continuation_guard_final_leg_pct_max",
    }
    min_keys = {
        "task_frontier_continuation_guard_active_assignment_min",
        "task_frontier_continuation_guard_final_leg_pct_min",
    }
    last_keys = {
        "task_frontier_continuation_guard_active_assignment_last",
        "task_frontier_continuation_guard_final_leg_pct_last",
    }
    for line in log_text.splitlines():
        if not line.startswith("[LORR_HUGE_BOUNDED_PLANNER]"):
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        guard_checks = fields.get("task_frontier_continuation_guard_checks", 0)
        if (
            guard_checks > 0
            and "task_frontier_continuation_guard_active_assignment_sum" in fields
        ):
            active_sample = (
                fields["task_frontier_continuation_guard_active_assignment_sum"]
                // guard_checks
            )
            fields["task_frontier_continuation_guard_active_assignment_min"] = active_sample
            fields["task_frontier_continuation_guard_active_assignment_max"] = active_sample
            fields["task_frontier_continuation_guard_active_assignment_last"] = active_sample
        if (
            guard_checks > 0
            and "task_frontier_continuation_guard_final_leg_pct_sum" in fields
        ):
            final_leg_pct_sample = (
                fields["task_frontier_continuation_guard_final_leg_pct_sum"]
                // guard_checks
            )
            fields["task_frontier_continuation_guard_final_leg_pct_min"] = final_leg_pct_sample
            fields["task_frontier_continuation_guard_final_leg_pct_max"] = final_leg_pct_sample
            fields["task_frontier_continuation_guard_final_leg_pct_last"] = final_leg_pct_sample
        for key in huge_bounded_totals:
            if key not in fields:
                continue
            if key in snapshot_keys:
                huge_bounded_totals[key] = fields[key]
            elif key in max_keys:
                huge_bounded_totals[key] = max(huge_bounded_totals[key], fields[key])
            elif key in min_keys:
                if huge_bounded_totals[key] == 0:
                    huge_bounded_totals[key] = fields[key]
                else:
                    huge_bounded_totals[key] = min(huge_bounded_totals[key], fields[key])
            elif key in last_keys:
                huge_bounded_totals[key] = fields[key]
            else:
                huge_bounded_totals[key] += fields[key]

huge_completion_totals = {
    "invocations": 0,
    "tasks": 0,
    "kept": 0,
    "congestion_aware_invocations": 0,
    "pickup_cost_sum": 0,
    "remaining_cost_sum": 0,
    "congestion_penalty_sum": 0,
    "pairing_agent_count_sum": 0,
    "pairing_credit_sum": 0,
    "selection_score_sum": 0,
    "guided_refine_requested": 0,
    "guided_refine_candidates": 0,
    "guided_refine_targets": 0,
    "guided_refine_cost_updates": 0,
    "guided_refine_pickup_cost_sum": 0,
    "guided_reject_requested": 0,
    "guided_reject_candidates": 0,
    "guided_reject_targets": 0,
    "guided_reject_cost_updates": 0,
    "guided_reject_count": 0,
    "guided_probe_agents": 0,
    "guided_reject_pickup_cost_sum": 0,
    "guided_reject_delta_sum": 0,
}
if log_text:
    for line in log_text.splitlines():
        if not line.startswith("[LORR_HUGE_COMPLETION_SCHEDULER]"):
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        for key in huge_completion_totals:
            if key in fields:
                huge_completion_totals[key] += fields[key]

huge_assignment_totals = {
    "invocations": 0,
    "tasks": 0,
    "assigned": 0,
    "region_limited_invocations": 0,
    "binned_hits": 0,
    "fallbacks": 0,
    "scanned_agents": 0,
    "full_scan_agents": 0,
}
if log_text:
    for line in log_text.splitlines():
        if not line.startswith("[LORR_HUGE_ASSIGNMENT_SCHEDULER]"):
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        for key in huge_assignment_totals:
            if key in fields:
                huge_assignment_totals[key] += fields[key]

iron_long_run_rhythm_totals = {
    "records": 0,
    "completion_candidate_tasks_sum": 0,
    "completion_candidate_kept_sum": 0,
    "completion_candidate_kept_min": 0,
    "completion_candidate_kept_max": 0,
    "completion_candidate_kept_last": 0,
    "assignment_tasks_sum": 0,
    "assignment_assigned_sum": 0,
    "assignment_assigned_min": 0,
    "assignment_assigned_max": 0,
    "assignment_assigned_last": 0,
    "active_assignments_last": 0,
    "assignment_budget_last": 0,
    "free_agents_after_last": 0,
    "free_tasks_after_last": 0,
    "interval_end_last": 0,
    "floor_checks": 0,
    "floor_violations": 0,
    "floor_margin_min": 0,
    "floor_margin_last": 0,
    "floor_violation_0_1000": 0,
    "floor_violation_1000_2000": 0,
    "floor_violation_2000_3000": 0,
    "floor_violation_3000_4000": 0,
    "floor_violation_4000_5000": 0,
    "total_floor_violations": 0,
    "total_assigned_floor_margin": 0,
    "total_kept_floor_margin": 0,
}
default_2000_3000_floor = 650 if sim_time >= 5000 else 1100
iron_long_run_rhythm_assignment_floors = {
    (0, 1000): env_int("IRON_RHYTHM_FLOOR_0_1000_VALUE", 2500),
    (1000, 2000): env_int("IRON_RHYTHM_FLOOR_1000_2000_VALUE", 550),
    (2000, 3000): env_int(
        "IRON_RHYTHM_FLOOR_2000_3000_VALUE",
        default_2000_3000_floor,
    ),
    (3000, 4000): env_int("IRON_RHYTHM_FLOOR_3000_4000_VALUE", 800),
    (4000, 5000): env_int("IRON_RHYTHM_FLOOR_4000_5000_VALUE", 450),
}
iron_long_run_rhythm_total_assigned_floor = env_int(
    "IRON_RHYTHM_TOTAL_ASSIGNED_FLOOR_VALUE",
    -1,
)
iron_long_run_rhythm_total_kept_floor = env_int(
    "IRON_RHYTHM_TOTAL_KEPT_FLOOR_VALUE",
    -1,
)
if log_text:
    for line in log_text.splitlines():
        if not line.startswith("[LORR_IRON_LONG_RUN_RHYTHM]"):
            continue
        if "source=scheduler" not in line:
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        iron_long_run_rhythm_totals["records"] += 1
        for key in (
            "completion_candidate_tasks",
            "completion_candidate_kept",
            "assignment_tasks",
            "assignment_assigned",
        ):
            if key in fields:
                iron_long_run_rhythm_totals[f"{key}_sum"] += fields[key]
        for source_key, min_key, max_key, last_key in (
            (
                "completion_candidate_kept",
                "completion_candidate_kept_min",
                "completion_candidate_kept_max",
                "completion_candidate_kept_last",
            ),
            (
                "assignment_assigned",
                "assignment_assigned_min",
                "assignment_assigned_max",
                "assignment_assigned_last",
            ),
        ):
            if source_key not in fields:
                continue
            value = fields[source_key]
            if iron_long_run_rhythm_totals[min_key] == 0:
                iron_long_run_rhythm_totals[min_key] = value
            else:
                iron_long_run_rhythm_totals[min_key] = min(
                    iron_long_run_rhythm_totals[min_key],
                    value,
                )
            iron_long_run_rhythm_totals[max_key] = max(
                iron_long_run_rhythm_totals[max_key],
                value,
            )
            iron_long_run_rhythm_totals[last_key] = value
        for source_key, target_key in (
            ("active_assignments", "active_assignments_last"),
            ("assignment_budget", "assignment_budget_last"),
            ("free_agents_after", "free_agents_after_last"),
            ("free_tasks_after", "free_tasks_after_last"),
            ("interval_end", "interval_end_last"),
        ):
            if source_key in fields:
                iron_long_run_rhythm_totals[target_key] = fields[source_key]
        interval_key = (
            fields.get("interval_start"),
            fields.get("interval_end"),
        )
        if (
            interval_key in iron_long_run_rhythm_assignment_floors
            and "assignment_assigned" in fields
        ):
            floor = iron_long_run_rhythm_assignment_floors[interval_key]
            margin = fields["assignment_assigned"] - floor
            iron_long_run_rhythm_totals["floor_checks"] += 1
            iron_long_run_rhythm_totals["floor_margin_last"] = margin
            if iron_long_run_rhythm_totals["floor_margin_min"] == 0:
                iron_long_run_rhythm_totals["floor_margin_min"] = margin
            else:
                iron_long_run_rhythm_totals["floor_margin_min"] = min(
                    iron_long_run_rhythm_totals["floor_margin_min"],
                    margin,
                )
            if margin < 0:
                iron_long_run_rhythm_totals["floor_violations"] += 1
                if interval_key == (0, 1000):
                    iron_long_run_rhythm_totals["floor_violation_0_1000"] = 1
                elif interval_key == (1000, 2000):
                    iron_long_run_rhythm_totals["floor_violation_1000_2000"] = 1
                elif interval_key == (2000, 3000):
                    iron_long_run_rhythm_totals["floor_violation_2000_3000"] = 1
                elif interval_key == (3000, 4000):
                    iron_long_run_rhythm_totals["floor_violation_3000_4000"] = 1
                elif interval_key == (4000, 5000):
                    iron_long_run_rhythm_totals["floor_violation_4000_5000"] = 1

if iron_long_run_rhythm_total_assigned_floor >= 0:
    margin = (
        iron_long_run_rhythm_totals["assignment_assigned_sum"]
        - iron_long_run_rhythm_total_assigned_floor
    )
    iron_long_run_rhythm_totals["total_assigned_floor_margin"] = margin
    if margin < 0:
        iron_long_run_rhythm_totals["total_floor_violations"] += 1
if iron_long_run_rhythm_total_kept_floor >= 0:
    margin = (
        iron_long_run_rhythm_totals["completion_candidate_kept_sum"]
        - iron_long_run_rhythm_total_kept_floor
    )
    iron_long_run_rhythm_totals["total_kept_floor_margin"] = margin
    if margin < 0:
        iron_long_run_rhythm_totals["total_floor_violations"] += 1

iron_rhythm_floor_failed = (
    fail_on_iron_rhythm_floor
    and iron_long_run_rhythm_totals["floor_violations"] > 0
)
iron_rhythm_total_floor_failed = (
    fail_on_iron_rhythm_total_floor
    and iron_long_run_rhythm_totals["total_floor_violations"] > 0
)
if status == "ok" and iron_rhythm_floor_failed:
    status = "iron_rhythm_floor_failed"
if status == "ok" and iron_rhythm_total_floor_failed:
    status = "iron_rhythm_total_floor_failed"

city_completion_totals = {
    "invocations": 0,
    "tasks": 0,
    "penalty_tasks": 0,
    "penalty_sum": 0,
    "weight_sum": 0,
    "bin_size_sum": 0,
    "last_timestep": 0,
    "max_timestep": 0,
}
if log_text:
    for line in log_text.splitlines():
        if not line.startswith("[LORR_CITY_COMPLETION_SCHEDULER]"):
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        city_completion_totals["invocations"] += 1
        city_completion_totals["tasks"] += fields.get("tasks", 0)
        city_completion_totals["penalty_tasks"] += fields.get("penalty_tasks", 0)
        city_completion_totals["penalty_sum"] += fields.get("penalty_sum", 0)
        city_completion_totals["weight_sum"] += fields.get("weight", 0)
        city_completion_totals["bin_size_sum"] += fields.get("bin_size", 0)
        timestep = fields.get("timestep", 0)
        city_completion_totals["last_timestep"] = timestep
        city_completion_totals["max_timestep"] = max(
            city_completion_totals["max_timestep"],
            timestep,
        )

assignment_congestion_totals = {
    "invocations": 0,
    "agents": 0,
    "tasks": 0,
    "refined_edges": 0,
    "fallback_edges": 0,
    "penalized_edges": 0,
    "edge_penalty_sum": 0,
    "max_edge_penalty": 0,
    "task_raw_sum": 0,
    "task_penalty_sum": 0,
    "agent_raw_sum": 0,
    "task_weight_sum": 0,
    "agent_weight_sum": 0,
    "divisor_sum": 0,
    "cap_sum": 0,
    "bin_size_sum": 0,
    "last_timestep": 0,
    "max_timestep": 0,
}
if log_text:
    for line in log_text.splitlines():
        if not line.startswith("[LORR_ASSIGNMENT_CONGESTION_SCHEDULER]"):
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        assignment_congestion_totals["invocations"] += 1
        for key in (
            "agents",
            "tasks",
            "refined_edges",
            "fallback_edges",
            "penalized_edges",
            "edge_penalty_sum",
            "task_raw_sum",
            "task_penalty_sum",
            "agent_raw_sum",
        ):
            assignment_congestion_totals[key] += fields.get(key, 0)
        assignment_congestion_totals["max_edge_penalty"] = max(
            assignment_congestion_totals["max_edge_penalty"],
            fields.get("max_edge_penalty", 0),
        )
        assignment_congestion_totals["task_weight_sum"] += fields.get(
            "task_weight",
            0,
        )
        assignment_congestion_totals["agent_weight_sum"] += fields.get(
            "agent_weight",
            0,
        )
        assignment_congestion_totals["divisor_sum"] += fields.get("divisor", 0)
        assignment_congestion_totals["cap_sum"] += fields.get("cap", 0)
        assignment_congestion_totals["bin_size_sum"] += fields.get("bin_size", 0)
        timestep = fields.get("timestep", 0)
        assignment_congestion_totals["last_timestep"] = timestep
        assignment_congestion_totals["max_timestep"] = max(
            assignment_congestion_totals["max_timestep"],
            timestep,
        )

region_limited_candidate_totals = {
    "invocations": 0,
    "tasks": 0,
    "kept": 0,
    "budget": 0,
    "congestion_aware_invocations": 0,
    "balanced_invocations": 0,
    "active_bins": 0,
    "balance_quota": 0,
    "balanced_reserve_pct": 0,
    "balanced_reserve_budget": 0,
    "balanced_global_kept": 0,
    "balanced_kept": 0,
    "overflow_kept": 0,
    "pickup_cost_sum": 0,
    "remaining_cost_sum": 0,
    "congestion_penalty_sum": 0,
    "score_sum": 0,
    "last_timestep": 0,
    "max_timestep": 0,
}
if log_text:
    for line in log_text.splitlines():
        if not line.startswith("[LORR_REGION_LIMITED_CANDIDATE_SCHEDULER]"):
            continue
        fields = {
            key: int(value)
            for key, value in re.findall(r"([A-Za-z0-9_]+)=(-?\d+)", line)
        }
        region_limited_candidate_totals["invocations"] += 1
        region_limited_candidate_totals["tasks"] += fields.get("tasks", 0)
        region_limited_candidate_totals["kept"] += fields.get("kept", 0)
        region_limited_candidate_totals["budget"] += fields.get("budget", 0)
        region_limited_candidate_totals["congestion_aware_invocations"] += fields.get(
            "congestion_aware",
            0,
        )
        region_limited_candidate_totals["balanced_invocations"] += fields.get(
            "balanced",
            0,
        )
        region_limited_candidate_totals["active_bins"] += fields.get("active_bins", 0)
        region_limited_candidate_totals["balance_quota"] += fields.get(
            "balance_quota",
            0,
        )
        region_limited_candidate_totals["balanced_reserve_pct"] += fields.get(
            "balanced_reserve_pct",
            0,
        )
        region_limited_candidate_totals["balanced_reserve_budget"] += fields.get(
            "balanced_reserve_budget",
            0,
        )
        region_limited_candidate_totals["balanced_global_kept"] += fields.get(
            "balanced_global_kept",
            0,
        )
        region_limited_candidate_totals["balanced_kept"] += fields.get(
            "balanced_kept",
            0,
        )
        region_limited_candidate_totals["overflow_kept"] += fields.get(
            "overflow_kept",
            0,
        )
        region_limited_candidate_totals["pickup_cost_sum"] += fields.get(
            "pickup_cost_sum",
            0,
        )
        region_limited_candidate_totals["remaining_cost_sum"] += fields.get(
            "remaining_cost_sum",
            0,
        )
        region_limited_candidate_totals["congestion_penalty_sum"] += fields.get(
            "congestion_penalty_sum",
            0,
        )
        region_limited_candidate_totals["score_sum"] += fields.get("score_sum", 0)
        timestep = fields.get("timestep", 0)
        region_limited_candidate_totals["last_timestep"] = timestep
        region_limited_candidate_totals["max_timestep"] = max(
            region_limited_candidate_totals["max_timestep"],
            timestep,
        )

executor_staged_totals = {
    "samples": 0,
    "cap_sum": 0,
    "cap_max": 0,
    "initial_nonwait": 0,
    "initial_at_cap_agents": 0,
    "initial_max": 0,
    "appended_nonwait": 0,
    "throttle_skips": 0,
    "throttle_agents": 0,
}
if log_text:
    executor_staged_matches = re.findall(
        r"\[LORR_EXECUTOR_STAGED_ACTION\]\s+"
        r"cap=(\d+)\s+"
        r"initial_nonwait=(\d+)\s+"
        r"initial_at_cap_agents=(\d+)\s+"
        r"initial_max=(\d+)\s+"
        r"appended_nonwait=(\d+)\s+"
        r"throttle_skips=(\d+)\s+"
        r"throttle_agents=(\d+)",
        log_text,
    )
    for match in executor_staged_matches:
        cap = int(match[0])
        executor_staged_totals["samples"] += 1
        executor_staged_totals["cap_sum"] += cap
        executor_staged_totals["cap_max"] = max(
            executor_staged_totals["cap_max"],
            cap,
        )
        executor_staged_totals["initial_nonwait"] += int(match[1])
        executor_staged_totals["initial_at_cap_agents"] += int(match[2])
        executor_staged_totals["initial_max"] = max(
            executor_staged_totals["initial_max"],
            int(match[3]),
        )
        executor_staged_totals["appended_nonwait"] += int(match[4])
        executor_staged_totals["throttle_skips"] += int(match[5])
        executor_staged_totals["throttle_agents"] += int(match[6])

external_totals = {
    "facade_successes": 0,
    "facade_fallbacks": 0,
    "active_slots": 0,
    "actionful_slots": 0,
    "requested_forward": 0,
    "accepted_forward": 0,
    "blocked_forward": 0,
    "sparse_step0_shadow_probes": 0,
    "sparse_step0_shadow_solved_clusters": 0,
    "sparse_step0_shadow_improved_clusters": 0,
    "sparse_step0_shadow_cluster_agents": 0,
    "sparse_step0_shadow_max_cluster_size": 0,
    "sparse_step0_shadow_baseline_actionful": 0,
    "sparse_step0_shadow_baseline_accepted_forward": 0,
    "sparse_step0_shadow_step2_actionful": 0,
    "sparse_step0_shadow_step2_accepted_forward": 0,
    "destroy_repair_shadow_probes": 0,
    "destroy_repair_shadow_solved_clusters": 0,
    "destroy_repair_shadow_improved_clusters": 0,
    "destroy_repair_shadow_cluster_agents": 0,
    "destroy_repair_shadow_max_cluster_size": 0,
    "destroy_repair_shadow_baseline_actionful": 0,
    "destroy_repair_shadow_baseline_accepted_forward": 0,
    "destroy_repair_shadow_repair_actionful": 0,
    "destroy_repair_shadow_repair_accepted_forward": 0,
    "blocked_forward_shadow_probes": 0,
    "blocked_forward_shadow_solved_clusters": 0,
    "blocked_forward_shadow_improved_clusters": 0,
    "blocked_forward_shadow_cluster_agents": 0,
    "blocked_forward_shadow_max_cluster_size": 0,
    "blocked_forward_shadow_baseline_actionful": 0,
    "blocked_forward_shadow_baseline_accepted_forward": 0,
    "blocked_forward_shadow_repair_actionful": 0,
    "blocked_forward_shadow_repair_accepted_forward": 0,
    "windowed_subset_profile_episodes": 0,
    "windowed_subset_profile_focus_agents": 0,
    "windowed_subset_profile_unresolved_forward_agents": 0,
    "windowed_subset_profile_contested_forward_agents": 0,
    "windowed_subset_profile_terminal_wait_agents": 0,
    "windowed_subset_profile_cluster_count": 0,
    "windowed_subset_profile_max_cluster_size": 0,
    "windowed_subset_profile_repaired_clusters": 0,
    "windowed_subset_profile_improved_clusters": 0,
    "windowed_subset_profile_repaired_agents": 0,
    "windowed_subset_attempts": 0,
    "windowed_subset_commits": 0,
    "windowed_subset_fallbacks": 0,
    "windowed_subset_low_forward_mass_shadow_hits": 0,
    "windowed_subset_low_forward_mass_shadow_commits": 0,
    "windowed_subset_low_forward_mass_shadow_no_gain": 0,
    "windowed_subset_singleton_fragmented_shadow_hits": 0,
    "windowed_subset_singleton_fragmented_shadow_commits": 0,
    "windowed_subset_singleton_fragmented_shadow_no_gain": 0,
    "short_horizon_subset_primary_attempts": 0,
    "short_horizon_subset_primary_commits": 0,
    "short_horizon_subset_primary_fallbacks": 0,
    "short_horizon_subset_primary_frontier_size": 0,
    "short_horizon_subset_primary_subset_size": 0,
    "short_horizon_subset_primary_horizon": 0,
    "short_horizon_subset_primary_base_accepted_forward": 0,
    "short_horizon_subset_primary_final_accepted_forward": 0,
    "short_horizon_subset_primary_base_blocked_forward": 0,
    "short_horizon_subset_primary_final_blocked_forward": 0,
    "short_horizon_subset_primary_base_actionful_slots": 0,
    "short_horizon_subset_primary_final_actionful_slots": 0,
    "short_horizon_subset_primary_changed_agents": 0,
    "short_horizon_subset_primary_changed_slots": 0,
    "short_horizon_subset_primary_solved_clusters": 0,
    "short_horizon_subset_primary_cluster_count": 0,
    "short_horizon_subset_primary_max_cluster_size": 0,
    "short_horizon_subset_primary_near_goal_agents": 0,
    "short_horizon_subset_primary_contested_agents": 0,
    "short_horizon_subset_primary_step0_pair_bucket_count": 0,
    "short_horizon_subset_primary_step0_pair_plus_one_candidate_count": 0,
    "short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count": 0,
    "short_horizon_subset_primary_step0_selector_contested_pair_selected_count": 0,
    "short_horizon_subset_primary_executor_pair_plus_one_expanded_count": 0,
    "short_horizon_subset_primary_step0_pair_plus_one_unselected_count": 0,
    "last_short_horizon_subset_primary_attempt": 0,
    "last_short_horizon_subset_primary_commit": 0,
    "last_short_horizon_subset_primary_profile": None,
    "last_short_horizon_subset_primary_reason": None,
    "last_short_horizon_subset_primary_frontier_size": 0,
    "last_short_horizon_subset_primary_subset_size": 0,
    "last_short_horizon_subset_primary_horizon": 0,
    "last_short_horizon_subset_primary_base_accepted_forward": 0,
    "last_short_horizon_subset_primary_final_accepted_forward": 0,
    "last_short_horizon_subset_primary_base_blocked_forward": 0,
    "last_short_horizon_subset_primary_final_blocked_forward": 0,
    "last_short_horizon_subset_primary_base_actionful_slots": 0,
    "last_short_horizon_subset_primary_final_actionful_slots": 0,
    "last_short_horizon_subset_primary_changed_agents": 0,
    "last_short_horizon_subset_primary_changed_slots": 0,
    "last_short_horizon_subset_primary_solved_clusters": 0,
    "last_short_horizon_subset_primary_cluster_count": 0,
    "last_short_horizon_subset_primary_max_cluster_size": 0,
    "last_short_horizon_subset_primary_near_goal_agents": 0,
    "last_short_horizon_subset_primary_contested_agents": 0,
    "last_short_horizon_subset_primary_step0_pair_bucket_count": 0,
    "last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count": 0,
    "last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count": 0,
    "last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count": 0,
    "last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count": 0,
    "last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count": 0,
    "last_used_facade": 0,
    "last_horizon": 0,
    "last_profile": None,
    "last_reason": None,
    "primary_pipeline_invocations": 0,
    "primary_pipeline_base_window_builds": 0,
    "primary_pipeline_base_window_build_successes": 0,
    "primary_pipeline_base_window_build_failures": 0,
    "primary_pipeline_structural_commits": 0,
    "primary_pipeline_default_fallbacks": 0,
    "last_primary_pipeline_lane": None,
    "last_primary_pipeline_policy_enabled": 0,
    "last_primary_pipeline_build_attempted": 0,
    "last_primary_pipeline_build_succeeded": 0,
    "last_primary_pipeline_initial_active_agents": 0,
    "last_primary_pipeline_min_plan_steps": 0,
    "epibt_macro_diagnostic_invocations": 0,
    "epibt_macro_diagnostic_candidate_agents": 0,
    "epibt_macro_diagnostic_agents_with_valid_ops": 0,
    "epibt_macro_diagnostic_valid_ops": 0,
    "epibt_macro_diagnostic_footprint_conflicts": 0,
    "epibt_macro_diagnostic_endpoint_conflicts": 0,
    "last_epibt_macro_diagnostic_invocation": 0,
    "last_epibt_macro_catalog_depth3_ops": 0,
    "last_epibt_macro_catalog_depth4_ops": 0,
    "last_epibt_macro_frontier_size": 0,
    "last_epibt_macro_candidate_agents": 0,
    "last_epibt_macro_agents_with_valid_ops": 0,
    "last_epibt_macro_valid_ops": 0,
    "last_epibt_macro_footprint_conflicts": 0,
    "last_epibt_macro_endpoint_conflicts": 0,
    "last_epibt_macro_best_score": 0,
    "last_epibt_macro_best_agent": -1,
    "last_epibt_macro_best_depth": 0,
    "last_epibt_macro_best_forward_steps": 0,
}
strict_gate_totals = {
    "checks": 0,
    "admits": 0,
    "rejects": 0,
    "admit_focus_agents_sum": 0,
    "admit_near_goal_agents_sum": 0,
    "admit_contested_agents_sum": 0,
    "admit_cluster_count_sum": 0,
    "admit_max_cluster_size_sum": 0,
    "reject_focus_agents_sum": 0,
    "reject_near_goal_agents_sum": 0,
    "reject_contested_agents_sum": 0,
    "reject_cluster_count_sum": 0,
    "reject_max_cluster_size_sum": 0,
    "last_checked": 0,
    "last_admitted": 0,
    "last_profile": None,
    "last_focus_agents": 0,
    "last_near_goal_agents": 0,
    "last_contested_agents": 0,
    "last_cluster_count": 0,
    "last_max_cluster_size": 0,
}
if log_text:
    external_matches = re.findall(
        r"\[LORR_EXTERNAL_PLANNER\]\s+facade_successes=(\d+)\s+facade_fallbacks=(\d+)\s+"
        r"active_slots=(\d+)\s+actionful_slots=(\d+)\s+requested_fw=(\d+)\s+"
        r"accepted_fw=(\d+)\s+blocked_fw=(\d+)\s+"
        r"sparse_step0_shadow_probes=(\d+)\s+"
        r"sparse_step0_shadow_solved_clusters=(\d+)\s+"
        r"sparse_step0_shadow_improved_clusters=(\d+)\s+"
        r"sparse_step0_shadow_cluster_agents=(\d+)\s+"
        r"sparse_step0_shadow_max_cluster_size=(\d+)\s+"
        r"sparse_step0_shadow_baseline_actionful=(\d+)\s+"
        r"sparse_step0_shadow_baseline_accepted_fw=(\d+)\s+"
        r"sparse_step0_shadow_step2_actionful=(\d+)\s+"
        r"sparse_step0_shadow_step2_accepted_fw=(\d+)\s+"
        r"destroy_repair_shadow_probes=(\d+)\s+"
        r"destroy_repair_shadow_solved_clusters=(\d+)\s+"
        r"destroy_repair_shadow_improved_clusters=(\d+)\s+"
        r"destroy_repair_shadow_cluster_agents=(\d+)\s+"
        r"destroy_repair_shadow_max_cluster_size=(\d+)\s+"
        r"destroy_repair_shadow_baseline_actionful=(\d+)\s+"
        r"destroy_repair_shadow_baseline_accepted_fw=(\d+)\s+"
        r"destroy_repair_shadow_repair_actionful=(\d+)\s+"
        r"destroy_repair_shadow_repair_accepted_fw=(\d+)\s+"
        r"blocked_forward_shadow_probes=(\d+)\s+"
        r"blocked_forward_shadow_solved_clusters=(\d+)\s+"
        r"blocked_forward_shadow_improved_clusters=(\d+)\s+"
        r"blocked_forward_shadow_cluster_agents=(\d+)\s+"
        r"blocked_forward_shadow_max_cluster_size=(\d+)\s+"
        r"blocked_forward_shadow_baseline_actionful=(\d+)\s+"
        r"blocked_forward_shadow_baseline_accepted_fw=(\d+)\s+"
        r"blocked_forward_shadow_repair_actionful=(\d+)\s+"
        r"blocked_forward_shadow_repair_accepted_fw=(\d+)\s+"
        r"windowed_subset_profile_episodes=(\d+)\s+"
        r"windowed_subset_profile_focus_agents=(\d+)\s+"
        r"windowed_subset_profile_unresolved_forward_agents=(\d+)\s+"
        r"windowed_subset_profile_contested_forward_agents=(\d+)\s+"
        r"windowed_subset_profile_terminal_wait_agents=(\d+)\s+"
        r"windowed_subset_profile_cluster_count=(\d+)\s+"
        r"windowed_subset_profile_max_cluster_size=(\d+)\s+"
        r"windowed_subset_profile_repaired_clusters=(\d+)\s+"
        r"windowed_subset_profile_improved_clusters=(\d+)\s+"
        r"windowed_subset_profile_repaired_agents=(\d+)\s+"
        r"windowed_subset_attempts=(\d+)\s+"
        r"windowed_subset_commits=(\d+)\s+"
        r"windowed_subset_fallbacks=(\d+)\s+"
        r"last_used_facade=(\d+)\s+"
        r"last_horizon=(\d+)\s+last_profile=([^\s]+)\s+last_reason=([^\s]+)\s+"
        r"windowed_subset_preattempt_shadow_hits=\d+\s+"
        r"windowed_subset_preattempt_shadow_commits=\d+\s+"
        r"windowed_subset_preattempt_shadow_no_gain=\d+\s+"
        r"windowed_subset_low_forward_mass_shadow_hits=(\d+)\s+"
        r"windowed_subset_low_forward_mass_shadow_commits=(\d+)\s+"
        r"windowed_subset_low_forward_mass_shadow_no_gain=(\d+)\s+"
        r"windowed_subset_singleton_fragmented_shadow_hits=(\d+)\s+"
        r"windowed_subset_singleton_fragmented_shadow_commits=(\d+)\s+"
        r"windowed_subset_singleton_fragmented_shadow_no_gain=(\d+)",
        log_text,
    )
    for match in external_matches:
        values = match[:-8]
        profile = match[-8]
        reason = match[-7]
        low_forward_mass_shadow_hits = int(match[-6])
        low_forward_mass_shadow_commits = int(match[-5])
        low_forward_mass_shadow_no_gain = int(match[-4])
        singleton_fragmented_shadow_hits = int(match[-3])
        singleton_fragmented_shadow_commits = int(match[-2])
        singleton_fragmented_shadow_no_gain = int(match[-1])
        external_totals["facade_successes"] += int(values[0])
        external_totals["facade_fallbacks"] += int(values[1])
        external_totals["active_slots"] += int(values[2])
        external_totals["actionful_slots"] += int(values[3])
        external_totals["requested_forward"] += int(values[4])
        external_totals["accepted_forward"] += int(values[5])
        external_totals["blocked_forward"] += int(values[6])
        external_totals["sparse_step0_shadow_probes"] += int(values[7])
        external_totals["sparse_step0_shadow_solved_clusters"] += int(values[8])
        external_totals["sparse_step0_shadow_improved_clusters"] += int(values[9])
        external_totals["sparse_step0_shadow_cluster_agents"] += int(values[10])
        external_totals["sparse_step0_shadow_max_cluster_size"] = max(
            external_totals["sparse_step0_shadow_max_cluster_size"], int(values[11])
        )
        external_totals["sparse_step0_shadow_baseline_actionful"] += int(values[12])
        external_totals["sparse_step0_shadow_baseline_accepted_forward"] += int(values[13])
        external_totals["sparse_step0_shadow_step2_actionful"] += int(values[14])
        external_totals["sparse_step0_shadow_step2_accepted_forward"] += int(values[15])
        external_totals["destroy_repair_shadow_probes"] += int(values[16])
        external_totals["destroy_repair_shadow_solved_clusters"] += int(values[17])
        external_totals["destroy_repair_shadow_improved_clusters"] += int(values[18])
        external_totals["destroy_repair_shadow_cluster_agents"] += int(values[19])
        external_totals["destroy_repair_shadow_max_cluster_size"] = max(
            external_totals["destroy_repair_shadow_max_cluster_size"], int(values[20])
        )
        external_totals["destroy_repair_shadow_baseline_actionful"] += int(values[21])
        external_totals["destroy_repair_shadow_baseline_accepted_forward"] += int(values[22])
        external_totals["destroy_repair_shadow_repair_actionful"] += int(values[23])
        external_totals["destroy_repair_shadow_repair_accepted_forward"] += int(values[24])
        external_totals["blocked_forward_shadow_probes"] += int(values[25])
        external_totals["blocked_forward_shadow_solved_clusters"] += int(values[26])
        external_totals["blocked_forward_shadow_improved_clusters"] += int(values[27])
        external_totals["blocked_forward_shadow_cluster_agents"] += int(values[28])
        external_totals["blocked_forward_shadow_max_cluster_size"] = max(
            external_totals["blocked_forward_shadow_max_cluster_size"], int(values[29])
        )
        external_totals["blocked_forward_shadow_baseline_actionful"] += int(values[30])
        external_totals["blocked_forward_shadow_baseline_accepted_forward"] += int(values[31])
        external_totals["blocked_forward_shadow_repair_actionful"] += int(values[32])
        external_totals["blocked_forward_shadow_repair_accepted_forward"] += int(values[33])
        external_totals["windowed_subset_profile_episodes"] += int(values[34])
        external_totals["windowed_subset_profile_focus_agents"] += int(values[35])
        external_totals["windowed_subset_profile_unresolved_forward_agents"] += int(values[36])
        external_totals["windowed_subset_profile_contested_forward_agents"] += int(values[37])
        external_totals["windowed_subset_profile_terminal_wait_agents"] += int(values[38])
        external_totals["windowed_subset_profile_cluster_count"] += int(values[39])
        external_totals["windowed_subset_profile_max_cluster_size"] = max(
            external_totals["windowed_subset_profile_max_cluster_size"], int(values[40])
        )
        external_totals["windowed_subset_profile_repaired_clusters"] += int(values[41])
        external_totals["windowed_subset_profile_improved_clusters"] += int(values[42])
        external_totals["windowed_subset_profile_repaired_agents"] += int(values[43])
        external_totals["windowed_subset_attempts"] += int(values[44])
        external_totals["windowed_subset_commits"] += int(values[45])
        external_totals["windowed_subset_fallbacks"] += int(values[46])
        external_totals["last_used_facade"] = int(values[47])
        external_totals["last_horizon"] = int(values[48])
        external_totals["last_profile"] = profile
        external_totals["last_reason"] = reason
        external_totals["windowed_subset_low_forward_mass_shadow_hits"] += (
            low_forward_mass_shadow_hits
        )
        external_totals["windowed_subset_low_forward_mass_shadow_commits"] += (
            low_forward_mass_shadow_commits
        )
        external_totals["windowed_subset_low_forward_mass_shadow_no_gain"] += (
            low_forward_mass_shadow_no_gain
        )
        external_totals["windowed_subset_singleton_fragmented_shadow_hits"] += (
            singleton_fragmented_shadow_hits
        )
        external_totals["windowed_subset_singleton_fragmented_shadow_commits"] += (
            singleton_fragmented_shadow_commits
        )
        external_totals["windowed_subset_singleton_fragmented_shadow_no_gain"] += (
            singleton_fragmented_shadow_no_gain
        )

    primary_pipeline_matches = re.findall(
        r"\[LORR_PRIMARY_PIPELINE\]\s+"
        r"invocations=(\d+)\s+"
        r"base_window_builds=(\d+)\s+"
        r"base_window_build_successes=(\d+)\s+"
        r"base_window_build_failures=(\d+)\s+"
        r"structural_commits=(\d+)\s+"
        r"default_fallbacks=(\d+)\s+"
        r"last_lane=([^\s]+)\s+"
        r"last_policy_enabled=(\d+)\s+"
        r"last_build_attempted=(\d+)\s+"
        r"last_build_succeeded=(\d+)\s+"
        r"last_initial_active_agents=(\d+)\s+"
        r"last_min_plan_steps=(\d+)",
        log_text,
    )
    for match in primary_pipeline_matches:
        external_totals["primary_pipeline_invocations"] += int(match[0])
        external_totals["primary_pipeline_base_window_builds"] += int(match[1])
        external_totals["primary_pipeline_base_window_build_successes"] += int(match[2])
        external_totals["primary_pipeline_base_window_build_failures"] += int(match[3])
        external_totals["primary_pipeline_structural_commits"] += int(match[4])
        external_totals["primary_pipeline_default_fallbacks"] += int(match[5])
        external_totals["last_primary_pipeline_lane"] = match[6]
        external_totals["last_primary_pipeline_policy_enabled"] = int(match[7])
        external_totals["last_primary_pipeline_build_attempted"] = int(match[8])
        external_totals["last_primary_pipeline_build_succeeded"] = int(match[9])
        external_totals["last_primary_pipeline_initial_active_agents"] = int(match[10])
        external_totals["last_primary_pipeline_min_plan_steps"] = int(match[11])

    epibt_macro_matches = re.findall(
        r"\[LORR_EPIBT_MACRO_DIAGNOSTIC\]\s+"
        r"invocations=(\d+)\s+"
        r"candidate_agents=(\d+)\s+"
        r"agents_with_valid_ops=(\d+)\s+"
        r"valid_ops=(\d+)\s+"
        r"footprint_conflicts=(\d+)\s+"
        r"endpoint_conflicts=(\d+)\s+"
        r"last_invocation=(\d+)\s+"
        r"last_catalog_depth3_ops=(\d+)\s+"
        r"last_catalog_depth4_ops=(\d+)\s+"
        r"last_frontier_size=(\d+)\s+"
        r"last_candidate_agents=(\d+)\s+"
        r"last_agents_with_valid_ops=(\d+)\s+"
        r"last_valid_ops=(\d+)\s+"
        r"last_footprint_conflicts=(\d+)\s+"
        r"last_endpoint_conflicts=(\d+)\s+"
        r"last_best_score=(-?\d+)\s+"
        r"last_best_agent=(-?\d+)\s+"
        r"last_best_depth=(\d+)\s+"
        r"last_best_forward_steps=(\d+)",
        log_text,
    )
    for match in epibt_macro_matches:
        external_totals["epibt_macro_diagnostic_invocations"] += int(match[0])
        external_totals["epibt_macro_diagnostic_candidate_agents"] += int(match[1])
        external_totals["epibt_macro_diagnostic_agents_with_valid_ops"] += int(match[2])
        external_totals["epibt_macro_diagnostic_valid_ops"] += int(match[3])
        external_totals["epibt_macro_diagnostic_footprint_conflicts"] += int(match[4])
        external_totals["epibt_macro_diagnostic_endpoint_conflicts"] += int(match[5])
        external_totals["last_epibt_macro_diagnostic_invocation"] = int(match[6])
        external_totals["last_epibt_macro_catalog_depth3_ops"] = int(match[7])
        external_totals["last_epibt_macro_catalog_depth4_ops"] = int(match[8])
        external_totals["last_epibt_macro_frontier_size"] = int(match[9])
        external_totals["last_epibt_macro_candidate_agents"] = int(match[10])
        external_totals["last_epibt_macro_agents_with_valid_ops"] = int(match[11])
        external_totals["last_epibt_macro_valid_ops"] = int(match[12])
        external_totals["last_epibt_macro_footprint_conflicts"] = int(match[13])
        external_totals["last_epibt_macro_endpoint_conflicts"] = int(match[14])
        external_totals["last_epibt_macro_best_score"] = int(match[15])
        external_totals["last_epibt_macro_best_agent"] = int(match[16])
        external_totals["last_epibt_macro_best_depth"] = int(match[17])
        external_totals["last_epibt_macro_best_forward_steps"] = int(match[18])

    strict_gate_matches = re.findall(
        r"\[LORR_STRICT_SHORT_HORIZON_GATE\]\s+checks=(\d+)\s+admits=(\d+)\s+rejects=(\d+)\s+"
        r"admit_focus_agents_sum=(\d+)\s+admit_near_goal_agents_sum=(\d+)\s+"
        r"admit_contested_agents_sum=(\d+)\s+admit_cluster_count_sum=(\d+)\s+"
        r"admit_max_cluster_size_sum=(\d+)\s+reject_focus_agents_sum=(\d+)\s+"
        r"reject_near_goal_agents_sum=(\d+)\s+reject_contested_agents_sum=(\d+)\s+"
        r"reject_cluster_count_sum=(\d+)\s+reject_max_cluster_size_sum=(\d+)\s+"
        r"last_checked=(\d+)\s+last_admitted=(\d+)\s+last_profile=([^\s]+)\s+"
        r"last_focus_agents=(\d+)\s+last_near_goal_agents=(\d+)\s+"
        r"last_contested_agents=(\d+)\s+last_cluster_count=(\d+)\s+"
        r"last_max_cluster_size=(\d+)",
        log_text,
    )
    for match in strict_gate_matches:
        strict_gate_totals["checks"] += int(match[0])
        strict_gate_totals["admits"] += int(match[1])
        strict_gate_totals["rejects"] += int(match[2])
        strict_gate_totals["admit_focus_agents_sum"] += int(match[3])
        strict_gate_totals["admit_near_goal_agents_sum"] += int(match[4])
        strict_gate_totals["admit_contested_agents_sum"] += int(match[5])
        strict_gate_totals["admit_cluster_count_sum"] += int(match[6])
        strict_gate_totals["admit_max_cluster_size_sum"] += int(match[7])
        strict_gate_totals["reject_focus_agents_sum"] += int(match[8])
        strict_gate_totals["reject_near_goal_agents_sum"] += int(match[9])
        strict_gate_totals["reject_contested_agents_sum"] += int(match[10])
        strict_gate_totals["reject_cluster_count_sum"] += int(match[11])
        strict_gate_totals["reject_max_cluster_size_sum"] += int(match[12])
        strict_gate_totals["last_checked"] = int(match[13])
        strict_gate_totals["last_admitted"] = int(match[14])
        strict_gate_totals["last_profile"] = match[15]
        strict_gate_totals["last_focus_agents"] = int(match[16])
        strict_gate_totals["last_near_goal_agents"] = int(match[17])
        strict_gate_totals["last_contested_agents"] = int(match[18])
        strict_gate_totals["last_cluster_count"] = int(match[19])
        strict_gate_totals["last_max_cluster_size"] = int(match[20])

    subset_primary_matches = re.findall(
        r"\[LORR_SHORT_HORIZON_SUBSET_PRIMARY\]\s+(?:planner_cycle=\d+\s+)?"
        r"attempts=(\d+)\s+commits=(\d+)\s+"
        r"fallbacks=(\d+)\s+frontier_size_sum=(\d+)\s+subset_size_sum=(\d+)\s+"
        r"horizon_sum=(\d+)\s+base_accepted_fw_sum=(\d+)\s+final_accepted_fw_sum=(\d+)\s+"
        r"base_blocked_fw_sum=(\d+)\s+final_blocked_fw_sum=(\d+)\s+"
        r"base_actionful_slots_sum=(\d+)\s+final_actionful_slots_sum=(\d+)\s+"
        r"changed_agents_sum=(\d+)\s+changed_slots_sum=(\d+)\s+solved_clusters_sum=(\d+)\s+"
        r"cluster_count_sum=(\d+)\s+max_cluster_size_sum=(\d+)\s+"
        r"near_goal_agents_sum=(\d+)\s+contested_agents_sum=(\d+)\s+"
        r"step0_pair_bucket_sum=(\d+)\s+"
        r"step0_pair_plus_one_candidate_sum=(\d+)\s+"
        r"step0_selector_pair_plus_one_selected_sum=(\d+)\s+"
        r"step0_selector_contested_pair_selected_sum=(\d+)\s+"
        r"executor_pair_plus_one_expanded_sum=(\d+)\s+"
        r"step0_pair_plus_one_unselected_sum=(\d+)\s+"
        r"last_attempt=(\d+)\s+last_commit=(\d+)\s+last_profile=([^\s]+)\s+"
        r"last_reason=([^\s]+)\s+last_frontier_size=(\d+)\s+last_subset_size=(\d+)\s+"
        r"last_horizon=(\d+)\s+last_base_accepted_fw=(\d+)\s+"
        r"last_final_accepted_fw=(\d+)\s+last_base_blocked_fw=(\d+)\s+"
        r"last_final_blocked_fw=(\d+)\s+last_base_actionful_slots=(\d+)\s+"
        r"last_final_actionful_slots=(\d+)\s+last_changed_agents=(\d+)\s+"
        r"last_changed_slots=(\d+)\s+last_solved_clusters=(\d+)\s+"
        r"last_cluster_count=(\d+)\s+last_max_cluster_size=(\d+)\s+"
        r"last_near_goal_agents=(\d+)\s+last_contested_agents=(\d+)\s+"
        r"last_step0_pair_bucket_count=(\d+)\s+"
        r"last_step0_pair_plus_one_candidate_count=(\d+)\s+"
        r"last_step0_selector_pair_plus_one_selected_count=(\d+)\s+"
        r"last_step0_selector_contested_pair_selected_count=(\d+)\s+"
        r"last_executor_pair_plus_one_expanded_count=(\d+)\s+"
        r"last_step0_pair_plus_one_unselected_count=(\d+)",
        log_text,
    )
    for match in subset_primary_matches:
        external_totals["short_horizon_subset_primary_attempts"] += int(match[0])
        external_totals["short_horizon_subset_primary_commits"] += int(match[1])
        external_totals["short_horizon_subset_primary_fallbacks"] += int(match[2])
        external_totals["short_horizon_subset_primary_frontier_size"] += int(match[3])
        external_totals["short_horizon_subset_primary_subset_size"] += int(match[4])
        external_totals["short_horizon_subset_primary_horizon"] += int(match[5])
        external_totals["short_horizon_subset_primary_base_accepted_forward"] += int(match[6])
        external_totals["short_horizon_subset_primary_final_accepted_forward"] += int(match[7])
        external_totals["short_horizon_subset_primary_base_blocked_forward"] += int(match[8])
        external_totals["short_horizon_subset_primary_final_blocked_forward"] += int(match[9])
        external_totals["short_horizon_subset_primary_base_actionful_slots"] += int(match[10])
        external_totals["short_horizon_subset_primary_final_actionful_slots"] += int(match[11])
        external_totals["short_horizon_subset_primary_changed_agents"] += int(match[12])
        external_totals["short_horizon_subset_primary_changed_slots"] += int(match[13])
        external_totals["short_horizon_subset_primary_solved_clusters"] += int(match[14])
        external_totals["short_horizon_subset_primary_cluster_count"] += int(match[15])
        external_totals["short_horizon_subset_primary_max_cluster_size"] += int(match[16])
        external_totals["short_horizon_subset_primary_near_goal_agents"] += int(match[17])
        external_totals["short_horizon_subset_primary_contested_agents"] += int(match[18])
        external_totals["short_horizon_subset_primary_step0_pair_bucket_count"] += int(match[19])
        external_totals["short_horizon_subset_primary_step0_pair_plus_one_candidate_count"] += int(match[20])
        external_totals["short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count"] += int(match[21])
        external_totals["short_horizon_subset_primary_step0_selector_contested_pair_selected_count"] += int(match[22])
        external_totals["short_horizon_subset_primary_executor_pair_plus_one_expanded_count"] += int(match[23])
        external_totals["short_horizon_subset_primary_step0_pair_plus_one_unselected_count"] += int(match[24])
        external_totals["last_short_horizon_subset_primary_attempt"] = int(match[25])
        external_totals["last_short_horizon_subset_primary_commit"] = int(match[26])
        external_totals["last_short_horizon_subset_primary_profile"] = match[27]
        external_totals["last_short_horizon_subset_primary_reason"] = match[28]
        external_totals["last_short_horizon_subset_primary_frontier_size"] = int(match[29])
        external_totals["last_short_horizon_subset_primary_subset_size"] = int(match[30])
        external_totals["last_short_horizon_subset_primary_horizon"] = int(match[31])
        external_totals["last_short_horizon_subset_primary_base_accepted_forward"] = int(match[32])
        external_totals["last_short_horizon_subset_primary_final_accepted_forward"] = int(match[33])
        external_totals["last_short_horizon_subset_primary_base_blocked_forward"] = int(match[34])
        external_totals["last_short_horizon_subset_primary_final_blocked_forward"] = int(match[35])
        external_totals["last_short_horizon_subset_primary_base_actionful_slots"] = int(match[36])
        external_totals["last_short_horizon_subset_primary_final_actionful_slots"] = int(match[37])
        external_totals["last_short_horizon_subset_primary_changed_agents"] = int(match[38])
        external_totals["last_short_horizon_subset_primary_changed_slots"] = int(match[39])
        external_totals["last_short_horizon_subset_primary_solved_clusters"] = int(match[40])
        external_totals["last_short_horizon_subset_primary_cluster_count"] = int(match[41])
        external_totals["last_short_horizon_subset_primary_max_cluster_size"] = int(match[42])
        external_totals["last_short_horizon_subset_primary_near_goal_agents"] = int(match[43])
        external_totals["last_short_horizon_subset_primary_contested_agents"] = int(match[44])
        external_totals["last_short_horizon_subset_primary_step0_pair_bucket_count"] = int(match[45])
        external_totals["last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count"] = int(match[46])
        external_totals["last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count"] = int(match[47])
        external_totals["last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count"] = int(match[48])
        external_totals["last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count"] = int(match[49])
        external_totals["last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count"] = int(match[50])

external_actionful_ratio = 0.0
if external_totals["active_slots"] > 0:
    external_actionful_ratio = round(
        external_totals["actionful_slots"] / external_totals["active_slots"],
        6,
    )

external_blocked_forward_ratio = 0.0
if external_totals["requested_forward"] > 0:
    external_blocked_forward_ratio = round(
        external_totals["blocked_forward"] / external_totals["requested_forward"],
        6,
    )

huge_bounded_actionful_ratio = 0.0
if huge_bounded_totals["selected"] > 0:
    huge_bounded_actionful_ratio = round(
        huge_bounded_totals["actionful"] / huge_bounded_totals["selected"],
        6,
    )

huge_bounded_blocked_forward_ratio = 0.0
if huge_bounded_totals["forward"] > 0:
    huge_bounded_blocked_forward_ratio = round(
        huge_bounded_totals["blocked_forward"] / huge_bounded_totals["forward"],
        6,
    )

huge_completion_congestion_aware_ratio = 0.0
if huge_completion_totals["invocations"] > 0:
    huge_completion_congestion_aware_ratio = round(
        huge_completion_totals["congestion_aware_invocations"] /
        huge_completion_totals["invocations"],
        6,
    )

huge_assignment_region_limited_ratio = 0.0
if huge_assignment_totals["invocations"] > 0:
    huge_assignment_region_limited_ratio = round(
        huge_assignment_totals["region_limited_invocations"] /
        huge_assignment_totals["invocations"],
        6,
    )
huge_assignment_binned_hit_ratio = 0.0
if huge_assignment_totals["tasks"] > 0:
    huge_assignment_binned_hit_ratio = round(
        huge_assignment_totals["binned_hits"] /
        huge_assignment_totals["tasks"],
        6,
    )

city_completion_penalty_task_ratio = 0.0
if city_completion_totals["tasks"] > 0:
    city_completion_penalty_task_ratio = round(
        city_completion_totals["penalty_tasks"] /
        city_completion_totals["tasks"],
        6,
    )

city_completion_penalty_mean = 0.0
if city_completion_totals["penalty_tasks"] > 0:
    city_completion_penalty_mean = round(
        city_completion_totals["penalty_sum"] /
        city_completion_totals["penalty_tasks"],
        6,
    )

city_completion_weight_mean = 0.0
city_completion_bin_size_mean = 0.0
if city_completion_totals["invocations"] > 0:
    city_completion_weight_mean = round(
        city_completion_totals["weight_sum"] /
        city_completion_totals["invocations"],
        6,
    )
    city_completion_bin_size_mean = round(
        city_completion_totals["bin_size_sum"] /
        city_completion_totals["invocations"],
        6,
    )

assignment_congestion_edge_count = (
    assignment_congestion_totals["refined_edges"] +
    assignment_congestion_totals["fallback_edges"]
)
assignment_congestion_penalized_edge_ratio = 0.0
if assignment_congestion_edge_count > 0:
    assignment_congestion_penalized_edge_ratio = round(
        assignment_congestion_totals["penalized_edges"] /
        assignment_congestion_edge_count,
        6,
    )

assignment_congestion_edge_penalty_mean = 0.0
if assignment_congestion_totals["penalized_edges"] > 0:
    assignment_congestion_edge_penalty_mean = round(
        assignment_congestion_totals["edge_penalty_sum"] /
        assignment_congestion_totals["penalized_edges"],
        6,
    )

assignment_congestion_task_penalty_mean = 0.0
if assignment_congestion_totals["tasks"] > 0:
    assignment_congestion_task_penalty_mean = round(
        assignment_congestion_totals["task_penalty_sum"] /
        assignment_congestion_totals["tasks"],
        6,
    )

assignment_congestion_task_weight_mean = 0.0
assignment_congestion_agent_weight_mean = 0.0
assignment_congestion_divisor_mean = 0.0
assignment_congestion_cap_mean = 0.0
assignment_congestion_bin_size_mean = 0.0
if assignment_congestion_totals["invocations"] > 0:
    assignment_congestion_task_weight_mean = round(
        assignment_congestion_totals["task_weight_sum"] /
        assignment_congestion_totals["invocations"],
        6,
    )
    assignment_congestion_agent_weight_mean = round(
        assignment_congestion_totals["agent_weight_sum"] /
        assignment_congestion_totals["invocations"],
        6,
    )
    assignment_congestion_divisor_mean = round(
        assignment_congestion_totals["divisor_sum"] /
        assignment_congestion_totals["invocations"],
        6,
    )
    assignment_congestion_cap_mean = round(
        assignment_congestion_totals["cap_sum"] /
        assignment_congestion_totals["invocations"],
        6,
    )
    assignment_congestion_bin_size_mean = round(
        assignment_congestion_totals["bin_size_sum"] /
        assignment_congestion_totals["invocations"],
        6,
    )

region_limited_candidate_keep_ratio = 0.0
if region_limited_candidate_totals["tasks"] > 0:
    region_limited_candidate_keep_ratio = round(
        region_limited_candidate_totals["kept"] /
        region_limited_candidate_totals["tasks"],
        6,
    )

region_limited_candidate_congestion_aware_ratio = 0.0
region_limited_candidate_balanced_ratio = 0.0
region_limited_candidate_balanced_kept_ratio = 0.0
region_limited_candidate_balanced_global_kept_ratio = 0.0
region_limited_candidate_budget_mean = 0.0
region_limited_candidate_active_bins_mean = 0.0
region_limited_candidate_balance_quota_mean = 0.0
region_limited_candidate_balance_reserve_pct_mean = 0.0
region_limited_candidate_balance_reserve_budget_mean = 0.0
if region_limited_candidate_totals["invocations"] > 0:
    region_limited_candidate_congestion_aware_ratio = round(
        region_limited_candidate_totals["congestion_aware_invocations"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
    region_limited_candidate_balanced_ratio = round(
        region_limited_candidate_totals["balanced_invocations"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
    region_limited_candidate_budget_mean = round(
        region_limited_candidate_totals["budget"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
    region_limited_candidate_active_bins_mean = round(
        region_limited_candidate_totals["active_bins"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
    region_limited_candidate_balance_quota_mean = round(
        region_limited_candidate_totals["balance_quota"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
    region_limited_candidate_balance_reserve_pct_mean = round(
        region_limited_candidate_totals["balanced_reserve_pct"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
    region_limited_candidate_balance_reserve_budget_mean = round(
        region_limited_candidate_totals["balanced_reserve_budget"] /
        region_limited_candidate_totals["invocations"],
        6,
    )
if region_limited_candidate_totals["kept"] > 0:
    region_limited_candidate_balanced_kept_ratio = round(
        region_limited_candidate_totals["balanced_kept"] /
        region_limited_candidate_totals["kept"],
        6,
    )
    region_limited_candidate_balanced_global_kept_ratio = round(
        region_limited_candidate_totals["balanced_global_kept"] /
        region_limited_candidate_totals["kept"],
        6,
    )

huge_bounded_local_yield_actions = (
    huge_bounded_totals["idle_pushes"] +
    huge_bounded_totals["idle_rotations"] +
    huge_bounded_totals["forced_local_moves"]
)

executor_staged_action_cap_mean = 0.0
if executor_staged_totals["samples"] > 0:
    executor_staged_action_cap_mean = round(
        executor_staged_totals["cap_sum"] /
        executor_staged_totals["samples"],
        6,
    )
executor_staged_action_throttle_ratio = 0.0
executor_staged_action_total_candidates = (
    executor_staged_totals["appended_nonwait"] +
    executor_staged_totals["throttle_skips"]
)
if executor_staged_action_total_candidates > 0:
    executor_staged_action_throttle_ratio = round(
        executor_staged_totals["throttle_skips"] /
        executor_staged_action_total_candidates,
        6,
    )

huge_bounded_pre_yield_attempt_ratio = 0.0
if huge_bounded_totals["selected"] > 0:
    huge_bounded_pre_yield_attempt_ratio = round(
        huge_bounded_totals["pre_yield_attempts"] /
        huge_bounded_totals["selected"],
        6,
    )

huge_bounded_pre_yield_success_ratio = 0.0
if huge_bounded_totals["pre_yield_attempts"] > 0:
    huge_bounded_pre_yield_success_ratio = round(
        huge_bounded_totals["pre_yield_successes"] /
        huge_bounded_totals["pre_yield_attempts"],
        6,
    )

huge_bounded_yield_chain_success_ratio = 0.0
huge_bounded_yield_chain_attempts = (
    huge_bounded_totals["yield_chain_successes"] +
    huge_bounded_totals["yield_chain_failures"]
)
if huge_bounded_yield_chain_attempts > 0:
    huge_bounded_yield_chain_success_ratio = round(
        huge_bounded_totals["yield_chain_successes"] /
        huge_bounded_yield_chain_attempts,
        6,
    )

huge_bounded_local_yield_actions_per_opportunity = 0.0
huge_bounded_local_yield_trigger_opportunities = (
    huge_bounded_totals["blocked_forward"] +
    huge_bounded_totals["pre_yield_attempts"]
)
if huge_bounded_local_yield_trigger_opportunities > 0:
    huge_bounded_local_yield_actions_per_opportunity = round(
        huge_bounded_local_yield_actions /
        huge_bounded_local_yield_trigger_opportunities,
        6,
    )

huge_bounded_yield_success_requester_task_event_10_ratio = 0.0
huge_bounded_yield_success_requester_task_event_50_ratio = 0.0
huge_bounded_yield_success_requester_task_event_200_ratio = 0.0
huge_bounded_yield_success_requester_task_event_300_ratio = 0.0
huge_bounded_yield_success_requester_eta_slack50_task_event_ratio = 0.0
huge_bounded_yield_success_requester_delay_adjusted_eta_slack50_task_event_ratio = 0.0
huge_bounded_yield_success_requester_eta_due_task_event_10_ratio = 0.0
huge_bounded_yield_success_requester_eta_due_task_event_50_ratio = 0.0
huge_bounded_yield_success_requester_eta_due_delay_adjusted_task_event_50_ratio = 0.0
huge_bounded_yield_success_requester_eta_due_expired_ratio = 0.0
huge_bounded_yield_success_requester_eta_due_delay_adjusted_expired_ratio = 0.0
huge_bounded_yield_success_requester_eta_due_delayed_ratio = 0.0
huge_bounded_yield_success_requester_reachable50_task_event_50_ratio = 0.0
huge_bounded_yield_success_requester_reachable50_task_event_50_with_margin_ratio = 0.0
huge_bounded_yield_success_requester_reachable50_eta_slack_task_event_ratio = 0.0
huge_bounded_yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event_ratio = 0.0
huge_bounded_yield_success_requester_reachable50_expired_ratio = 0.0
huge_bounded_yield_success_requester_reachable50_delayed_ratio = 0.0
huge_bounded_yield_success_any_task_event_10_ratio = 0.0
huge_bounded_yield_success_any_task_event_50_ratio = 0.0
huge_bounded_yield_success_any_task_event_200_ratio = 0.0
huge_bounded_yield_success_any_task_event_300_ratio = 0.0
if huge_bounded_totals["yield_success_probes"] > 0:
    huge_bounded_yield_success_requester_task_event_10_ratio = round(
        huge_bounded_totals["yield_success_requester_task_event_10"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_requester_task_event_50_ratio = round(
        huge_bounded_totals["yield_success_requester_task_event_50"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_requester_task_event_200_ratio = round(
        huge_bounded_totals["yield_success_requester_task_event_200"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_requester_task_event_300_ratio = round(
        huge_bounded_totals["yield_success_requester_task_event_300"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_requester_eta_slack50_task_event_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_slack50_task_event"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_requester_delay_adjusted_eta_slack50_task_event_ratio = round(
        huge_bounded_totals["yield_success_requester_delay_adjusted_eta_slack50_task_event"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
if huge_bounded_totals["yield_success_requester_eta_due_probes"] > 0:
    huge_bounded_yield_success_requester_eta_due_task_event_10_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_due_task_event_10"] /
        huge_bounded_totals["yield_success_requester_eta_due_probes"],
        6,
    )
    huge_bounded_yield_success_requester_eta_due_task_event_50_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_due_task_event_50"] /
        huge_bounded_totals["yield_success_requester_eta_due_probes"],
        6,
    )
    huge_bounded_yield_success_requester_eta_due_delay_adjusted_task_event_50_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_due_delay_adjusted_task_event_50"] /
        huge_bounded_totals["yield_success_requester_eta_due_probes"],
        6,
    )
    huge_bounded_yield_success_requester_eta_due_expired_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_due_expired"] /
        huge_bounded_totals["yield_success_requester_eta_due_probes"],
        6,
    )
    huge_bounded_yield_success_requester_eta_due_delay_adjusted_expired_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_due_delay_adjusted_expired"] /
        huge_bounded_totals["yield_success_requester_eta_due_probes"],
        6,
    )
    huge_bounded_yield_success_requester_eta_due_delayed_ratio = round(
        huge_bounded_totals["yield_success_requester_eta_due_delayed"] /
        huge_bounded_totals["yield_success_requester_eta_due_probes"],
        6,
    )
if huge_bounded_totals["yield_success_requester_reachable50_probes"] > 0:
    huge_bounded_yield_success_requester_reachable50_task_event_50_ratio = round(
        huge_bounded_totals["yield_success_requester_reachable50_task_event_50"] /
        huge_bounded_totals["yield_success_requester_reachable50_probes"],
        6,
    )
    huge_bounded_yield_success_requester_reachable50_task_event_50_with_margin_ratio = round(
        huge_bounded_totals["yield_success_requester_reachable50_task_event_50_with_margin"] /
        huge_bounded_totals["yield_success_requester_reachable50_probes"],
        6,
    )
    huge_bounded_yield_success_requester_reachable50_eta_slack_task_event_ratio = round(
        huge_bounded_totals["yield_success_requester_reachable50_eta_slack_task_event"] /
        huge_bounded_totals["yield_success_requester_reachable50_probes"],
        6,
    )
    huge_bounded_yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event_ratio = round(
        huge_bounded_totals["yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event"] /
        huge_bounded_totals["yield_success_requester_reachable50_probes"],
        6,
    )
    huge_bounded_yield_success_requester_reachable50_expired_ratio = round(
        huge_bounded_totals["yield_success_requester_reachable50_expired"] /
        huge_bounded_totals["yield_success_requester_reachable50_probes"],
        6,
    )
    huge_bounded_yield_success_requester_reachable50_delayed_ratio = round(
        huge_bounded_totals["yield_success_requester_reachable50_delayed"] /
        huge_bounded_totals["yield_success_requester_reachable50_probes"],
        6,
    )
if huge_bounded_totals["yield_success_probes"] > 0:
    huge_bounded_yield_success_any_task_event_10_ratio = round(
        huge_bounded_totals["yield_success_any_task_event_10"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_any_task_event_50_ratio = round(
        huge_bounded_totals["yield_success_any_task_event_50"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_any_task_event_200_ratio = round(
        huge_bounded_totals["yield_success_any_task_event_200"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )
    huge_bounded_yield_success_any_task_event_300_ratio = round(
        huge_bounded_totals["yield_success_any_task_event_300"] /
        huge_bounded_totals["yield_success_probes"],
        6,
    )

def percentile(values, pct):
    if not values:
        return 0.0
    ordered = sorted(float(value) for value in values)
    if len(ordered) == 1:
        return round(ordered[0], 6)
    rank = max(0, min(len(ordered) - 1, math.ceil(pct * len(ordered)) - 1))
    return round(ordered[rank], 6)

def canonical_fallback_reason(reason):
    if reason in ("goal_close_stagnation", "predicted_goal_close_stagnation"):
        return "goal_close_stagnation"
    if reason in (
        "conflict_induced_stagnation",
        "predicted_conflict_induced_stagnation",
    ):
        return "conflict_induced_stagnation"
    return "other"

def mean_or_zero(values):
    if not values:
        return 0.0
    return round(sum(values) / len(values), 6)

def ratio_or_zero(numerator, denominator):
    if denominator <= 0:
        return 0.0
    return numerator / denominator

def short_horizon_share(records, threshold=2):
    if not records:
        return 0.0
    short_count = sum(1 for record in records if record["horizon"] <= threshold)
    return round(short_count / len(records), 6)

def exact_other_bucket(reason):
    if reason == "frontier_collapse_low_actionful":
        return "frontier_collapse_low_actionful"
    if reason == "turn_setup_low_actionful":
        return "turn_setup_low_actionful"
    if reason == "raw_blocked_forward_ratio":
        return "raw_blocked_forward_ratio"
    if reason == "blocked_forward_ratio":
        return "blocked_forward_ratio"
    if reason == "sparse_step0_early_fallback":
        return "sparse_step0_early_fallback"
    if reason == "sparse_low_actionful_ratio":
        return "sparse_low_actionful_ratio"
    if reason == "low_actionful_ratio":
        return "low_actionful_ratio"
    return "other_misc"

episode_records = []
if log_text:
    episode_matches = re.findall(
        r"\[LORR_EXTERNAL_PLANNER_EPISODE\]\s+(?:planner_cycle=\d+\s+)?"
        r"planner_ms=([0-9eE+\-.]+)\s+"
        r"used_facade=(\d+)\s+horizon=(\d+)\s+profile=([^\s]+)\s+reason=([^\s]+)\s+"
        r"shadow_reason=([^\s]+)\s+active_slots=(\d+)\s+actionful_slots=(\d+)\s+requested_fw=(\d+)\s+"
        r"accepted_fw=(\d+)\s+blocked_fw=(\d+)\s+shadow_probe=(\d+)\s+"
        r"shadow_solved_clusters=(\d+)\s+shadow_improved_clusters=(\d+)\s+"
        r"shadow_cluster_agents=(\d+)\s+shadow_max_cluster_size=(\d+)\s+"
        r"shadow_baseline_actionful=(\d+)\s+shadow_baseline_accepted_fw=(\d+)\s+"
        r"shadow_step2_actionful=(\d+)\s+shadow_step2_accepted_fw=(\d+)\s+"
        r"destroy_repair_shadow_probe=(\d+)\s+"
        r"destroy_repair_shadow_solved_clusters=(\d+)\s+"
        r"destroy_repair_shadow_improved_clusters=(\d+)\s+"
        r"destroy_repair_shadow_cluster_agents=(\d+)\s+"
        r"destroy_repair_shadow_max_cluster_size=(\d+)\s+"
        r"destroy_repair_shadow_baseline_actionful=(\d+)\s+"
        r"destroy_repair_shadow_baseline_accepted_fw=(\d+)\s+"
        r"destroy_repair_shadow_repair_actionful=(\d+)\s+"
        r"destroy_repair_shadow_repair_accepted_fw=(\d+)\s+"
        r"blocked_forward_shadow_probe=(\d+)\s+"
        r"blocked_forward_shadow_solved_clusters=(\d+)\s+"
        r"blocked_forward_shadow_improved_clusters=(\d+)\s+"
        r"blocked_forward_shadow_cluster_agents=(\d+)\s+"
        r"blocked_forward_shadow_max_cluster_size=(\d+)\s+"
        r"blocked_forward_shadow_baseline_actionful=(\d+)\s+"
        r"blocked_forward_shadow_baseline_accepted_fw=(\d+)\s+"
        r"blocked_forward_shadow_repair_actionful=(\d+)\s+"
        r"blocked_forward_shadow_repair_accepted_fw=(\d+)\s+"
        r"windowed_subset_profile_episode=(\d+)\s+"
        r"windowed_subset_profile_focus_agents=(\d+)\s+"
        r"windowed_subset_profile_unresolved_forward_agents=(\d+)\s+"
        r"windowed_subset_profile_contested_forward_agents=(\d+)\s+"
        r"windowed_subset_profile_terminal_wait_agents=(\d+)\s+"
        r"windowed_subset_profile_cluster_count=(\d+)\s+"
        r"windowed_subset_profile_max_cluster_size=(\d+)\s+"
        r"windowed_subset_profile_repaired_clusters=(\d+)\s+"
        r"windowed_subset_profile_improved_clusters=(\d+)\s+"
        r"windowed_subset_profile_repaired_agents=(\d+)\s+"
        r"windowed_subset_attempt=(\d+)\s+"
        r"windowed_subset_commit=(\d+)\s+"
        r"windowed_subset_focus_agents=(\d+)\s+"
        r"windowed_subset_unresolved_forward_agents=(\d+)\s+"
        r"windowed_subset_contested_forward_agents=(\d+)\s+"
        r"windowed_subset_terminal_wait_agents=(\d+)\s+"
        r"windowed_subset_cluster_count=(\d+)\s+"
        r"windowed_subset_max_cluster_size=(\d+)\s+"
        r"windowed_subset_repaired_clusters=(\d+)\s+"
        r"windowed_subset_improved_clusters=(\d+)\s+"
        r"windowed_subset_repaired_agents=(\d+)\s+"
        r"windowed_subset_active_slots=(\d+)\s+"
        r"windowed_subset_actionful_slots=(\d+)\s+"
        r"windowed_subset_requested_fw=(\d+)\s+"
        r"windowed_subset_accepted_fw=(\d+)\s+"
        r"windowed_subset_blocked_fw=(\d+)\s+"
        r"windowed_subset_reason=([^\s]+)",
        log_text,
    )
    for match in episode_matches:
        episode_records.append(
            {
                "planner_ms": float(match[0]),
                "used_facade": int(match[1]),
                "horizon": int(match[2]),
                "profile": match[3],
                "reason": match[4],
                "shadow_reason": match[5],
                "active_slots": int(match[6]),
                "actionful_slots": int(match[7]),
                "requested_forward": int(match[8]),
                "accepted_forward": int(match[9]),
                "blocked_forward": int(match[10]),
                "shadow_probe": int(match[11]),
                "shadow_solved_clusters": int(match[12]),
                "shadow_improved_clusters": int(match[13]),
                "shadow_cluster_agents": int(match[14]),
                "shadow_max_cluster_size": int(match[15]),
                "shadow_baseline_actionful": int(match[16]),
                "shadow_baseline_accepted_forward": int(match[17]),
                "shadow_step2_actionful": int(match[18]),
                "shadow_step2_accepted_forward": int(match[19]),
                "destroy_repair_shadow_probe": int(match[20]),
                "destroy_repair_shadow_solved_clusters": int(match[21]),
                "destroy_repair_shadow_improved_clusters": int(match[22]),
                "destroy_repair_shadow_cluster_agents": int(match[23]),
                "destroy_repair_shadow_max_cluster_size": int(match[24]),
                "destroy_repair_shadow_baseline_actionful": int(match[25]),
                "destroy_repair_shadow_baseline_accepted_forward": int(match[26]),
                "destroy_repair_shadow_repair_actionful": int(match[27]),
                "destroy_repair_shadow_repair_accepted_forward": int(match[28]),
                "blocked_forward_shadow_probe": int(match[29]),
                "blocked_forward_shadow_solved_clusters": int(match[30]),
                "blocked_forward_shadow_improved_clusters": int(match[31]),
                "blocked_forward_shadow_cluster_agents": int(match[32]),
                "blocked_forward_shadow_max_cluster_size": int(match[33]),
                "blocked_forward_shadow_baseline_actionful": int(match[34]),
                "blocked_forward_shadow_baseline_accepted_forward": int(match[35]),
                "blocked_forward_shadow_repair_actionful": int(match[36]),
                "blocked_forward_shadow_repair_accepted_forward": int(match[37]),
                "windowed_subset_profile_episode": int(match[38]),
                "windowed_subset_profile_focus_agents": int(match[39]),
                "windowed_subset_profile_unresolved_forward_agents": int(match[40]),
                "windowed_subset_profile_contested_forward_agents": int(match[41]),
                "windowed_subset_profile_terminal_wait_agents": int(match[42]),
                "windowed_subset_profile_cluster_count": int(match[43]),
                "windowed_subset_profile_max_cluster_size": int(match[44]),
                "windowed_subset_profile_repaired_clusters": int(match[45]),
                "windowed_subset_profile_improved_clusters": int(match[46]),
                "windowed_subset_profile_repaired_agents": int(match[47]),
                "windowed_subset_attempt": int(match[48]),
                "windowed_subset_commit": int(match[49]),
                "windowed_subset_focus_agents": int(match[50]),
                "windowed_subset_unresolved_forward_agents": int(match[51]),
                "windowed_subset_contested_forward_agents": int(match[52]),
                "windowed_subset_terminal_wait_agents": int(match[53]),
                "windowed_subset_cluster_count": int(match[54]),
                "windowed_subset_max_cluster_size": int(match[55]),
                "windowed_subset_repaired_clusters": int(match[56]),
                "windowed_subset_improved_clusters": int(match[57]),
                "windowed_subset_repaired_agents": int(match[58]),
                "windowed_subset_active_slots": int(match[59]),
                "windowed_subset_actionful_slots": int(match[60]),
                "windowed_subset_requested_forward": int(match[61]),
                "windowed_subset_accepted_forward": int(match[62]),
                "windowed_subset_blocked_forward": int(match[63]),
                "windowed_subset_reason": match[64],
                "primary_pipeline_lane": "n/a",
                "primary_pipeline_build_attempted": 0,
                "primary_pipeline_build_succeeded": 0,
                "short_horizon_subset_primary_attempt": 0,
                "short_horizon_subset_primary_commit": 0,
                "short_horizon_subset_primary_profile": "n/a",
                "short_horizon_subset_primary_reason": "n/a",
                "short_horizon_subset_primary_frontier_size": 0,
                "short_horizon_subset_primary_subset_size": 0,
                "short_horizon_subset_primary_horizon": 0,
                "short_horizon_subset_primary_base_accepted_forward": 0,
                "short_horizon_subset_primary_final_accepted_forward": 0,
                "short_horizon_subset_primary_base_blocked_forward": 0,
                "short_horizon_subset_primary_final_blocked_forward": 0,
                "short_horizon_subset_primary_base_actionful_slots": 0,
                "short_horizon_subset_primary_final_actionful_slots": 0,
                "short_horizon_subset_primary_changed_agents": 0,
                "short_horizon_subset_primary_changed_slots": 0,
                "short_horizon_subset_primary_solved_clusters": 0,
                "short_horizon_subset_primary_cluster_count": 0,
                "short_horizon_subset_primary_max_cluster_size": 0,
                "short_horizon_subset_primary_near_goal_agents": 0,
                "short_horizon_subset_primary_contested_agents": 0,
                "short_horizon_subset_primary_step0_pair_bucket_count": 0,
                "short_horizon_subset_primary_step0_pair_plus_one_candidate_count": 0,
                "short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count": 0,
                "short_horizon_subset_primary_step0_selector_contested_pair_selected_count": 0,
                "short_horizon_subset_primary_executor_pair_plus_one_expanded_count": 0,
                "short_horizon_subset_primary_step0_pair_plus_one_unselected_count": 0,
            }
        )

primary_pipeline_episode_matches = []
if log_text:
    primary_pipeline_episode_matches = re.findall(
        r"primary_pipeline_lane=([^\s]+)\s+"
        r"primary_pipeline_build_attempted=(\d+)\s+"
        r"primary_pipeline_build_succeeded=(\d+)",
        log_text,
    )
    for index, match in enumerate(primary_pipeline_episode_matches):
        if index >= len(episode_records):
            break
        episode_records[index].update(
            {
                "primary_pipeline_lane": match[0],
                "primary_pipeline_build_attempted": int(match[1]),
                "primary_pipeline_build_succeeded": int(match[2]),
            }
        )

subset_primary_episode_matches = []
if log_text:
    subset_primary_episode_matches = re.findall(
        r"short_horizon_subset_primary_attempt=(\d+)\s+"
        r"short_horizon_subset_primary_commit=(\d+)\s+"
        r"short_horizon_subset_primary_profile=([^\s]+)\s+"
        r"short_horizon_subset_primary_reason=([^\s]+)\s+"
        r"short_horizon_subset_primary_frontier_size=(\d+)\s+"
        r"short_horizon_subset_primary_subset_size=(\d+)\s+"
        r"short_horizon_subset_primary_horizon=(\d+)\s+"
        r"short_horizon_subset_primary_base_accepted_fw=(\d+)\s+"
        r"short_horizon_subset_primary_final_accepted_fw=(\d+)\s+"
        r"short_horizon_subset_primary_base_blocked_fw=(\d+)\s+"
        r"short_horizon_subset_primary_final_blocked_fw=(\d+)\s+"
        r"short_horizon_subset_primary_base_actionful_slots=(\d+)\s+"
        r"short_horizon_subset_primary_final_actionful_slots=(\d+)\s+"
        r"short_horizon_subset_primary_changed_agents=(\d+)\s+"
        r"short_horizon_subset_primary_changed_slots=(\d+)\s+"
        r"short_horizon_subset_primary_solved_clusters=(\d+)\s+"
        r"short_horizon_subset_primary_cluster_count=(\d+)\s+"
        r"short_horizon_subset_primary_max_cluster_size=(\d+)\s+"
        r"short_horizon_subset_primary_near_goal_agents=(\d+)\s+"
        r"short_horizon_subset_primary_contested_agents=(\d+)\s+"
        r"short_horizon_subset_primary_step0_pair_bucket_count=(\d+)\s+"
        r"short_horizon_subset_primary_step0_pair_plus_one_candidate_count=(\d+)\s+"
        r"short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count=(\d+)\s+"
        r"short_horizon_subset_primary_step0_selector_contested_pair_selected_count=(\d+)\s+"
        r"short_horizon_subset_primary_executor_pair_plus_one_expanded_count=(\d+)\s+"
        r"short_horizon_subset_primary_step0_pair_plus_one_unselected_count=(\d+)",
        log_text,
    )
    for index, match in enumerate(subset_primary_episode_matches):
        if index >= len(episode_records):
            break
        episode_records[index].update(
            {
                "short_horizon_subset_primary_attempt": int(match[0]),
                "short_horizon_subset_primary_commit": int(match[1]),
                "short_horizon_subset_primary_profile": match[2],
                "short_horizon_subset_primary_reason": match[3],
                "short_horizon_subset_primary_frontier_size": int(match[4]),
                "short_horizon_subset_primary_subset_size": int(match[5]),
                "short_horizon_subset_primary_horizon": int(match[6]),
                "short_horizon_subset_primary_base_accepted_forward": int(match[7]),
                "short_horizon_subset_primary_final_accepted_forward": int(match[8]),
                "short_horizon_subset_primary_base_blocked_forward": int(match[9]),
                "short_horizon_subset_primary_final_blocked_forward": int(match[10]),
                "short_horizon_subset_primary_base_actionful_slots": int(match[11]),
                "short_horizon_subset_primary_final_actionful_slots": int(match[12]),
                "short_horizon_subset_primary_changed_agents": int(match[13]),
                "short_horizon_subset_primary_changed_slots": int(match[14]),
                "short_horizon_subset_primary_solved_clusters": int(match[15]),
                "short_horizon_subset_primary_cluster_count": int(match[16]),
                "short_horizon_subset_primary_max_cluster_size": int(match[17]),
                "short_horizon_subset_primary_near_goal_agents": int(match[18]),
                "short_horizon_subset_primary_contested_agents": int(match[19]),
                "short_horizon_subset_primary_step0_pair_bucket_count": int(match[20]),
                "short_horizon_subset_primary_step0_pair_plus_one_candidate_count": int(match[21]),
                "short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count": int(match[22]),
                "short_horizon_subset_primary_step0_selector_contested_pair_selected_count": int(match[23]),
                "short_horizon_subset_primary_executor_pair_plus_one_expanded_count": int(match[24]),
                "short_horizon_subset_primary_step0_pair_plus_one_unselected_count": int(match[25]),
            }
        )

strict_gate_episode_records = []
if log_text:
    strict_gate_episode_matches = re.findall(
        r"\[LORR_STRICT_SHORT_HORIZON_GATE_EPISODE\]\s+checked=(\d+)\s+admitted=(\d+)\s+"
        r"profile=([^\s]+)\s+focus_agents=(\d+)\s+near_goal_agents=(\d+)\s+"
        r"contested_agents=(\d+)\s+cluster_count=(\d+)\s+max_cluster_size=(\d+)",
        log_text,
    )
    for match in strict_gate_episode_matches:
        strict_gate_episode_records.append(
            {
                "checked": int(match[0]),
                "admitted": int(match[1]),
                "profile": match[2],
                "focus_agents": int(match[3]),
                "near_goal_agents": int(match[4]),
                "contested_agents": int(match[5]),
                "cluster_count": int(match[6]),
                "max_cluster_size": int(match[7]),
            }
        )

open_structured_repair_records = []
if log_text:
    for line in re.findall(
        r"^\[LORR_OPEN_STRUCTURED_REPAIR_TRACE\].*$",
        log_text,
        flags=re.MULTILINE,
    ):
        fields = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))

        def int_field(name):
            value = fields.get(name)
            if value is None:
                return 0
            try:
                return int(value)
            except ValueError:
                return 0

        open_structured_repair_records.append(
            {
                "timestep": int_field("timestep"),
                "planner_cycle": int_field("planner_cycle"),
                "eligible": int_field("eligible"),
                "reason_bucket": fields.get("reason_bucket", "unknown"),
                "shape": fields.get("shape", "unknown"),
                "base_profile": fields.get("base_profile", "unknown"),
                "base_reason": fields.get("base_reason", "unknown"),
                "base_shadow_reason": fields.get("base_shadow_reason", "unknown"),
                "candidate_success": int_field("candidate_success"),
                "committed": int_field("committed"),
                "gate_reason": fields.get("gate_reason", "unknown"),
                "rollout_checked": int_field("rollout_checked"),
                "rollout_apply_steps": int_field("rollout_apply_steps"),
                "rollout_steps": int_field("rollout_steps"),
                "rollout_gate_reason": fields.get("rollout_gate_reason", "unknown"),
                "repair_reason": fields.get("repair_reason", "unknown"),
                "focus_agents": int_field("focus_agents"),
                "unresolved_forward_agents": int_field("unresolved_forward_agents"),
                "contested_forward_agents": int_field("contested_forward_agents"),
                "terminal_wait_agents": int_field("terminal_wait_agents"),
                "cluster_count": int_field("cluster_count"),
                "max_cluster_size": int_field("max_cluster_size"),
                "singleton_cluster_count": int_field("singleton_cluster_count"),
                "large_cluster_count": int_field("large_cluster_count"),
                "base_actionful_slots": int_field("base_actionful_slots"),
                "repair_actionful_slots": int_field("repair_actionful_slots"),
                "base_accepted_forward": int_field("base_accepted_fw"),
                "repair_accepted_forward": int_field("repair_accepted_fw"),
                "base_blocked_forward": int_field("base_blocked_fw"),
                "repair_blocked_forward": int_field("repair_blocked_fw"),
                "competitor_actionful_slots": int_field("competitor_actionful_slots"),
                "competitor_accepted_forward": int_field("competitor_accepted_fw"),
                "competitor_blocked_forward": int_field("competitor_blocked_fw"),
                "base_rollout_actionful_slots": int_field("base_rollout_actionful_slots"),
                "repair_rollout_actionful_slots": int_field("repair_rollout_actionful_slots"),
                "base_rollout_accepted_forward": int_field("base_rollout_accepted_fw"),
                "repair_rollout_accepted_forward": int_field("repair_rollout_accepted_fw"),
                "base_rollout_blocked_forward": int_field("base_rollout_blocked_fw"),
                "repair_rollout_blocked_forward": int_field("repair_rollout_blocked_fw"),
                "base_rollout_active_slots": int_field("base_rollout_active_slots"),
                "repair_rollout_active_slots": int_field("repair_rollout_active_slots"),
                "base_rollout_requested_forward": int_field("base_rollout_requested_fw"),
                "repair_rollout_requested_forward": int_field("repair_rollout_requested_fw"),
                "immediate_accepted_gain": int_field("immediate_accepted_gain"),
                "immediate_actionful_gain": int_field("immediate_actionful_gain"),
                "immediate_blocked_reduction": int_field("immediate_blocked_reduction"),
                "rollout_accepted_gain": int_field("rollout_accepted_gain"),
                "rollout_actionful_gain": int_field("rollout_actionful_gain"),
                "rollout_blocked_reduction": int_field("rollout_blocked_reduction"),
                "combined_accepted_gain": int_field("combined_accepted_gain"),
                "combined_actionful_gain": int_field("combined_actionful_gain"),
                "combined_blocked_reduction": int_field("combined_blocked_reduction"),
            }
        )

epibt_macro_proposal_records = []
if log_text:
    for line in re.findall(
        r"^\[LORR_EPIBT_MACRO_PROPOSAL\].*$",
        log_text,
        flags=re.MULTILINE,
    ):
        fields = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))

        def int_field(name):
            value = fields.get(name)
            if value is None:
                return 0
            try:
                return int(value)
            except ValueError:
                return 0

        base_accepted = int_field("base_accepted_fw")
        macro_accepted = int_field("macro_accepted_fw")
        base_blocked = int_field("base_blocked_fw")
        macro_blocked = int_field("macro_blocked_fw")
        base_actionful = int_field("base_actionful_slots")
        macro_actionful = int_field("macro_actionful_slots")
        epibt_macro_proposal_records.append(
            {
                "timestep": int_field("timestep"),
                "planner_cycle": int_field("planner_cycle"),
                "committed": int_field("committed"),
                "reason": fields.get("reason", "unknown"),
                "rollout_gate_reason": fields.get("rollout_gate_reason", "unknown"),
                "pre_rollout_gate_reason": fields.get(
                    "pre_rollout_gate_reason", "unknown"
                ),
                "secondary_gate_reason": fields.get("secondary_gate_reason", "unknown"),
                "base_gate_reason": fields.get("base_gate_reason", "unknown"),
                "changed_agents": int_field("changed_agents"),
                "changed_slots": int_field("changed_slots"),
                "base_accepted_forward": base_accepted,
                "macro_accepted_forward": macro_accepted,
                "base_blocked_forward": base_blocked,
                "macro_blocked_forward": macro_blocked,
                "base_actionful_slots": base_actionful,
                "macro_actionful_slots": macro_actionful,
                "accepted_gain": macro_accepted - base_accepted,
                "blocked_reduction": base_blocked - macro_blocked,
                "actionful_gain": macro_actionful - base_actionful,
                "rollout_checked": int_field("rollout_checked"),
                "rollout_apply_steps": int_field("rollout_apply_steps"),
                "rollout_steps": int_field("rollout_steps"),
                "base_rollout_actionful_slots": int_field("base_rollout_actionful_slots"),
                "macro_rollout_actionful_slots": int_field("macro_rollout_actionful_slots"),
                "base_rollout_accepted_forward": int_field("base_rollout_accepted_fw"),
                "macro_rollout_accepted_forward": int_field("macro_rollout_accepted_fw"),
                "base_rollout_blocked_forward": int_field("base_rollout_blocked_fw"),
                "macro_rollout_blocked_forward": int_field("macro_rollout_blocked_fw"),
                "immediate_accepted_gain": int_field("immediate_accepted_gain"),
                "immediate_actionful_gain": int_field("immediate_actionful_gain"),
                "immediate_blocked_reduction": int_field("immediate_blocked_reduction"),
                "rollout_accepted_gain": int_field("rollout_accepted_gain"),
                "rollout_actionful_gain": int_field("rollout_actionful_gain"),
                "rollout_blocked_reduction": int_field("rollout_blocked_reduction"),
                "combined_accepted_gain": int_field("combined_accepted_gain"),
                "combined_actionful_gain": int_field("combined_actionful_gain"),
                "combined_blocked_reduction": int_field("combined_blocked_reduction"),
                "pre_rollout_checked": int_field("pre_rollout_checked"),
                "pre_rollout_admitted": int_field("pre_rollout_admitted"),
                "pre_rollout_fallback_imminent": int_field(
                    "pre_rollout_fallback_imminent"
                ),
                "pre_rollout_low_actionful_high_blocked": int_field(
                    "pre_rollout_low_actionful_high_blocked"
                ),
                "pre_rollout_severe_blocked": int_field("pre_rollout_severe_blocked"),
                "pre_rollout_immediate_strong_gain": int_field(
                    "pre_rollout_immediate_strong_gain"
                ),
                "pre_rollout_low_quality_immediate_supported": int_field(
                    "pre_rollout_low_quality_immediate_supported"
                ),
                "pre_rollout_base_actionful_ratio_milli": int_field(
                    "pre_rollout_base_actionful_ratio_milli"
                ),
                "pre_rollout_base_blocked_ratio_milli": int_field(
                    "pre_rollout_base_blocked_ratio_milli"
                ),
                "pre_rollout_immediate_accepted_gain": int_field(
                    "pre_rollout_immediate_accepted_gain"
                ),
                "pre_rollout_immediate_blocked_reduction": int_field(
                    "pre_rollout_immediate_blocked_reduction"
                ),
                "secondary_checked": int_field("secondary_checked"),
                "secondary_admitted": int_field("secondary_admitted"),
                "secondary_fallback_imminent": int_field("secondary_fallback_imminent"),
                "secondary_low_actionful_high_blocked": int_field(
                    "secondary_low_actionful_high_blocked"
                ),
                "secondary_severe_blocked": int_field("secondary_severe_blocked"),
                "secondary_high_rollout_gain": int_field("secondary_high_rollout_gain"),
                "secondary_low_quality_combined_supported": int_field(
                    "secondary_low_quality_combined_supported"
                ),
                "secondary_base_actionful_ratio_milli": int_field(
                    "secondary_base_actionful_ratio_milli"
                ),
                "secondary_base_blocked_ratio_milli": int_field(
                    "secondary_base_blocked_ratio_milli"
                ),
                "base_gate_checked": int_field("base_gate_checked"),
                "base_gate_admitted": int_field("base_gate_admitted"),
                "base_gate_high_blocked_count": int_field(
                    "base_gate_high_blocked_count"
                ),
                "base_gate_low_actionful_ratio": int_field(
                    "base_gate_low_actionful_ratio"
                ),
                "base_gate_high_blocked_ratio": int_field(
                    "base_gate_high_blocked_ratio"
                ),
                "base_gate_fallback_imminent": int_field(
                    "base_gate_fallback_imminent"
                ),
                "base_gate_actionful_ratio_milli": int_field(
                    "base_gate_actionful_ratio_milli"
                ),
                "base_gate_blocked_ratio_milli": int_field(
                    "base_gate_blocked_ratio_milli"
                ),
            }
        )

proposal_arbitration_records = []
if log_text:
    for line in re.findall(
        r"^\[LORR_PROPOSAL_ARBITRATION\].*$",
        log_text,
        flags=re.MULTILINE,
    ):
        fields = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))

        def int_field(name):
            value = fields.get(name)
            if value is None:
                return 0
            try:
                return int(value)
            except ValueError:
                return 0

        source = fields.get("source", "unknown")
        selected_source = fields.get("selected_source", "unknown")
        proposal_arbitration_records.append(
            {
                "timestep": int_field("timestep"),
                "planner_cycle": int_field("planner_cycle"),
                "selected_source": selected_source,
                "source": source,
                "selected": 1 if source == selected_source else 0,
                "eligible": int_field("eligible"),
                "success": int_field("success"),
                "profile": fields.get("profile", "unknown"),
                "lane": fields.get("lane", "unknown"),
                "accepted_forward": int_field("accepted_fw"),
                "blocked_forward": int_field("blocked_fw"),
                "actionful_slots": int_field("actionful_slots"),
                "rollout_checked": int_field("rollout_checked"),
                "rollout_pre_gate_skipped": int_field("rollout_pre_gate_skipped"),
                "rollout_base_cache_hit": int_field("rollout_base_cache_hit"),
                "budget_skipped": int_field("budget_skipped"),
                "budget_remaining_ms": int_field("budget_remaining_ms"),
                "budget_required_ms": int_field("budget_required_ms"),
                "budget_skip_reason": fields.get("budget_skip_reason", "unknown"),
                "rollout_gate_reason": fields.get("rollout_gate_reason", "unknown"),
                "combined_accepted_gain": int_field("combined_accepted_gain"),
                "combined_blocked_reduction": int_field("combined_blocked_reduction"),
                "combined_actionful_gain": int_field("combined_actionful_gain"),
            }
        )

proposal_arbitration_selected_records = [
    record for record in proposal_arbitration_records if record["selected"] == 1
]
proposal_arbitration_cycles = {
    (record["timestep"], record["planner_cycle"])
    for record in proposal_arbitration_records
}

success_episode_planner_ms = [
    record["planner_ms"] for record in episode_records if record["used_facade"] == 1
]
fallback_episode_records = [
    record for record in episode_records if record["used_facade"] == 0
]
fallback_episode_planner_ms = [
    record["planner_ms"] for record in fallback_episode_records
]
goal_close_fallback_records = [
    record
    for record in fallback_episode_records
    if canonical_fallback_reason(record["reason"]) == "goal_close_stagnation"
]
conflict_fallback_records = [
    record
    for record in fallback_episode_records
    if canonical_fallback_reason(record["reason"]) == "conflict_induced_stagnation"
]
other_fallback_records = [
    record
    for record in fallback_episode_records
    if canonical_fallback_reason(record["reason"]) == "other"
]
raw_blocked_fallback_records = [
    record for record in fallback_episode_records
    if exact_other_bucket(record["reason"]) == "raw_blocked_forward_ratio"
]
blocked_fallback_records = [
    record for record in fallback_episode_records
    if exact_other_bucket(record["reason"]) == "blocked_forward_ratio"
]
sparse_step0_fallback_records = [
    record for record in fallback_episode_records
    if exact_other_bucket(record["reason"]) == "sparse_step0_early_fallback"
]
low_actionful_fallback_records = [
    record for record in fallback_episode_records
    if exact_other_bucket(record["reason"]) == "low_actionful_ratio"
]
sparse_low_actionful_fallback_records = [
    record for record in fallback_episode_records
    if exact_other_bucket(record["reason"]) == "sparse_low_actionful_ratio"
]
windowed_subset_attempt_records = [
    record for record in episode_records if record["windowed_subset_attempt"] == 1
]
windowed_subset_commit_records = [
    record for record in windowed_subset_attempt_records
    if record["windowed_subset_commit"] == 1
]
windowed_subset_fallback_records = [
    record for record in windowed_subset_attempt_records
    if record["windowed_subset_commit"] == 0
]
strict_gate_checked_records = [
    record for record in strict_gate_episode_records if record["checked"] == 1
]
strict_gate_admit_records = [
    record for record in strict_gate_checked_records if record["admitted"] == 1
]
strict_gate_reject_records = [
    record for record in strict_gate_checked_records if record["admitted"] == 0
]
fallback_reason_mode = None
other_exact_reason_mode = None
windowed_subset_fallback_reason_mode = None
if episode_records:
    fallback_reason_counts = collections.Counter(
        canonical_fallback_reason(record["reason"])
        for record in fallback_episode_records
    )
    if fallback_reason_counts:
        fallback_reason_mode = sorted(
            fallback_reason_counts.items(),
            key=lambda item: (-item[1], item[0]),
        )[0][0]
    other_exact_reason_counts = collections.Counter(
        exact_other_bucket(record["reason"])
        for record in other_fallback_records
    )
    if other_exact_reason_counts:
        other_exact_reason_mode = sorted(
            other_exact_reason_counts.items(),
            key=lambda item: (-item[1], item[0]),
        )[0][0]
    windowed_subset_fallback_reason_counts = collections.Counter(
        record["windowed_subset_reason"] for record in windowed_subset_fallback_records
    )
    if windowed_subset_fallback_reason_counts:
        windowed_subset_fallback_reason_mode = sorted(
            windowed_subset_fallback_reason_counts.items(),
            key=lambda item: (-item[1], item[0]),
        )[0][0]

entry_timeouts = payload.get("numEntryTimeouts") if payload else None
if log_text:
    log_timeout_count = len(re.findall(r"planner timeout", log_text))
    if entry_timeouts is None or entry_timeouts == 0:
        entry_timeouts = log_timeout_count

summary = {
    "case_id": case_id,
    "input_file": input_file,
    "simulation_time": sim_time,
    "status": status,
    "exit_code": exit_code,
    "timed_out": timed_out,
    "memory_exceeded": memory_exceeded,
    "wall_sec": wall_sec,
    "maxrss_kb": maxrss_kb,
    "peak_rss_kb": peak_rss_kb if peak_rss_kb is not None else maxrss_kb,
    "memory_limit_gib": memory_limit_gib,
    "memory_limit_kb": memory_limit_kb,
    "cuda_visible_devices": cuda_visible if cuda_visible else None,
    "benchmark_mode": "clean_default" if clean_default_mode else "standard",
    "clean_default_env_scrubbed": clean_default_mode,
    "fail_on_iron_rhythm_floor": fail_on_iron_rhythm_floor,
    "iron_rhythm_floor_failed": iron_rhythm_floor_failed,
    "fail_on_iron_rhythm_total_floor": fail_on_iron_rhythm_total_floor,
    "iron_rhythm_total_floor_failed": iron_rhythm_total_floor_failed,
    "fail_on_task_finished_floor": fail_on_task_finished_floor,
    "task_finished_floor_failed": task_finished_floor_failed,
    "active_lorr_env": active_lorr_env,
    "active_lorr_env_file": str(active_lorr_env_file),
    "output_json": str(output_json),
    "log_file": str(log_file),
    "metrics": {
        "numTaskFinished": num_task_finished,
        "taskFinishedFloor": task_finished_floor,
        "taskFinishedFloorMargin": task_finished_floor_margin,
        "numEntryTimeouts": entry_timeouts,
        "numPlannerErrors": payload.get("numPlannerErrors") if payload else None,
        "numScheduleErrors": payload.get("numScheduleErrors") if payload else None,
        "makespan": payload.get("makespan") if payload else None,
        "plannerEpisodes": len(planner_times),
        "plannerTimeTotalSec": round(sum(planner_times), 6) if planner_times else 0.0,
        "plannerTimeMeanSec": round(sum(planner_times) / len(planner_times), 6) if planner_times else 0.0,
        "plannerTimeMaxSec": round(max(planner_times), 6) if planner_times else 0.0,
        "guidedRelaxFusedChunks": relax_totals["fused_chunks"],
        "guidedRelaxFallbackChunks": relax_totals["fallback_chunks"],
        "guidedRelaxFusedKernelLaunches": relax_totals["fused_kernel_launches"],
        "guidedRelaxFallbackKernelLaunches": relax_totals["fallback_kernel_launches"],
        "guidedRelaxFusedTargetBatchHits": relax_totals["fused_target_batch_hits"],
        "guidedRelaxFusedTargetBatchMean": relax_target_batch_mean,
        "guidedRelaxFusedTargetBatchMax": relax_totals["fused_target_batch_max"],
        "executorStagedActionCapSamples": executor_staged_totals["samples"],
        "executorStagedActionCapMean": executor_staged_action_cap_mean,
        "executorStagedActionCapMax": executor_staged_totals["cap_max"],
        "executorStagedActionInitialNonwait": executor_staged_totals["initial_nonwait"],
        "executorStagedActionInitialAtCapAgents": executor_staged_totals["initial_at_cap_agents"],
        "executorStagedActionInitialMax": executor_staged_totals["initial_max"],
        "executorStagedActionAppendedNonwait": executor_staged_totals["appended_nonwait"],
        "executorStagedActionThrottleSkips": executor_staged_totals["throttle_skips"],
        "executorStagedActionThrottleAgents": executor_staged_totals["throttle_agents"],
        "executorStagedActionThrottleRatio": executor_staged_action_throttle_ratio,
        "hugeBoundedPlannerInvocations": huge_bounded_totals["invocations"],
        "hugeBoundedPlannerProfileGenericInvocations": huge_bounded_totals["profile_generic_invocations"],
        "hugeBoundedPlannerProfileIronHarvestInvocations": huge_bounded_totals["profile_iron_harvest_invocations"],
        "hugeBoundedPlannerSelected": huge_bounded_totals["selected"],
        "hugeBoundedPlannerActionful": huge_bounded_totals["actionful"],
        "hugeBoundedPlannerActionfulRatio": huge_bounded_actionful_ratio,
        "hugeBoundedPlannerForward": huge_bounded_totals["forward"],
        "hugeBoundedPlannerBlockedForward": huge_bounded_totals["blocked_forward"],
        "hugeBoundedPlannerBlockedForwardRatio": huge_bounded_blocked_forward_ratio,
        "hugeBoundedPlannerIdlePushes": huge_bounded_totals["idle_pushes"],
        "hugeBoundedPlannerIdleRotations": huge_bounded_totals["idle_rotations"],
        "hugeBoundedPlannerForcedLocalMoves": huge_bounded_totals["forced_local_moves"],
        "hugeBoundedPlannerActiveYields": huge_bounded_totals["active_yields"],
        "hugeBoundedPlannerLocalReservations": huge_bounded_totals["local_reservations"],
        "hugeBoundedPlannerYieldChainSuccesses": huge_bounded_totals["yield_chain_successes"],
        "hugeBoundedPlannerYieldChainFailures": huge_bounded_totals["yield_chain_failures"],
        "hugeBoundedPlannerYieldChainSuccessRatio": huge_bounded_yield_chain_success_ratio,
        "hugeBoundedPlannerPreYieldAttempts": huge_bounded_totals["pre_yield_attempts"],
        "hugeBoundedPlannerPreYieldSuccesses": huge_bounded_totals["pre_yield_successes"],
        "hugeBoundedPlannerPreYieldFailures": huge_bounded_totals["pre_yield_failures"],
        "hugeBoundedPlannerPreYieldAttemptRatio": huge_bounded_pre_yield_attempt_ratio,
        "hugeBoundedPlannerPreYieldSuccessRatio": huge_bounded_pre_yield_success_ratio,
        "hugeBoundedPlannerLocalYieldActions": huge_bounded_local_yield_actions,
        "hugeBoundedPlannerLocalYieldActionsPerOpportunity": huge_bounded_local_yield_actions_per_opportunity,
        "hugeBoundedPlannerCriticalRequesterAttempts": huge_bounded_totals["critical_requester_attempts"],
        "hugeBoundedPlannerCriticalRequesterSuccesses": huge_bounded_totals["critical_requester_successes"],
        "hugeBoundedPlannerNoncriticalYieldSkips": huge_bounded_totals["noncritical_yield_skips"],
        "hugeBoundedPlannerNoncriticalProgressGateRejects": huge_bounded_totals["noncritical_progress_gate_rejects"],
        "hugeBoundedPlannerNoncriticalProgressFallbackUses": huge_bounded_totals["noncritical_progress_fallback_uses"],
        "hugeBoundedPlannerWindowExpired": huge_bounded_totals["window_expired"],
        "hugeBoundedPlannerWindowDefaultFallbacks": huge_bounded_totals["window_default_fallbacks"],
        "hugeBoundedPlannerQualityRejected": huge_bounded_totals["quality_rejected"],
        "hugeBoundedPlannerQualityDefaultFallbacks": huge_bounded_totals["quality_default_fallbacks"],
        "hugeBoundedPlannerRequesterCorridorAgents": huge_bounded_totals["requester_corridor_agents"],
        "hugeBoundedPlannerRequesterCorridorReservations": huge_bounded_totals["requester_corridor_reservations"],
        "hugeBoundedPlannerRequesterCorridorContractAgents": huge_bounded_totals["requester_corridor_contract_agents"],
        "hugeBoundedPlannerRequesterCorridorContractReservations": huge_bounded_totals["requester_corridor_contract_reservations"],
        "hugeBoundedPlannerRequesterCorridorContractEtaReadyAgents": huge_bounded_totals["requester_corridor_contract_eta_ready_agents"],
        "hugeBoundedPlannerRequesterCorridorContractDeadendAgents": huge_bounded_totals["requester_corridor_contract_deadend_agents"],
        "hugeBoundedPlannerRequesterCorridorContractDeferred": huge_bounded_totals["requester_corridor_contract_deferred"],
        "hugeBoundedPlannerProactiveRequesterCandidates": huge_bounded_totals["proactive_requester_candidates"],
        "hugeBoundedPlannerProactiveRequesterCorridors": huge_bounded_totals["proactive_requester_corridors"],
        "hugeBoundedPlannerProactiveRequesterActiveLimitSkips": huge_bounded_totals["proactive_requester_active_limit_skips"],
        "hugeBoundedPlannerTaskFrontierSimulatedAdvances": huge_bounded_totals["task_frontier_simulated_advances"],
        "hugeBoundedPlannerTaskFrontierContinuationActions": huge_bounded_totals["task_frontier_continuation_actions"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardChecks": huge_bounded_totals["task_frontier_continuation_guard_checks"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardDisabled": huge_bounded_totals["task_frontier_continuation_guard_disabled"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentSum": huge_bounded_totals["task_frontier_continuation_guard_active_assignment_sum"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentMin": huge_bounded_totals["task_frontier_continuation_guard_active_assignment_min"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentMax": huge_bounded_totals["task_frontier_continuation_guard_active_assignment_max"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentLast": huge_bounded_totals["task_frontier_continuation_guard_active_assignment_last"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegAssignmentSum": huge_bounded_totals["task_frontier_continuation_guard_final_leg_assignment_sum"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctSum": huge_bounded_totals["task_frontier_continuation_guard_final_leg_pct_sum"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctMin": huge_bounded_totals["task_frontier_continuation_guard_final_leg_pct_min"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctMax": huge_bounded_totals["task_frontier_continuation_guard_final_leg_pct_max"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctLast": huge_bounded_totals["task_frontier_continuation_guard_final_leg_pct_last"],
        "hugeBoundedPlannerTaskFrontierContinuationGuardMinActiveRequiredMax": huge_bounded_totals["task_frontier_continuation_guard_min_active_required_max"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassForwardSteerAttempts": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassForwardSteerApplied": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassForwardSteerRejected": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassForwardSteerRejectedDistance": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassForwardSteerRejectedBlocked": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassForwardSteerRejectedGuided": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassUTurnCountersteerAttempts": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassUTurnCountersteerApplied": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied"],
        "hugeBoundedPlannerTaskFrontierTwoLegDirectBypassUTurnCountersteerRejectedSide": huge_bounded_totals["task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side"],
        "hugeBoundedPlannerDynamicFreshHandoffCriticalRequesters": huge_bounded_totals["dynamic_fresh_handoff_critical_requesters"],
        "hugeBoundedPlannerDynamicFreshHandoffOpenedWaitRequesters": huge_bounded_totals["dynamic_fresh_handoff_opened_wait_requesters"],
        "hugeBoundedPlannerDynamicFreshHandoffOptimisticReused": huge_bounded_totals["dynamic_fresh_handoff_optimistic_reused"],
        "hugeBoundedPlannerDynamicFreshHandoffDirectBypass": huge_bounded_totals["dynamic_fresh_handoff_direct_bypass"],
        "hugeBoundedPlannerDynamicFreshHandoffDirectOpenedBypass": huge_bounded_totals["dynamic_fresh_handoff_direct_opened_bypass"],
        "hugeBoundedPlannerDynamicFreshHandoffDirectFinalLegBypass": huge_bounded_totals["dynamic_fresh_handoff_direct_final_leg_bypass"],
        "hugeBoundedPlannerDynamicFreshHandoffFrontierReady": huge_bounded_totals["dynamic_fresh_handoff_frontier_ready"],
        "hugeBoundedPlannerDynamicFreshHandoffGoalMismatch": huge_bounded_totals["dynamic_fresh_handoff_goal_mismatch"],
        "hugeBoundedPlannerDynamicFreshHandoffNoNextLeg": huge_bounded_totals["dynamic_fresh_handoff_no_next_leg"],
        "hugeBoundedPlannerDynamicFreshHandoffBlockedStagedSlack": huge_bounded_totals["dynamic_fresh_handoff_blocked_staged_slack"],
        "hugeBoundedPlannerDynamicFreshHandoffBlockedSystemEta": huge_bounded_totals["dynamic_fresh_handoff_blocked_system_eta"],
        "hugeBoundedPlannerDynamicFreshHandoffProposals": huge_bounded_totals["dynamic_fresh_handoff_proposals"],
        "hugeBoundedPlannerDynamicFreshHandoffAdmitted": huge_bounded_totals["dynamic_fresh_handoff_admitted"],
        "hugeBoundedPlannerDynamicFreshHandoffRejected": huge_bounded_totals["dynamic_fresh_handoff_rejected"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalRequesters": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_requesters"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalCloseToNext": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_close_to_next"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalNotAtNext": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_not_at_next"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalFrontierReady": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_frontier_ready"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalBlockedStagedSlack": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_blocked_staged_slack"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalBlockedSystemEta": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_blocked_system_eta"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalProposals": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_proposals"],
        "hugeBoundedPlannerDynamicFreshHandoffUnopenedNonfinalAdmitted": huge_bounded_totals["dynamic_fresh_handoff_unopened_nonfinal_admitted"],
        "hugeBoundedPlannerOpenedFrontierWaitAgents": huge_bounded_totals["opened_frontier_wait_agents"],
        "hugeBoundedPlannerOpenedFrontierWaitReadyAgents": huge_bounded_totals["opened_frontier_wait_ready_agents"],
        "hugeBoundedPlannerOpenedFrontierWaitSelected": huge_bounded_totals["opened_frontier_wait_selected"],
        "hugeBoundedPlannerOpenedFrontierWaitActions": huge_bounded_totals["opened_frontier_wait_actions"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedActions": huge_bounded_totals["opened_frontier_wait_guided_actions"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedDeadendActions": huge_bounded_totals["opened_frontier_wait_guided_deadend_actions"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedFollowSelected": huge_bounded_totals["opened_frontier_wait_guided_follow_selected"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedFollowActions": huge_bounded_totals["opened_frontier_wait_guided_follow_actions"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryAttempts": huge_bounded_totals["opened_frontier_wait_guided_blocked_retry_attempts"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryActions": huge_bounded_totals["opened_frontier_wait_guided_blocked_retry_actions"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorAttempts": huge_bounded_totals["opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorActions": huge_bounded_totals["opened_frontier_wait_guided_blocked_retry_requester_corridor_actions"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorEtaReadyAttempts": huge_bounded_totals["opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts"],
        "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorEtaReadyActions": huge_bounded_totals["opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions"],
        "hugeBoundedPlannerYieldSuccessProbes": huge_bounded_totals["yield_success_probes"],
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent10": huge_bounded_totals["yield_success_requester_task_event_10"],
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent50": huge_bounded_totals["yield_success_requester_task_event_50"],
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent200": huge_bounded_totals["yield_success_requester_task_event_200"],
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent300": huge_bounded_totals["yield_success_requester_task_event_300"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaSlack50TaskEvent": huge_bounded_totals["yield_success_requester_eta_slack50_task_event"],
        "hugeBoundedPlannerYieldSuccessRequesterDelayAdjustedEtaSlack50TaskEvent": huge_bounded_totals["yield_success_requester_delay_adjusted_eta_slack50_task_event"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueProbes": huge_bounded_totals["yield_success_requester_eta_due_probes"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent10": huge_bounded_totals["yield_success_requester_eta_due_task_event_10"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent50": huge_bounded_totals["yield_success_requester_eta_due_task_event_50"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedTaskEvent50": huge_bounded_totals["yield_success_requester_eta_due_delay_adjusted_task_event_50"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueExpired": huge_bounded_totals["yield_success_requester_eta_due_expired"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedExpired": huge_bounded_totals["yield_success_requester_eta_due_delay_adjusted_expired"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayed": huge_bounded_totals["yield_success_requester_eta_due_delayed"],
        "hugeBoundedPlannerYieldSuccessRequesterEtaDuePending": huge_bounded_totals["yield_success_requester_eta_due_pending"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50Probes": huge_bounded_totals["yield_success_requester_reachable50_probes"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50": huge_bounded_totals["yield_success_requester_reachable50_task_event_50"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50WithMargin": huge_bounded_totals["yield_success_requester_reachable50_task_event_50_with_margin"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50EtaSlackTaskEvent": huge_bounded_totals["yield_success_requester_reachable50_eta_slack_task_event"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50DelayAdjustedEtaSlackTaskEvent": huge_bounded_totals["yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50Expired": huge_bounded_totals["yield_success_requester_reachable50_expired"],
        "hugeBoundedPlannerYieldSuccessRequesterReachable50Delayed": huge_bounded_totals["yield_success_requester_reachable50_delayed"],
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent10Ratio": huge_bounded_yield_success_requester_task_event_10_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent50Ratio": huge_bounded_yield_success_requester_task_event_50_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent200Ratio": huge_bounded_yield_success_requester_task_event_200_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterTaskEvent300Ratio": huge_bounded_yield_success_requester_task_event_300_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaSlack50TaskEventRatio": huge_bounded_yield_success_requester_eta_slack50_task_event_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterDelayAdjustedEtaSlack50TaskEventRatio": huge_bounded_yield_success_requester_delay_adjusted_eta_slack50_task_event_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent10Ratio": huge_bounded_yield_success_requester_eta_due_task_event_10_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent50Ratio": huge_bounded_yield_success_requester_eta_due_task_event_50_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedTaskEvent50Ratio": huge_bounded_yield_success_requester_eta_due_delay_adjusted_task_event_50_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueExpiredRatio": huge_bounded_yield_success_requester_eta_due_expired_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedExpiredRatio": huge_bounded_yield_success_requester_eta_due_delay_adjusted_expired_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayedRatio": huge_bounded_yield_success_requester_eta_due_delayed_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50Ratio": huge_bounded_yield_success_requester_reachable50_task_event_50_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50WithMarginRatio": huge_bounded_yield_success_requester_reachable50_task_event_50_with_margin_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterReachable50EtaSlackTaskEventRatio": huge_bounded_yield_success_requester_reachable50_eta_slack_task_event_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterReachable50DelayAdjustedEtaSlackTaskEventRatio": huge_bounded_yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterReachable50ExpiredRatio": huge_bounded_yield_success_requester_reachable50_expired_ratio,
        "hugeBoundedPlannerYieldSuccessRequesterReachable50DelayedRatio": huge_bounded_yield_success_requester_reachable50_delayed_ratio,
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent10": huge_bounded_totals["yield_success_any_task_event_10"],
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent50": huge_bounded_totals["yield_success_any_task_event_50"],
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent200": huge_bounded_totals["yield_success_any_task_event_200"],
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent300": huge_bounded_totals["yield_success_any_task_event_300"],
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent10Ratio": huge_bounded_yield_success_any_task_event_10_ratio,
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent50Ratio": huge_bounded_yield_success_any_task_event_50_ratio,
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent200Ratio": huge_bounded_yield_success_any_task_event_200_ratio,
        "hugeBoundedPlannerYieldSuccessAnyTaskEvent300Ratio": huge_bounded_yield_success_any_task_event_300_ratio,
        "hugeBoundedPlannerYieldSuccessPending": huge_bounded_totals["yield_success_pending"],
        "hugeBoundedPlannerYieldSuccessDuplicateSkips": huge_bounded_totals["yield_success_duplicate_skips"],
        "hugeCompletionSchedulerInvocations": huge_completion_totals["invocations"],
        "hugeCompletionSchedulerTasks": huge_completion_totals["tasks"],
        "hugeCompletionSchedulerKept": huge_completion_totals["kept"],
        "hugeCompletionSchedulerCongestionAwareInvocations": huge_completion_totals["congestion_aware_invocations"],
        "hugeCompletionSchedulerCongestionAwareRatio": huge_completion_congestion_aware_ratio,
        "hugeCompletionSchedulerPickupCostSum": huge_completion_totals["pickup_cost_sum"],
        "hugeCompletionSchedulerRemainingCostSum": huge_completion_totals["remaining_cost_sum"],
        "hugeCompletionSchedulerCongestionPenaltySum": huge_completion_totals["congestion_penalty_sum"],
        "hugeCompletionSchedulerPairingAgentCountSum": huge_completion_totals["pairing_agent_count_sum"],
        "hugeCompletionSchedulerPairingCreditSum": huge_completion_totals["pairing_credit_sum"],
        "hugeCompletionSchedulerSelectionScoreSum": huge_completion_totals["selection_score_sum"],
        "hugeCompletionSchedulerGuidedRefineRequested": huge_completion_totals["guided_refine_requested"],
        "hugeCompletionSchedulerGuidedRefineCandidates": huge_completion_totals["guided_refine_candidates"],
        "hugeCompletionSchedulerGuidedRefineTargets": huge_completion_totals["guided_refine_targets"],
        "hugeCompletionSchedulerGuidedRefineCostUpdates": huge_completion_totals["guided_refine_cost_updates"],
        "hugeCompletionSchedulerGuidedRefinePickupCostSum": huge_completion_totals["guided_refine_pickup_cost_sum"],
        "hugeCompletionSchedulerGuidedRejectRequested": huge_completion_totals["guided_reject_requested"],
        "hugeCompletionSchedulerGuidedRejectCandidates": huge_completion_totals["guided_reject_candidates"],
        "hugeCompletionSchedulerGuidedRejectTargets": huge_completion_totals["guided_reject_targets"],
        "hugeCompletionSchedulerGuidedRejectCostUpdates": huge_completion_totals["guided_reject_cost_updates"],
        "hugeCompletionSchedulerGuidedRejectCount": huge_completion_totals["guided_reject_count"],
        "hugeCompletionSchedulerGuidedProbeAgents": huge_completion_totals["guided_probe_agents"],
        "hugeCompletionSchedulerGuidedRejectPickupCostSum": huge_completion_totals["guided_reject_pickup_cost_sum"],
        "hugeCompletionSchedulerGuidedRejectDeltaSum": huge_completion_totals["guided_reject_delta_sum"],
        "hugeAssignmentSchedulerInvocations": huge_assignment_totals["invocations"],
        "hugeAssignmentSchedulerTasks": huge_assignment_totals["tasks"],
        "hugeAssignmentSchedulerAssigned": huge_assignment_totals["assigned"],
        "hugeAssignmentSchedulerRegionLimitedInvocations": huge_assignment_totals["region_limited_invocations"],
        "hugeAssignmentSchedulerRegionLimitedRatio": huge_assignment_region_limited_ratio,
        "hugeAssignmentSchedulerBinnedHits": huge_assignment_totals["binned_hits"],
        "hugeAssignmentSchedulerBinnedHitRatio": huge_assignment_binned_hit_ratio,
        "hugeAssignmentSchedulerFallbacks": huge_assignment_totals["fallbacks"],
        "hugeAssignmentSchedulerScannedAgents": huge_assignment_totals["scanned_agents"],
        "hugeAssignmentSchedulerFullScanAgents": huge_assignment_totals["full_scan_agents"],
        "ironLongRunRhythmRecords": iron_long_run_rhythm_totals["records"],
        "ironLongRunRhythmCompletionCandidateTasksSum": iron_long_run_rhythm_totals["completion_candidate_tasks_sum"],
        "ironLongRunRhythmCompletionCandidateKeptSum": iron_long_run_rhythm_totals["completion_candidate_kept_sum"],
        "ironLongRunRhythmCompletionCandidateKeptMin": iron_long_run_rhythm_totals["completion_candidate_kept_min"],
        "ironLongRunRhythmCompletionCandidateKeptMax": iron_long_run_rhythm_totals["completion_candidate_kept_max"],
        "ironLongRunRhythmCompletionCandidateKeptLast": iron_long_run_rhythm_totals["completion_candidate_kept_last"],
        "ironLongRunRhythmAssignmentTasksSum": iron_long_run_rhythm_totals["assignment_tasks_sum"],
        "ironLongRunRhythmAssignmentAssignedSum": iron_long_run_rhythm_totals["assignment_assigned_sum"],
        "ironLongRunRhythmAssignmentAssignedMin": iron_long_run_rhythm_totals["assignment_assigned_min"],
        "ironLongRunRhythmAssignmentAssignedMax": iron_long_run_rhythm_totals["assignment_assigned_max"],
        "ironLongRunRhythmAssignmentAssignedLast": iron_long_run_rhythm_totals["assignment_assigned_last"],
        "ironLongRunRhythmActiveAssignmentsLast": iron_long_run_rhythm_totals["active_assignments_last"],
        "ironLongRunRhythmAssignmentBudgetLast": iron_long_run_rhythm_totals["assignment_budget_last"],
        "ironLongRunRhythmFreeAgentsAfterLast": iron_long_run_rhythm_totals["free_agents_after_last"],
        "ironLongRunRhythmFreeTasksAfterLast": iron_long_run_rhythm_totals["free_tasks_after_last"],
        "ironLongRunRhythmIntervalEndLast": iron_long_run_rhythm_totals["interval_end_last"],
        "ironLongRunRhythmFloor0To1000": iron_long_run_rhythm_assignment_floors[(0, 1000)],
        "ironLongRunRhythmFloor1000To2000": iron_long_run_rhythm_assignment_floors[(1000, 2000)],
        "ironLongRunRhythmFloor2000To3000": iron_long_run_rhythm_assignment_floors[(2000, 3000)],
        "ironLongRunRhythmFloor3000To4000": iron_long_run_rhythm_assignment_floors[(3000, 4000)],
        "ironLongRunRhythmFloor4000To5000": iron_long_run_rhythm_assignment_floors[(4000, 5000)],
        "ironLongRunRhythmFloorChecks": iron_long_run_rhythm_totals["floor_checks"],
        "ironLongRunRhythmFloorViolations": iron_long_run_rhythm_totals["floor_violations"],
        "ironLongRunRhythmFloorMarginMin": iron_long_run_rhythm_totals["floor_margin_min"],
        "ironLongRunRhythmFloorMarginLast": iron_long_run_rhythm_totals["floor_margin_last"],
        "ironLongRunRhythmFloorViolation0To1000": iron_long_run_rhythm_totals["floor_violation_0_1000"],
        "ironLongRunRhythmFloorViolation1000To2000": iron_long_run_rhythm_totals["floor_violation_1000_2000"],
        "ironLongRunRhythmFloorViolation2000To3000": iron_long_run_rhythm_totals["floor_violation_2000_3000"],
        "ironLongRunRhythmFloorViolation3000To4000": iron_long_run_rhythm_totals["floor_violation_3000_4000"],
        "ironLongRunRhythmFloorViolation4000To5000": iron_long_run_rhythm_totals["floor_violation_4000_5000"],
        "ironLongRunRhythmTotalAssignedFloor": iron_long_run_rhythm_total_assigned_floor,
        "ironLongRunRhythmTotalKeptFloor": iron_long_run_rhythm_total_kept_floor,
        "ironLongRunRhythmTotalFloorViolations": iron_long_run_rhythm_totals["total_floor_violations"],
        "ironLongRunRhythmTotalAssignedFloorMargin": iron_long_run_rhythm_totals["total_assigned_floor_margin"],
        "ironLongRunRhythmTotalKeptFloorMargin": iron_long_run_rhythm_totals["total_kept_floor_margin"],
        "cityCompletionSchedulerInvocations": city_completion_totals["invocations"],
        "cityCompletionSchedulerTasks": city_completion_totals["tasks"],
        "cityCompletionSchedulerPenaltyTasks": city_completion_totals["penalty_tasks"],
        "cityCompletionSchedulerPenaltyTaskRatio": city_completion_penalty_task_ratio,
        "cityCompletionSchedulerPenaltySum": city_completion_totals["penalty_sum"],
        "cityCompletionSchedulerPenaltyMean": city_completion_penalty_mean,
        "cityCompletionSchedulerWeightMean": city_completion_weight_mean,
        "cityCompletionSchedulerBinSizeMean": city_completion_bin_size_mean,
        "cityCompletionSchedulerLastTimestep": city_completion_totals["last_timestep"],
        "cityCompletionSchedulerMaxTimestep": city_completion_totals["max_timestep"],
        "assignmentCongestionSchedulerInvocations": assignment_congestion_totals["invocations"],
        "assignmentCongestionSchedulerAgents": assignment_congestion_totals["agents"],
        "assignmentCongestionSchedulerTasks": assignment_congestion_totals["tasks"],
        "assignmentCongestionSchedulerRefinedEdges": assignment_congestion_totals["refined_edges"],
        "assignmentCongestionSchedulerFallbackEdges": assignment_congestion_totals["fallback_edges"],
        "assignmentCongestionSchedulerEdges": assignment_congestion_edge_count,
        "assignmentCongestionSchedulerPenalizedEdges": assignment_congestion_totals["penalized_edges"],
        "assignmentCongestionSchedulerPenalizedEdgeRatio": assignment_congestion_penalized_edge_ratio,
        "assignmentCongestionSchedulerEdgePenaltySum": assignment_congestion_totals["edge_penalty_sum"],
        "assignmentCongestionSchedulerEdgePenaltyMean": assignment_congestion_edge_penalty_mean,
        "assignmentCongestionSchedulerMaxEdgePenalty": assignment_congestion_totals["max_edge_penalty"],
        "assignmentCongestionSchedulerTaskRawSum": assignment_congestion_totals["task_raw_sum"],
        "assignmentCongestionSchedulerTaskPenaltySum": assignment_congestion_totals["task_penalty_sum"],
        "assignmentCongestionSchedulerTaskPenaltyMean": assignment_congestion_task_penalty_mean,
        "assignmentCongestionSchedulerAgentRawSum": assignment_congestion_totals["agent_raw_sum"],
        "assignmentCongestionSchedulerTaskWeightMean": assignment_congestion_task_weight_mean,
        "assignmentCongestionSchedulerAgentWeightMean": assignment_congestion_agent_weight_mean,
        "assignmentCongestionSchedulerDivisorMean": assignment_congestion_divisor_mean,
        "assignmentCongestionSchedulerCapMean": assignment_congestion_cap_mean,
        "assignmentCongestionSchedulerBinSizeMean": assignment_congestion_bin_size_mean,
        "assignmentCongestionSchedulerLastTimestep": assignment_congestion_totals["last_timestep"],
        "assignmentCongestionSchedulerMaxTimestep": assignment_congestion_totals["max_timestep"],
        "regionLimitedCandidateSchedulerInvocations": region_limited_candidate_totals["invocations"],
        "regionLimitedCandidateSchedulerTasks": region_limited_candidate_totals["tasks"],
        "regionLimitedCandidateSchedulerKept": region_limited_candidate_totals["kept"],
        "regionLimitedCandidateSchedulerKeepRatio": region_limited_candidate_keep_ratio,
        "regionLimitedCandidateSchedulerBudgetMean": region_limited_candidate_budget_mean,
        "regionLimitedCandidateSchedulerCongestionAwareInvocations": region_limited_candidate_totals["congestion_aware_invocations"],
        "regionLimitedCandidateSchedulerCongestionAwareRatio": region_limited_candidate_congestion_aware_ratio,
        "regionLimitedCandidateSchedulerBalancedInvocations": region_limited_candidate_totals["balanced_invocations"],
        "regionLimitedCandidateSchedulerBalancedRatio": region_limited_candidate_balanced_ratio,
        "regionLimitedCandidateSchedulerActiveBins": region_limited_candidate_totals["active_bins"],
        "regionLimitedCandidateSchedulerActiveBinsMean": region_limited_candidate_active_bins_mean,
        "regionLimitedCandidateSchedulerBalanceQuotaMean": region_limited_candidate_balance_quota_mean,
        "regionLimitedCandidateSchedulerBalanceReservePctMean": region_limited_candidate_balance_reserve_pct_mean,
        "regionLimitedCandidateSchedulerBalanceReserveBudgetMean": region_limited_candidate_balance_reserve_budget_mean,
        "regionLimitedCandidateSchedulerBalancedGlobalKept": region_limited_candidate_totals["balanced_global_kept"],
        "regionLimitedCandidateSchedulerBalancedGlobalKeptRatio": region_limited_candidate_balanced_global_kept_ratio,
        "regionLimitedCandidateSchedulerBalancedKept": region_limited_candidate_totals["balanced_kept"],
        "regionLimitedCandidateSchedulerOverflowKept": region_limited_candidate_totals["overflow_kept"],
        "regionLimitedCandidateSchedulerBalancedKeptRatio": region_limited_candidate_balanced_kept_ratio,
        "regionLimitedCandidateSchedulerPickupCostSum": region_limited_candidate_totals["pickup_cost_sum"],
        "regionLimitedCandidateSchedulerRemainingCostSum": region_limited_candidate_totals["remaining_cost_sum"],
        "regionLimitedCandidateSchedulerCongestionPenaltySum": region_limited_candidate_totals["congestion_penalty_sum"],
        "regionLimitedCandidateSchedulerScoreSum": region_limited_candidate_totals["score_sum"],
        "regionLimitedCandidateSchedulerLastTimestep": region_limited_candidate_totals["last_timestep"],
        "regionLimitedCandidateSchedulerMaxTimestep": region_limited_candidate_totals["max_timestep"],
        "externalFacadeSuccesses": external_totals["facade_successes"],
        "externalFacadeFallbacks": external_totals["facade_fallbacks"],
        "externalFacadeActiveSlots": external_totals["active_slots"],
        "externalFacadeActionfulSlots": external_totals["actionful_slots"],
        "externalFacadeActionfulRatio": external_actionful_ratio,
        "externalFacadeRequestedForward": external_totals["requested_forward"],
        "externalFacadeAcceptedForward": external_totals["accepted_forward"],
        "externalFacadeBlockedForward": external_totals["blocked_forward"],
        "externalFacadeBlockedForwardRatio": external_blocked_forward_ratio,
        "externalFacadeSparseStep0ShadowProbes": external_totals["sparse_step0_shadow_probes"],
        "externalFacadeSparseStep0ShadowSolvedClusters": external_totals["sparse_step0_shadow_solved_clusters"],
        "externalFacadeSparseStep0ShadowImprovedClusters": external_totals["sparse_step0_shadow_improved_clusters"],
        "externalFacadeSparseStep0ShadowClusterAgents": external_totals["sparse_step0_shadow_cluster_agents"],
        "externalFacadeSparseStep0ShadowMaxClusterSize": external_totals["sparse_step0_shadow_max_cluster_size"],
        "externalFacadeSparseStep0ShadowBaselineActionful": external_totals["sparse_step0_shadow_baseline_actionful"],
        "externalFacadeSparseStep0ShadowBaselineAcceptedForward": external_totals["sparse_step0_shadow_baseline_accepted_forward"],
        "externalFacadeSparseStep0ShadowStep2Actionful": external_totals["sparse_step0_shadow_step2_actionful"],
        "externalFacadeSparseStep0ShadowStep2AcceptedForward": external_totals["sparse_step0_shadow_step2_accepted_forward"],
        "externalFacadeDestroyRepairShadowProbes": external_totals["destroy_repair_shadow_probes"],
        "externalFacadeDestroyRepairShadowSolvedClusters": external_totals["destroy_repair_shadow_solved_clusters"],
        "externalFacadeDestroyRepairShadowImprovedClusters": external_totals["destroy_repair_shadow_improved_clusters"],
        "externalFacadeDestroyRepairShadowClusterAgents": external_totals["destroy_repair_shadow_cluster_agents"],
        "externalFacadeDestroyRepairShadowMaxClusterSize": external_totals["destroy_repair_shadow_max_cluster_size"],
        "externalFacadeDestroyRepairShadowBaselineActionful": external_totals["destroy_repair_shadow_baseline_actionful"],
        "externalFacadeDestroyRepairShadowBaselineAcceptedForward": external_totals["destroy_repair_shadow_baseline_accepted_forward"],
        "externalFacadeDestroyRepairShadowRepairActionful": external_totals["destroy_repair_shadow_repair_actionful"],
        "externalFacadeDestroyRepairShadowRepairAcceptedForward": external_totals["destroy_repair_shadow_repair_accepted_forward"],
        "externalFacadeBlockedForwardShadowProbes": external_totals["blocked_forward_shadow_probes"],
        "externalFacadeBlockedForwardShadowSolvedClusters": external_totals["blocked_forward_shadow_solved_clusters"],
        "externalFacadeBlockedForwardShadowImprovedClusters": external_totals["blocked_forward_shadow_improved_clusters"],
        "externalFacadeBlockedForwardShadowClusterAgents": external_totals["blocked_forward_shadow_cluster_agents"],
        "externalFacadeBlockedForwardShadowMaxClusterSize": external_totals["blocked_forward_shadow_max_cluster_size"],
        "externalFacadeBlockedForwardShadowBaselineActionful": external_totals["blocked_forward_shadow_baseline_actionful"],
        "externalFacadeBlockedForwardShadowBaselineAcceptedForward": external_totals["blocked_forward_shadow_baseline_accepted_forward"],
        "externalFacadeBlockedForwardShadowRepairActionful": external_totals["blocked_forward_shadow_repair_actionful"],
        "externalFacadeBlockedForwardShadowRepairAcceptedForward": external_totals["blocked_forward_shadow_repair_accepted_forward"],
        "externalFacadeWindowedSubsetProfileEpisodes": external_totals["windowed_subset_profile_episodes"],
        "externalFacadeWindowedSubsetProfileFocusAgents": external_totals["windowed_subset_profile_focus_agents"],
        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents": external_totals["windowed_subset_profile_unresolved_forward_agents"],
        "externalFacadeWindowedSubsetProfileContestedForwardAgents": external_totals["windowed_subset_profile_contested_forward_agents"],
        "externalFacadeWindowedSubsetProfileTerminalWaitAgents": external_totals["windowed_subset_profile_terminal_wait_agents"],
        "externalFacadeWindowedSubsetProfileClusterCount": external_totals["windowed_subset_profile_cluster_count"],
        "externalFacadeWindowedSubsetProfileMaxClusterSize": external_totals["windowed_subset_profile_max_cluster_size"],
        "externalFacadeWindowedSubsetProfileRepairedClusters": external_totals["windowed_subset_profile_repaired_clusters"],
        "externalFacadeWindowedSubsetProfileImprovedClusters": external_totals["windowed_subset_profile_improved_clusters"],
        "externalFacadeWindowedSubsetProfileRepairedAgents": external_totals["windowed_subset_profile_repaired_agents"],
        "externalFacadeWindowedSubsetAttempts": external_totals["windowed_subset_attempts"],
        "externalFacadeWindowedSubsetCommits": external_totals["windowed_subset_commits"],
        "externalFacadeWindowedSubsetFallbacks": external_totals["windowed_subset_fallbacks"],
        "externalFacadeWindowedSubsetLowForwardMassShadowHits": external_totals["windowed_subset_low_forward_mass_shadow_hits"],
        "externalFacadeWindowedSubsetLowForwardMassShadowCommits": external_totals["windowed_subset_low_forward_mass_shadow_commits"],
        "externalFacadeWindowedSubsetLowForwardMassShadowNoGain": external_totals["windowed_subset_low_forward_mass_shadow_no_gain"],
        "externalFacadeWindowedSubsetSingletonFragmentedShadowHits": external_totals["windowed_subset_singleton_fragmented_shadow_hits"],
        "externalFacadeWindowedSubsetSingletonFragmentedShadowCommits": external_totals["windowed_subset_singleton_fragmented_shadow_commits"],
        "externalFacadeWindowedSubsetSingletonFragmentedShadowNoGain": external_totals["windowed_subset_singleton_fragmented_shadow_no_gain"],
        "externalFacadeLastUsed": external_totals["last_used_facade"],
        "externalFacadeLastHorizon": external_totals["last_horizon"],
        "externalFacadeLastProfile": external_totals["last_profile"],
        "externalFacadeLastReason": external_totals["last_reason"],
        "externalFacadePrimaryPipelineInvocations": external_totals["primary_pipeline_invocations"],
        "externalFacadePrimaryPipelineBaseWindowBuilds": external_totals["primary_pipeline_base_window_builds"],
        "externalFacadePrimaryPipelineBaseWindowBuildSuccesses": external_totals["primary_pipeline_base_window_build_successes"],
        "externalFacadePrimaryPipelineBaseWindowBuildFailures": external_totals["primary_pipeline_base_window_build_failures"],
        "externalFacadePrimaryPipelineStructuralCommits": external_totals["primary_pipeline_structural_commits"],
        "externalFacadePrimaryPipelineDefaultFallbacks": external_totals["primary_pipeline_default_fallbacks"],
        "externalFacadeLastPrimaryPipelineLane": external_totals["last_primary_pipeline_lane"],
        "externalFacadeLastPrimaryPipelinePolicyEnabled": external_totals["last_primary_pipeline_policy_enabled"],
        "externalFacadeLastPrimaryPipelineBuildAttempted": external_totals["last_primary_pipeline_build_attempted"],
        "externalFacadeLastPrimaryPipelineBuildSucceeded": external_totals["last_primary_pipeline_build_succeeded"],
        "externalFacadeLastPrimaryPipelineInitialActiveAgents": external_totals["last_primary_pipeline_initial_active_agents"],
        "externalFacadeLastPrimaryPipelineMinPlanSteps": external_totals["last_primary_pipeline_min_plan_steps"],
        "externalFacadeEpibtMacroDiagnosticInvocations": external_totals[
            "epibt_macro_diagnostic_invocations"
        ],
        "externalFacadeEpibtMacroDiagnosticCandidateAgents": external_totals[
            "epibt_macro_diagnostic_candidate_agents"
        ],
        "externalFacadeEpibtMacroDiagnosticAgentsWithValidOps": external_totals[
            "epibt_macro_diagnostic_agents_with_valid_ops"
        ],
        "externalFacadeEpibtMacroDiagnosticValidOps": external_totals[
            "epibt_macro_diagnostic_valid_ops"
        ],
        "externalFacadeEpibtMacroDiagnosticFootprintConflicts": external_totals[
            "epibt_macro_diagnostic_footprint_conflicts"
        ],
        "externalFacadeEpibtMacroDiagnosticEndpointConflicts": external_totals[
            "epibt_macro_diagnostic_endpoint_conflicts"
        ],
        "externalFacadeEpibtMacroDiagnosticLastInvocation": external_totals[
            "last_epibt_macro_diagnostic_invocation"
        ],
        "externalFacadeEpibtMacroDiagnosticLastCatalogDepth3Ops": external_totals[
            "last_epibt_macro_catalog_depth3_ops"
        ],
        "externalFacadeEpibtMacroDiagnosticLastCatalogDepth4Ops": external_totals[
            "last_epibt_macro_catalog_depth4_ops"
        ],
        "externalFacadeEpibtMacroDiagnosticLastFrontierSize": external_totals[
            "last_epibt_macro_frontier_size"
        ],
        "externalFacadeEpibtMacroDiagnosticLastCandidateAgents": external_totals[
            "last_epibt_macro_candidate_agents"
        ],
        "externalFacadeEpibtMacroDiagnosticLastAgentsWithValidOps": external_totals[
            "last_epibt_macro_agents_with_valid_ops"
        ],
        "externalFacadeEpibtMacroDiagnosticLastValidOps": external_totals[
            "last_epibt_macro_valid_ops"
        ],
        "externalFacadeEpibtMacroDiagnosticLastFootprintConflicts": external_totals[
            "last_epibt_macro_footprint_conflicts"
        ],
        "externalFacadeEpibtMacroDiagnosticLastEndpointConflicts": external_totals[
            "last_epibt_macro_endpoint_conflicts"
        ],
        "externalFacadeEpibtMacroDiagnosticLastBestScore": external_totals[
            "last_epibt_macro_best_score"
        ],
        "externalFacadeEpibtMacroDiagnosticLastBestAgent": external_totals[
            "last_epibt_macro_best_agent"
        ],
        "externalFacadeEpibtMacroDiagnosticLastBestDepth": external_totals[
            "last_epibt_macro_best_depth"
        ],
        "externalFacadeEpibtMacroDiagnosticLastBestForwardSteps": external_totals[
            "last_epibt_macro_best_forward_steps"
        ],
        "externalFacadeEpibtMacroProposalTraceCount": len(
            epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalCommitCount": sum(
            record["committed"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalReasonCounts": dict(
            sorted(collections.Counter(
                record["reason"] for record in epibt_macro_proposal_records
            ).items())
        ),
        "externalFacadeEpibtMacroProposalRolloutCheckedCount": sum(
            record["rollout_checked"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalRolloutGateReasonCounts": dict(
            sorted(collections.Counter(
                record["rollout_gate_reason"] for record in epibt_macro_proposal_records
            ).items())
        ),
        "externalFacadeEpibtMacroProposalBaseGateCheckedCount": sum(
            record["base_gate_checked"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseGateAdmittedCount": sum(
            record["base_gate_admitted"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseGateReasonCounts": dict(
            sorted(collections.Counter(
                record["base_gate_reason"] for record in epibt_macro_proposal_records
            ).items())
        ),
        "externalFacadeEpibtMacroProposalBaseGateHighBlockedCount": sum(
            record["base_gate_high_blocked_count"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseGateLowActionfulRatioCount": sum(
            record["base_gate_low_actionful_ratio"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseGateHighBlockedRatioCount": sum(
            record["base_gate_high_blocked_ratio"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseGateFallbackImminentCount": sum(
            record["base_gate_fallback_imminent"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseGateActionfulRatioMilliMean": mean_or_zero(
            [
                record["base_gate_actionful_ratio_milli"]
                for record in epibt_macro_proposal_records
                if record["base_gate_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalBaseGateBlockedRatioMilliMean": mean_or_zero(
            [
                record["base_gate_blocked_ratio_milli"]
                for record in epibt_macro_proposal_records
                if record["base_gate_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalPreRolloutCheckedCount": sum(
            record["pre_rollout_checked"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutAdmittedCount": sum(
            record["pre_rollout_admitted"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutGateReasonCounts": dict(
            sorted(collections.Counter(
                record["pre_rollout_gate_reason"]
                for record in epibt_macro_proposal_records
            ).items())
        ),
        "externalFacadeEpibtMacroProposalPreRolloutFallbackImminentCount": sum(
            record["pre_rollout_fallback_imminent"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutLowActionfulHighBlockedCount": sum(
            record["pre_rollout_low_actionful_high_blocked"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutSevereBlockedCount": sum(
            record["pre_rollout_severe_blocked"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutImmediateStrongGainCount": sum(
            record["pre_rollout_immediate_strong_gain"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutLowQualityImmediateSupportedCount": sum(
            record["pre_rollout_low_quality_immediate_supported"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalPreRolloutBaseActionfulRatioMilliMean": mean_or_zero(
            [
                record["pre_rollout_base_actionful_ratio_milli"]
                for record in epibt_macro_proposal_records
                if record["pre_rollout_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalPreRolloutBaseBlockedRatioMilliMean": mean_or_zero(
            [
                record["pre_rollout_base_blocked_ratio_milli"]
                for record in epibt_macro_proposal_records
                if record["pre_rollout_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalPreRolloutImmediateAcceptedGainMean": mean_or_zero(
            [
                record["pre_rollout_immediate_accepted_gain"]
                for record in epibt_macro_proposal_records
                if record["pre_rollout_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalPreRolloutImmediateBlockedReductionMean": mean_or_zero(
            [
                record["pre_rollout_immediate_blocked_reduction"]
                for record in epibt_macro_proposal_records
                if record["pre_rollout_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalSecondaryCheckedCount": sum(
            record["secondary_checked"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondaryAdmittedCount": sum(
            record["secondary_admitted"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondaryGateReasonCounts": dict(
            sorted(collections.Counter(
                record["secondary_gate_reason"] for record in epibt_macro_proposal_records
            ).items())
        ),
        "externalFacadeEpibtMacroProposalSecondaryFallbackImminentCount": sum(
            record["secondary_fallback_imminent"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondaryLowActionfulHighBlockedCount": sum(
            record["secondary_low_actionful_high_blocked"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondarySevereBlockedCount": sum(
            record["secondary_severe_blocked"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondaryHighRolloutGainCount": sum(
            record["secondary_high_rollout_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondaryLowQualityCombinedSupportedCount": sum(
            record["secondary_low_quality_combined_supported"]
            for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalSecondaryBaseActionfulRatioMilliMean": mean_or_zero(
            [
                record["secondary_base_actionful_ratio_milli"]
                for record in epibt_macro_proposal_records
                if record["secondary_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalSecondaryBaseBlockedRatioMilliMean": mean_or_zero(
            [
                record["secondary_base_blocked_ratio_milli"]
                for record in epibt_macro_proposal_records
                if record["secondary_checked"] == 1
            ]
        ),
        "externalFacadeEpibtMacroProposalChangedAgents": sum(
            record["changed_agents"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalChangedSlots": sum(
            record["changed_slots"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseAcceptedForward": sum(
            record["base_accepted_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalMacroAcceptedForward": sum(
            record["macro_accepted_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseBlockedForward": sum(
            record["base_blocked_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalMacroBlockedForward": sum(
            record["macro_blocked_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseActionfulSlots": sum(
            record["base_actionful_slots"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalMacroActionfulSlots": sum(
            record["macro_actionful_slots"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalAcceptedGain": sum(
            record["accepted_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBlockedReduction": sum(
            record["blocked_reduction"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalActionfulGain": sum(
            record["actionful_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseRolloutAcceptedForward": sum(
            record["base_rollout_accepted_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalMacroRolloutAcceptedForward": sum(
            record["macro_rollout_accepted_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseRolloutActionfulSlots": sum(
            record["base_rollout_actionful_slots"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalMacroRolloutActionfulSlots": sum(
            record["macro_rollout_actionful_slots"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalBaseRolloutBlockedForward": sum(
            record["base_rollout_blocked_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalMacroRolloutBlockedForward": sum(
            record["macro_rollout_blocked_forward"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalImmediateAcceptedGain": sum(
            record["immediate_accepted_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalImmediateActionfulGain": sum(
            record["immediate_actionful_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalImmediateBlockedReduction": sum(
            record["immediate_blocked_reduction"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalRolloutAcceptedGain": sum(
            record["rollout_accepted_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalRolloutActionfulGain": sum(
            record["rollout_actionful_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalRolloutBlockedReduction": sum(
            record["rollout_blocked_reduction"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalCombinedAcceptedGain": sum(
            record["combined_accepted_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalCombinedActionfulGain": sum(
            record["combined_actionful_gain"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeEpibtMacroProposalCombinedBlockedReduction": sum(
            record["combined_blocked_reduction"] for record in epibt_macro_proposal_records
        ),
        "externalFacadeProposalArbitrationTraceCount": len(
            proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationCycleCount": len(
            proposal_arbitration_cycles
        ),
        "externalFacadeProposalArbitrationCandidateSuccessCount": sum(
            record["success"] for record in proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationEligibleCount": sum(
            record["eligible"] for record in proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationSelectedCount": len(
            proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSourceCounts": dict(
            sorted(collections.Counter(
                record["source"] for record in proposal_arbitration_records
            ).items())
        ),
        "externalFacadeProposalArbitrationEligibleSourceCounts": dict(
            sorted(collections.Counter(
                record["source"]
                for record in proposal_arbitration_records
                if record["eligible"] == 1
            ).items())
        ),
        "externalFacadeProposalArbitrationSelectedSourceCounts": dict(
            sorted(collections.Counter(
                record["source"] for record in proposal_arbitration_selected_records
            ).items())
        ),
        "externalFacadeProposalArbitrationRolloutCheckedCount": sum(
            record["rollout_checked"] for record in proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationRolloutPreGateSkippedCount": sum(
            record["rollout_pre_gate_skipped"]
            for record in proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationRolloutPreGateSkippedSourceCounts": dict(
            sorted(collections.Counter(
                record["source"]
                for record in proposal_arbitration_records
                if record["rollout_pre_gate_skipped"] == 1
            ).items())
        ),
        "externalFacadeProposalArbitrationRolloutBaseCacheHitCount": sum(
            record["rollout_base_cache_hit"] for record in proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationRolloutBaseCacheHitSourceCounts": dict(
            sorted(collections.Counter(
                record["source"]
                for record in proposal_arbitration_records
                if record["rollout_base_cache_hit"] == 1
            ).items())
        ),
        "externalFacadeProposalArbitrationBudgetSkippedCount": sum(
            record["budget_skipped"] for record in proposal_arbitration_records
        ),
        "externalFacadeProposalArbitrationBudgetSkippedSourceCounts": dict(
            sorted(collections.Counter(
                record["source"]
                for record in proposal_arbitration_records
                if record["budget_skipped"] == 1
            ).items())
        ),
        "externalFacadeProposalArbitrationBudgetSkipReasonCounts": dict(
            sorted(collections.Counter(
                record["budget_skip_reason"]
                for record in proposal_arbitration_records
                if record["budget_skipped"] == 1
            ).items())
        ),
        "externalFacadeProposalArbitrationBudgetSkippedRemainingMsMean": mean_or_zero(
            [
                record["budget_remaining_ms"]
                for record in proposal_arbitration_records
                if record["budget_skipped"] == 1
            ]
        ),
        "externalFacadeProposalArbitrationBudgetSkippedRequiredMsMean": mean_or_zero(
            [
                record["budget_required_ms"]
                for record in proposal_arbitration_records
                if record["budget_skipped"] == 1
            ]
        ),
        "externalFacadeProposalArbitrationRolloutGateReasonCounts": dict(
            sorted(collections.Counter(
                record["rollout_gate_reason"] for record in proposal_arbitration_records
            ).items())
        ),
        "externalFacadeProposalArbitrationSelectedAcceptedForward": sum(
            record["accepted_forward"] for record in proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSelectedBlockedForward": sum(
            record["blocked_forward"] for record in proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSelectedActionfulSlots": sum(
            record["actionful_slots"] for record in proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSelectedCombinedAcceptedGain": sum(
            record["combined_accepted_gain"]
            for record in proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSelectedCombinedBlockedReduction": sum(
            record["combined_blocked_reduction"]
            for record in proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSelectedCombinedActionfulGain": sum(
            record["combined_actionful_gain"]
            for record in proposal_arbitration_selected_records
        ),
        "externalFacadeProposalArbitrationSelectedCombinedAcceptedGainMean": mean_or_zero(
            [
                record["combined_accepted_gain"]
                for record in proposal_arbitration_selected_records
            ]
        ),
        "externalFacadeProposalArbitrationSelectedCombinedBlockedReductionMean": mean_or_zero(
            [
                record["combined_blocked_reduction"]
                for record in proposal_arbitration_selected_records
            ]
        ),
        "externalFacadeProposalArbitrationSelectedCombinedActionfulGainMean": mean_or_zero(
            [
                record["combined_actionful_gain"]
                for record in proposal_arbitration_selected_records
            ]
        ),
        "externalFacadeOpenStructuredRepairTraceCount": len(open_structured_repair_records),
        "externalFacadeOpenStructuredRepairCandidateSuccessCount": sum(
            record["candidate_success"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCommitCount": sum(
            record["committed"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairEligibleCount": sum(
            record["eligible"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairShapeCounts": dict(
            sorted(collections.Counter(
                record["shape"] for record in open_structured_repair_records
            ).items())
        ),
        "externalFacadeOpenStructuredRepairReasonBucketCounts": dict(
            sorted(collections.Counter(
                record["reason_bucket"] for record in open_structured_repair_records
            ).items())
        ),
        "externalFacadeOpenStructuredRepairGateReasonCounts": dict(
            sorted(collections.Counter(
                record["gate_reason"] for record in open_structured_repair_records
            ).items())
        ),
        "externalFacadeOpenStructuredRepairRolloutCheckedCount": sum(
            record["rollout_checked"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRolloutGateReasonCounts": dict(
            sorted(collections.Counter(
                record["rollout_gate_reason"] for record in open_structured_repair_records
            ).items())
        ),
        "externalFacadeOpenStructuredRepairCandidateSuccessShapeCounts": dict(
            sorted(collections.Counter(
                record["shape"]
                for record in open_structured_repair_records
                if record["candidate_success"] == 1
            ).items())
        ),
        "externalFacadeOpenStructuredRepairCommitShapeCounts": dict(
            sorted(collections.Counter(
                record["shape"]
                for record in open_structured_repair_records
                if record["committed"] == 1
            ).items())
        ),
        "externalFacadeOpenStructuredRepairBaseAcceptedForward": sum(
            record["base_accepted_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRepairAcceptedForward": sum(
            record["repair_accepted_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairBaseActionfulSlots": sum(
            record["base_actionful_slots"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRepairActionfulSlots": sum(
            record["repair_actionful_slots"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairBaseBlockedForward": sum(
            record["base_blocked_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRepairBlockedForward": sum(
            record["repair_blocked_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCompetitorAcceptedForward": sum(
            record["competitor_accepted_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCompetitorActionfulSlots": sum(
            record["competitor_actionful_slots"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCompetitorBlockedForward": sum(
            record["competitor_blocked_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairBaseRolloutAcceptedForward": sum(
            record["base_rollout_accepted_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRepairRolloutAcceptedForward": sum(
            record["repair_rollout_accepted_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairBaseRolloutActionfulSlots": sum(
            record["base_rollout_actionful_slots"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRepairRolloutActionfulSlots": sum(
            record["repair_rollout_actionful_slots"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairBaseRolloutBlockedForward": sum(
            record["base_rollout_blocked_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRepairRolloutBlockedForward": sum(
            record["repair_rollout_blocked_forward"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairImmediateAcceptedGain": sum(
            record["immediate_accepted_gain"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairImmediateActionfulGain": sum(
            record["immediate_actionful_gain"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairImmediateBlockedReduction": sum(
            record["immediate_blocked_reduction"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRolloutAcceptedGain": sum(
            record["rollout_accepted_gain"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRolloutActionfulGain": sum(
            record["rollout_actionful_gain"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairRolloutBlockedReduction": sum(
            record["rollout_blocked_reduction"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCombinedAcceptedGain": sum(
            record["combined_accepted_gain"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCombinedActionfulGain": sum(
            record["combined_actionful_gain"] for record in open_structured_repair_records
        ),
        "externalFacadeOpenStructuredRepairCombinedBlockedReduction": sum(
            record["combined_blocked_reduction"] for record in open_structured_repair_records
        ),
        "externalFacadeStrictShortHorizonGateChecks": strict_gate_totals["checks"],
        "externalFacadeStrictShortHorizonGateAdmits": strict_gate_totals["admits"],
        "externalFacadeStrictShortHorizonGateRejects": strict_gate_totals["rejects"],
        "externalFacadeStrictShortHorizonGateAdmitFocusAgentsMean": mean_or_zero(
            [record["focus_agents"] for record in strict_gate_admit_records]
        ),
        "externalFacadeStrictShortHorizonGateAdmitNearGoalAgentsMean": mean_or_zero(
            [record["near_goal_agents"] for record in strict_gate_admit_records]
        ),
        "externalFacadeStrictShortHorizonGateAdmitContestedAgentsMean": mean_or_zero(
            [record["contested_agents"] for record in strict_gate_admit_records]
        ),
        "externalFacadeStrictShortHorizonGateAdmitClusterCountMean": mean_or_zero(
            [record["cluster_count"] for record in strict_gate_admit_records]
        ),
        "externalFacadeStrictShortHorizonGateAdmitMaxClusterSizeMean": mean_or_zero(
            [record["max_cluster_size"] for record in strict_gate_admit_records]
        ),
        "externalFacadeStrictShortHorizonGateRejectFocusAgentsMean": mean_or_zero(
            [record["focus_agents"] for record in strict_gate_reject_records]
        ),
        "externalFacadeStrictShortHorizonGateRejectNearGoalAgentsMean": mean_or_zero(
            [record["near_goal_agents"] for record in strict_gate_reject_records]
        ),
        "externalFacadeStrictShortHorizonGateRejectContestedAgentsMean": mean_or_zero(
            [record["contested_agents"] for record in strict_gate_reject_records]
        ),
        "externalFacadeStrictShortHorizonGateRejectClusterCountMean": mean_or_zero(
            [record["cluster_count"] for record in strict_gate_reject_records]
        ),
        "externalFacadeStrictShortHorizonGateRejectMaxClusterSizeMean": mean_or_zero(
            [record["max_cluster_size"] for record in strict_gate_reject_records]
        ),
        "externalFacadeShortHorizonSubsetPrimaryAttempts": external_totals[
            "short_horizon_subset_primary_attempts"
        ],
        "externalFacadeShortHorizonSubsetPrimaryCommits": external_totals[
            "short_horizon_subset_primary_commits"
        ],
        "externalFacadeShortHorizonSubsetPrimaryFallbacks": external_totals[
            "short_horizon_subset_primary_fallbacks"
        ],
        "externalFacadeShortHorizonSubsetPrimaryFrontierSize": external_totals[
            "short_horizon_subset_primary_frontier_size"
        ],
        "externalFacadeShortHorizonSubsetPrimarySubsetSize": external_totals[
            "short_horizon_subset_primary_subset_size"
        ],
        "externalFacadeShortHorizonSubsetPrimaryHorizon": external_totals[
            "short_horizon_subset_primary_horizon"
        ],
        "externalFacadeShortHorizonSubsetPrimaryBaseAcceptedForward": external_totals[
            "short_horizon_subset_primary_base_accepted_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryFinalAcceptedForward": external_totals[
            "short_horizon_subset_primary_final_accepted_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryBaseBlockedForward": external_totals[
            "short_horizon_subset_primary_base_blocked_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryFinalBlockedForward": external_totals[
            "short_horizon_subset_primary_final_blocked_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryBaseActionfulSlots": external_totals[
            "short_horizon_subset_primary_base_actionful_slots"
        ],
        "externalFacadeShortHorizonSubsetPrimaryFinalActionfulSlots": external_totals[
            "short_horizon_subset_primary_final_actionful_slots"
        ],
        "externalFacadeShortHorizonSubsetPrimaryChangedAgents": external_totals[
            "short_horizon_subset_primary_changed_agents"
        ],
        "externalFacadeShortHorizonSubsetPrimaryChangedSlots": external_totals[
            "short_horizon_subset_primary_changed_slots"
        ],
        "externalFacadeShortHorizonSubsetPrimarySolvedClusters": external_totals[
            "short_horizon_subset_primary_solved_clusters"
        ],
        "externalFacadeShortHorizonSubsetPrimaryClusterCount": external_totals[
            "short_horizon_subset_primary_cluster_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryMaxClusterSize": external_totals[
            "short_horizon_subset_primary_max_cluster_size"
        ],
        "externalFacadeShortHorizonSubsetPrimaryNearGoalAgents": external_totals[
            "short_horizon_subset_primary_near_goal_agents"
        ],
        "externalFacadeShortHorizonSubsetPrimaryContestedAgents": external_totals[
            "short_horizon_subset_primary_contested_agents"
        ],
        "externalFacadeShortHorizonSubsetPrimaryStep0PairBucketCount": external_totals[
            "short_horizon_subset_primary_step0_pair_bucket_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryStep0PairPlusOneCandidateCount": external_totals[
            "short_horizon_subset_primary_step0_pair_plus_one_candidate_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryStep0SelectorPairPlusOneSelectedCount": external_totals[
            "short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryStep0SelectorContestedPairSelectedCount": external_totals[
            "short_horizon_subset_primary_step0_selector_contested_pair_selected_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryExecutorPairPlusOneExpandedCount": external_totals[
            "short_horizon_subset_primary_executor_pair_plus_one_expanded_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryStep0PairPlusOneUnselectedCount": external_totals[
            "short_horizon_subset_primary_step0_pair_plus_one_unselected_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastAttempt": external_totals[
            "last_short_horizon_subset_primary_attempt"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastCommit": external_totals[
            "last_short_horizon_subset_primary_commit"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastProfile": external_totals[
            "last_short_horizon_subset_primary_profile"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastReason": external_totals[
            "last_short_horizon_subset_primary_reason"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastFrontierSize": external_totals[
            "last_short_horizon_subset_primary_frontier_size"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastSubsetSize": external_totals[
            "last_short_horizon_subset_primary_subset_size"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastHorizon": external_totals[
            "last_short_horizon_subset_primary_horizon"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastBaseAcceptedForward": external_totals[
            "last_short_horizon_subset_primary_base_accepted_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastFinalAcceptedForward": external_totals[
            "last_short_horizon_subset_primary_final_accepted_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastBaseBlockedForward": external_totals[
            "last_short_horizon_subset_primary_base_blocked_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastFinalBlockedForward": external_totals[
            "last_short_horizon_subset_primary_final_blocked_forward"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastBaseActionfulSlots": external_totals[
            "last_short_horizon_subset_primary_base_actionful_slots"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastFinalActionfulSlots": external_totals[
            "last_short_horizon_subset_primary_final_actionful_slots"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastChangedAgents": external_totals[
            "last_short_horizon_subset_primary_changed_agents"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastChangedSlots": external_totals[
            "last_short_horizon_subset_primary_changed_slots"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastSolvedClusters": external_totals[
            "last_short_horizon_subset_primary_solved_clusters"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastClusterCount": external_totals[
            "last_short_horizon_subset_primary_cluster_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastMaxClusterSize": external_totals[
            "last_short_horizon_subset_primary_max_cluster_size"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastNearGoalAgents": external_totals[
            "last_short_horizon_subset_primary_near_goal_agents"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastContestedAgents": external_totals[
            "last_short_horizon_subset_primary_contested_agents"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastStep0PairBucketCount": external_totals[
            "last_short_horizon_subset_primary_step0_pair_bucket_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastStep0PairPlusOneCandidateCount": external_totals[
            "last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastStep0SelectorPairPlusOneSelectedCount": external_totals[
            "last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastStep0SelectorContestedPairSelectedCount": external_totals[
            "last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastExecutorPairPlusOneExpandedCount": external_totals[
            "last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count"
        ],
        "externalFacadeShortHorizonSubsetPrimaryLastStep0PairPlusOneUnselectedCount": external_totals[
            "last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count"
        ],
        "externalFacadeEpisodeCount": len(episode_records),
        "externalFacadeEpisodeStrictShortHorizonGateCheckCount": len(
            strict_gate_checked_records
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitCount": len(
            strict_gate_admit_records
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectCount": len(
            strict_gate_reject_records
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitProfileMode": (
            sorted(
                collections.Counter(
                    record["profile"] for record in strict_gate_admit_records
                ).items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
            if strict_gate_admit_records
            else None
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitFocusAgentsMean": mean_or_zero(
            [record["focus_agents"] for record in strict_gate_admit_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitNearGoalAgentsMean": mean_or_zero(
            [record["near_goal_agents"] for record in strict_gate_admit_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitContestedAgentsMean": mean_or_zero(
            [record["contested_agents"] for record in strict_gate_admit_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitClusterCountMean": mean_or_zero(
            [record["cluster_count"] for record in strict_gate_admit_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateAdmitMaxClusterSizeMean": mean_or_zero(
            [record["max_cluster_size"] for record in strict_gate_admit_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectProfileMode": (
            sorted(
                collections.Counter(
                    record["profile"] for record in strict_gate_reject_records
                ).items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
            if strict_gate_reject_records
            else None
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectFocusAgentsMean": mean_or_zero(
            [record["focus_agents"] for record in strict_gate_reject_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectNearGoalAgentsMean": mean_or_zero(
            [record["near_goal_agents"] for record in strict_gate_reject_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectContestedAgentsMean": mean_or_zero(
            [record["contested_agents"] for record in strict_gate_reject_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectClusterCountMean": mean_or_zero(
            [record["cluster_count"] for record in strict_gate_reject_records]
        ),
        "externalFacadeEpisodeStrictShortHorizonGateRejectMaxClusterSizeMean": mean_or_zero(
            [record["max_cluster_size"] for record in strict_gate_reject_records]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryAttemptCount": sum(
            record["short_horizon_subset_primary_attempt"] for record in episode_records
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryCommitCount": sum(
            record["short_horizon_subset_primary_commit"] for record in episode_records
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFallbackCount": sum(
            1
            for record in episode_records
            if record["short_horizon_subset_primary_attempt"] == 1 and
            record["short_horizon_subset_primary_commit"] == 0
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryProfileMode": (
            sorted(
                collections.Counter(
                    record["short_horizon_subset_primary_profile"]
                    for record in episode_records
                    if record["short_horizon_subset_primary_attempt"] == 1
                ).items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
            if any(record["short_horizon_subset_primary_attempt"] == 1 for record in episode_records)
            else None
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryReasonMode": (
            sorted(
                collections.Counter(
                    record["short_horizon_subset_primary_reason"]
                    for record in episode_records
                    if record["short_horizon_subset_primary_attempt"] == 1
                ).items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
            if any(record["short_horizon_subset_primary_attempt"] == 1 for record in episode_records)
            else None
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFrontierSizeMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_frontier_size"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimarySubsetSizeMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_subset_size"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryHorizonMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_horizon"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseAcceptedForwardMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_base_accepted_forward"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalAcceptedForwardMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_final_accepted_forward"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseBlockedForwardMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_base_blocked_forward"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalBlockedForwardMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_final_blocked_forward"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseActionfulSlotsMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_base_actionful_slots"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalActionfulSlotsMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_final_actionful_slots"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedAgentsMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_changed_agents"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedSlotsMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_changed_slots"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimarySolvedClustersMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_solved_clusters"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryClusterCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_cluster_count"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryMaxClusterSizeMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_max_cluster_size"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryNearGoalAgentsMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_near_goal_agents"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryContestedAgentsMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_contested_agents"]
                for record in episode_records
                if record["short_horizon_subset_primary_attempt"] == 1
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryStep0PairBucketCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_step0_pair_bucket_count"]
                for record in episode_records
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryStep0PairPlusOneCandidateCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_step0_pair_plus_one_candidate_count"]
                for record in episode_records
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryStep0SelectorPairPlusOneSelectedCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count"]
                for record in episode_records
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryStep0SelectorContestedPairSelectedCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_step0_selector_contested_pair_selected_count"]
                for record in episode_records
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryExecutorPairPlusOneExpandedCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_executor_pair_plus_one_expanded_count"]
                for record in episode_records
            ]
        ),
        "externalFacadeEpisodeShortHorizonSubsetPrimaryStep0PairPlusOneUnselectedCountMean": mean_or_zero(
            [
                record["short_horizon_subset_primary_step0_pair_plus_one_unselected_count"]
                for record in episode_records
            ]
        ),
        "externalFacadeEpisodeSuccessCount": len(success_episode_planner_ms),
        "externalFacadeEpisodeFallbackCount": len(fallback_episode_planner_ms),
        "externalFacadeEpisodeSuccessPlannerMeanMs": round(
            sum(success_episode_planner_ms) / len(success_episode_planner_ms),
            6,
        ) if success_episode_planner_ms else 0.0,
        "externalFacadeEpisodeSuccessPlannerP90Ms": percentile(
            success_episode_planner_ms, 0.9
        ),
        "externalFacadeEpisodeSuccessPlannerMaxMs": round(
            max(success_episode_planner_ms), 6
        ) if success_episode_planner_ms else 0.0,
        "externalFacadeEpisodeFallbackPlannerMeanMs": round(
            sum(fallback_episode_planner_ms) / len(fallback_episode_planner_ms),
            6,
        ) if fallback_episode_planner_ms else 0.0,
        "externalFacadeEpisodeFallbackPlannerP90Ms": percentile(
            fallback_episode_planner_ms, 0.9
        ),
        "externalFacadeEpisodeFallbackPlannerMaxMs": round(
            max(fallback_episode_planner_ms), 6
        ) if fallback_episode_planner_ms else 0.0,
        "externalFacadeEpisodeFallbackReasonMode": fallback_reason_mode,
        "externalFacadeEpisodeGoalCloseFallbackCount": len(goal_close_fallback_records),
        "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in goal_close_fallback_records]
        ),
        "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms": percentile(
            [record["planner_ms"] for record in goal_close_fallback_records], 0.9
        ),
        "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs": round(
            max((record["planner_ms"] for record in goal_close_fallback_records), default=0.0),
            6,
        ),
        "externalFacadeEpisodeGoalCloseFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in goal_close_fallback_records]
        ),
        "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare": short_horizon_share(
            goal_close_fallback_records
        ),
        "externalFacadeEpisodeConflictFallbackCount": len(conflict_fallback_records),
        "externalFacadeEpisodeConflictFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in conflict_fallback_records]
        ),
        "externalFacadeEpisodeConflictFallbackPlannerP90Ms": percentile(
            [record["planner_ms"] for record in conflict_fallback_records], 0.9
        ),
        "externalFacadeEpisodeConflictFallbackPlannerMaxMs": round(
            max((record["planner_ms"] for record in conflict_fallback_records), default=0.0),
            6,
        ),
        "externalFacadeEpisodeConflictFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in conflict_fallback_records]
        ),
        "externalFacadeEpisodeConflictFallbackShortHorizonShare": short_horizon_share(
            conflict_fallback_records
        ),
        "externalFacadeEpisodeOtherFallbackCount": len(other_fallback_records),
        "externalFacadeEpisodeOtherFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in other_fallback_records]
        ),
        "externalFacadeEpisodeOtherFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in other_fallback_records]
        ),
        "externalFacadeEpisodeOtherExactReasonMode": other_exact_reason_mode,
        "externalFacadeEpisodeRawBlockedFallbackCount": len(raw_blocked_fallback_records),
        "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in raw_blocked_fallback_records]
        ),
        "externalFacadeEpisodeRawBlockedFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in raw_blocked_fallback_records]
        ),
        "externalFacadeEpisodeBlockedFallbackCount": len(blocked_fallback_records),
        "externalFacadeEpisodeBlockedFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in blocked_fallback_records]
        ),
        "externalFacadeEpisodeBlockedFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in blocked_fallback_records]
        ),
        "externalFacadeEpisodeSparseStep0FallbackCount": len(sparse_step0_fallback_records),
        "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in sparse_step0_fallback_records]
        ),
        "externalFacadeEpisodeSparseStep0FallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in sparse_step0_fallback_records]
        ),
        "externalFacadeEpisodeSparseStep0ShadowProbeCount": sum(
            record["shadow_probe"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowSolvedClusters": sum(
            record["shadow_solved_clusters"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowImprovedClusters": sum(
            record["shadow_improved_clusters"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowClusterAgents": sum(
            record["shadow_cluster_agents"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize": round(
            max((record["shadow_max_cluster_size"] for record in sparse_step0_fallback_records), default=0),
            6,
        ),
        "externalFacadeEpisodeSparseStep0ShadowBaselineActionful": sum(
            record["shadow_baseline_actionful"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward": sum(
            record["shadow_baseline_accepted_forward"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowStep2Actionful": sum(
            record["shadow_step2_actionful"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward": sum(
            record["shadow_step2_accepted_forward"] for record in sparse_step0_fallback_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowProbeCount": sum(
            record["destroy_repair_shadow_probe"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowSolvedClusters": sum(
            record["destroy_repair_shadow_solved_clusters"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowImprovedClusters": sum(
            record["destroy_repair_shadow_improved_clusters"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowClusterAgents": sum(
            record["destroy_repair_shadow_cluster_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize": round(
            max((record["destroy_repair_shadow_max_cluster_size"] for record in episode_records), default=0),
            6,
        ),
        "externalFacadeEpisodeDestroyRepairShadowBaselineActionful": sum(
            record["destroy_repair_shadow_baseline_actionful"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward": sum(
            record["destroy_repair_shadow_baseline_accepted_forward"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowRepairActionful": sum(
            record["destroy_repair_shadow_repair_actionful"] for record in episode_records
        ),
        "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward": sum(
            record["destroy_repair_shadow_repair_accepted_forward"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowProbeCount": sum(
            record["blocked_forward_shadow_probe"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowSolvedClusters": sum(
            record["blocked_forward_shadow_solved_clusters"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowImprovedClusters": sum(
            record["blocked_forward_shadow_improved_clusters"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowClusterAgents": sum(
            record["blocked_forward_shadow_cluster_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize": round(
            max((record["blocked_forward_shadow_max_cluster_size"] for record in episode_records), default=0),
            6,
        ),
        "externalFacadeEpisodeBlockedForwardShadowBaselineActionful": sum(
            record["blocked_forward_shadow_baseline_actionful"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward": sum(
            record["blocked_forward_shadow_baseline_accepted_forward"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowRepairActionful": sum(
            record["blocked_forward_shadow_repair_actionful"] for record in episode_records
        ),
        "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward": sum(
            record["blocked_forward_shadow_repair_accepted_forward"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileCount": sum(
            record["windowed_subset_profile_episode"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileFocusAgents": sum(
            record["windowed_subset_profile_focus_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents": sum(
            record["windowed_subset_profile_unresolved_forward_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents": sum(
            record["windowed_subset_profile_contested_forward_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents": sum(
            record["windowed_subset_profile_terminal_wait_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileClusterCount": sum(
            record["windowed_subset_profile_cluster_count"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize": round(
            max((record["windowed_subset_profile_max_cluster_size"] for record in episode_records), default=0),
            6,
        ),
        "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters": sum(
            record["windowed_subset_profile_repaired_clusters"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters": sum(
            record["windowed_subset_profile_improved_clusters"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents": sum(
            record["windowed_subset_profile_repaired_agents"] for record in episode_records
        ),
        "externalFacadeEpisodeWindowedSubsetAttemptCount": len(
            windowed_subset_attempt_records
        ),
        "externalFacadeEpisodeWindowedSubsetCommitCount": len(
            windowed_subset_commit_records
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackCount": len(
            windowed_subset_fallback_records
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackReasonMode": windowed_subset_fallback_reason_mode,
        "externalFacadeEpisodeWindowedSubsetCommitFocusAgentsMean": mean_or_zero(
            [record["windowed_subset_focus_agents"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitUnresolvedForwardAgentsMean": mean_or_zero(
            [record["windowed_subset_unresolved_forward_agents"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitContestedForwardAgentsMean": mean_or_zero(
            [record["windowed_subset_contested_forward_agents"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitTerminalWaitAgentsMean": mean_or_zero(
            [record["windowed_subset_terminal_wait_agents"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitClusterCountMean": mean_or_zero(
            [record["windowed_subset_cluster_count"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitMaxClusterSizeMean": mean_or_zero(
            [record["windowed_subset_max_cluster_size"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitRepairedClustersMean": mean_or_zero(
            [record["windowed_subset_repaired_clusters"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitImprovedClustersMean": mean_or_zero(
            [record["windowed_subset_improved_clusters"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitRepairedAgentsMean": mean_or_zero(
            [record["windowed_subset_repaired_agents"] for record in windowed_subset_commit_records]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitActionfulRatioMean": mean_or_zero(
            [
                ratio_or_zero(
                    record["windowed_subset_actionful_slots"],
                    record["windowed_subset_active_slots"],
                )
                for record in windowed_subset_commit_records
            ]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitAcceptanceRatioMean": mean_or_zero(
            [
                ratio_or_zero(
                    record["windowed_subset_accepted_forward"],
                    record["windowed_subset_requested_forward"],
                )
                for record in windowed_subset_commit_records
            ]
        ),
        "externalFacadeEpisodeWindowedSubsetCommitBlockedRatioMean": mean_or_zero(
            [
                ratio_or_zero(
                    record["windowed_subset_blocked_forward"],
                    record["windowed_subset_requested_forward"],
                )
                for record in windowed_subset_commit_records
            ]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackFocusAgentsMean": mean_or_zero(
            [record["windowed_subset_focus_agents"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackUnresolvedForwardAgentsMean": mean_or_zero(
            [record["windowed_subset_unresolved_forward_agents"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackContestedForwardAgentsMean": mean_or_zero(
            [record["windowed_subset_contested_forward_agents"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackTerminalWaitAgentsMean": mean_or_zero(
            [record["windowed_subset_terminal_wait_agents"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackClusterCountMean": mean_or_zero(
            [record["windowed_subset_cluster_count"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackMaxClusterSizeMean": mean_or_zero(
            [record["windowed_subset_max_cluster_size"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackRepairedClustersMean": mean_or_zero(
            [record["windowed_subset_repaired_clusters"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackImprovedClustersMean": mean_or_zero(
            [record["windowed_subset_improved_clusters"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackRepairedAgentsMean": mean_or_zero(
            [record["windowed_subset_repaired_agents"] for record in windowed_subset_fallback_records]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackActionfulRatioMean": mean_or_zero(
            [
                ratio_or_zero(
                    record["windowed_subset_actionful_slots"],
                    record["windowed_subset_active_slots"],
                )
                for record in windowed_subset_fallback_records
            ]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackAcceptanceRatioMean": mean_or_zero(
            [
                ratio_or_zero(
                    record["windowed_subset_accepted_forward"],
                    record["windowed_subset_requested_forward"],
                )
                for record in windowed_subset_fallback_records
            ]
        ),
        "externalFacadeEpisodeWindowedSubsetFallbackBlockedRatioMean": mean_or_zero(
            [
                ratio_or_zero(
                    record["windowed_subset_blocked_forward"],
                    record["windowed_subset_requested_forward"],
                )
                for record in windowed_subset_fallback_records
            ]
        ),
        "externalFacadeEpisodeLowActionfulFallbackCount": len(low_actionful_fallback_records),
        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in low_actionful_fallback_records]
        ),
        "externalFacadeEpisodeLowActionfulFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in low_actionful_fallback_records]
        ),
        "externalFacadeEpisodeSparseLowActionfulFallbackCount": len(
            sparse_low_actionful_fallback_records
        ),
        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs": mean_or_zero(
            [record["planner_ms"] for record in sparse_low_actionful_fallback_records]
        ),
        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean": mean_or_zero(
            [record["horizon"] for record in sparse_low_actionful_fallback_records]
        ),
    },
}

if trace_file.exists():
    summary["trace_file"] = str(trace_file)
if local_cluster_trace_file.exists():
    summary["local_cluster_trace_file"] = str(local_cluster_trace_file)
if city_strict_bridge_trace_file.exists():
    summary["city_strict_bridge_trace_file"] = str(city_strict_bridge_trace_file)
if open_structured_repair_trace_file.exists():
    summary["open_structured_repair_trace_file"] = str(open_structured_repair_trace_file)
if proposal_arbitration_trace_file.exists():
    summary["proposal_arbitration_trace_file"] = str(proposal_arbitration_trace_file)
if lifecycle_trace_file.exists():
    summary["planner_lifecycle_trace_file"] = str(lifecycle_trace_file)
if bounded_plan_trace_file.exists():
    summary["huge_bounded_plan_trace_file"] = str(bounded_plan_trace_file)
if executor_boundary_trace_file.exists():
    summary["executor_boundary_trace_file"] = str(executor_boundary_trace_file)
if entry_boundary_trace_file.exists():
    summary["entry_boundary_trace_file"] = str(entry_boundary_trace_file)

meta_json.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print(json.dumps(summary, indent=2, sort_keys=True))
PY
