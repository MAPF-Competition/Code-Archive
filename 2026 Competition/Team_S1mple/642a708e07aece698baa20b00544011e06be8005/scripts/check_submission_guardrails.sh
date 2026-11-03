#!/usr/bin/env bash
set -euo pipefail

mode="${1:-quick}"
strict=0
if [[ "${mode}" == "--strict" || "${mode}" == "strict" ]]; then
    strict=1
elif [[ "${mode}" != "quick" && "${mode}" != "--quick" ]]; then
    echo "usage: scripts/check_submission_guardrails.sh [--quick|--strict]" >&2
    exit 2
fi

failures=0

warn() {
    echo "[guardrail][warn] $*" >&2
}

fail() {
    echo "[guardrail][fail] $*" >&2
    failures=$((failures + 1))
}

repo_warning_pattern='(^|/)(src|default_planner|python/common|tests|inc)/[^:]+:[0-9]+(:[0-9]+)?: warning:'

run_and_check_repo_warnings() {
    local log_file
    log_file="$(mktemp)"
    if ! "$@" 2>&1 | tee "${log_file}"; then
        rm -f "${log_file}"
        return 1
    fi
    if grep -E "${repo_warning_pattern}" "${log_file}" >/dev/null; then
        fail "compiler warnings detected in repository sources"
        grep -E "${repo_warning_pattern}" "${log_file}" >&2
    fi
    rm -f "${log_file}"
}

strict_or_warn() {
    if [[ "${strict}" -eq 1 ]]; then
        fail "$@"
    else
        warn "$@"
    fi
}

repo_root="$(git rev-parse --show-toplevel)"
cd "${repo_root}"

echo "[guardrail] repo=${repo_root}"
echo "[guardrail] branch=$(git branch --show-current)"

protected_file_list="$(
    python3 - <<'PY'
from pathlib import Path
import re

text = Path("Evaluation_Environment.md").read_text(encoding="utf-8")
match = re.search(r"In \*\*any track\*\*.*?```\n(.*?)\n```", text, re.S)
if not match:
    raise SystemExit(0)
for part in re.split(r"[\n,]+", match.group(1)):
    part = part.strip()
    if part:
        print(part)
PY
)"

if ! diff_check_output="$(git diff --check 2>&1)"; then
    fail "git diff --check found whitespace or conflict-marker problems"
    echo "${diff_check_output}" >&2
fi

status_output="$(git status --short)"
if [[ -n "${status_output}" ]]; then
    strict_or_warn "working tree has uncommitted changes; stage intentionally, never via blind git add ."
    echo "${status_output}" >&2
fi

experimental_env_vars=(
    LORR_COMBINED_TRACK_ENABLE
    LORR_COMBINED_SCENE_PROFILE
    LORR_COMBINED_SCENE_PROFILE_ALLOWLIST
    LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST
    LORR_COMBINED_SCHEDULER_ENABLE
    LORR_COMBINED_PLANNER_ENABLE
    LORR_COMBINED_EXECUTOR_ENABLE
    LORR_OFFICIAL_DEFAULT_EXECUTOR_RESTORE_ENABLE
    LORR_OFFICIAL_DEFAULT_EXECUTOR_RESTORE_PROFILES
    LORR_EXTERNAL_PLANNER_ENABLE
    LORR_PLANNER_FRONTIER_SCORE_ENABLE
    LORR_EPIBT_MACRO_ENABLE
    LORR_EPIBT_MACRO_DIAGNOSTICS_ENABLE
    LORR_EPIBT_MACRO_DIAGNOSTICS_MAX_AGENTS
    LORR_EPIBT_MACRO_DIAGNOSTICS_MAX_DEPTH
    LORR_EPIBT_MACRO_DIAGNOSTICS_INTERVAL
    LORR_EPIBT_MACRO_DIAGNOSTICS_START_CYCLE
    LORR_EPIBT_MACRO_MAX_AGENTS
    LORR_EPIBT_MACRO_MAX_DEPTH
    LORR_CITY_PLANNER_FLOW_BUDGET_CAP_MS
    LORR_CITY_COMPLETION_CONGESTION_AWARE_ENABLE
    LORR_CITY_COMPLETION_CONGESTION_BIN_SIZE
    LORR_CITY_COMPLETION_CONGESTION_PENALTY_WEIGHT
    LORR_SCHEDULER_ASSIGNMENT_CONGESTION_AWARE_ENABLE
    LORR_SCHEDULER_ASSIGNMENT_CONGESTION_BIN_SIZE
    LORR_SCHEDULER_ASSIGNMENT_CONGESTION_TASK_WEIGHT
    LORR_SCHEDULER_ASSIGNMENT_CONGESTION_AGENT_WEIGHT
    LORR_SCHEDULER_ASSIGNMENT_CONGESTION_PENALTY_DIVISOR
    LORR_SCHEDULER_ASSIGNMENT_CONGESTION_MAX_PENALTY
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_EXTRACTION_ENABLE
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_TASK_MULTIPLIER
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_MIN_TASKS
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_ACTIVE_CAP_MIN_TASKS
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_AGE_CREDIT_DIVISOR
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_ENABLE
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_MIN_PER_BIN
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_RESERVE_PCT
    LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_START_TIMESTEP
    LORR_SCHEDULER_CUDA_TARGET_COSTS_ENABLE
    LORR_SCHEDULER_GUIDED_TASK_SUFFIX_ENABLE
    LORR_SCHEDULER_TASK_SUFFIX_WEIGHT_PCT
    LORR_ROOM_PORTAL_TASK_ADJUSTMENT
    LORR_ROOM_PORTAL_TASK_RADIUS
    LORR_ROOM_PORTAL_TASK_MIN_DISTANCE
    LORR_ROOM_PORTAL_TASK_EARLY_RADIUS
    LORR_ROOM_PORTAL_TASK_START_TIMESTEP
    LORR_ROOM_PORTAL_TASK_EARLY_END_TIMESTEP
    LORR_ROOM_PORTAL_TASK_COMPONENT_MODE
    LORR_ROOM_PORTAL_TASK_STRUCTURE_MODE
    LORR_ROOM_PORTAL_EDGE_ADJUSTMENT
    LORR_ROOM_PORTAL_EDGE_COMPONENT_MODE
    LORR_ROOM_PORTAL_EDGE_END_TIMESTEP
    LORR_ROOM_PORTAL_EDGE_APPROACH_MODE
    LORR_ROOM_PORTAL_EDGE_MAX_AGENT_PORTAL_DISTANCE
    LORR_ROOM_ACTIVE_TASK_CAP
    LORR_ROOM_ACTIVE_TASK_EARLY_CAP
    LORR_ROOM_ACTIVE_TASK_EARLY_END_TIMESTEP
    LORR_HUGE_BOUNDED_PLANNER_ENABLE
    LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP
    LORR_HUGE_BOUNDED_WINDOW_FALLBACK_TO_DEFAULT
    LORR_HUGE_BOUNDED_WINDOW_DEFAULT_FALLBACK_LIMIT_MS
    LORR_HUGE_BOUNDED_WINDOW_DEFAULT_FALLBACK_LIMIT_UNTIL_TIMESTEP
    LORR_HUGE_BOUNDED_QUALITY_FALLBACK_TO_DEFAULT
    LORR_HUGE_BOUNDED_QUALITY_MIN_SELECTED
    LORR_HUGE_BOUNDED_QUALITY_MIN_ACTIONFUL_RATIO_MILLI
    LORR_HUGE_BOUNDED_QUALITY_MAX_BLOCKED_FORWARD_RATIO_MILLI
    LORR_HUGE_BOUNDED_FRONTIER_TRACE_STEP
    LORR_HUGE_BOUNDED_FRONTIER_TRACE_PLANNER_CYCLE
    LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP
    LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_BEGIN
    LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_END
    LORR_HUGE_BOUNDED_FRONTIER_TRACE_HEAD_CAP
    LORR_HUGE_BOUNDED_SYSTEM_FRONTIER_STATE_ENABLE
    LORR_EXECUTOR_BOUNDARY_TRACE_ENABLE
    LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP
    LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP_BEGIN
    LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP_END
    LORR_ENTRY_BOUNDARY_TRACE_ENABLE
    LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP
    LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP_BEGIN
    LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP_END
    LORR_HUGE_NONCRITICAL_LOCAL_YIELD_BUDGET_PER_STEP
    LORR_HUGE_NONCRITICAL_LOCAL_YIELD_OPENED_WAIT_ONLY
    LORR_HUGE_NONCRITICAL_LOCAL_YIELD_REQUIRE_PROGRESS_EVIDENCE
    LORR_HUGE_NONCRITICAL_LOCAL_YIELD_PROGRESS_FALLBACK_BUDGET_PER_STEP
    LORR_HUGE_ASSIGNMENT_REGION_LIMITED_ENABLE
    LORR_HUGE_ASSIGNMENT_REGION_LIMITED_MAX_RADIUS_BINS
    LORR_HUGE_ASSIGNMENT_REGION_LIMITED_FALLBACK_ENABLE
    LORR_HUGE_PLANNER_ACTIVE_CAP_EARLY
    LORR_HUGE_PLANNER_ACTIVE_CAP_EARLY_UNTIL_TIMESTEP
    LORR_HUGE_TASK_FRONTIER_HANDOFF_MAX_PROJECTED_SYSTEM_DISTANCE
    LORR_HUGE_TASK_FRONTIER_HANDOFF_SYSTEM_AT_NEXT_ENABLE
    LORR_HUGE_TASK_FRONTIER_CONTINUATION_MERGE_ACTIVE_ENABLE
    LORR_HUGE_TASK_FRONTIER_CONTINUATION_FINAL_TARGET_ONLY
    LORR_HUGE_TASK_FRONTIER_CONTINUATION_MAX_TARGET_DISTANCE
    LORR_HUGE_COMPLETION_CANDIDATE_SELECTION_ENABLE
    LORR_HUGE_COMPLETION_CANDIDATE_BIN_SIZE
    LORR_HUGE_COMPLETION_CONGESTION_AWARE_ENABLE
    LORR_HUGE_COMPLETION_CONGESTION_PENALTY_WEIGHT
    LORR_HUGE_COMPLETION_AGE_CREDIT_DIVISOR
    LORR_HUGE_COMPLETION_PICKUP_COST_WEIGHT
    LORR_HUGE_COMPLETION_REMAINING_COST_WEIGHT
    LORR_HUGE_COMPLETION_FINISH_DIVERSITY_ENABLE
    LORR_HUGE_COMPLETION_FINISH_DIVERSITY_RESERVE_PCT
    LORR_HUGE_COMPLETION_FINISH_DIVERSITY_MAX_PER_BIN
    LORR_HUGE_COMPLETION_PAIRING_CREDIT_ENABLE
    LORR_HUGE_COMPLETION_PAIRING_CREDIT_SLACK
    LORR_HUGE_COMPLETION_PAIRING_CREDIT_MAX_AGENTS
    LORR_HUGE_COMPLETION_PAIRING_CREDIT_WEIGHT
    LORR_HUGE_COMPLETION_GUIDED_REFINE_ENABLE
    LORR_HUGE_COMPLETION_GUIDED_REFINE_MULTIPLIER
    LORR_HUGE_COMPLETION_GUIDED_REJECT_ENABLE
    LORR_HUGE_COMPLETION_GUIDED_REJECT_ABS_DELTA
    LORR_HUGE_COMPLETION_GUIDED_REJECT_RATIO_PCT
    LORR_HUGE_COMPLETION_GUIDED_PROBE_MAX_AGENTS
    LORR_HUGE_COMPLETION_GUIDED_PROBE_RADIUS_BINS
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_STEP_ENABLE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_ESCAPE_ENABLE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_ESCAPE_BUDGET
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_ENABLE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_REQUIRE_PRIORITY
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_REFRESH_ENABLE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_ACTIVE_CAP
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_TTL
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_MAX_DISTANCE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_ENABLE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_BUDGET
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_REQUESTER_CORRIDOR_ENABLE
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_REQUESTER_CORRIDOR_ETA_READY_ONLY
    LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_REQUESTER_CORRIDOR_MAX_ETA_TICKS
    LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_ENABLE
    LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_MAX_EXTRA_DISTANCE
    LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_CLEAR
    LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_GUIDED
    LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_ENABLE
    LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_REQUIRE_SIDE_ADVANTAGE
    LORR_WAREHOUSE_ACTIVE_TASK_CAP
    LORR_WAREHOUSE_EXPERIMENTAL_SCHEDULER_ENABLE
    LORR_WAREHOUSE_EXPERIMENTAL_PLANNER_ENABLE
    LORR_WAREHOUSE_EXPERIMENTAL_EXECUTOR_ENABLE
    LORR_IRON_HARVEST_EXPERIMENTAL_SCHEDULER_ENABLE
    LORR_IRON_HARVEST_EXPERIMENTAL_PLANNER_ENABLE
    LORR_IRON_HARVEST_EXPERIMENTAL_EXECUTOR_ENABLE
    LORR_GAME_EXPERIMENTAL_SCHEDULER_ENABLE
    LORR_GAME_EXPERIMENTAL_PLANNER_ENABLE
    LORR_GAME_EXPERIMENTAL_EXECUTOR_ENABLE
    LORR_ORZ_EXPERIMENTAL_SCHEDULER_ENABLE
    LORR_ORZ_EXPERIMENTAL_PLANNER_ENABLE
    LORR_ORZ_EXPERIMENTAL_EXECUTOR_ENABLE
    LORR_ORZ_FLOWCAP_PLANNER_ENABLE
    LORR_ORZ_FLOW_BUDGET_CAP_MS
    LORR_ORZ_FLOWCAP_ADAPTIVE_ENABLE
)
set_experimental_env=()
for env_name in "${experimental_env_vars[@]}"; do
    if [[ -n "${!env_name+x}" ]]; then
        set_experimental_env+=("${env_name}=${!env_name}")
    fi
done
if [[ "${#set_experimental_env[@]}" -ne 0 ]]; then
    strict_or_warn "combined experimental environment variables are set; unset them before official submission/baseline evaluation"
    printf '%s\n' "${set_experimental_env[@]}" >&2
fi

ignored_docs="$(git ls-files --others --ignored --exclude-standard docs 2>/dev/null || true)"
if [[ -n "${ignored_docs}" ]]; then
    warn "docs/ is ignored; submission-critical notes there will not sync unless force-added"
    echo "${ignored_docs}" >&2
fi

if [[ -n "${protected_file_list}" ]]; then
    protected_changes="$(
        {
            while IFS= read -r protected_file; do
                [[ -n "${protected_file}" ]] || continue
                git diff --name-only -- "${protected_file}"
                git diff --cached --name-only -- "${protected_file}"
            done <<< "${protected_file_list}"
        } | sort -u
    )"
    if [[ -n "${protected_changes}" ]]; then
        strict_or_warn "protected start-kit files changed; evaluator overwrites these files, so do not depend on those edits"
        echo "${protected_changes}" >&2
    fi
fi

if [[ -f apt.txt ]] && grep -Eq '(^|[[:space:]])pybind11-dev([[:space:]]|$)' apt.txt; then
    fail "apt.txt must not install pybind11-dev; Ubuntu 22 pybind11 2.9.1 is incompatible with the evaluator Python 3.11"
fi

required_apt_packages=(
    libboost-program-options-dev
    libboost-system-dev
    libboost-filesystem-dev
    libboost-log-dev
)
for required_package in "${required_apt_packages[@]}"; do
    if [[ ! -f apt.txt ]] || ! grep -Eq "(^|[[:space:]])${required_package}([[:space:]]|$)" apt.txt; then
        fail "apt.txt must include ${required_package}; CMake requires Boost program_options/system/filesystem/log/log_setup in the evaluator image"
    fi
done

if [[ -f pip.txt ]]; then
    if ! python3 - <<'PY'
from pathlib import Path
import re

minimum = (2, 12, 0)
found = False
ok = False
for raw in Path("pip.txt").read_text(encoding="utf-8").splitlines():
    line = raw.strip()
    if not line or line.startswith("#"):
        continue
    if not line.startswith("pybind11-global"):
        continue
    found = True
    match = re.search(r"(?:>=|==)\s*([0-9]+(?:\.[0-9]+){0,2})", line)
    if not match:
        continue
    parts = tuple(int(part) for part in match.group(1).split("."))
    parts = parts + (0,) * (3 - len(parts))
    if parts >= minimum:
        ok = True
if not (found and ok):
    raise SystemExit(1)
PY
    then
        fail "pip.txt must include pybind11-global>=2.12.0 for evaluator Python 3.11 compatibility"
    fi
else
    fail "missing pip.txt; include pybind11-global>=2.12.0 for evaluator Python 3.11 compatibility"
fi

for required_file in SUBMISSION_GUARDRAILS.md scripts/check_submission_guardrails.sh; do
    if [[ ! -f "${required_file}" ]]; then
        fail "missing ${required_file}"
    fi
done

for required_file in config/official_instance_gates.json scripts/check_official_instance_gates.py; do
    if [[ ! -f "${required_file}" ]]; then
        fail "missing ${required_file}"
    fi
done

if [[ -n "${LORR_OFFICIAL_RESULT_JSON:-}" ]]; then
    echo "[guardrail] checking official instance hard gates from ${LORR_OFFICIAL_RESULT_JSON}"
    official_gate_args=(
        "${LORR_OFFICIAL_RESULT_JSON}"
        --mode "${LORR_OFFICIAL_GATE_MODE:-promote}"
    )
    if [[ -n "${LORR_OFFICIAL_SUBMISSION_DATE:-}" ]]; then
        official_gate_args+=(--submission-date "${LORR_OFFICIAL_SUBMISSION_DATE}")
    fi
    if ! ./scripts/check_official_instance_gates.py "${official_gate_args[@]}"; then
        fail "official instance hard gates failed"
    fi
else
    warn "LORR_OFFICIAL_RESULT_JSON is unset; official per-instance hard gate not evaluated"
fi

for branch in main track-combined track-scheduler track-execution; do
    if ! git show-ref --verify --quiet "refs/heads/${branch}"; then
        warn "missing local branch ${branch}"
        continue
    fi
    if ! git cat-file -e "${branch}:SUBMISSION_GUARDRAILS.md" 2>/dev/null; then
        strict_or_warn "${branch} does not contain SUBMISSION_GUARDRAILS.md"
    fi
    if ! git cat-file -e "${branch}:scripts/check_submission_guardrails.sh" 2>/dev/null; then
        strict_or_warn "${branch} does not contain scripts/check_submission_guardrails.sh"
    fi
done

protected_changes="$(
    {
        git diff --name-only -- competition_constraints.json Evaluation_Environment.md Submission_Instruction.md
        git diff --cached --name-only -- competition_constraints.json Evaluation_Environment.md Submission_Instruction.md
    } | sort -u
)"
if [[ -n "${protected_changes}" ]]; then
    strict_or_warn "submission/rules files changed; confirm this is documentation-only and not evaluator tampering"
    echo "${protected_changes}" >&2
fi

upstream="$(git rev-parse --abbrev-ref --symbolic-full-name '@{upstream}' 2>/dev/null || true)"
if [[ -n "${upstream}" ]]; then
    read -r behind ahead < <(git rev-list --left-right --count "${upstream}...HEAD")
    if [[ "${behind}" != "0" ]]; then
        strict_or_warn "branch is behind ${upstream} by ${behind} commits"
    fi
    if [[ "${ahead}" != "0" ]]; then
        warn "branch is ahead of ${upstream} by ${ahead} commits"
    fi
else
    warn "current branch has no upstream"
fi

if [[ "${strict}" -eq 1 ]]; then
    echo "[guardrail] strict mode: running build and tests"
    run_and_check_repo_warnings ./compile.sh
    ctest --test-dir build --output-on-failure

    if [[ "${LORR_GUARDRAIL_SKIP_PROTECTED_OVERLAY:-0}" != "1" && -n "${protected_file_list}" ]]; then
        echo "[guardrail] strict mode: compiling with evaluator-style protected-file overlay"
        overlay_tmp="$(mktemp -d)"
        overlay_tree="${overlay_tmp}/repo"
        cleanup_overlay() {
            git worktree remove --force "${overlay_tree}" >/dev/null 2>&1 || true
            rm -rf "${overlay_tmp}"
        }
        trap cleanup_overlay EXIT
        git worktree add --detach "${overlay_tree}" HEAD >/dev/null
        while IFS= read -r protected_file; do
            [[ -n "${protected_file}" ]] || continue
            if git cat-file -e "bcc81b7:${protected_file}" 2>/dev/null; then
                mkdir -p "${overlay_tree}/$(dirname "${protected_file}")"
                git show "bcc81b7:${protected_file}" > "${overlay_tree}/${protected_file}"
            fi
        done <<< "${protected_file_list}"
        (cd "${overlay_tree}" && run_and_check_repo_warnings ./compile.sh)
        cleanup_overlay
        trap - EXIT
    fi
fi

if [[ "${failures}" -ne 0 ]]; then
    echo "[guardrail] failed with ${failures} issue(s)" >&2
    exit 1
fi

echo "[guardrail] passed"
