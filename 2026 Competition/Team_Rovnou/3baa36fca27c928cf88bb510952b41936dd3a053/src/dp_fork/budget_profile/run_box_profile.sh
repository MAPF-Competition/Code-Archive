#!/usr/bin/env bash
# Runs the canonical dp_fork budget profile with one frozen binary.
set -euo pipefail

readonly SIMULATION_TICKS=3000
readonly PLANNING_WINDOW_MS=1000
readonly SCRIPT_DIRECTORY="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly DEFAULT_PROJECT_ROOT="$(cd "${SCRIPT_DIRECTORY}/../../.." && pwd)"

readonly -a PROFILE_CASES=(
  "maze_40|example_problems/maze.domain/maze-example_40.json"
  "random_400|example_problems/random.domain/random-example_400.json"
  "room_150|example_problems/room.domain/room-example_150.json"
  "room_syn|example_problems/room.domain/room-syn.json"
  "fulfill_2500|example_problems/warehouse.domain/fulfill-example_2500.json"
  "bos_600|example_problems/city.domain/bos-example_600.json"
  "orz_1800|example_problems/game.domain/orz-example_1800.json"
  "ironmini_2000|example_problems/iron_harvest.domain/iron-mini_2000.json"
)

print_plan() {
  local entry name input_path
  for entry in "${PROFILE_CASES[@]}"; do
    IFS='|' read -r name input_path <<<"${entry}"
    echo "${name} ticks=${SIMULATION_TICKS} input=${input_path}"
  done
}

usage() {
  echo "usage: run_box_profile.sh --binary PATH --output-dir PATH [--project-root PATH]"
  echo "       run_box_profile.sh --print-plan"
}

require_empty_output_directory() {
  local output_directory="$1"
  if [[ -e "${output_directory}" ]] && [[ -n "$(find "${output_directory}" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
    echo "ERROR: output directory is not empty: ${output_directory}" >&2
    return 1
  fi
  mkdir -p "${output_directory}"
}

write_provenance() {
  local project_root="$1"
  local binary_path="$2"
  local output_directory="$3"
  {
    echo "ticks=${SIMULATION_TICKS}"
    echo "planning_window_ms=${PLANNING_WINDOW_MS}"
    echo "project_root=${project_root}"
    echo "binary=${binary_path}"
    echo "binary_sha256=$(sha256sum "${binary_path}" | awk '{print $1}')"
    echo "host=$(hostname)"
    echo "kernel=$(uname -srmo)"
    echo "compiler=$(g++ --version | head -n 1)"
    echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  } >"${output_directory}/campaign.meta"
}

run_case() {
  local project_root="$1"
  local binary_path="$2"
  local output_directory="$3"
  local name="$4"
  local relative_input="$5"
  local input_path="${project_root}/${relative_input}"
  local log_path="${output_directory}/${name}.log"
  local result_path="${output_directory}/${name}.json"
  local time_path="${output_directory}/${name}.time"

  if [[ ! -f "${input_path}" ]]; then
    echo "ERROR: missing input for ${name}: ${input_path}" >&2
    return 1
  fi
  echo "START ${name} ticks=${SIMULATION_TICKS}"
  if ! /usr/bin/time -v -o "${time_path}" env LORR_PROF=1 "${binary_path}" \
      --inputFile "${input_path}" \
      -o "${result_path}" \
      --simulationTime "${SIMULATION_TICKS}" \
      -t "${PLANNING_WINDOW_MS}" >"${log_path}" 2>&1; then
    echo "ERROR: ${name} failed; see ${log_path}" >&2
    return 1
  fi
  if ! grep -q '\[PROF_TICK\].*phase=planner' "${log_path}"; then
    echo "ERROR: ${name} has no planner PROF_TICK receipt" >&2
    return 1
  fi
  echo "DONE ${name} result=${result_path}"
}

main() {
  local project_root="${DEFAULT_PROJECT_ROOT}"
  local binary_path=""
  local output_directory=""
  if [[ "${1:-}" == "--print-plan" ]]; then
    print_plan
    return 0
  fi
  while (($# > 0)); do
    case "$1" in
      --binary) binary_path="$2"; shift 2 ;;
      --output-dir) output_directory="$2"; shift 2 ;;
      --project-root) project_root="$2"; shift 2 ;;
      --help) usage; return 0 ;;
      *) echo "ERROR: unknown argument: $1" >&2; usage >&2; return 2 ;;
    esac
  done
  if [[ ! -x "${binary_path}" || -z "${output_directory}" ]]; then
    echo "ERROR: --binary must be executable and --output-dir is required" >&2
    return 2
  fi
  if ! /usr/bin/time -v -o /dev/null true >/dev/null 2>&1; then
    echo "ERROR: GNU /usr/bin/time is required" >&2
    return 2
  fi
  require_empty_output_directory "${output_directory}"
  write_provenance "${project_root}" "${binary_path}" "${output_directory}"

  local initial_binary_hash entry name input_path
  initial_binary_hash="$(sha256sum "${binary_path}" | awk '{print $1}')"
  for entry in "${PROFILE_CASES[@]}"; do
    IFS='|' read -r name input_path <<<"${entry}"
    run_case "${project_root}" "${binary_path}" "${output_directory}" "${name}" "${input_path}"
  done
  if [[ "$(sha256sum "${binary_path}" | awk '{print $1}')" != "${initial_binary_hash}" ]]; then
    echo "ERROR: frozen binary changed during campaign" >&2
    return 1
  fi
  echo "PASS maps=${#PROFILE_CASES[@]} ticks=${SIMULATION_TICKS} output=${output_directory}"
}

main "$@"
