#!/usr/bin/env bash
#
# parity_gate.sh - Gate G1 (trace parity) for the LoRR 2026 executor track.
#
# Builds the project twice into separate build dirs:
#   * stock   = current sources, unmodified            (build_stock/)
#   * custom  = same sources compiled with the custom-executor flag
#               (default -DEXEC_CUSTOM=1, injected via CXXFLAGS)  (build_custom/)
# then runs BOTH binaries on a list of instances and asserts BIT-IDENTICAL
# executor behaviour: actualPaths, plannerPaths, numTaskFinished and events must
# match EXACTLY between the stock and custom run of the same instance.
#
# The custom flag need not exist in the C++ sources yet: if it changes nothing,
# the two binaries are identical and the gate trivially passes. The moment a
# future `#ifdef EXEC_CUSTOM` (or a CMake option; see CUSTOM_CMAKE) changes
# executor output, this gate turns red.
#
# Usage:
#   scripts/parity_gate.sh [options] [instance.json ...]
#
# Options:
#   -s, --sim N          simulation steps per run          (default: 300)
#       --stock DIR      stock build directory             (default: <repo>/build_stock)
#       --custom DIR     custom build directory            (default: <repo>/build_custom)
#       --custom-flag S  compile flag for the custom build (default: -DEXEC_CUSTOM=1)
#       --work DIR       output/work directory             (default: <repo>/build_parity)
#       --skip-build     reuse existing build dirs (do not reconfigure/rebuild)
#   -h, --help           show this help and exit
#
# Env overrides (flags win over env):
#   VENV          path to the venv activate script (default /root/robot-runners/.venv/bin/activate)
#   STOCK_DIR CUSTOM_DIR WORK_DIR SIM_TIME CUSTOM_FLAG
#   CUSTOM_CMAKE  extra `-D...` args passed ONLY to the custom cmake configure
#                 (use when the custom flag is wired as a CMake option instead of
#                 a preprocessor define). Space-separated. Default: empty.
#
# Deps: bash + cmake + make + python3 (stdlib json only, via scripts/parity_diff.py).
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
DIFF_PY="$SCRIPT_DIR/parity_diff.py"

# ---- defaults (env-overridable) -------------------------------------------
VENV="${VENV:-/root/robot-runners/.venv/bin/activate}"
STOCK_DIR="${STOCK_DIR:-$REPO_ROOT/build_stock}"
CUSTOM_DIR="${CUSTOM_DIR:-$REPO_ROOT/build_custom}"
# default work dir starts with "build" so it is covered by the repo's build* gitignore
WORK_DIR="${WORK_DIR:-$REPO_ROOT/build_parity}"
SIM_TIME="${SIM_TIME:-300}"
CUSTOM_FLAG="${CUSTOM_FLAG:--DEXEC_CUSTOM=1}"
CUSTOM_CMAKE="${CUSTOM_CMAKE:-}"
SKIP_BUILD=0

DEFAULT_INSTANCES=(
  "example_problems/maze.domain/maze-example_40.json"
  "example_problems/warehouse.domain/fulfill-example_2500.json"
  "example_problems/random.domain/random-example_400.json"
)

usage() { sed -n '2,40p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

# ---- arg parsing -----------------------------------------------------------
INSTANCES=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    -s|--sim)        SIM_TIME="$2"; shift 2 ;;
    --stock)         STOCK_DIR="$2"; shift 2 ;;
    --custom)        CUSTOM_DIR="$2"; shift 2 ;;
    --custom-flag)   CUSTOM_FLAG="$2"; shift 2 ;;
    --work)          WORK_DIR="$2"; shift 2 ;;
    --skip-build)    SKIP_BUILD=1; shift ;;
    -h|--help)       usage; exit 0 ;;
    --)              shift; while [[ $# -gt 0 ]]; do INSTANCES+=("$1"); shift; done ;;
    -*)              echo "Unknown option: $1" >&2; exit 2 ;;
    *)               INSTANCES+=("$1"); shift ;;
  esac
done
[[ ${#INSTANCES[@]} -eq 0 ]] && INSTANCES=("${DEFAULT_INSTANCES[@]}")

# ---- environment -----------------------------------------------------------
if [[ ! -f "$VENV" ]]; then
  echo "ERROR: venv activate script not found: $VENV" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$VENV"

abspath() { case "$1" in /*) printf '%s\n' "$1" ;; *) printf '%s/%s\n' "$REPO_ROOT" "$1" ;; esac; }

# ---- build one variant -----------------------------------------------------
# $1 = build dir, $2 = CXXFLAGS to inject, $3.. = extra cmake -D args
build_variant() {
  local dir="$1"; shift
  local cxxflags="$1"; shift
  local extra_cmake=("$@")
  local pybind_dir log
  pybind_dir="$(python -c 'import pybind11; print(pybind11.get_cmake_dir())')"
  log="$dir.buildlog"

  echo ">> configure $dir  CXXFLAGS='${cxxflags}'  extra_cmake='${extra_cmake[*]:-}'"
  rm -rf "$dir"
  set +e
  CXXFLAGS="$cxxflags" cmake -B "$dir" "$REPO_ROOT" \
      -DCMAKE_BUILD_TYPE=Release \
      -DPython3_EXECUTABLE="$(command -v python)" \
      -Dpybind11_DIR="$pybind_dir" \
      "${extra_cmake[@]}" >"$log" 2>&1
  local rc=$?
  set -e
  if [[ $rc -ne 0 ]]; then
    echo "ERROR: cmake configure failed for $dir (see $log):" >&2
    tail -n 40 "$log" >&2
    exit 1
  fi

  echo ">> build     $dir  (make lifelong -j$(nproc))"
  set +e
  make -C "$dir" -j"$(nproc)" lifelong >>"$log" 2>&1
  rc=$?
  set -e
  if [[ $rc -ne 0 ]]; then
    echo "ERROR: build failed for $dir (see $log):" >&2
    tail -n 40 "$log" >&2
    exit 1
  fi
  if [[ ! -x "$dir/lifelong" ]]; then
    echo "ERROR: expected binary $dir/lifelong not produced" >&2
    exit 1
  fi
}

if [[ $SKIP_BUILD -eq 1 ]]; then
  echo "== skip-build: reusing $STOCK_DIR and $CUSTOM_DIR =="
  for d in "$STOCK_DIR" "$CUSTOM_DIR"; do
    if [[ ! -x "$d/lifelong" ]]; then
      echo "ERROR: --skip-build but $d/lifelong is missing; run without --skip-build first" >&2
      exit 1
    fi
  done
else
  echo "== G1: building stock and custom executors =="
  # STOCK: no extra flags.
  build_variant "$STOCK_DIR" ""
  # CUSTOM: inject the custom flag as a real compile-time define via CXXFLAGS.
  # Also forward CUSTOM_CMAKE (if set) so an option()-style wiring can pick it up.
  read -r -a _custom_cmake_args <<< "$CUSTOM_CMAKE"
  build_variant "$CUSTOM_DIR" "$CUSTOM_FLAG" "${_custom_cmake_args[@]}"
fi

# ---- run + compare ---------------------------------------------------------
mkdir -p "$WORK_DIR"
cd "$REPO_ROOT"

echo
echo "== G1: running ${#INSTANCES[@]} instance(s), sim=$SIM_TIME steps =="
printf '   stock  : %s\n   custom : %s\n   work   : %s\n\n' "$STOCK_DIR" "$CUSTOM_DIR" "$WORK_DIR"

run_variant() {  # $1=binary dir, $2=input json, $3=output json, $4=log
  "$1/lifelong" --inputFile "$2" -o "$3" -s "$SIM_TIME" --prettyPrintJson >"$4" 2>&1
}

overall_pass=1
for rel in "${INSTANCES[@]}"; do
  inst="$(abspath "$rel")"
  base="${rel##*/}"; base="${base%.json}"
  domain="$(basename "$(dirname "$rel")")"
  tag="${domain}__${base}"

  if [[ ! -f "$inst" ]]; then
    echo "FAIL  $tag  (instance not found: $inst)"
    overall_pass=0
    continue
  fi

  # Delay sanity check (informational; seeded delays keep parity deterministic).
  python3 "$DIFF_PY" delays "$inst" --label "$tag" || true

  stock_out="$WORK_DIR/$tag.stock.json"
  custom_out="$WORK_DIR/$tag.custom.json"
  stock_log="$WORK_DIR/$tag.stock.log"
  custom_log="$WORK_DIR/$tag.custom.log"

  ok=1
  if ! run_variant "$STOCK_DIR" "$inst" "$stock_out" "$stock_log"; then
    echo "FAIL  $tag  (stock run failed; see $stock_log)"; tail -n 15 "$stock_log" | sed 's/^/      /'
    overall_pass=0; continue
  fi
  if ! run_variant "$CUSTOM_DIR" "$inst" "$custom_out" "$custom_log"; then
    echo "FAIL  $tag  (custom run failed; see $custom_log)"; tail -n 15 "$custom_log" | sed 's/^/      /'
    overall_pass=0; continue
  fi

  if python3 "$DIFF_PY" compare "$stock_out" "$custom_out" --label "$tag"; then
    echo "PASS  $tag"
  else
    echo "FAIL  $tag  (executor trace mismatch)"
    overall_pass=0
  fi
done

echo
if [[ $overall_pass -eq 1 ]]; then
  echo "G1 PASS  (stock and custom executor traces are bit-identical)"
  exit 0
else
  echo "G1 FAIL  (executor behaviour diverged; see mismatches above)"
  exit 1
fi
