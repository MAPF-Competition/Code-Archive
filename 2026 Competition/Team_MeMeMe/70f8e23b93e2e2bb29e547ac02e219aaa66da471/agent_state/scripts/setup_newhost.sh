#!/bin/bash
# =============================================================================
# setup_newhost.sh — reproduce the LoRR robotRunnner build+run environment.
# Run this ON THE NEW MACHINE after the work tree has been copied over
# (see MIGRATION.md for the copy step). Idempotent: safe to re-run.
#
# Reproduces (verified from old host, macOS 15.7.7 arm64):
#   cmake 3.27.7 | python 3.12.7 + numpy 1.26.4 | boost + pybind11 (brew) | C++17
# =============================================================================
set -euo pipefail

# --- 0. locate the work tree (edit if you copied it elsewhere) ---------------
ROOT="${ROBOT_ROOT:-$HOME/Desktop/robotRunnner}"
KIT="$ROOT/Start-Kit"
echo "==> work tree: $ROOT"
[ -d "$KIT" ] || { echo "ERROR: $KIT not found. Copy the tree first (see MIGRATION.md)."; exit 1; }

# --- 1. Homebrew -------------------------------------------------------------
if ! command -v brew >/dev/null 2>&1; then
  echo "==> installing Homebrew"
  /bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
  # arm64 shells need brew on PATH:
  eval "$(/opt/homebrew/bin/brew shellenv)" 2>/dev/null || true
else
  echo "==> Homebrew present: $(brew --version | head -1)"
fi

# --- 2. Xcode command-line tools (clang/make) --------------------------------
xcode-select -p >/dev/null 2>&1 || { echo "==> installing Xcode CLT"; xcode-select --install || true; }

# --- 3. C++ toolchain deps ---------------------------------------------------
echo "==> installing build deps (cmake boost pybind11)"
brew install cmake boost pybind11 || brew upgrade cmake boost pybind11 || true

# --- 4. Python deps ----------------------------------------------------------
echo "==> python deps (numpy)"
python3 --version
python3 -m pip install --user --upgrade "numpy==1.26.4" 2>/dev/null \
  || python3 -m pip install --user --upgrade numpy \
  || echo "WARN: pip numpy failed — install manually if bench/run.py needs it."

# --- 5. verify toolchain -----------------------------------------------------
echo "==> versions:"
cmake --version | head -1
clang++ --version | head -1
python3 -c "import numpy; print('numpy', numpy.__version__)" 2>/dev/null || echo "numpy: MISSING"
ls "$(brew --prefix)/include/boost" >/dev/null 2>&1 && echo "boost headers: OK" || echo "boost: MISSING"

# --- 6. build ----------------------------------------------------------------
echo "==> building Start-Kit (Release)"
cd "$KIT"
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release
make -C build -j"$(sysctl -n hw.ncpu)"
echo "==> build done: $KIT/build/lifelong"

# --- 7. smoke test -----------------------------------------------------------
echo "==> smoke test (one CITY instance, E1 executor ON)"
SMOKE=$(ls "$ROOT"/bench/mock26/*CITY*.json 2>/dev/null | head -1 || true)
if [ -n "$SMOKE" ]; then
  echo "    using $SMOKE"
  LORR_LACAM_MAX_CELLS=1 LORR_SCHED_MAX_CELLS=1 LORR_TG=on \
    "$KIT/build/lifelong" -i "$SMOKE" -o "$ROOT/bench/_smoke_out.json" --simulationTime 200 2>&1 | tail -5 \
    || echo "    (adjust flags to match run.py invocation if this errors)"
else
  echo "    no CITY instance found under bench/mock26 — copy the benchmark (MIGRATION.md §C)."
fi

echo ""
echo "============================================================"
echo " TOOLCHAIN READY. Next: verify Claude harness config copied"
echo " (settings.json / skills / memory) per MIGRATION.md §A, then"
echo " open a Claude session in $ROOT and read bench/CHECKPOINT.md."
echo "============================================================"
