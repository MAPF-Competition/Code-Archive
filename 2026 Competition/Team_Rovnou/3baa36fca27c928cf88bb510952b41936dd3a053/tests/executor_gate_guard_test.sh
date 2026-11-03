#!/usr/bin/env bash
# EXECUTOR DANGEROUS-FEATURE DEFAULT-OFF LOCK (2026-06-29 regression-lock).
#
# The order-mutating / admission executor mechanisms must stay env-gated and
# default-OFF so the shipped/default execution path is byte-identical to the
# stock TPG baseline. History this guards:
#   - delay_aware (TPG visiting-order bypass) shipping ON caused the 2026-06-11
#     [Invalid Actions] incident on ALL 11 eval instances.
#   - btpg_switch generalizes order switching beyond frozen heads, so it must
#     remain opt-in until high-delay proxy gates clear.
#   - EXEC_CHAIN (out-of-order grant) measured room -74.8%.
#   - METER (regional admission) measured room -4.5% / maze -1.2% (2026-06-29).
# These live as file-local statics in default_executor.cpp (not header-exposed
# for a C++ unit test), so they are locked here by source invariant — the same
# pattern as runtime_tuning_guard_test.sh.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
EXEC="$ROOT_DIR/src/dp_fork/default_executor.cpp"
BTPG="$ROOT_DIR/src/dp_fork/btpg_switch.h"
METER="$ROOT_DIR/src/dp_fork/meter.h"
MAPCFG="$ROOT_DIR/src/dp_fork/map_config.h"

# Both bypass gates are env-gated (read their LORR_* var)...
grep -Fq 'getenv("LORR_EXEC_BYPASS")' "$EXEC"
grep -Fq 'getenv("LORR_DELAY_AWARE")' "$EXEC"
grep -Fq 'getenv("LORR_BTPG_SWITCH")' "$BTPG"
# ...and default to FALSE when unset: the `return p != nullptr && (...)` idiom
# yields false on getenv==nullptr. Both functions must use it (>=2 occurrences).
[ "$(grep -c 'return p != nullptr &&' "$EXEC")" -ge 2 ]
grep -Fq 'return p != nullptr &&' "$BTPG"
# Neither may be forced unconditionally on.
! grep -Eq 'bool (exec_bypass|delay_aware)\(\)\s*\{\s*return true' "$EXEC"
! grep -Eq 'bool enabled\(\)\s*\{\s*return true' "$BTPG"

# The junction-metering pass (PASS M) must be guarded by the Meter gate, never
# run unconditionally.
grep -Fq 'if (Meter::enabled())' "$EXEC"
# Meter ships default-OFF: its per-map default is false and NO map pins it on.
grep -Eq 'static bool d = false;' "$METER"           # Meter::map_default() == false
! grep -Eq '(with_meter|\.meter\s*=\s*true|idle_dwell\s*=\s*true|with_idle_dwell)' "$MAPCFG"

# The reverted out-of-order chain grant must not have crept back in.
! grep -Fq 'LORR_EXEC_CHAIN' "$EXEC"

echo "  executor_gate_guard (exec_bypass/btpg_switch/delay_aware/meter/exec_chain default-OFF): OK"
