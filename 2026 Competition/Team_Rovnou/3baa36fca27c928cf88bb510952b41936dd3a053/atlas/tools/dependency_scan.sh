#!/usr/bin/env bash
# atlas/tools/dependency_scan.sh -- independence guard for the Atlas tree.
#
# ATLAS must compile with the C++ standard library and other atlas/ headers
# only, and the final submission must build when dp_fork/, rovnou/, and
# default_planner/ are absent. This script rejects, in compilable atlas sources,
# the two ways that independence silently rots:
#
#   LEGACY    the literal names dp_fork / rovnou / default_planner in
#             atlas/**/*.{h,hpp,cpp,cu} or atlas/Makefile. Matched as exact
#             substrings, NOT a `default_` prefix -- `default_executor` is a
#             legitimate reference in comments and must not trip. Documentation
#             (atlas/*.md, atlas/plans/*.md) is exempt: plans may name the
#             baseline, and the extension filter excludes it.
#
#   FRAMEWORK an include of ../inc, of a protected framework header
#             (ActionModel/Grid/SharedEnv/Plan/common/States/Tasks/Executor/
#             MAPFPlanner/TaskScheduler .h), or of any <boost/...> in
#             atlas/**/*.{h,hpp,cpp}, EXCEPT inside the sanctioned areas that
#             carry protected types/headers on purpose:
#               atlas/tests/contract/**
#               atlas/tests/pristine/**
#               atlas/integration/framework_*_entry.cpp
#               atlas/tests/integration/literal_bridge_identity_test.cpp
#               atlas/tests/integration/command_linearization_test.cpp
#               atlas/tests/integration/summary_thread_ownership_test.cpp
#               atlas/tests/integration/telemetry_ownership_test.cpp
#             The last four COMPILE THE PRODUCTION BRIDGE TRANSLATION UNIT ITSELF
#             (see their rules in atlas/Makefile: all three link
#             integration/framework_bridge_entry.cpp), so they necessarily see the
#             same protected headers that entry TU is already exempted for. They are
#             tests: they never enter the deletion build, and scan 1 (legacy names)
#             still covers them. The exemption is BY EXACT PATH and not a glob over
#             tests/integration/**, because a glob would let a genuine framework leak
#             into a new library-facing test pass unnoticed -- which is the failure this
#             scan exists to prevent.
#             (The comment here used to say literal_bridge_identity_test.cpp was "the
#             ONLY test that compiles the production bridge TU". That stopped being true
#             when B3's command-plane linearization oracle was written: it drives the
#             LITERAL bridge entries against a real SharedEnvironment, which is the whole
#             reason it is evidence about production and not about a mock.)
#             tests/pristine/** vendors the UNMODIFIED upstream start-kit
#             framework headers/sources (the B3 independence overlay); they are
#             protected framework files by definition and framework includes
#             there are the point of the fixture, not a leak. Only scan 2
#             (framework includes) exempts them -- scan 1 (legacy names) still
#             covers the compilable pristine files, so a dp_fork/rovnou/
#             default_planner literal smuggled into a vendored file is still
#             caught (defense in depth).
#             (geom/box_motion.h defines its own GridView precisely to avoid
#              Grid.h; this scan is what keeps that from regressing.)
#
# Usage: dependency_scan.sh [ROOT]
#   ROOT defaults to the repository root (two levels above this script) so the
#   Makefile can call `bash tools/dependency_scan.sh ..`. Passing an explicit
#   ROOT lets the self-test aim the scanner at a scratch copy carrying a planted
#   violation -- a scanner that cannot fail on a planted violation is worthless.
#
# Exit: 0 only when BOTH scans are clean; 1 on any violation (each printed as
# file:line); 2 on a usage/structure error.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
default_root="$(cd "$script_dir/../.." && pwd)"
ROOT="${1:-$default_root}"
ATLAS="$ROOT/atlas"

if [ ! -d "$ATLAS" ]; then
  echo "dependency_scan: no atlas/ directory under ROOT=$ROOT" >&2
  exit 2
fi

# Legacy implementation names (exact literals; alternation, not a prefix).
LEGACY_RE='dp_fork|rovnou|default_planner'

# Framework includes: three alternatives -- a named protected header, a boost
# header, or any ../inc path. The delimiter [<"] is consumed so a bare
# `#include "Grid.h"` matches; the optional ([^">]*/)? swallows a path prefix so
# `#include "../inc/Grid.h"` matches too, without matching `MyGrid.h`.
FRAMEWORK_RE='#[[:space:]]*include[[:space:]]*[<"]([^">]*/)?(ActionModel|Grid|SharedEnv|Plan|common|States|Tasks|Executor|MAPFPlanner|TaskScheduler)\.h|#[[:space:]]*include[[:space:]]*<boost/|#[[:space:]]*include[[:space:]]*[<"][^">]*\.\./inc'

# Collect a newline-free file list into an indexed array (bash 3.2 safe: no
# mapfile). Atlas source paths never contain spaces or newlines.
collect() {  # usage: collect VAR find-args...
  local __var="$1"; shift
  local __f
  eval "$__var=()"
  while IFS= read -r __f; do
    eval "$__var+=(\"\$__f\")"
  done < <(find "$@" -type f 2>/dev/null | sort)
}

# Grep a file list without hanging on an empty list or aborting under set -e
# when grep finds nothing (exit 1). Prints file:line:match lines to stdout.
grep_files() {  # usage: grep_files REGEX file...
  local re="$1"; shift
  [ "$#" -eq 0 ] && return 0
  grep -HnE "$re" "$@" 2>/dev/null || true
}

violations=0

# ---- scan 1: legacy names ---------------------------------------------------
collect legacy_files "$ATLAS" \
  '(' -name '*.h' -o -name '*.hpp' -o -name '*.cpp' -o -name '*.cu' ')' \
  -not -path "$ATLAS/build/*"
[ -f "$ATLAS/Makefile" ] && legacy_files+=("$ATLAS/Makefile")

legacy_hits="$(grep_files "$LEGACY_RE" ${legacy_files[@]+"${legacy_files[@]}"})"
if [ -n "$legacy_hits" ]; then
  echo "== LEGACY name violations (dp_fork / rovnou / default_planner) =="
  printf '%s\n' "$legacy_hits"
  violations=$((violations + $(printf '%s\n' "$legacy_hits" | grep -c '')))
fi

# ---- scan 2: framework includes (outside the two sanctioned areas) ----------
collect framework_files "$ATLAS" \
  '(' -name '*.h' -o -name '*.hpp' -o -name '*.cpp' ')' \
  -not -path "$ATLAS/build/*" \
  -not -path "$ATLAS/tests/contract/*" \
  -not -path "$ATLAS/tests/pristine/*" \
  -not -path "$ATLAS/tests/integration/literal_bridge_identity_test.cpp" \
  -not -path "$ATLAS/tests/integration/command_linearization_test.cpp" \
  -not -path "$ATLAS/tests/integration/summary_thread_ownership_test.cpp" \
  -not -path "$ATLAS/tests/integration/telemetry_ownership_test.cpp" \
  -not -path "$ATLAS/integration/framework_*_entry.cpp"

framework_hits="$(grep_files "$FRAMEWORK_RE" ${framework_files[@]+"${framework_files[@]}"})"
if [ -n "$framework_hits" ]; then
  echo "== FRAMEWORK include violations (../inc / protected header / boost) =="
  printf '%s\n' "$framework_hits"
  violations=$((violations + $(printf '%s\n' "$framework_hits" | grep -c '')))
fi

# ---- summary ----------------------------------------------------------------
scanned=$(( ${#legacy_files[@]} + ${#framework_files[@]} ))
if [ "$violations" -eq 0 ]; then
  echo "dependency_scan: CLEAN -- 0 violations over $scanned file scans under $ATLAS"
  exit 0
fi
echo "dependency_scan: FAIL -- $violations violation(s) under $ATLAS" >&2
exit 1
