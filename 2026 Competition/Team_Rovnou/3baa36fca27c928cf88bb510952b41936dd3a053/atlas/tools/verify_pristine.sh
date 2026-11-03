#!/usr/bin/env bash
# atlas/tools/verify_pristine.sh -- vendor + verify pristine Start-Kit v3.1.0
# protected files for the `contract-pristine` independence gate.
#
# WHY (blocker B3): the local checkout's inc/ActionModel.h carries a dp_fork
# include, and the contract suite reaches it transitively (oracle.h compiles
# src/ActionModel.cpp, which includes inc/ActionModel.h). dependency_scan.sh
# scans only atlas/** and cannot see it. The gate builds the contract suite
# against the PRISTINE header instead, so the dp_fork include vanishes -- but
# only if the pristine header we shadow with is genuinely the upstream one.
# This script is what proves the vendored copies ARE the upstream v3.1.0 files.
#
# Behaviour:
#   * fetch each VENDORED file from raw.githubusercontent (v3.1.0) into
#     tests/pristine/<path> and verify its sha256 against MANIFEST.sha256;
#   * fetch to a temp file, verify, THEN atomic-move -- an unverified blob is
#     never written to a vendored path;
#   * idempotent: an already-vendored file that matches the manifest needs no
#     network; a vendored file that DRIFTED from the manifest fails (it is not
#     silently overwritten -- pass --refresh to force a refetch);
#   * also verify the LOCAL repo copies of the two already-pristine files the
#     contract build compiles directly (src/ActionModel.cpp, src/Grid.cpp), so
#     contamination of a compiled translation unit also fails the gate;
#   * fail loudly (non-zero) on any fetch failure or digest mismatch. Never
#     silently passes when the network is unavailable and a file is missing.
#
# Usage:  verify_pristine.sh [--refresh]
#         verify_pristine.sh --scan-trace <compiler -H header-trace file>
#
# The --scan-trace mode is the teeth of the contract-pristine gate. The gate
# keeps -I../inc on the include path (the pristine framework headers need it),
# and /repo/inc/../src holds the legacy tree, so a re-contaminated shadow header
# can still RESOLVE its legacy include through that backdoor and compile clean --
# include-path exclusion alone does NOT give the gate teeth. So the Makefile
# traces every header the pristine build opens (g++ -H) and hands the trace here;
# this mode fails when the build actually reached the legacy tree. The literal
# legacy names live in THIS .sh on purpose: dependency_scan.sh scans atlas
# *.{h,hpp,cpp,cu} and the Makefile for those names but not *.sh, so keeping them
# here lets the Makefile stay clean under dependency-check.
set -euo pipefail

readonly TAG="v3.1.0"
# Fetch source. Defaults to the upstream raw endpoint at the pinned tag. An
# override (mirror / offline cache / test double) is allowed via the env var,
# but is NOT a trust hole: every fetched file is still checked against the pinned
# MANIFEST.sha256, so a wrong source can only fail the gate, never inject content.
readonly BASE_URL="${ATLAS_PRISTINE_BASE_URL:-https://raw.githubusercontent.com/MAPF-Competition/Start-Kit/${TAG}}"

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
atlas_dir="$(cd "$script_dir/.." && pwd)"
repo_root="$(cd "$atlas_dir/.." && pwd)"
pristine_dir="$atlas_dir/tests/pristine"
manifest="$pristine_dir/MANIFEST.sha256"

# Vendored (fetched + checked-in). Only inc/ActionModel.h is on the oracle
# compile path and is what the gate NEEDS; the rest are a complete independence
# record so the manifest documents every protected file that drifted locally.
VENDOR_FILES=(
  inc/ActionModel.h
  inc/Plan.h
  inc/Simulator.h
  inc/TaskManager.h
  src/Simulator.cpp
  src/TaskManager.cpp
  src/CompetitionSystem.cpp
  src/driver.cpp
)

# Already byte-identical to pristine in this checkout. The contract build
# compiles ../src/ActionModel.cpp and ../src/Grid.cpp directly, so we do NOT
# vendor a second copy; we verify the local repo copy still matches the pin.
LOCAL_CLEAN_FILES=(
  src/ActionModel.cpp
  src/Grid.cpp
)

sha256_of() {  # <path> -> hex digest on stdout
  if command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "$1" | awk '{print $1}'
  else
    sha256sum "$1" | awk '{print $1}'
  fi
}

expected_sha() {  # <manifest-relative-path> -> pinned digest (empty if absent)
  awk -v p="$1" '$2 == p {print $1}' "$manifest"
}

# Fetch (only if missing) and verify one vendored file. Returns non-zero on any
# problem; the caller aggregates so one bad file does not mask the others.
fetch_and_verify() {
  local rel="$1"
  local dest="$pristine_dir/$rel"
  local want; want="$(expected_sha "$rel")"
  if [ -z "$want" ]; then
    echo "verify_pristine: FATAL: no manifest entry for $rel" >&2
    return 1
  fi

  if [ -f "$dest" ]; then
    local have; have="$(sha256_of "$dest")"
    if [ "$have" = "$want" ]; then
      echo "  ok  cached    $rel"
      return 0
    fi
    echo "verify_pristine: FATAL: vendored $rel drifted from the manifest" >&2
    echo "                 have=$have" >&2
    echo "                 want=$want" >&2
    echo "                 refusing to overwrite silently; run with --refresh to refetch," >&2
    echo "                 or restore the pinned upstream copy." >&2
    return 1
  fi

  mkdir -p "$(dirname "$dest")"
  local tmp; tmp="$(mktemp "${TMPDIR:-/tmp}/verify_pristine.XXXXXX")"
  echo "  fetch         $rel"
  if ! curl -fsSL --max-time 30 "$BASE_URL/$rel" -o "$tmp"; then
    rm -f "$tmp"
    echo "verify_pristine: FATAL: fetch failed for $rel" >&2
    echo "                 ($BASE_URL/$rel -- network down or upstream moved). NOT passing." >&2
    return 1
  fi
  local got; got="$(sha256_of "$tmp")"
  if [ "$got" != "$want" ]; then
    rm -f "$tmp"
    echo "verify_pristine: FATAL: fetched $rel sha256 mismatch -- refusing to install" >&2
    echo "                 got=$got" >&2
    echo "                 want=$want" >&2
    return 1
  fi
  mv "$tmp" "$dest"
  echo "  ok  vendored   $rel"
}

# Verify a local repo file (compiled directly by the gate) against the manifest.
verify_local_clean() {
  local rel="$1"
  local path="$repo_root/$rel"
  local want; want="$(expected_sha "$rel")"
  if [ -z "$want" ]; then
    echo "verify_pristine: FATAL: no manifest entry for $rel" >&2
    return 1
  fi
  if [ ! -f "$path" ]; then
    echo "verify_pristine: FATAL: local file missing: $path" >&2
    return 1
  fi
  local have; have="$(sha256_of "$path")"
  if [ "$have" != "$want" ]; then
    echo "verify_pristine: FATAL: local $rel drifted from pristine v3.1.0" >&2
    echo "                 have=$have" >&2
    echo "                 want=$want" >&2
    echo "                 the contract-pristine build compiles this file directly;" >&2
    echo "                 it must stay byte-identical to upstream v3.1.0." >&2
    return 1
  fi
  echo "  ok  local      $rel"
}

# Assert a compiler -H header trace opened NO legacy header. One opened header
# per line (dots + path); a path under dp_fork / rovnou / default_planner means
# the pristine build reached the legacy tree and the independence gate is
# defeated. Returns 1 on any hit, 2 on a missing trace, 0 when legacy-free.
scan_trace() {
  local trace="$1"
  if [ -z "$trace" ] || [ ! -f "$trace" ]; then
    echo "verify_pristine: --scan-trace: no such header-trace file: '$trace'" >&2
    return 2
  fi
  local hits
  hits="$(grep -E 'dp_fork|rovnou|default_planner' "$trace" | sort -u || true)"
  if [ -n "$hits" ]; then
    echo "verify_pristine: TEETH FAILURE: the pristine contract build opened a legacy header:" >&2
    printf '    %s\n' "$hits" >&2
    echo "  the contract suite must build with the legacy tree unreachable; a legacy header in" >&2
    echo "  the -H trace means the shadow header is contaminated or the include path leaked the" >&2
    echo "  legacy tree through the -I../inc backdoor. Gate FAILED." >&2
    return 1
  fi
  echo "  ok  trace legacy-free  $trace"
  return 0
}

main() {
  # Teeth check for the contract-pristine gate; needs no manifest or network.
  if [ "${1:-}" = "--scan-trace" ]; then
    scan_trace "${2:-}"
    exit $?
  fi

  [ -f "$manifest" ] || {
    echo "verify_pristine: FATAL: manifest not found at $manifest" >&2
    exit 2
  }

  if [ "${1:-}" = "--refresh" ]; then
    echo "verify_pristine: --refresh: dropping vendored copies to force a clean refetch"
    for rel in "${VENDOR_FILES[@]}"; do rm -f "$pristine_dir/$rel"; done
  elif [ -n "${1:-}" ]; then
    echo "verify_pristine: FATAL: unknown argument '$1' (expected: --refresh, --scan-trace <file>, or none)" >&2
    exit 2
  fi

  echo "verify_pristine: Start-Kit $TAG pristine protected files -> $pristine_dir"
  local rc=0
  for rel in "${VENDOR_FILES[@]}"; do fetch_and_verify "$rel" || rc=1; done
  for rel in "${LOCAL_CLEAN_FILES[@]}"; do verify_local_clean "$rel" || rc=1; done

  if [ "$rc" -ne 0 ]; then
    echo "verify_pristine: FAILED" >&2
    exit 1
  fi
  echo "verify_pristine: OK (${#VENDOR_FILES[@]} vendored + ${#LOCAL_CLEAN_FILES[@]} local-clean verified against MANIFEST.sha256)"
}

main "$@"
