#!/usr/bin/env bash
# Guard test: short per-map make targets `make <map>` / `make remote-<map>`.
#
# Every domain in the 2024 competition must have a one-word LOCAL and REMOTE
# target that dispatches the correct bench.sh --problem. This protects against:
#   1. a map silently missing its short target,
#   2. a short target wired to the wrong --problem (iron -> iron_harvest and
#      iron-mini -> iron_mini are easy to swap),
#   3. phantom maps that are not in the competition sneaking in.
#
# Existence + dispatch are checked with `make -n` (dry-run: prints recipes,
# executes nothing, never connects to the remote or writes the tree). The short
# targets are generated via $(eval), so there is no literal `^name:` line to
# grep — `make -n` is the source of truth for whether a target resolves.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

fail() { echo "map_targets_guard_test: FAIL: $*" >&2; exit 1; }

# Short target name -> expected bench.sh --problem value.
# (mac ships bash 3.2 without associative arrays, so use parallel arrays.)
names=(random warehouse city game maze room iron iron-mini fulfill orz)
probs=(random warehouse city game maze room iron_harvest iron_mini warehouse game)
proxy_names=(iron-proxy-3000 iron-proxy-4000 iron-proxy-6000)
proxy_probs=(iron_proxy_3000 iron_proxy_4000 iron_proxy_6000)

# 1. Each LOCAL short target resolves and dispatches the right --problem.
for i in "${!names[@]}"; do
    n="${names[$i]}"
    p="${probs[$i]}"
    out="$(make -n "$n" 2>/dev/null)" || fail "local target '$n' missing or errored"
    printf '%s\n' "$out" | grep -Eq -- "--problem ${p}([[:space:]]|\$)" \
        || fail "local '$n' must dispatch --problem $p"
done

# 2. Each REMOTE short target resolves (dry-run only; -n never connects/writes).
for n in "${names[@]}"; do
    make -n "remote-$n" >/dev/null 2>&1 || fail "remote target 'remote-$n' missing"
done

# 2b. Dense-regime iron proxies must expose explicit local/remote targets.
for i in "${!proxy_names[@]}"; do
    n="${proxy_names[$i]}"
    p="${proxy_probs[$i]}"
    out="$(make -n "$n" 2>/dev/null)" || fail "local target '$n' missing or errored"
    printf '%s\n' "$out" | grep -Eq -- "--problem ${p}([[:space:]]|\$)" \
        || fail "local '$n' must dispatch --problem $p"
    out="$(make -n "remote-$n" 2>/dev/null)" || fail "remote target 'remote-$n' missing or errored"
    printf '%s\n' "$out" | grep -Eq -- "--problem ${p}([[:space:]]|\$)" \
        || fail "remote '$n' must dispatch --problem $p"
done

# 3. remote-iron-mini must target the 2000-agent dev proxy (--problem iron_mini),
#    never 10k iron (which OOM-hangs the 19GB dev box).
out="$(make -n remote-iron-mini 2>/dev/null)" || fail "remote-iron-mini missing"
printf '%s\n' "$out" | grep -Eq -- '--problem iron_mini([[:space:]]|$)' \
    || fail "remote-iron-mini must dispatch --problem iron_mini"

# 4. No phantom (non-competition) maps as short targets.
for ghost in paris brc202d sortation; do
    ! make -n "$ghost" >/dev/null 2>&1 || fail "phantom map target '$ghost' present"
done

echo "map_targets_guard_test: ok"
