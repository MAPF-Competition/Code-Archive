#!/usr/bin/env bash
# The FOURTH POINT of the four-point knob rule: prove an env knob actually REACHES the
# binary, in all three states -- unset, on, off -- by reading it back out of the
# [ATLAS:CONFIG] banner. A knob that does not reach the binary is indistinguishable from
# a null arm, and this repo has shipped exactly that bug before ([Bench] read a stale
# csv; bench.sh was silently missing -e LORR_CONTROLLER). The banner is the receipt.
#
# Usage: atlas/tools/knob_unset_on_off.sh [instance.json]
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
BIN="$ROOT/build/lifelong"
INSTANCE="${1:-$ROOT/example_problems/random.domain/random-example_400.json}"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

[ -x "$BIN" ] || { echo "knob_unset_on_off: no binary at $BIN (run: make build)"; exit 1; }

banner_token() {   # banner_token "<env assignments, space separated>" <token-name>
  # NOTE: the assignments are DELIBERATELY word-split. Quoting "$1" as a single argument to
  # env passes 'A=1 B=2' as ONE variable name containing a space, so NEITHER takes effect --
  # and the test then silently measures the default while claiming to measure an override.
  # (It did exactly that: a split-policy case reported "joint" because neither knob arrived.)
  local token="$2" log="$OUT/run.log"
  # shellcheck disable=SC2086
  env $1 LORR_CONTROLLER=atlas "$BIN" -i "$INSTANCE" -o "$OUT/o.json" -s 1 -d 2 \
    > "$log" 2>&1 || true
  grep -o "${token}=[^ ]*" "$log" | head -1 | cut -d= -f2
}

fail=0
check() {  # check <what> <got> <want>
  if [ "$2" = "$3" ]; then
    printf '  ok    %-40s %s\n' "$1" "$2"
  else
    printf '  FAIL  %-40s got=%s want=%s\n' "$1" "$2" "$3"
    fail=1
  fi
}

echo "knob_unset_on_off: LORR_ATLAS_ORDER -- the DEEP-PREFIX POLICY (order + derived depth)"
# UNSET must be the CODE DEFAULT, and the policy ships ON. It is ONE mechanism: the order
# ALONE measured NULL, and the depth WITHOUT it is destructive (fulfill 1212 -> 27). The
# per-map-pin rule is for MAP-CONDITIONAL levers; this wins on every registered map.
# A-lite (LORR_ATLAS_SHADOW): the DEFAULT-OFF decision/observation cross-tab. It is pure
# observability -- it changes no classification, no fleet gate, no GO/STOP and no published action
# (proven byte-identical ON vs OFF, 3/3 matched pairs on maze) -- but a knob that does not REACH the
# binary is indistinguishable from one that does nothing, and that is a bug this repo has shipped.
check "shadow: unset -> OFF (it costs nothing on a production run)" \
  "$(banner_token '' atlas_shadow)" "off"
check "shadow: =1   -> reaches the binary" \
  "$(banner_token 'LORR_ATLAS_SHADOW=1' atlas_shadow)" "on"
check "shadow: =on  -> reaches the binary" \
  "$(banner_token 'LORR_ATLAS_SHADOW=on' atlas_shadow)" "on"
check "shadow: =off -> reaches the binary" \
  "$(banner_token 'LORR_ATLAS_SHADOW=off' atlas_shadow)" "off"
check "shadow: =garbage -> falls back to the default" \
  "$(banner_token 'LORR_ATLAS_SHADOW=banana' atlas_shadow)" "off"

check "unset -> the code default (on)" "$(banner_token '' atlas_order)" "on"
check "=on  -> reaches the binary"      "$(banner_token 'LORR_ATLAS_ORDER=on' atlas_order)" "on"
check "=off -> reaches the binary"      "$(banner_token 'LORR_ATLAS_ORDER=off' atlas_order)" "off"
# Garbage must fall back to the default rather than silently enabling anything.
check "=garbage -> falls back to default" \
  "$(banner_token 'LORR_ATLAS_ORDER=banana' atlas_order)" "on"

# The window budget is DERIVED from the framework, never hardcoded: 1000/(100*3)+1 = 4.
check "atlas_window is the framework formula" "$(banner_token '' atlas_window)" "4"

# THE OVERRIDE MUST ACTUALLY OVERRIDE -- IN BOTH DIRECTIONS. This is the assertion that
# was missing, and its absence hid a real bug: the derived depth was max()-ed OVER the
# env value, so LORR_ATLAS_HORIZON=2 silently became max(2,4)=4 and every A/B arm that
# tried to pin a shallower depth was secretly running the deep one. A knob test that only
# checks the UNSET value is not a knob test.
check "the policy: depth follows the cadence" "$(banner_token '' atlas_horizon)" "4"
check "order OFF: depth drops back to safe"   \
  "$(banner_token 'LORR_ATLAS_ORDER=off' atlas_horizon)" "2"
check "horizon=2 DOWNWARD override is honoured" \
  "$(banner_token 'LORR_ATLAS_HORIZON=2' atlas_horizon)" "2"
check "horizon=1 DOWNWARD override is honoured" \
  "$(banner_token 'LORR_ATLAS_HORIZON=1' atlas_horizon)" "1"
check "horizon=6 UPWARD override is honoured" \
  "$(banner_token 'LORR_ATLAS_HORIZON=6' atlas_horizon)" "6"

# THE TWO HALVES ARE ONE POLICY. Either alone is worthless or destructive, so the default
# is JOINT and any split -- in either direction -- is named in the banner. A diagnostic arm
# may still ask for one; it may not get one by accident.
check "the default policy is JOINT"  "$(banner_token '' atlas_policy)" "joint"
check "order OFF alone is still joint (shallow+unenforced)" \
  "$(banner_token 'LORR_ATLAS_ORDER=off' atlas_policy)" "joint"
check "deep WITHOUT the order is a SPLIT" \
  "$(banner_token 'LORR_ATLAS_ORDER=off LORR_ATLAS_HORIZON=4' atlas_policy)" "split"
check "the order WITHOUT the depth is a SPLIT" \
  "$(banner_token 'LORR_ATLAS_HORIZON=2' atlas_policy)" "split"

# The known-destructive half (a deep plan with NO order to enforce it: fulfill 1212 -> 27)
# stays reachable for diagnostics, but it is NAMED, never taken silently.
check "unsafe combo is not the default" "$(banner_token '' unsafe_combo)" "0"
check "unsafe combo is FLAGGED when asked for" \
  "$(banner_token 'LORR_ATLAS_ORDER=off LORR_ATLAS_HORIZON=4' unsafe_combo)" "1"

echo "knob_unset_on_off: LORR_ATLAS_LANES -- the ONE-WAY CORRIDOR BIAS (a MAP-CLASS PIN)"
# THE KNOB IS TRI-STATE, and that is the point. Unset means "let the MAP decide"; 0 is OFF,
# forced; >0 is the penalty, forced. So there is no single "unset value" to assert -- there are
# two, and BOTH must be checked, on two different maps, or the test proves nothing.
#
# It was shipped as a GLOBAL DEFAULT ON, which AGENTS.md forbids (a new mechanism ships
# default-OFF; a map-conditional lever is pinned per map class). And the evidence agreed with the
# rule: the gains claimed for room, random and orz all came from a fallback orientation measured
# at -60%, and the mechanism only ever PROVED on the warehouse.
#
# The default instance here is random -- an open map with no laneable corridor system.
check "unset on an OPEN map -> the pin DECLINES (0)" "$(banner_token '' atlas_lanes)" "0"
check "and says so"                                  "$(banner_token '' lanes_pin)" "0"
check "=6 -> the force reaches the binary"  "$(banner_token 'LORR_ATLAS_LANES=6' atlas_lanes)" "6"
check "=0 -> the force reaches the binary"  "$(banner_token 'LORR_ATLAS_LANES=0' atlas_lanes)" "0"
check "=garbage -> falls back to the pin"   "$(banner_token 'LORR_ATLAS_LANES=banana' atlas_lanes)" "0"

# AND ON A WAREHOUSE THE PIN MUST FIRE. A pin that never fires is a mechanism that never ships;
# a pin that always fires is the global default it was supposed to replace. Both halves, or
# neither is tested.
WAREHOUSE="$ROOT/example_problems/warehouse.domain/fulfill-example_2500.json"
if [ -s "$WAREHOUSE" ]; then
  wh_token() {
    local token="$2" log="$OUT/wh.log"
    # shellcheck disable=SC2086
    env $1 LORR_CONTROLLER=atlas "$BIN" -i "$WAREHOUSE" -o "$OUT/wh.json" -s 1 -d 2 \
      > "$log" 2>&1 || true
    grep -o "${token}=[^ ]*" "$log" | head -1 | cut -d= -f2
  }
  check "unset on a WAREHOUSE -> the pin FIRES (2)" "$(wh_token '' atlas_lanes)" "2"
  check "and says so"                               "$(wh_token '' lanes_pin)" "1"
  # THE ARM MUST BE NAMED. Robbins' DFS orientation is ALSO strongly connected, and it measured
  # 470 -> 186 on this very map. lane_ok cannot tell them apart; lane_alt can, and must.
  check "the ALTERNATING orientation is what shipped" "$(wh_token '' lane_alt)" "1"
  check "=0 FORCES it off even on a warehouse"      "$(wh_token 'LORR_ATLAS_LANES=0' atlas_lanes)" "0"
else
  echo "  SKIP  the warehouse instance is absent -- the PIN-FIRES half is UNTESTED"
  fail=1
fi

echo "knob_unset_on_off: LORR_ATLAS_PRICE -- the QUANTIZED CONGESTION PRICE (Pmax; 0 == off)"
# It is Pmax -- the CLAMP -- not a lambda. Every price the snapshot returns is an integer in
# [0, Pmax], because it is an addend of the DISTANCE FIELD's edge cost and that field is a Dial:
# its bucket ring is one wider than the largest edge cost. An unbounded price would make the ring
# the size of the map and hand back the O(n^2) frontier the dial was built to remove.
check "unset -> off (0)"              "$(banner_token '' atlas_price)" "0"
check "=3 -> reaches the binary"      "$(banner_token 'LORR_ATLAS_PRICE=3' atlas_price)" "3"
check "=garbage -> falls back to off" "$(banner_token 'LORR_ATLAS_PRICE=banana' atlas_price)" "0"
check "the epoch cadence defaults to 8" "$(banner_token '' atlas_price_period)" "8"
check "and the cadence is overridable"  \
  "$(banner_token 'LORR_ATLAS_PRICE_PERIOD=4' atlas_price_period)" "4"

if [ "$fail" -ne 0 ]; then
  echo "knob_unset_on_off: FAILED"
  exit 1
fi
echo "knob_unset_on_off: OK (unset/on/off/garbage all verified at the banner)"
