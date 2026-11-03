#!/usr/bin/env bash
# Guard test for planning-document invariants that drive the per-map roadmap.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
SMALLMAP_DOC="$ROOT_DIR/docs/SMALLMAP_PLAN.md"
PERMAP_DOC="$ROOT_DIR/docs/PERMAP_PLAN.md"

fail() { echo "planning_docs_guard_test: FAIL: $*" >&2; exit 1; }

require_regex() {
    local file="$1"
    local pattern="$2"
    local message="$3"
    grep -Eq "$pattern" "$file" || fail "$message"
}

require_fixed() {
    local file="$1"
    local text="$2"
    local message="$3"
    grep -Fq "$text" "$file" || fail "$message"
}

test -f "$SMALLMAP_DOC" || fail "missing docs/SMALLMAP_PLAN.md"
test -f "$PERMAP_DOC" || fail "missing docs/PERMAP_PLAN.md"

# SMALLMAP SM2.5 must keep the fulfill extension attached to the small-map
# dispatch path and must preserve the already-banked fulfill machinery.
require_regex "$SMALLMAP_DOC" '^## SM2\.5.*fulfill.*dispatch 対象' \
    "SM2.5 heading must explicitly add fulfill to dispatch"
require_fixed "$SMALLMAP_DOC" "70,000 cells" \
    "SM2.5 must state the 70k-cell small-map-path fact"
require_fixed "$SMALLMAP_DOC" "is_large_map 閾値 90k" \
    "SM2.5 must tie fulfill to the existing 90k small-map threshold"
require_regex "$SMALLMAP_DOC" 'NMS.*fulfill-B score 0\.998' \
    "SM2.5 must cite the NMS 0.998 fulfill-B proof point"
require_regex "$SMALLMAP_DOC" 'lanes 場.*guidance 入力.*継承' \
    "SM2.5 must preserve lanes as guidance input"
require_regex "$SMALLMAP_DOC" 'DEFAULT scheduler.*無改変|DEFAULT-sched.*無改変' \
    "SM2.5 must keep the DEFAULT scheduler unchanged"
require_regex "$SMALLMAP_DOC" 'fraction cap.*無改変|fraction-cap.*無改変' \
    "SM2.5 must keep the fraction cap unchanged"
require_regex "$SMALLMAP_DOC" 'P0 bisect.*baseline.*浄化|baseline.*浄化.*P0 bisect' \
    "SM2.5 must require P0 bisect baseline cleanup before work starts"

# PERMAP must make the all-11-instance decision matrix explicit. Grouped prose is
# useful, but each eval instance needs the same audit columns before work starts.
for column in "現状値" "noise 帯" "root cause" "担当計画" "gate" "注意点"; do
    require_fixed "$PERMAP_DOC" "$column" "PERMAP detail table must include '$column'"
done

instances=(
    "rand-A"
    "room-A"
    "room-B"
    "fulfill-A"
    "fulfill-B"
    "fulfill-C"
    "maze-A"
    "maze-B"
    "orz"
    "bos"
    "iron"
)
for instance in "${instances[@]}"; do
    require_regex "$PERMAP_DOC" "^[|][[:space:]]*${instance}[[:space:]]*[|]" \
        "PERMAP detail table missing row for ${instance}"
done

for priority in P0 P1 P2 P3 P4 P5; do
    require_regex "$PERMAP_DOC" "^${priority}:" "PERMAP priority list missing ${priority}"
done

require_regex "$PERMAP_DOC" 'agent 数階段 dispatch' \
    "PERMAP must preserve the agent-count ladder dispatch infrastructure"
require_regex "$PERMAP_DOC" 'engagement banner' \
    "PERMAP must preserve the engagement-banner discipline"

closed_items=(
    "共有型並列 SA"
    "landmark 増強・subset"
    "stuck-admission"
    "凍結 FW 場"
    "predict_hold"
    "scheduler 代替"
    "executor 書換"
    "窓 score 最適化の refine"
)
for item in "${closed_items[@]}"; do
    require_fixed "$PERMAP_DOC" "$item" "PERMAP closed-axis list missing '$item'"
done

echo "planning_docs_guard_test: ok"
