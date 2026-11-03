#!/usr/bin/env bash
# S7 R7 remote gates + paired ABBA comparison (owner 2nd review findings 1 + 7).
#
# Design (recovery §7-R7 / §8.3):
#   * SAME binary for both arms; the arm is selected ONLY by LORR_CONTROLLER
#     (A = atlas, B = dp_fork default). Identical limits everywhere.
#   * REGISTERED SEEDS: the framework has no --seed flag; the delay realization
#     comes from delayConfig.seed in the instance JSON, so each seed arm is a
#     generated instance copy (written NEXT TO the original so relative
#     mapFile/agentFile paths keep resolving) with only that field changed.
#   * ABBA ORDER: seed 0: A,B ; seed 1: B,A ; seed 2: A,B ; seed 3: B,A --
#     arm order alternates across seeds so slow host drift cancels in the
#     paired deltas.
#   * SMALL MAPS (full ABBA, 4 seeds): maze-example_40@2000, room-example_150
#     @2000, random-example_400@1500.
#   * BIG MAPS (screening ABBA, 2 seeds): fulfill-example_2500@2500,
#     orz-example_1800@1800, iron-mini_2000@2000.
#   * GATES read from the atlas arm logs afterwards:
#       - random: NO "[ATLAS:LIVE] ... all_wait_streak_max>=3" alarm line may
#         exist (the bridge FORCES a print whenever the streak exceeds 2);
#       - iron-mini: NO "busy_after_deadline=<nonzero>" line may exist (ditto).
#
# Output: results/s7_abba/<name>_s<seed>_<arm>.{json,log} + run_order.txt.
set -u
cd "$(dirname "$0")/../.."  # repo root
BIN=./build/lifelong
OUT=results/s7_abba
mkdir -p "$OUT"
: > "$OUT/run_order.txt"

seeded_instance() {  # <orig.json> <seed> -> prints the seeded copy's path
    python3 - "$1" "$2" <<'EOF'
import json, os, sys
orig, seed = sys.argv[1], int(sys.argv[2])
d = json.load(open(orig))
d.setdefault('delayConfig', {})['seed'] = seed
base = os.path.basename(orig).rsplit('.', 1)[0]
path = os.path.join(os.path.dirname(orig), f's7seed_{base}_{seed}.json')
json.dump(d, open(path, 'w'))
print(path)
EOF
}

run_one() {  # <name> <arm:A|B> <inst> <ticks> <seed>
    local name=$1 arm=$2 inst=$3 ticks=$4 seed=$5
    local tag="${name}_s${seed}_${arm}"
    local seeded
    seeded=$(seeded_instance "$inst" "$seed")
    echo "$(date -u +%H:%M:%S) START $tag" | tee -a "$OUT/run_order.txt"
    if [ "$arm" = "A" ]; then
        LORR_CONTROLLER=atlas "$BIN" -i "$seeded" -o "$OUT/$tag.json" -s "$ticks" \
            -d 2 >"$OUT/$tag.stdout" 2>"$OUT/$tag.log"
    else
        "$BIN" -i "$seeded" -o "$OUT/$tag.json" -s "$ticks" \
            -d 2 >"$OUT/$tag.stdout" 2>"$OUT/$tag.log"
    fi
    echo "$(date -u +%H:%M:%S) DONE  $tag rc=$?" | tee -a "$OUT/run_order.txt"
}

abba_pair() {  # <name> <inst> <ticks> <seed> <order:AB|BA>
    local name=$1 inst=$2 ticks=$3 seed=$4 order=$5
    if [ "$order" = "AB" ]; then
        run_one "$name" A "$inst" "$ticks" "$seed"
        run_one "$name" B "$inst" "$ticks" "$seed"
    else
        run_one "$name" B "$inst" "$ticks" "$seed"
        run_one "$name" A "$inst" "$ticks" "$seed"
    fi
}

# ---- small maps: full ABBA over 4 registered seeds ---------------------------
for spec in \
    "maze example_problems/maze.domain/maze-example_40.json 2000" \
    "room example_problems/room.domain/room-example_150.json 2000" \
    "random example_problems/random.domain/random-example_400.json 1500"; do
    set -- $spec
    name=$1 inst=$2 ticks=$3
    abba_pair "$name" "$inst" "$ticks" 0 AB
    abba_pair "$name" "$inst" "$ticks" 1 BA
    abba_pair "$name" "$inst" "$ticks" 2 AB
    abba_pair "$name" "$inst" "$ticks" 3 BA
done

# ---- big maps: screening ABBA over 2 registered seeds ------------------------
for spec in \
    "fulfill example_problems/warehouse.domain/fulfill-example_2500.json 2500" \
    "orz example_problems/game.domain/orz-example_1800.json 1800" \
    "ironmini example_problems/iron_harvest.domain/iron-mini_2000.json 2000"; do
    set -- $spec
    name=$1 inst=$2 ticks=$3
    abba_pair "$name" "$inst" "$ticks" 0 AB
    abba_pair "$name" "$inst" "$ticks" 1 BA
done

# Clean the generated seed instances (results keep the seed in their filenames).
rm -f example_problems/*/s7seed_*.json
echo "$(date -u +%H:%M:%S) ALL DONE" | tee -a "$OUT/run_order.txt"
