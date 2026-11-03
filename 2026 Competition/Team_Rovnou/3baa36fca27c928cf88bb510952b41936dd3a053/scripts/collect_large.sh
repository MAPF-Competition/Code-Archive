#!/usr/bin/env bash
# Large-map diagnosis collection: orz (game, 1800 agents) and iron (10,000
# agents) at REAL time (S=1) with tickdump+SolverStats. Flock-serialized.
set -uo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
exec 9>/tmp/lorr_exp.lock
flock -w 7200 9 || { echo LOCK_FAIL; exit 1; }
OUT="$PROJECT_DIR/results/diag_large"
mkdir -p "$OUT"
bash "$SCRIPT_DIR/bench.sh" --tickdump --compile-only </dev/null >/dev/null 2>&1
run() {
    local name="$1" prob="$2" ticks="$3"
    echo "==> [$(date +%H:%M:%S)] $name"
    bash "$SCRIPT_DIR/bench.sh" --tickdump --problem "$prob" --ticks "$ticks" --no-compile </dev/null >/dev/null 2>&1
    mkdir -p "$OUT/$name"
    cp "$PROJECT_DIR"/results/latest/${prob}*.json "$PROJECT_DIR"/results/latest/${prob}*.log "$OUT/$name/" 2>/dev/null
    du -sh "$OUT/$name"
}
run game_s1 game 1000
run iron_s1 iron_harvest 600
echo LARGE_COLLECTED
