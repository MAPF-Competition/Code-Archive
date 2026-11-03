#!/usr/bin/env bash
# Hunt the flaky fork segfault under ASan+UBSan in Docker.
#
# Builds build-asan (RelWithDebInfo + sanitizers) and replays the crashing
# configuration (DPFork with all delay features off) across seeds and both
# delay profiles until a sanitizer report fires.
#
# Usage: bash scripts/asan_hunt.sh [seeds] [ticks] [scale]
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
IMAGE_NAME="lorr26_base"
SEEDS="${1:-6}"
TICKS="${2:-1000}"
SCALE="${3:-4}"

cd "$PROJECT_DIR"

echo "==> Building ASan+UBSan binary"
docker run --rm -v "$PROJECT_DIR:/MAPF/codes" -w /MAPF/codes "$IMAGE_NAME" \
    bash -lc "cmake -B build-asan -DCMAKE_BUILD_TYPE=RelWithDebInfo -DENABLE_ASAN=ON -DENABLE_UBSAN=ON -DBUILD_TESTS=OFF . > /dev/null && make -C build-asan lifelong -j20 2>&1 | tail -2" \
    < /dev/null || { echo "BUILD FAILED"; exit 1; }

make_variant() {
    python3 - "$PROJECT_DIR" "$1" "$2" "$3" <<'PY'
import json, os, sys
root, rel, seed, profile = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
d = json.load(open(os.path.join(root, rel)))
dc = d.setdefault('delayConfig', {})
suffix = ''
if profile == 'high':
    dc['pDelay'] = 0.02; dc['minDelay'] = 50; dc['maxDelay'] = 200
    suffix += '_dhigh'
dc['seed'] = int(seed)
suffix += '_seed' + seed
base, ext = os.path.splitext(rel)
out = base + suffix + ext
json.dump(d, open(os.path.join(root, out), 'w'), indent=2)
print(out)
PY
}

BASE="example_problems/random.domain/random-example_400.json"
T=$((1000 / SCALE)); A=$((100 / SCALE))

for profile in std high; do
    for s in $(seq 1 "$SEEDS"); do
        p="$profile"; [ "$p" = std ] && p=""
        variant="$(make_variant "$BASE" "$s" "$p")"
        echo "==> profile=$profile seed=$s ($variant)"
        docker run --rm \
            -e LORR_DELAY_AWARE=off -e LORR_FROZEN_SCHED=off -e LORR_REASSIGN=off \
            -e ASAN_OPTIONS=halt_on_error=1:abort_on_error=1 \
            -v "$PROJECT_DIR:/MAPF/codes" -w /MAPF/codes "$IMAGE_NAME" \
            bash -lc "mkdir -p results/crash; ./build-asan/lifelong --inputFile \"$variant\" -o /tmp/out.json --simulationTime $TICKS -t $T -a $A -x $A -n $T > /tmp/run.log 2>&1; ec=\$?; if [ \$ec -ne 0 ]; then echo CRASH_EXIT=\$ec; echo '--- sanitizer report (if any) ---'; grep -A 40 -m1 -E 'ERROR: (Address|LeakSanitizer)|runtime error|SUMMARY' /tmp/run.log | head -60; echo '--- log tail ---'; tail -30 /tmp/run.log; cp /tmp/run.log \"results/crash/${profile}_s${s}.log\"; cp \"$variant\" \"results/crash/${profile}_s${s}.json\" 2>/dev/null; else echo ok; fi" \
            < /dev/null
        rm -f "$PROJECT_DIR/$variant"
    done
done
echo "HUNT_COMPLETE"
