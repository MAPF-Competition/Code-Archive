#!/usr/bin/env bash
# Wait for each fresh viz sim json to appear (sim writes output only at the end),
# then generate its snapshot npz. Runs on the farm in lorr_bench.
set -u
cd "$(dirname "$0")/.." 2>/dev/null || cd ~/lorr_bench
declare -A MAP STRIDE
MAP[viz_maze]="example_problems/maze.domain/maps/maze-32-32-2.map";        STRIDE[viz_maze]=500
MAP[viz_room]="example_problems/room.domain/maps/room-64-64-16.map";       STRIDE[viz_room]=1000
MAP[viz_boston]="example_problems/city.domain/maps/Boston_0_256.map";      STRIDE[viz_boston]=1000
for n in viz_maze viz_room viz_boston; do
  for i in $(seq 1 240); do            # up to 20 min per sim
    if [ -f "staging/$n.json" ] && ! pgrep -f "o staging/$n.json" >/dev/null; then
      echo "[$n] sim done, generating npz"
      python3 snapshot_positions.py "staging/$n.json" --map "${MAP[$n]}" \
        -o "staging/$n.npz" --stride "${STRIDE[$n]}" > "staging/${n}_npz.log" 2>&1
      echo "[$n] npz done"
      break
    fi
    sleep 5
  done
done
echo "ALL_VIZ_NPZ_DONE"
