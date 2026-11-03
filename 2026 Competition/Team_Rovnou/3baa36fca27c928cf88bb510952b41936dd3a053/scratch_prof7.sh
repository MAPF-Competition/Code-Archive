#!/usr/bin/env bash
# Canonical budget-profile campaign on the COMMITTED HEAD binary, all maps
# except the iron family (per owner: iron does not fit this box's memory; room_syn: generated proxy absent on this box).
# Format-identical to /private/tmp/dp_fork_budget_profile_20260719.
set -u
OUT=~/prof_20260721
SRC=~/LORR26_ekusiadadus
HC=~/LORR26_headcheck

echo "=== wait for box idle (other session) ==="
for i in $(seq 1 60); do
  busy=$(pgrep -cf "ab_bench.s[h]")
  load=$(cut -d" " -f1 /proc/loadavg | cut -d. -f1)
  if [ "$busy" -eq 0 ] && [ "$load" -le 2 ]; then echo idle; break; fi
  sleep 60
done
echo "=== prep ==="
ln -sfn "$SRC/example_problems" "$HC/example_problems"
sed -e '/ironmini_2000/d' -e '/room_syn/d' "$SRC/src/dp_fork/budget_profile/run_box_profile.sh" \
  > /tmp/rbp_noiron.sh
chmod +x /tmp/rbp_noiron.sh
rm -rf "$OUT"

echo "=== run 7 maps x 3000t (sequential, frozen HEAD binary) ==="
bash /tmp/rbp_noiron.sh --binary "$HC/build/lifelong" \
  --project-root "$HC" --output-dir "$OUT" 2>&1 | tail -12

echo "=== manifest ==="
COMMIT=$(cd "$SRC" && git log -1 --format=%h 2>/dev/null || echo 5f41c87)
python3 - "$OUT" <<'PY'
import json, sys, socket
out = sys.argv[1]
scales = {
 "maze_40":      {"agents":40,"cells":1024,"horizon":3000,"width":32,"height":32,"walkable":666},
 "random_400":   {"agents":400,"cells":4096,"horizon":3000,"width":64,"height":64,"walkable":3687},
 "room_150":     {"agents":150,"cells":4096,"horizon":3000,"width":64,"height":64,"walkable":3646},
 "fulfill_2500": {"agents":2500,"cells":70000,"horizon":3000,"width":500,"height":140,"walkable":38643},
 "bos_600":      {"agents":600,"cells":65536,"horizon":3000,"width":256,"height":256,"walkable":47768},
 "orz_1800":     {"agents":1800,"cells":978096,"horizon":3000,"width":1491,"height":656,"walkable":96603},
}
manifest = {
  "schema_version": 1,
  "title": "dp_fork budget profile 2026-07-21 (orz racing recipe, iron+room_syn excluded)",
  "window_ms": 1000,
  "source": {
    "commit": "HEAD-5f41c87",
    "host": socket.gethostname(),
    "ticks": 3000,
    "provenance": ("frozen HEAD build (fw off + parallel best-of-24 restart "
                   "racing pinned on orz); iron excluded: does not fit this "
                   "box's memory"),
  },
  "comparison": {"horizon": 3000,
                 "required_instances": sorted(scales.keys())},
  "instances": [
    {"name": n, "log": f"{n}.log", "result": f"{n}.json",
     "time": f"{n}.time", "local": s}
    for n, s in sorted(scales.items())
  ],
}
with open(f"{out}/manifest.json", "w") as f:
    json.dump(manifest, f, indent=2)
print("manifest written")
PY

echo "=== render ==="
cd "$SRC" && PYTHONDONTWRITEBYTECODE=1 python3 \
  src/dp_fork/budget_profile/budget_profile.py \
  --manifest "$OUT/manifest.json" --output-dir "$OUT" \
  && echo RENDER_OK || echo RENDER_FAIL
echo PROF7_DONE > /tmp/prof7.done
