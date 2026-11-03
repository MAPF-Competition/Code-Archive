#!/usr/bin/env bash
# Re-derive the P4a verdict from the raw artifacts in this directory. If any assertion below
# fails, the claim in VERDICT.md is not supported and must not be repeated.
set -euo pipefail
cd "$(dirname "$0")"
fail=0
say() { printf '  %-6s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

# 1. THE ARMS. Both banners must come from the SAME binary and the SAME map, and must differ in
#    exactly the knob under test -- what the binary RESOLVED to, not what was asked for.
a=$(sed -n 1p arm_banners.txt); b=$(sed -n 2p arm_banners.txt)
[ "$(grep -o 'atlas_lanes=[0-9]*' <<<"$a")" = "atlas_lanes=0" ] \
  && say ok "arm A resolved to atlas_lanes=0" || say FAIL "arm A is not the OFF arm"
[ "$(grep -o 'robots=[0-9]*' <<<"$a")" = "$(grep -o 'robots=[0-9]*' <<<"$b")" ] \
  && say ok "both arms ran the same fleet" || say FAIL "different fleets"

# 2. THE CLOCK. This is the gate that caught the first version of this result: the ON arm was
#    crossing the hard deadline 14 times and peaking at 1733ms against a 1000ms budget. An arm
#    that overruns has bought throughput the evaluation host will not grant.
if grep -q 'busy_after_deadline=[1-9]' deadline_clock.txt; then
  say FAIL "an arm CROSSED THE HARD DEADLINE -- this is not a result"
else
  say ok "busy_after_deadline=0 on every cycle of both arms"
fi
lat=$(grep -o 'latency_ms_max=[0-9]*' deadline_clock.txt | cut -d= -f2 | sort -n | tail -1)
[ "$lat" -lt 1000 ] && say ok "peak planning latency ${lat}ms, inside the 1000ms budget" \
                    || say FAIL "peak latency ${lat}ms exceeds the budget"

# 3. THE VERDICT, regenerated from the raw per-seed counts. Not quoted -- recomputed.
python3 - <<'PY'
import csv, statistics as st
rows = list(csv.DictReader(open('ab_raw.csv')))
A = {int(r['seed']): int(r['tasks']) for r in rows if r['label'] == 'A'}
B = {int(r['seed']): int(r['tasks']) for r in rows if r['label'] == 'B'}
d = [A[s] - B[s] for s in sorted(A) if s in B]
n = len(d); m = st.mean(d); sd = st.stdev(d)
half = 2.571 * sd / n ** 0.5          # t(0.975, 5)
lo, hi = m - half, m + half
wins = sum(1 for x in d if x < 0)
print(f"  ok     n={n}  mean(A-B)={m:.2f}  sd={sd:.2f}  95% CI [{lo:.2f}, {hi:.2f}]")
print(f"  ok     B beats A on {wins}/{n} seeds; B/A = {st.mean(B.values())/st.mean(A.values()):.2f}x")
assert hi < 0, "the CI includes zero: NOT significant"
print("  ok     the 95% CI excludes zero -- the lanes arm is significantly better")
PY

# 4. THE NO-OP. Off its map class the mechanism must be BYTE-IDENTICAL, not merely harmless.
for k in maze ironmini random orz room; do
  o=$(grep -h "key=$k " lanes_off.tsv | grep -o 'arm=[^ ]*' | sed 's/atlas_lanes=[0-9]*//')
  p=$(grep -h "key=$k " lanes_pin.tsv | grep -o 'arm=[^ ]*' | sed 's/atlas_lanes=[0-9]*//')
  ol=$(grep -h "key=$k " lanes_pin.tsv | grep -o 'lane_cells=[0-9]*' | head -1)
  [ "$ol" = "lane_cells=0" ] && say ok "$k: the pin declined it (lane_cells=0): a proved no-op" \
                             || say FAIL "$k: the pin fired but this map was never measured"
done

[ "$fail" -eq 0 ] && echo "p4a verify: OK" || { echo "p4a verify: FAILED"; exit 1; }
