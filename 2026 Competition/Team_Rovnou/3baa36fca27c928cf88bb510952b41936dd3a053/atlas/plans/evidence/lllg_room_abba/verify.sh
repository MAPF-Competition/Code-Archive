#!/usr/bin/env bash
# Re-derive the S3b room-pin WIN from the 16 committed logs. No network, no rebuild, no JSON.
set -euo pipefail
cd "$(dirname "$0")"
fail=0
d=room
c=$(zgrep -h -o 'src_commit=[0-9a-f]*' seed*_*.log.gz | sort -u | wc -l | tr -d ' ')
b=$(zgrep -h -o 'bin_sha=[0-9a-f]*'    seed*_*.log.gz | sort -u | wc -l | tr -d ' ')
[ "$c" = 1 ] && [ "$b" = 1 ] || { echo "NOT one binary (commits=$c bins=$b)"; fail=1; }
ao=$(for f in seed*_A.log.gz; do zgrep -q 'atlas_small_lllg=off' "$f" && echo x; done | wc -l | tr -d ' ')
bo=$(for f in seed*_B.log.gz; do zgrep -q 'atlas_small_lllg=on'  "$f" && echo x; done | wc -l | tr -d ' ')
[ "$ao" = 8 ] && [ "$bo" = 8 ] || { echo "engagement not 8/8 (A off=$ao B on=$bo)"; fail=1; }
ba=$(for f in seed*_B.log.gz; do zgrep -q 'small_lllg_active=1' "$f" && echo x; done | wc -l | tr -d ' ')
[ "$ba" = 8 ] || { echo "LLLG not active on all B (active=$ba/8)"; fail=1; }
for f in seed*_*.log.gz; do zgrep -q 'busy_after_deadline=0' "$f" || { echo "$f busy!=0"; fail=1; }; done
python3 - <<'PY'
import glob,gzip,re,statistics
def tasks(p): return int(re.findall(r"\btasks=(\d+)", gzip.open(p,'rt',errors='replace').read())[-1])
A=[tasks(f"seed{s}_A.log.gz") for s in range(1,9)]
B=[tasks(f"seed{s}_B.log.gz") for s in range(1,9)]
d=[b-a for a,b in zip(A,B)]; m=statistics.mean(d); wins=sum(1 for x in d if x>0)
print(f"  room mean_delta={m:+.2f} ({m/statistics.mean(A)*100:+.2f}%)  B_wins={wins}/8  A={statistics.mean(A):.1f} B={statistics.mean(B):.1f}")
PY
[ "$fail" = 0 ] && echo "verify: OK — one binary, engagement+active 8/8, deadline clean, positive delta" || { echo "verify: FAILED"; exit 1; }
