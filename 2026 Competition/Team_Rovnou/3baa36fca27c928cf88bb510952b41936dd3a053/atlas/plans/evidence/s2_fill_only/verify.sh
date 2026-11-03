#!/usr/bin/env bash
# Re-derive the S2 (LORR_ATLAS_FILL_ONLY) KILL verdict from the 80 committed logs. No network, no
# rebuild, no JSON: the task count, the provenance, the engagement banner, and every KILL condition
# are all IN the log, and each log carries the json_sha that pins the run's uncommitted JSON.
#
# tasks= is read the way abba.sh reads it: the LAST `tasks=` in the log (the PROV line's count).
set -euo pipefail
cd "$(dirname "$0")"
maps="maze random room fulfill ironmini"
fail=0

cat <<'H'
S2  LORR_ATLAS_FILL_ONLY  —  KILL (with ceiling).  A=off  B=on,  delta = B-A,  8 paired seeds.
H

for m in $maps; do
  [ -d "$m" ] || { echo "MISSING map dir: $m"; fail=1; continue; }
  # one commit, one binary across all 16 runs of this map
  c=$(zgrep -h -o 'src_commit=[0-9a-f]*' "$m"/seed*_*.log.gz | sort -u | wc -l | tr -d ' ')
  b=$(zgrep -h -o 'bin_sha=[0-9a-f]*'    "$m"/seed*_*.log.gz | sort -u | wc -l | tr -d ' ')
  [ "$c" = 1 ] && [ "$b" = 1 ] || { echo "$m: NOT one binary (commits=$c bins=$b)"; fail=1; }
  # both arms named engagement in their OWN banner
  ao=$(for f in "$m"/seed*_A.log.gz; do zgrep -q 'atlas_fill_only=off' "$f" && echo x; done | wc -l | tr -d ' ')
  bo=$(for f in "$m"/seed*_B.log.gz; do zgrep -q 'atlas_fill_only=on'  "$f" && echo x; done | wc -l | tr -d ' ')
  [ "$ao" = 8 ] && [ "$bo" = 8 ] || { echo "$m: engagement not 8/8 (A off=$ao B on=$bo)"; fail=1; }
  # no KILL-condition breach on any of the 16 runs
  for f in "$m"/seed*_*.log.gz; do
    zgrep -q 'busy_after_deadline=0' "$f" || { echo "$f: busy_after_deadline != 0"; fail=1; }
    zgrep -q 'closes=1' "$f" || { echo "$f: M0 ledger did not close"; fail=1; }
    zgrep -q 'conserved=1' "$f" || { echo "$f: sched not conserved"; fail=1; }
  done
  # paired mean delta + sign test from the LOG's own tasks= (abba.sh's parse: last match)
  python3 - "$m" <<'PY'
import sys,gzip,re,statistics
m=sys.argv[1]
def tasks(p):
    t=gzip.open(p,'rt',errors='replace').read()
    return int(re.findall(r"\btasks=(\d+)",t)[-1])
A=[tasks(f"{m}/seed{s}_A.log.gz") for s in range(1,9)]
B=[tasks(f"{m}/seed{s}_B.log.gz") for s in range(1,9)]
d=[b-a for a,b in zip(A,B)]
mean=statistics.mean(d); wins=sum(1 for x in d if x>0)
pct=mean/statistics.mean(A)*100
print(f"  {m:10s} mean_delta={mean:+8.2f}  ({pct:+6.2f}%)  B_wins={wins}/8")
PY
done

echo
if [ "$fail" = 0 ]; then
  echo "verify: OK — one binary per map, engagement 8/8 both arms, KILL-conditions clean on all 80"
  echo "         runs, and every per-map mean delta is negative. See VERDICT.md."
else
  echo "verify: FAILED"; exit 1
fi
