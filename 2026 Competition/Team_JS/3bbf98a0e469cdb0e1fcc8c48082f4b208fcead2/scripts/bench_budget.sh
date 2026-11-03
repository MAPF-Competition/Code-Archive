#!/bin/bash
# Re-validate at the OFFICIAL tight scheduler budget. planCommTimeLimit (-t) sets
# min-comm; scheduler gets t/2 - tol. Official min-comm can be 250ms => ~115ms.
# Compares default vs matcher-only (m0) vs shipped (matcher+cong+turns).
# Usage: bash bench_budget.sh <tl>   (e.g. 250 tight, 1000 my old local, 5000 generous)
set -u
TL=${1:-250}
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"; BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/bb$TL; rm -rf $OUT; mkdir -p $OUT/inst $OUT/res
declare -A BASE=(
 [maze]="$EX/maze.domain/maze-example_40.json:150:4000"
 [room]="$EX/room.domain/room-example_150.json:400:4000"
 [random]="$EX/random.domain/random-example_400.json:900:4000"
 [city]="$EX/city.domain/bos-example_600.json:1200:6000"
 [game]="$EX/game.domain/orz-example_1800.json:3000:6000"
 [fulfilment]="$EX/warehouse.domain/fulfill-example_2500.json:3500:8000"
 [iron]="$EX/iron_harvest.domain/iron-example_10000.json:10000:4000"
)
MAPS="maze room random city game fulfilment iron"
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in 0 1; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1; done; done
JOBS=()
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in 0 1; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
    JOBS+=("$m|$s|default|SCHED_SOTA=default|$IN|$hz")
    JOBS+=("$m|$s|m0|SOTA_CONG_K=0 SOTA_TURN_W=0|$IN|$hz")
    JOBS+=("$m|$s|ship||$IN|$hz")
  done; done
MAXJ=30; running=0; idx=0
for J in "${JOBS[@]}"; do IFS='|' read m s lab env IN hz <<< "$J"
  lo=$((8 + (idx % MAXJ) * 6)); idx=$((idx+1))
  ( env $env taskset -c $lo-$((lo+5)) $BIN --inputFile "$IN" -o $OUT/res/${m}_s${s}_${lab}.json -c 3 -s $hz -t $TL >/dev/null 2>&1 ) &
  running=$((running+1)); if [ $running -ge $MAXJ ]; then wait -n 2>/dev/null || wait; running=$((running-1)); fi
done
wait
echo "=== budget tl=$TL (scheduler ~$((TL/2-10))ms): default vs m0(matcher) vs ship(+cong+turns) ==="
python3 - "$OUT/res" <<'PY'
import json,statistics,sys
OUT=sys.argv[1]
def t(p):
  try: d=json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)
  except: return None,0
print(f"{'map':12s}{'default':>9s}{'m0':>9s}{'rel':>7s}{'ship':>9s}{'rel':>7s}  errs")
for m in "maze room random city game fulfilment iron".split():
  med={}; e=0
  for l in ['default','m0','ship']:
    vs=[]
    for s in [0,1]:
      v,ee=t(f"{OUT}/{m}_s{s}_{l}.json")
      if v: vs.append(v)
      e+=ee
    med[l]=statistics.median(vs) if vs else None
  b=med['default']
  def f(l):
    v=med[l]
    return f"{int(v):>9d}{(v/b-1)*100:>+6.1f}%" if (v and b) else f"{'?':>16s}"
  print(f"{m:12s}{int(b) if b else 0:>9d}{f('m0')}{f('ship')}  {e}")
PY
echo BB_DONE
