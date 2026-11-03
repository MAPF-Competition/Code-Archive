#!/bin/bash
# Decisive validation: shipped binary (matcher + congestion k0.5) vs default,
# all 7 families, long-ish horizons (congestion shines at steady state), 3 seeds.
# Wave-batched core pinning so we never oversubscribe.
set -u
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"
BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/swf; rm -rf $OUT; mkdir -p $OUT/inst $OUT/res
SEEDS="0 1 2"
# map -> base:agents:horizon
declare -A BASE=(
  [maze]="$EX/maze.domain/maze-example_40.json:150:6000"
  [room]="$EX/room.domain/room-example_150.json:400:6000"
  [random]="$EX/random.domain/random-example_400.json:900:6000"
  [city]="$EX/city.domain/bos-example_600.json:1200:10000"
  [game]="$EX/game.domain/orz-example_1800.json:3000:10000"
  [fulfilment]="$EX/warehouse.domain/fulfill-example_2500.json:3500:16000"
  [iron]="$EX/iron_harvest.domain/iron-example_10000.json:10000:6000"
)
MAPS="maze room random city game fulfilment iron"
echo "=== generate ==="
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in $SEEDS; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1 || echo "GEN FAIL $m s$s"; done
done
# build job list
JOBS=()
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in $SEEDS; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
    JOBS+=("$m|$s|default|SCHED_SOTA=default|$IN|$hz")
    JOBS+=("$m|$s|ship||$IN|$hz")    # empty env => shipped binary (k0.5)
  done
done
echo "=== run ${#JOBS[@]} jobs, 32 concurrent, 6-core blocks ==="
MAXJ=32; running=0; idx=0
for J in "${JOBS[@]}"; do
  IFS='|' read m s lab env IN hz <<< "$J"
  lo=$((8 + (idx % MAXJ) * 6)); idx=$((idx+1))
  ( env $env taskset -c $lo-$((lo+5)) $BIN --inputFile "$IN" -o $OUT/res/${m}_s${s}_${lab}.json -c 3 -s $hz >/dev/null 2>&1 ) &
  running=$((running+1))
  if [ $running -ge $MAXJ ]; then wait -n 2>/dev/null || wait; running=$((running-1)); fi
done
wait
echo "=== results (median over seeds) ==="
python3 - <<'PY'
import json,statistics
OUT="/tmp/swf/res"
def t(p):
  try: d=json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)+d.get('numEntryTimeouts',0)
  except: return None,0
maps="maze room random city game fulfilment iron".split()
print(f"{'map':12s}{'default':>9s}{'ship':>9s}{'rel':>7s}{'errs':>6s}  seeds(ship)")
wins=0; total=0
for m in maps:
  dv=[]; sv=[]; e=0
  for s in [0,1,2]:
    v,ee=t(f"{OUT}/{m}_s{s}_default.json");
    if v: dv.append(v)
    e+=ee
    v,ee=t(f"{OUT}/{m}_s{s}_ship.json");
    if v: sv.append(v)
    e+=ee
  if not dv or not sv: print(f"{m:12s} MISSING"); continue
  md=statistics.median(dv); ms=statistics.median(sv); rel=(ms/md-1)*100
  total+=1; wins+= 1 if ms>=md*0.99 else 0
  print(f"{m:12s}{int(md):>9d}{int(ms):>9d}{rel:>6.1f}%{e:>6d}  {sorted(sv)}")
print(f"\nship >= default (within 1%) on {wins}/{total} families")
PY
echo SWEEPFULL_DONE
