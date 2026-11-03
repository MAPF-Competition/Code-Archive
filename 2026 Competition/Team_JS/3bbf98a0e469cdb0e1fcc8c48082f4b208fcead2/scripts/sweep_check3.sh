#!/bin/bash
set -u
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"
BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/sw3; rm -rf $OUT; mkdir -p $OUT/inst $OUT/res
declare -A BASE=(
  [room]="$EX/room.domain/room-example_150.json:400:3000"
  [random]="$EX/random.domain/random-example_400.json:900:3000"
  [game]="$EX/game.domain/orz-example_1800.json:3000:6000"
)
for m in room random game; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in 0 1 2; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1 && echo "$m s$s ok" || echo "$m s$s FAIL"; done
done
core=8
for m in room random game; do IFS=':' read base ag hz <<< "${BASE[$m]}"
 for s in 0 1 2; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
  for cfg in "default:SCHED_SOTA=default" "k0:SOTA_CONG_K=0" "k05:SOTA_CONG_K=0.5"; do
    lab=${cfg%%:*}; env=${cfg#*:}; lo=$core; core=$((core+6))
    ( eval "$env" taskset -c $lo-$((lo+5)) $BIN --inputFile "$IN" -o $OUT/res/${m}_s${s}_${lab}.json -c 3 -s $hz >/dev/null 2>&1 ) &
  done
 done
done
wait
python3 - <<'PY'
import json,statistics
OUT="/tmp/sw3/res"
def t(p):
  try: d=json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)
  except: return None,0
print(f"{'map':9s}{'default':>9s}{'k0':>10s}{'k05':>10s}  errs")
for m in ['room','random','game']:
  meds={}; errt=0
  for l in ['default','k0','k05']:
    vs=[]
    for s in [0,1,2]:
      v,e=t(f"{OUT}/{m}_s{s}_{l}.json")
      if v is not None: vs.append(v)
      errt+=e
    meds[l]=statistics.median(vs) if vs else None
  b=meds['default']
  row=f"{m:9s}{int(b):>9d}"
  for l in ['k0','k05']:
    v=meds[l]; row+=f"{int(v):>5d}{(v/b-1)*100:+4.0f}%"
  print(row+f"  {errt}")
PY
echo CHECK3_DONE
