#!/bin/bash
# Congestion lambda sweep: k in {0,0.5,1,2} vs default, across maze/city/fulfilment/iron.
# k=0 must reproduce the pure matcher exactly (wiring check). Pinned, parallel.
set -u
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"
BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"
OUT=/tmp/sw; rm -rf $OUT; mkdir -p $OUT/inst $OUT/res
EX=example_problems
declare -A BASE=(
  [maze]="$EX/maze.domain/maze-example_40.json:150:3000"
  [city]="$EX/city.domain/bos-example_600.json:1200:4000"
  [fulfilment]="$EX/warehouse.domain/fulfill-example_2500.json:3500:6000"
  [iron]="$EX/iron_harvest.domain/iron-example_10000.json:10000:3000"
)

echo "=== generate instances ==="
for m in maze city fulfilment iron; do
  IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in 0 1; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1 \
     && echo "  $m s$s ag=$ag hz=$hz ok" || echo "  $m s$s GEN FAIL ($base)"; done
done

echo "=== run sweep (default + k0/k0.5/k1/k2) ==="
core=8
launch(){ # map seed label envk
  local m=$1 s=$2 lab=$3 envk=$4
  IFS=':' read base ag hz <<< "${BASE[$m]}"
  local IN=$(ls $OUT/inst/${m}_s${s}/*.json 2>/dev/null | head -1)
  [ -z "$IN" ] && return
  local lo=$core; core=$((core+6))
  ( eval "$envk" taskset -c $lo-$((lo+5)) $BIN --inputFile "$IN" -o $OUT/res/${m}_s${s}_${lab}.json -c 3 -s $hz >/dev/null 2>&1 ) &
}
for m in maze city fulfilment iron; do for s in 0 1; do
  launch $m $s default "SCHED_SOTA=default"
  launch $m $s k0   "SOTA_CONG_K=0"
  launch $m $s k05  "SOTA_CONG_K=0.5"
  launch $m $s k1   "SOTA_CONG_K=1"
  launch $m $s k2   "SOTA_CONG_K=2"
done; done
wait

echo "=== results (tasks; median over seeds) ==="
python3 - <<'PY'
import json,glob,statistics,os
OUT="/tmp/sw/res"
def tasks(p):
    try:
        d=json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)+d.get('numEntryTimeouts',0)
    except: return None,None
maps=['maze','city','fulfilment','iron']; labs=['default','k0','k05','k1','k2']
print(f"{'map':12s}"+"".join(f"{l:>10s}" for l in labs)+"   errs")
for m in maps:
    meds={}; errt=0
    for l in labs:
        vs=[];
        for s in [0,1]:
            t,e=tasks(f"{OUT}/{m}_s{s}_{l}.json")
            if t is not None: vs.append(t)
            if e: errt+=e
        meds[l]=statistics.median(vs) if vs else None
    row=f"{m:12s}"
    base=meds['default']
    for l in labs:
        v=meds[l]
        if v is None: row+=f"{'-':>10s}"
        elif l=='default': row+=f"{int(v):>10d}"
        else:
            rel=(v/base-1)*100 if base else 0
            row+=f"{int(v):>6d}{rel:+4.0f}%"
    row+=f"   {errt}"
    print(row)
print("\nnote: k0 should ~= default's matcher (pure). compare k0.5/k1/k2 vs k0 for the congestion lift.")
PY
echo SWEEP_DONE
