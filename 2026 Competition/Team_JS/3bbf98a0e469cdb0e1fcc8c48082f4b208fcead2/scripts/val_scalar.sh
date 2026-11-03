#!/bin/bash
# Validate the scalar-congestion iron fix at tl=250 + re-tune cong_k for the new
# scalar magnitude. default vs scalar-cong k in {0.5,2,8} (turns 0.6). 7 maps, 6 seeds.
set -u
ALIVE=$(ps -eo args 2>/dev/null | grep -E "build/lifelong" | grep -v grep | wc -l)
if [ "$ALIVE" -gt 0 ]; then echo "ABORT: $ALIVE lifelong already running"; exit 3; fi
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"; BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/valsc; rm -rf $OUT; mkdir -p $OUT/inst $OUT/res
declare -A BASE=(
 [maze]="$EX/maze.domain/maze-example_40.json:150:4000"
 [room]="$EX/room.domain/room-example_150.json:400:4000"
 [random]="$EX/random.domain/random-example_400.json:900:4000"
 [city]="$EX/city.domain/bos-example_600.json:1200:6000"
 [game]="$EX/game.domain/orz-example_1800.json:3000:6000"
 [fulfilment]="$EX/warehouse.domain/fulfill-example_2500.json:3500:8000"
 [iron]="$EX/iron_harvest.domain/iron-example_10000.json:10000:3000"
)
MAPS="maze room random city game fulfilment iron"
SEEDS="0 1 2 3 4 5"
declare -A CFG=(
 [default]="SCHED_SOTA=default"
 [k0.5]="SOTA_CONG_K=0.5 SOTA_TURN_W=0.6"
 [k2]="SOTA_CONG_K=2 SOTA_TURN_W=0.6"
 [k8]="SOTA_CONG_K=8 SOTA_TURN_W=0.6"
)
echo "=== generating ==="
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in $SEEDS; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1; done
done
JOBS=()
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
 for s in $SEEDS; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
  for c in default k0.5 k2 k8; do JOBS+=("$m|$s|$c|${CFG[$c]}|$IN|$hz"); done
 done
done
echo "=== running ${#JOBS[@]} jobs @ tl=250, 80 concurrent ==="
MAXJ=40; running=0; idx=0
for J in "${JOBS[@]}"; do IFS='|' read m s c env IN hz <<< "$J"
  lo=$((8 + (idx % MAXJ) * 2)); idx=$((idx+1))
  ( env $env taskset -c $lo-$((lo+1)) $BIN --inputFile "$IN" -o $OUT/res/${m}_s${s}_${c}.json -c 3 -s $hz -t 250 >/dev/null 2>&1 ) &
  running=$((running+1))
  if [ $running -ge $MAXJ ]; then wait -n 2>/dev/null || wait; running=$((running-1)); fi
done
wait
echo "=== tl=250, median over 6 seeds, % vs default ==="
python3 - <<'PY'
import json, statistics
R="/tmp/valsc/res"
def t(p):
    try:
        d=json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)
    except Exception: return None,0
maps="maze room random city game fulfilment iron".split()
cfgs=['k0.5','k2','k8']
print(f"{'map':12s}{'default':>9s}{'k0.5':>11s}{'k2':>11s}{'k8':>11s}  errs")
for m in maps:
    e=0; med={}
    for l in ['default']+cfgs:
        vs=[]
        for s in range(6):
            v,ee=t(f"{R}/{m}_s{s}_{l}.json")
            if v: vs.append(v)
            e+=ee
        med[l]=statistics.median(vs) if vs else None
    b=med['default']
    def f(l):
        v=med[l]; return f"{(v/b-1)*100:>+9.1f}%" if (v and b) else f"{'?':>10s}"
    print(f"{m:12s}{int(b) if b else 0:>9d}{f('k0.5'):>11s}{f('k2'):>11s}{f('k8'):>11s}   {e}")
PY
echo VALSC_DONE
