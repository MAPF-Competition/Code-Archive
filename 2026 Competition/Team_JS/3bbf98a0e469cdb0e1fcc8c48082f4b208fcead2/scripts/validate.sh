#!/bin/bash
# Clean budget-robustness validation: candidate (0f57acb = k05t6) vs default vs
# k1t6, at the two official-budget extremes (tight 250ms, generous 5000ms),
# 7 maps x 6 seeds. 80 concurrent, 2-core blocks (cores 8..167) -> ~160 cores,
# leaving headroom for node/codex. Pre-flight aborts if any of my sims are alive.
set -u
# --- pre-flight: never overlap with another run ---
ALIVE=$(ps -eo args 2>/dev/null | grep -E "build/lifelong" | grep -v grep | wc -l)
if [ "$ALIVE" -gt 0 ]; then echo "ABORT: $ALIVE lifelong processes already running (would overlap)"; exit 3; fi
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"; BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/validate; rm -rf $OUT; mkdir -p $OUT/inst $OUT/res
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
BUDGETS="250 5000"
declare -A CFG=(
 [default]="SCHED_SOTA=default"
 [cand]="SOTA_CONG_K=0.5 SOTA_TURN_W=0.6"
 [k1t6]="SOTA_CONG_K=1 SOTA_TURN_W=0.6"
)
echo "=== generating instances ==="
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in $SEEDS; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1; done
done
JOBS=()
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
 for s in $SEEDS; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
  for tl in $BUDGETS; do for c in default cand k1t6; do
    JOBS+=("$m|$s|$tl|$c|${CFG[$c]}|$IN|$hz")
  done; done
 done
done
echo "=== running ${#JOBS[@]} jobs, 80 concurrent (cores 8..167) ==="
MAXJ=80; running=0; idx=0
for J in "${JOBS[@]}"; do IFS='|' read m s tl c env IN hz <<< "$J"
  lo=$((8 + (idx % MAXJ) * 2)); idx=$((idx+1))
  ( env $env taskset -c $lo-$((lo+1)) $BIN --inputFile "$IN" -o $OUT/res/${m}_s${s}_t${tl}_${c}.json -c 3 -s $hz -t $tl >/dev/null 2>&1 ) &
  running=$((running+1))
  if [ $running -ge $MAXJ ]; then wait -n 2>/dev/null || wait; running=$((running-1)); fi
done
wait
echo "=== RESULT (median over 6 seeds, % vs default, per budget) ==="
python3 - <<'PY'
import json, statistics
R = "/tmp/validate/res"
def t(p):
    try:
        d = json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)+d.get('numEntryTimeouts',0)
    except Exception:
        return None, 0
maps = "maze room random city game fulfilment iron".split()
cfgs = ['cand', 'k1t6']
for tl in ['250', '5000']:
    print(f"\n--- budget tl={tl} (scheduler ~{int(tl)//2-10}ms) ---")
    print(f"{'map':12s}{'default':>9s}{'cand(0f57acb)':>15s}{'k1t6':>11s}   errs")
    nwin=0
    for m in maps:
        e=0; meds={}
        for l in ['default']+cfgs:
            vs=[]
            for s in range(6):
                v,ee=t(f"{R}/{m}_s{s}_t{tl}_{l}.json")
                if v: vs.append(v)
                e+=ee
            meds[l]=statistics.median(vs) if vs else None
        b=meds['default']
        cand=meds['cand']
        if cand and b and cand>=b*0.99: nwin+=1
        def f(l):
            v=meds[l]; return f"{(v/b-1)*100:>+9.1f}%" if (v and b) else f"{'?':>10s}"
        print(f"{m:12s}{int(b) if b else 0:>9d}{f('cand'):>15s}{f('k1t6'):>11s}   {e}")
    print(f"  cand >= default (within 1%) on {nwin}/7 maps")
PY
echo VALIDATE_DONE
