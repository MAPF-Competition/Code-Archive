#!/bin/bash
# Full validation of the combined candidate (iron-fix adaptive congestion + turns +
# dynamic reassignment, all on by default) vs default. 7 maps, 6 seeds, tl in {250,5000}.
# Reports tasks %-vs-default AND schedule errors (must be 0) per map per budget.
set -u
ALIVE=$(ps -eo comm 2>/dev/null | grep -c '^lifelong$')
if [ "$ALIVE" -gt 0 ]; then echo "ABORT: $ALIVE lifelong already running"; exit 3; fi
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"; BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/val3; mkdir -p $OUT/inst $OUT/res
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
# reuse instances from val2 if present
cp -rn /tmp/val2/inst/* $OUT/inst/ 2>/dev/null || true
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in $SEEDS; do [ -d $OUT/inst/${m}_s${s} ] || $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1; done
done
JOBS=()
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
 for s in $SEEDS; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
  for tl in 250 5000; do
    JOBS+=("$m|$s|$tl|default|SCHED_SOTA=default|$IN|$hz")
    JOBS+=("$m|$s|$tl|cand||$IN|$hz")
  done
 done
done
echo "=== running ${#JOBS[@]} jobs, 40 concurrent ==="
MAXJ=40; running=0; idx=0
for J in "${JOBS[@]}"; do IFS='|' read m s tl lab env IN hz <<< "$J"
  RES=$OUT/res/${m}_s${s}_t${tl}_${lab}.json; [ -s "$RES" ] && continue
  lo=$((8 + (idx % MAXJ) * 2)); idx=$((idx+1))
  ( env $env taskset -c $lo-$((lo+1)) $BIN --inputFile "$IN" -o "$RES" -c 3 -s $hz -t $tl >/dev/null 2>&1 ) &
  running=$((running+1)); if [ $running -ge $MAXJ ]; then wait -n 2>/dev/null || wait; running=$((running-1)); fi
done
wait
python3 - <<'PY'
import json, statistics
R="/tmp/val3/res"
def t(p):
    try:
        d=json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)
    except Exception: return None,0
maps="maze room random city game fulfilment iron".split()
for tl in ['250','5000']:
    print(f"\n=== tl={tl} (sched ~{int(tl)//2-10}ms): median 6 seeds, cand %-vs-default + errors ===")
    print(f"{'map':12s}{'default':>9s}{'cand':>9s}{'rel':>8s}{'errs':>7s}")
    tot_err=0
    for m in maps:
        dv=[]; sv=[]; e=0
        for s in range(6):
            v,ee=t(f"{R}/{m}_s{s}_t{tl}_default.json");
            if v: dv.append(v)
            v,ee=t(f"{R}/{m}_s{s}_t{tl}_cand.json");
            if v: sv.append(v)
            e+=ee
        tot_err+=e
        if not dv or not sv: print(f"{m:12s} MISSING"); continue
        md=statistics.median(dv); ms=statistics.median(sv)
        print(f"{m:12s}{int(md):>9d}{int(ms):>9d}{(ms/md-1)*100:>+7.1f}%{e:>7d}")
    print(f"  total errors this budget: {tot_err}")
PY
echo VAL3_DONE
