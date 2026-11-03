#!/bin/bash
# ONE comprehensive decision matrix: all 7 maps x 3 budgets x configs x seeds,
# max parallel. Answers "which config is >= default at every official budget".
set -u
source /home/dosung/miniconda/etc/profile.d/conda.sh && conda activate /home/dosung/envs/lorr2026 2>/dev/null
W=/home/dosung/jinseong/LORR-scheduler-sota; cd "$W"; BIN=./build/lifelong; G="python3 scripts/gen_scaled.py"; EX=example_problems
OUT=/tmp/matrix; mkdir -p $OUT/inst $OUT/res   # keep existing results, resume
declare -A BASE=(
 [maze]="$EX/maze.domain/maze-example_40.json:150:3000"
 [room]="$EX/room.domain/room-example_150.json:400:3000"
 [random]="$EX/random.domain/random-example_400.json:900:3000"
 [city]="$EX/city.domain/bos-example_600.json:1200:5000"
 [game]="$EX/game.domain/orz-example_1800.json:3000:5000"
 [fulfilment]="$EX/warehouse.domain/fulfill-example_2500.json:3500:6000"
 [iron]="$EX/iron_harvest.domain/iron-example_10000.json:10000:3000"
)
MAPS="maze room random city game fulfilment iron"
SEEDS="0 1 2 3 4 5"
BUDGETS="250 5000"
declare -A CFG=(
 [default]="SCHED_SOTA=default"
 [k05t6]="SOTA_CONG_K=0.5 SOTA_TURN_W=0.6"
 [k1t6]="SOTA_CONG_K=1 SOTA_TURN_W=0.6"
 [k05t0]="SOTA_CONG_K=0.5 SOTA_TURN_W=0"
)
echo "=== generating instances ==="
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
  for s in $SEEDS; do $G --base "$base" --agents $ag --seed $s --out-dir $OUT/inst/${m}_s${s} >/dev/null 2>&1; done
done
JOBS=()
for m in $MAPS; do IFS=':' read base ag hz <<< "${BASE[$m]}"
 for s in $SEEDS; do IN=$(ls $OUT/inst/${m}_s${s}/*.json|head -1)
  for tl in $BUDGETS; do for c in default k05t6 k1t6 k05t0; do
    JOBS+=("$m|$s|$tl|$c|${CFG[$c]}|$IN|$hz")
  done; done
 done
done
echo "=== running ${#JOBS[@]} jobs, 40 concurrent ==="
MAXJ=100; running=0; idx=0
for J in "${JOBS[@]}"; do IFS='|' read m s tl c env IN hz <<< "$J"
  RES=$OUT/res/${m}_s${s}_t${tl}_${c}.json
  [ -s "$RES" ] && continue   # already done, skip (resume after disconnect)
  lo=$((8 + (idx % MAXJ) * 2)); idx=$((idx+1))
  ( env $env taskset -c $lo-$((lo+1)) $BIN --inputFile "$IN" -o "$RES" -c 3 -s $hz -t $tl >/dev/null 2>&1 ) &
  running=$((running+1))
  if [ $running -ge $MAXJ ]; then wait -n 2>/dev/null || wait; running=$((running-1)); fi
done
wait
echo "=== DECISION MATRIX (median over 6 seeds, % vs default per budget) ==="
python3 scripts/matrix_report.py
echo MATRIX_DONE
