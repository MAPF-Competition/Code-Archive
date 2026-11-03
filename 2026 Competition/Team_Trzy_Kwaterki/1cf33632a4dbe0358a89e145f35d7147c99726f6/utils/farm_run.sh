#!/usr/bin/env bash
# Launch a named simulation on polimi-gpu with env knobs, appending a
# "done <name> ..." line to staging/evx_progress.txt that monitors watch.
#
# Usage:
#   utils/farm_run.sh <name> <binary> <problem.json> <simTicks> [ENV=V ...]
# Example:
#   utils/farm_run.sh iron_rotw4 lifelong_v6e \
#     example_problems/iron_harvest.domain/iron-real_10000.json 60000 \
#     LORR_GEO_ROTW=4 LORR_DELAY_FREEZE=0
#
# Conventions this codifies (memory: feedback_no_local_sims, farm protocol):
# - ALL sims run on polimi-gpu, never locally.
# - LORR_PIBT_RT100=1 is always set (eval parity: protected const.h means
#   the rt knob cannot exist on eval).
# - OMP_NUM_THREADS bounded (default 8); keep total concurrent sims ~6 so
#   wall-clock planner budgets stay honest (timing-sensitive benchmarks!).
set -euo pipefail
NAME=$1; BIN=$2; PROB=$3; TICKS=$4; shift 4
ENVS="LORR_PIBT_RT100=1 OMP_NUM_THREADS=${OMP:-8} $*"
# FAST=k scales all wall budgets down by k (tick 100->100/k ms, comm
# 1000->1000/k). Ratios (window, mps) are preserved; budget-consuming
# planners do k x less work, so use for COARSE sweeps only — validate
# rankings against a full-speed run before trusting (E47 calibration).
# -x is floored at 50ms: executor process_new_plan needs ~34ms at 10k
# agents and an overrun burns simulated ticks (the eval fulfill-A lesson).
EXTRA=""
if [ -n "${FAST:-}" ]; then
  A=$((100/FAST)); T=$((1000/FAST)); X=$(( (100/FAST)>50 ? 100/FAST : 50 ))
  EXTRA="-a $A -t $T -n $T -x $X"
fi
CM="-o ControlMaster=auto -o ControlPath=$HOME/.ssh/cm/%r@%h:%p -o ControlPersist=600"
ssh $CM polimi-gpu "cd lorr_bench && nohup bash -c '
env $ENVS ./$BIN --inputFile $PROB --simulationTime $TICKS $EXTRA \
  -o staging/$NAME.json > staging/$NAME.log 2>&1
echo \"done $NAME \$(grep -o \"\\\"numTaskFinished\\\":[0-9]*\" staging/$NAME.json)\" >> staging/evx_progress.txt
' > staging/${NAME}_runner.log 2>&1 & echo LAUNCHED $NAME"
