#!/bin/bash
# MANDATORY PRE-SUBMIT GATE — reconstruct what the evaluation server actually does.
#
# Evaluation_Environment.md, step 2: "overwrite the set of unmodifiable files from the
# start-kit". Anything we wrote into a protected file is DELETED before the build. This
# script reproduces that, then builds — so we find out HERE instead of on the leaderboard.
#
# On 13 Jul 2026 this gate proved the repo would score ZERO: our planner, scheduler and
# executor all lived in default_planner/ (protected in EVERY track), and the orphaned
# lacam.cpp then left undefined symbols => link failure => no binary at all.
#
# Usage:  ./evalsim.sh <track>        track = scheduling | execution | combined
#
# Exit 0 means the build SURVIVES the overwrite. It does NOT prove our algorithm still
# runs — a build that silently falls back to stock is still a zero. Always follow up by
# running the benchmark against the produced binary and checking the score is OURS.

set -euo pipefail
TRACK="${1:-combined}"
KIT="$(cd "$(dirname "$0")/../.." && pwd)"          # .../Start-Kit
PRISTINE="357cd81"                                  # the initial (unmodified) start-kit commit
OUT="${EVALSIM_OUT:-/tmp/lorr-evalsim-$TRACK}"

# ---- The "Unmodified Files" list, verbatim from Evaluation_Environment.md ----
# Protected in ANY track:
ANY_TRACK="
src/ActionModel.cpp src/Evaluation.cpp src/Logger.cpp src/States.cpp src/driver.cpp
src/CompetitionSystem.cpp src/Grid.cpp src/common.cpp src/TaskManager.cpp src/Simulator.cpp
src/DelayGenerator.cpp
inc/ActionModel.h inc/Evaluation.h inc/Logger.h inc/SharedEnv.h inc/Tasks.h
inc/CompetitionSystem.h inc/Grid.h inc/States.h inc/common.h inc/TaskManager.h
inc/Simulator.h inc/DelayGenerator.h inc/Counter.h inc/Delay.h inc/Plan.h
inc/nlohmann/json.hpp inc/nlohmann/json_fwd.hpp
default_planner/Memory.h default_planner/heap.h default_planner/pibt.cpp
default_planner/search_node.h default_planner/planner.h default_planner/search.cpp
default_planner/utils.cpp default_planner/TrajLNS.h default_planner/flow.cpp
default_planner/heuristics.cpp default_planner/pibt.h default_planner/scheduler.cpp
default_planner/search.h default_planner/utils.h default_planner/Types.h
default_planner/flow.h default_planner/heuristics.h default_planner/planner.cpp
default_planner/scheduler.h default_planner/default_executor.cpp
default_planner/default_executor.h default_planner/const.h
python/__init__.py python/common/MAPFbinding.cpp python/common/opaque_types.h
python/common/pyEntry.hpp python/common/pyExecutor.cpp python/common/pyExecutor.hpp
python/common/pyMAPFPlanner.cpp python/common/pyMAPFPlanner.hpp
python/common/pyTaskScheduler.cpp python/common/pyTaskScheduler.hpp
"
# Additionally protected PER TRACK — these are the components the organizers supply, so a
# submission for that track must NOT rely on its own version of them.
case "$TRACK" in
  execution)  EXTRA="inc/MAPFPlanner.h src/MAPFPlanner.cpp inc/TaskScheduler.h src/TaskScheduler.cpp inc/Entry.h src/Entry.cpp inc/Plan.h" ;;
  scheduling) EXTRA="inc/MAPFPlanner.h src/MAPFPlanner.cpp inc/Entry.h src/Entry.cpp inc/Executor.h src/Executor.cpp inc/Plan.h" ;;
  combined)   EXTRA="" ;;
  *) echo "unknown track: $TRACK (use scheduling|execution|combined)"; exit 2 ;;
esac

echo "### EVAL-SIM  track=$TRACK  out=$OUT"
mkdir -p "$OUT"
rsync -a --delete --exclude build --exclude agent_state --exclude .git "$KIT"/ "$OUT"/

echo "### step 2: overwrite protected files with the pristine start-kit ($PRISTINE)"
n=0
for f in $ANY_TRACK $EXTRA; do
  if git -C "$KIT" cat-file -e "$PRISTINE:$f" 2>/dev/null; then
    mkdir -p "$OUT/$(dirname "$f")"
    git -C "$KIT" show "$PRISTINE:$f" > "$OUT/$f"
    n=$((n+1))
  fi
done
echo "### overwrote $n protected files"

echo "### step 3: build exactly as the evaluator does"
cd "$OUT"
if ./compile.sh > "$OUT/build.log" 2>&1 && [ -x "$OUT/build/lifelong" ]; then
  echo "### PASS — build/lifelong exists:  $OUT/build/lifelong"
  echo "### NOW VERIFY THE SCORE IS STILL OURS — a build that silently runs stock is still a zero."
else
  echo "### FAIL — no binary produced. This submission would score ZERO. Tail of build log:"
  tail -25 "$OUT/build.log"
  exit 1
fi
