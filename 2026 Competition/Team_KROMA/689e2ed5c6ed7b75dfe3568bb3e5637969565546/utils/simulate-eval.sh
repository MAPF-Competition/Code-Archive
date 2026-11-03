#!/bin/bash
# simulate-eval.sh — reproduce the competition server's build preconditions
# Usage: ./utils/simulate-eval.sh [baseline-commit]
#   baseline-commit defaults to 85df48b (v3.1.0 pure upstream state on this repo)
#
# Procedure:
#  1. git worktree add a temp copy at current HEAD
#  2. In the copy, `git checkout <baseline>` every file listed as unmodifiable
#     in Evaluation_Environment.md ("any track" section, lines 11-28)
#  3. Compile; report exit code + error/warning counts
#  4. Clean up
set -euo pipefail
BASELINE="${1:-85df48b}"
REPO="$(git rev-parse --show-toplevel)"
WT="/tmp/simulate-eval-$$"

cleanup() {
  git worktree remove "$WT" --force 2>/dev/null || true
}
trap cleanup EXIT

git worktree add "$WT" HEAD
cd "$WT"

# Protected files (derived manually from Evaluation_Environment.md any-track list)
PROTECTED_FILES=(
  src/ActionModel.cpp src/Evaluation.cpp src/Logger.cpp src/States.cpp src/driver.cpp
  src/CompetitionSystem.cpp src/Grid.cpp src/common.cpp src/TaskManager.cpp
  src/Simulator.cpp src/DelayGenerator.cpp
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
  python/__init__.py
  python/common/MAPFbinding.cpp python/common/opaque_types.h python/common/pyEntry.hpp
  python/common/pyExecutor.cpp python/common/pyExecutor.hpp
  python/common/pyMAPFPlanner.cpp python/common/pyMAPFPlanner.hpp
  python/common/pyTaskScheduler.cpp python/common/pyTaskScheduler.hpp
)

echo "Resetting ${#PROTECTED_FILES[@]} protected files to $BASELINE..."
for f in "${PROTECTED_FILES[@]}"; do
  git checkout "$BASELINE" -- "$f" 2>/dev/null || echo "  SKIP (not in baseline): $f"
done

echo "Compiling..."
rm -rf build
./compile.sh 2>&1 | tee /tmp/simulate-eval-build.log
EXIT=$?

ERRCOUNT=$(grep -cE 'error:|undefined reference|multiple definition' /tmp/simulate-eval-build.log || echo 0)
echo
echo "=== simulate-eval summary ==="
echo "compile exit: $EXIT"
echo "errors: $ERRCOUNT"
echo "binary present: $(test -f build/lifelong && echo yes || echo no)"

exit $EXIT
