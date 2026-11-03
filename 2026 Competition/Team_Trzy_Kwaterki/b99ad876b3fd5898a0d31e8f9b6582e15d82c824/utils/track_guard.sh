#!/bin/bash
# Verify a single-track branch only modifies its ALLOWED files vs the track base.
# A track FIXES the other components to the reference at eval, so touching them is
# a silent disqualifier. Run before submitting.
#   utils/track_guard.sh exec  [base]   # base defaults to exec/base
#   utils/track_guard.sh sched [base]   # base defaults to sched/base
set -e
track="$1"; base="${2:-${track}/base}"
case "$track" in
  exec)  forbidden="src/MAPFPlanner.cpp inc/MAPFPlanner.h src/TaskScheduler.cpp inc/TaskScheduler.h src/Entry.cpp inc/Entry.h inc/Plan.h" ;;
  sched) forbidden="src/MAPFPlanner.cpp inc/MAPFPlanner.h src/Executor.cpp inc/Executor.h src/Entry.cpp inc/Entry.h inc/Plan.h" ;;
  *) echo "usage: track_guard.sh exec|sched [base]"; exit 2 ;;
esac
# also never touch the start-kit protected sets (default_planner, protected inc/src)
protected="default_planner inc/ActionModel.h inc/SharedEnv.h inc/Tasks.h src/Simulator.cpp src/CompetitionSystem.cpp src/TaskManager.cpp"
bad=$(git diff --name-only "$base" -- $forbidden $protected)
if [ -n "$bad" ]; then
  echo "FAIL: $track branch changed files it must NOT touch (vs $base):"; echo "$bad"; exit 1
fi
echo "OK: only allowed files changed vs $base. Changed files:"
git diff --name-only "$base"
