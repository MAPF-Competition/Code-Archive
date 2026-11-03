# Changed Files

## `src/TaskScheduler.cpp`

Added Conservative Region Congestion Greedy.

Key changes:

- keeps the Phase 1 guardrail scheduler flow
- adds a coarse region cache derived from map size, team size, and obstacle layout
- computes current region load from agent locations and delay states
- adds a capped congestion penalty to task distance score in larger runtime situations
- falls back to Phase 1 behavior for small or low-contention situations

No planner, executor, simulator, task manager, input/output, or default planner files were modified.

## `trials/2026-05-14_120143_UTC_first-strategy-phase3-conservative-congestion/phase_03_algorithm_overview.md`

Documents the Phase 3 algorithm, fallback behavior, cost function, and anti-overfit constraints.

## `trials/2026-05-14_120143_UTC_first-strategy-phase3-conservative-congestion/results.md`

Records build and benchmark results.

## `trials/2026-05-14_120143_UTC_first-strategy-phase3-conservative-congestion/outputs/.gitignore`

Keeps raw benchmark outputs and logs out of git.
