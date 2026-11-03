# Changed Files

## `src/TaskScheduler.cpp`

Added a strict overload gate to the Phase 3b congestion penalty.

Key changes:

- adds `region_strictly_overloaded`
- changes `has_overloaded_region` to use the strict overload condition
- requires region occupancy to be at least `1.5 * global_occupancy`
- also requires region agent count to exceed expected count by at least 2 agents
- computes overload penalty only above the strict threshold
- preserves same-region zero penalty and adjacent-region half penalty

No planner, executor, simulator, task manager, input/output, or default planner files were modified.

## `trials/2026-05-14_122929_UTC_first-strategy-phase3c-strict-overload/phase_03c_algorithm_overview.md`

Documents the strict overload gate and why this phase remains before sparse/global greedy.

## `trials/2026-05-14_122929_UTC_first-strategy-phase3c-strict-overload/results.md`

Records build and benchmark results.

## `trials/2026-05-14_122929_UTC_first-strategy-phase3c-strict-overload/outputs/.gitignore`

Keeps raw benchmark outputs and logs out of git.
