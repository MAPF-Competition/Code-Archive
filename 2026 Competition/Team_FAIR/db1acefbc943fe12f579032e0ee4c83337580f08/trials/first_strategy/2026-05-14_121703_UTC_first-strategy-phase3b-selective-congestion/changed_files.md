# Changed Files

## `src/TaskScheduler.cpp`

Refined the Phase 3 region congestion penalty.

Key changes:

- passes `agent_id` into the region penalty function
- removes the penalty when the agent is already in the task next-goal region
- halves the penalty for adjacent regions
- applies occupancy and obstacle penalties only when the task region is above global average occupancy
- disables the congestion path unless at least one region is overloaded

No planner, executor, simulator, task manager, input/output, or default planner files were modified.

## `trials/2026-05-14_121703_UTC_first-strategy-phase3b-selective-congestion/phase_03b_algorithm_overview.md`

Documents the selective congestion refinement and why Phase 3b stays before sparse/global greedy.

## `trials/2026-05-14_121703_UTC_first-strategy-phase3b-selective-congestion/results.md`

Records build and benchmark results.

## `trials/2026-05-14_121703_UTC_first-strategy-phase3b-selective-congestion/outputs/.gitignore`

Keeps raw benchmark outputs and logs out of git.
