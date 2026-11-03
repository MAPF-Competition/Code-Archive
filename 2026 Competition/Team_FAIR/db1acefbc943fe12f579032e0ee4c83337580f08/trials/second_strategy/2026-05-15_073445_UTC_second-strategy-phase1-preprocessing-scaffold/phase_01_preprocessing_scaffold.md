# Phase 01 Preprocessing Scaffold

## Purpose

Phase 1 starts the second-strategy branch by adding static map preprocessing data without changing online task assignment behavior.

The scheduler should still behave like the Phase 3e safety baseline during `plan()`:

- sanitize the outgoing `proposed_schedule`
- preserve valid current/open assignments
- filter stale free agents and stale tasks
- assign free agents with the same nearest-task greedy rule
- return timeout-safe partial schedules

The new preprocessing data is intentionally unused by assignment scoring in this phase. Later phases can use it for region-local assignment, shadow traffic, and delay/wait heat.

## Preprocessed Data

`TaskScheduler::initialize()` now builds coarse region metadata:

- map dimensions
- traversable and obstacle counts
- traversable ratio
- cell-to-region mapping
- region grid dimensions and region centers
- per-region traversable count
- per-region obstacle count and obstacle density
- per-region free-neighbor degree average
- per-region bottleneck/doorway candidate count
- region adjacency lists

Region sizing is map-size-relative and does not depend on public map names.

## Behavior Contract

Phase 1 must not change scheduler output intentionally.

The preprocessing cache is private to `src/TaskScheduler.cpp` and does not modify:

- `SharedEnvironment`
- `task_pool`
- `curr_task_schedule`
- default planner state beyond the existing scheduler initialization call
- executor/system state

If any validation result changes materially from Phase 3e, treat it as a bug unless it is explained by preprocessing budget pressure.
