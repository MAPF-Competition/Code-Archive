# Phase 02 Region-Local Assignment

## Purpose

Phase 2 connects the Phase 1 coarse region scaffold to online task assignment.

The goal is conservative locality, not a new scoring function:

- prefer tasks whose next goal is in the agent's current region
- then consider adjacent-region tasks
- then fall back to the existing global nearest-task greedy scan

Inside every candidate set, task choice still uses `estimate_task_distance()`.

## Assignment Flow

The scheduler keeps the Phase 3e safety path:

- sanitize `proposed_schedule`
- build `reserved_tasks` from sanitized schedules
- filter stale free agents and stale free tasks
- reject missing, finished, opened, assigned, or reserved tasks
- return a valid partial schedule on timeout

Phase 2 adds a region bucket after `available_tasks` is built:

1. Put each available task into a bucket based on the region of `task.locations[task.idx_next_loc]`.
2. For each free agent, look up the agent's current region.
3. Scan the local region bucket first.
4. If no local assignment is found, scan adjacent region buckets.
5. If still unassigned, scan the full `available_tasks` list as a global fallback.

If preprocessing is incomplete or a region lookup is invalid, the scheduler skips the region path and uses the global fallback.

For short communication budgets (`time_limit < 500ms`), the scheduler also skips region buckets and uses the Phase 3e global greedy path. This keeps the new locality logic out of the highest timing-risk profile.

## Safety Constraints

Phase 2 does not:

- use public map names
- change public scheduler APIs
- modify `SharedEnvironment`, planner state, executor state, or system state
- assign tasks without the existing reserved/finished/open/assigned checks

The region signal only changes candidate order. It does not override the final distance-based choice within a candidate set.

## Expected Effect

This phase may reduce unnecessary long-range pulls and global scans on larger maps.

Small maps can regress if locality is too strict, so this implementation always falls back to the Phase 3e global greedy behavior when local and adjacent buckets cannot assign a task.
