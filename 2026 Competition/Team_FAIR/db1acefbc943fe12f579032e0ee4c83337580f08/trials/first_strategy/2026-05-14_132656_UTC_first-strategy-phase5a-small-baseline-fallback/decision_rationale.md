# Phase 5a Decision Rationale

## Starting Point

The current branch candidate before this trial was Phase 3d: guardrail-only nearest-task greedy.

The remaining ideas in `first_strategy.md` were reviewed after Phase 4b:

| Idea | Status before Phase 5a |
| --- | --- |
| Conservative congestion cost | Already tested in Phase 3/3b/3c with mixed results |
| Sparse global greedy | Tested in Phase 4b and rejected |
| Simple delayed-agent deferral | Tested in Phase 4a and rejected |
| Flow-based assignment | Still plausible but too large and risky for the current branch |
| Small/low-contention baseline behavior | Still untested as a focused trial |

## Why Phase 5a

Phase 3d was the best recorded candidate, but the strategy document still called out that small or low-contention situations should stay close to the baseline scheduler. Phase 5a therefore tested whether small/medium instances could use baseline-like assignment behavior while large instances kept Phase 3d.

The intended benefit was to recover small/medium behavior without changing the stronger large-instance Phase 3d path.

## What Was Learned

Calling `DefaultPlanner::schedule_plan` directly from the custom scheduler is not safe enough for this branch.

The default scheduler owns persistent internal `free_agents` and `free_tasks` sets that are not exposed to `TaskScheduler.cpp`. A post-call sanitizer can clean `proposed_schedule`, but it cannot remove stale task ids from the default scheduler's internal sets. In long runs this allowed already-finished tasks to be proposed again.

The result is a rule-safety failure, not merely a scoring regression.

## Decision

Phase 5a is rejected and the branch should restore Phase 3d as the current submission candidate.

This closes the direct baseline-fallback path. A future small-instance trial would need to reimplement the relevant baseline behavior inside the guarded scheduler state rather than call `DefaultPlanner::schedule_plan`.
