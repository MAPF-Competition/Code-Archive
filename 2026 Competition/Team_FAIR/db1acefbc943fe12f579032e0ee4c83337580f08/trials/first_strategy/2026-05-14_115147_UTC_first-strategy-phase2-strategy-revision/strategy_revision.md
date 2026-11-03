# Phase 02: Strategy Revision and Anti-Overfit Protocol

## Purpose

Phase 2 intentionally does not change scheduler code. The purpose is to correct the strategy after Phase 1 showed that assignment ordering is performance-sensitive and public example scores can be misleading.

The previous measurement-only plan is rejected as a main development step. Measuring the four public examples can help debugging, but it is not a reliable basis for algorithm selection because competition evaluation uses hidden/main/test instances and live leaderboard scoring.

## Decision

`revise-strategy`.

Use public examples as smoke/regression tests only, not as a training set.

## What Changed

The strategy now prioritizes:

- rule-safe scheduling through the official `proposed_schedule` API
- structural runtime features instead of map/domain names
- worst-case regression control instead of public total-score chasing
- conservative scheduler changes before global heap matching
- explicit separation between stable mainline changes and advanced experimental branches

The strategy now rejects:

- tuning thresholds to the four public example scores
- branching on public domain or map names
- adopting an algorithm because it improves only the selected local total
- treating assignment-order changes as harmless implementation cleanup

## Phase 1 Lessons Incorporated

Phase 1 remains useful as a safety base:

- all selected runs had zero schedule errors, planner errors, and entry timeouts
- stale free agents/tasks are filtered
- opened tasks and reserved assignments are preserved
- valid partial schedules are returned when time is tight

Phase 1 is not a final scoring strategy:

- `maze-example_40`: -5 tasks vs baseline
- `room-example_150`: -10 tasks vs baseline
- `random-example_400`: +32 tasks vs baseline
- `bos-example_600`: +4 tasks vs baseline

The main lesson is that ordering changes are algorithmic. Any Phase 3 change must either preserve baseline-like ordering or explicitly justify and test the ordering policy.

## Anti-Overfit Validation Policy

Public benchmark use is limited to:

- build verification
- schedule/planner/timeout error checks
- gross regression detection
- cross-domain direction checks

Public benchmark use is not allowed for:

- parameter fitting to exact task counts
- domain-name special casing
- accepting a change solely because the four-case total improves
- hiding a small-domain regression behind a large-domain gain

Accept a future scheduler change only if:

- every public example keeps `numScheduleErrors == 0`
- every public example keeps `numPlannerErrors == 0`
- every public example keeps `numEntryTimeouts == 0`
- at least three domains avoid meaningful regression
- worst-case regression does not grow beyond Phase 1 without a strong structural reason
- the algorithm relies on hidden-generalizable features

## Revised Next Step

Phase 3 should be a conservative structural improvement:

- keep Phase 1 guardrails
- minimize assignment order disruption
- avoid map/domain-name branches
- use scale-normalized runtime features such as agent count, free-agent/task ratio, traversable ratio, local obstacle density, and region occupancy
- add only a small congestion-aware cost before attempting sparse global greedy

Sparse global greedy, delay heatmaps, and flow-based assignment remain viable, but they should be separate phases after the conservative mainline is stable.
