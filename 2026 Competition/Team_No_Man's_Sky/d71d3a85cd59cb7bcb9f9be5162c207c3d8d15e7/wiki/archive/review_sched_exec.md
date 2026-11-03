# Archive Synthesis: Scheduler Executor Review

## Raw Source

- `REVIEW_sched_exec.md`

## Status

Historical consensus review for scheduler/executor/bos/rand-A. Still useful as
backlog triage.

## Key Claims

- `MULTI_GREEDY` and `CONGESTION_GREEDY` were considered implemented but
  under-tested.
- On large warehouse instances, TOPK/Hungarian differences could collapse to
  source-weight differences because both fall back to heap mode.
- `PRIORITY_TPG` `chain_bonus` and `random_tie_break` had not been independently
  swept in the reviewed context.
- rand-A regression was attributed mainly to planner/default-stack changes, not
  to `PRIORITY_TPG` alone.

## Current Caveats

Current defaults and code may have moved. Recheck `kDefaults.scheduler` and
`kDefaults.executor` before using the exact sweep priorities.

## Maintained Links

- [scheduler/assignment.md](../scheduler/assignment.md)
- [executor/dispatch.md](../executor/dispatch.md)
- [archive/schedulers_deep.md](schedulers_deep.md)
- [archive/priority_tpg_deep.md](priority_tpg_deep.md)

## Next Check

Create paired scheduler/executor sweep pages before running new remote
benchmarks.
