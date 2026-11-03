# Phase 2 Results

Status: rejected.

## Summary

Phase 2 tested a bucket-local bounded auction on top of second-strategy Phase 5.
The source candidate compiled and every acceptance run stayed safety-clean:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

However, performance failed the Phase 2 keep rule. Primary total dropped from
Phase 0 acceptance `2564` to `2475`, and the target dense workload
`fulfill_1000` dropped from `505` to `412`.

The implementation was reverted after validation. No Phase 2 scheduler source
changes should be used as the next base.

## Acceptance Results

Phase 0 acceptance baseline:

| Case | Phase 0 | Phase 2 | Delta | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze_1000 | 95 | 99 | +4 | 0 | 0 | 0 |
| room_1000 | 185 | 167 | -18 | 0 | 0 | 0 |
| random_1000 | 732 | 735 | +3 | 0 | 0 | 0 |
| bos_1000 | 360 | 371 | +11 | 0 | 0 | 0 |
| fulfill_1000 | 505 | 412 | -93 | 0 | 0 | 0 |
| orz_1000 | 366 | 364 | -2 | 0 | 0 | 0 |
| iron_1000 | 321 | 327 | +6 | 0 | 0 | 0 |
| Primary total | 2564 | 2475 | -89 | 0 | 0 | 0 |
| maze_1000_t250 | 98 | 97 | -1 | 0 | 0 | 0 |
| iron_500_t250 | 93 | 95 | +2 | 0 | 0 | 0 |

## Interpretation

The result disproves the initial Phase 2 hypothesis in this form. Sorting
current/adjacent bucket edges for all eligible agents improved `bos` and left
large-map guards clean, but it badly hurt dense warehouse throughput. That means
the problem is not simply "region-local greedy ordering is too weak"; the second
Phase 5 assignment order is doing useful pacing for `fulfill`.

Likely failure modes:

- all-agent local auction over-reserved good local work too early
- local edge sorting reduced the rolling greedy behavior that kept dense
  assignment flow moving
- the age bonus and edge cost were too weak to recover from the reservation
  shape
- building auction assignments before the per-agent loop changed task ownership
  globally within a tick, even though the auction itself was region-local

## Decision

Reject and revert source.

Next direction:

- do not continue broad all-agent bucket-local auction
- do not try to stabilize this candidate with small penalties
- preserve Phase 0/second Phase 5 code as the base
- if continuing fourth strategy, use a narrower Phase 3: instrumentation or a
  dense-mode micro-probe that changes only a small subset of free agents or only
  late fallback cases, with `fulfill_1000` checked first
