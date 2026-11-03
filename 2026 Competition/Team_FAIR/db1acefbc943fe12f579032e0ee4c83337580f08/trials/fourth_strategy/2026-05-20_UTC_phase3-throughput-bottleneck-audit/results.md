# Phase 3 Results

Status: complete.

## Summary

Phase 3 added diagnostics-only instrumentation and used it to audit the Phase 2
failure. Normal acceptance behavior stayed safety-clean:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Best-supported hypothesis: **pacing / dispatch coverage**.

`fulfill` leaves very large numbers of free agents unassigned during early
scheduler calls even though it is not hard-failing. In `fulfill_1000`, the
diagnostic run made only `2939` assignments across `31573` free-agent
opportunities, a `9.3%` assignment rate. The first calls assign only `3`, `3`,
`4`, `1`, and `2` agents while roughly `2500` agents are free.

This is not primarily a planner-error problem: all hard-fail fields stay zero.
It is also not a pure wall-clock hard timeout: calls are expensive, but no entry
timeout occurs. The issue is that the current bounded scan/region-flow logic
does not dispatch enough agents quickly on dense warehouse-like starts.

## Normal Acceptance Sanity

| Case | Phase 0 Acceptance | Phase 3 Normal | Delta | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| fulfill_1000 | 505 | 549 | +44 | 0 | 0 | 0 |
| bos_1000 | 360 | 363 | +3 | 0 | 0 | 0 |
| orz_1000 | 366 | 363 | -3 | 0 | 0 | 0 |

## Diagnostic Summary

| Case | Tasks | Avg elapsed ms | Avg free agents | Avg available tasks | Avg assignments | Local % | Adjacent % | Global % | Avg local bucket | Avg shadow concentration | Interpretation |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| fulfill_1000 | 468 | 67.7 | 312.6 | 1562.6 | 29.1 | 36.5 | 46.0 | 17.5 | 7.4 | 0.156 | dispatch backlog |
| fulfill_500 | 2 | 120.7 | 620.8 | 1870.8 | 49.0 | 40.2 | 44.0 | 15.8 | 10.2 | 0.024 | severe early backlog |
| bos_1000 | 359 | 42.5 | 39.4 | 339.4 | 9.5 | 91.7 | 8.3 | 0.0 | 4.6 | 0.363 | mild backlog, local-heavy |
| room_1000 | 185 | 1.5 | 3.3 | 78.3 | 3.3 | 63.0 | 31.3 | 5.7 | 0.9 | 0.511 | clears free agents |
| random_1000 | 733 | 5.0 | 11.1 | 211.1 | 11.1 | 82.3 | 17.5 | 0.3 | 3.1 | 0.211 | clears free agents |

Additional diagnostic signals:

| Case | Active rows | Assignment/free ratio | Rows with backlog | Rows using global fallback |
| --- | ---: | ---: | ---: | ---: |
| fulfill_1000 | 56 | 0.793 | 12 | 44 |
| fulfill_500 | 13 | 0.092 | 12 | 8 |
| bos_1000 | 92 | 0.942 | 6 | 0 |
| random_1000 | 96 | 1.000 | 0 | 2 |
| room_1000 | 82 | 1.000 | 0 | 15 |

## Interpretation

The bottleneck is not "auction is missing" and not simply "locality penalty is
wrong." The stronger explanation is that dense starts need a high-throughput
dispatch phase. Second Phase 5's region-flow logic eventually works, but its
bounded scan profile leaves thousands of agents free for many early scheduler
calls on `fulfill`.

This explains Phase 2:

- all-agent bucket-local auction changed pacing and hurt `fulfill`
- but broad auction was solving the wrong problem
- the real issue is initial dispatch coverage under dense starts, not global
matching optimality

The shadow counterfactual is consistent with this: on `fulfill`, sampled
shadow choices are usually different from greedy and have a positive distance
delta, while `random` and `room` clear free agents without backlog. Auction-like
selection is therefore not a clear dense-workload fix.

## Decision

Proceed to a narrow Phase 4 dispatch-coverage probe, not another auction phase.

Phase 4 should:

- keep second Phase 5 source as the base
- target only dense early backlog conditions
- preserve existing local/adjacent/global fallback order
- avoid global auction and broad all-agent pre-reservation
- test `fulfill_500` first because it exposes early dispatch failure fastest

Candidate direction:

- add an emergency dense-start fill path only when free-agent backlog is very
  high and assignment coverage is low
- use cheap region-local or adjacent scans only
- cap per-call work tightly
- stop immediately if `fulfill_500` or `fulfill_1000` regresses
