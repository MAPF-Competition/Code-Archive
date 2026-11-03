# Final Result

## Summary

Phase 1 created a trial branch and reproducible experiment record, then implemented scheduler guardrails in `src/TaskScheduler.cpp`.

The final code passed safety checks on all selected smoke and medium benchmarks:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput was mixed:

| problem | baseline | phase 1 | delta |
|---|---:|---:|---:|
| maze-example_40 | 98 | 93 | -5 |
| room-example_150 | 162 | 152 | -10 |
| random-example_400 | 657 | 689 | +32 |
| bos-example_600 | 308 | 312 | +4 |
| total | 1225 | 1246 | +21 |

## Decision

`modify`.

This phase is useful as an experiment protocol and safety base, but not enough as a final scoring strategy. It improves total throughput on the selected set, but small-domain regressions are real and should be addressed before treating the branch as a candidate submission.

## Key Lesson

Changing assignment order is not a harmless cleanup. Ascending and fixed-hash deterministic order variants caused domain-specific regressions. Future phases should treat ordering as an algorithmic parameter, not merely an implementation detail.

## Recommended Next Step

Proceed to Phase 2 on a new commit or branch from this trial:

- heap-based sparse global greedy
- top-K candidate control
- compare against both default baseline and Phase 1
- include fallback behavior for small maps if regressions persist

