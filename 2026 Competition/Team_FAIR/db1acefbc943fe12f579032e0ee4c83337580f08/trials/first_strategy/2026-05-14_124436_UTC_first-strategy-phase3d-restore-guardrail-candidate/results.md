# Phase 03d Results

## Summary

Phase 3d restores the Phase 1 guardrail-only scheduler candidate.

The restored candidate passed all selected smoke/regression benchmarks with clean safety counters:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput was the best recorded total in this branch so far on the selected set.

## Build

Passed.

```bash
./compile.sh
```

## Benchmark Commands

All benchmark runs use:

```bash
-s 1000 --outputScreen 3
```

Cases:

- `example_problems/maze.domain/maze-example_40.json`
- `example_problems/room.domain/room-example_150.json`
- `example_problems/random.domain/random-example_400.json`
- `example_problems/city.domain/bos-example_600.json`

## Metrics

| problem | baseline | phase 1 | phase 3c | phase 3d | phase 3d vs phase 1 | phase 3d vs phase 3c | schedule errors | planner errors | entry timeouts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 93 | 93 | 98 | +5 | +5 | 0 | 0 | 0 |
| room-example_150 | 162 | 152 | 147 | 155 | +3 | +8 | 0 | 0 | 0 |
| random-example_400 | 657 | 689 | 694 | 687 | -2 | -7 | 0 | 0 | 0 |
| bos-example_600 | 308 | 312 | 309 | 315 | +3 | +6 | 0 | 0 | 0 |
| total | 1225 | 1246 | 1243 | 1255 | +9 | +12 | 0 target | 0 target | 0 target |

## Decision

`keep`.

Phase 3d is the current submission candidate. It keeps the Phase 1 guardrails, removes the mixed congestion signal, and improves the selected total versus all previous recorded phases.

## Analysis

The guardrail-only candidate is stronger than expected in this rerun:

- It improves three of four cases versus the recorded Phase 1 results.
- It trails Phase 3c on `random-example_400`, but improves `maze`, `room`, and `city`.
- It avoids the interpretability risk of carrying a congestion penalty that helped one large case while hurting another.

This does not prove hidden performance, but it is the cleanest candidate currently available:

- simple scheduler surface
- no map-name branching
- no public-score-tuned parameter
- no congestion heuristic with mixed domain behavior
- clean safety counters

Phase 4a should now be tested as a separate commit on top of this candidate. If Phase 4a does not improve the selected regression profile, the branch should keep Phase 3d as the submission candidate.
