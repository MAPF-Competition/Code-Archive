# Phase 04a Results

## Summary

Phase 4a adds delay-aware scarce-task deferral on top of the Phase 3d guardrail candidate.

The scheduler passed all selected smoke/regression benchmarks with clean safety counters:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput did not beat Phase 3d. The delayed-agent deferral helped `room`, held `maze` and `random` even, but regressed `city`.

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

| problem | baseline | phase 1 | phase 3d | phase 4a | phase 4a vs phase 3d | schedule errors | planner errors | entry timeouts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 93 | 98 | 98 | 0 | 0 | 0 | 0 |
| room-example_150 | 162 | 152 | 155 | 157 | +2 | 0 | 0 | 0 |
| random-example_400 | 657 | 689 | 687 | 687 | 0 | 0 | 0 | 0 |
| bos-example_600 | 308 | 312 | 315 | 306 | -9 | 0 | 0 | 0 |
| total | 1225 | 1246 | 1255 | 1248 | -7 | 0 target | 0 target | 0 target |

## Decision

`modify`.

Phase 4a is safe, but it is not the current submission candidate. The city regression is larger than the gains elsewhere, so the branch should restore the Phase 3d guardrail candidate after recording this trial.

## Analysis

What worked:

- Safety counters stayed clean.
- `maze-example_40` and `random-example_400` matched Phase 3d.
- `room-example_150` improved by 2 tasks.

What did not work:

- `bos-example_600` dropped by 9 tasks.
- Total throughput is 7 below Phase 3d.

Interpretation:

The simple delayed-agent deferral is too blunt. In task-scarce moments it can leave delayed agents unassigned even when assigning them would still be better for downstream throughput. The rule may need a second-pass fallback or a delay-aware tie-break rather than a hard skip.

Final candidate:

- Keep Phase 3d as the current submission candidate.
- Do not carry Phase 4a code in the branch head after this trial.

Decision rule:

- `rollback`: schedule/planner/entry timeout error appears
- `modify`: safety passes but total or worst-case regression is worse than Phase 3d
- `keep`: error-free, total is at least Phase 3d, and at least three domains avoid meaningful regression
