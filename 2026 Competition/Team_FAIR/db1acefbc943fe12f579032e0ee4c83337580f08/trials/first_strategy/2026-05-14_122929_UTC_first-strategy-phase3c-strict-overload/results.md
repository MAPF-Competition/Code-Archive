# Phase 03c Results

## Summary

Phase 3c gates the Phase 3b congestion penalty on strict overload.

The scheduler passed all safety checks on the selected smoke/regression benchmarks:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

The strict gate improved both large cases versus Phase 3b, including the best `random-example_400` result in this branch so far. The total still did not reach the recorded Phase 1 total because the small fallback cases were lower in this run.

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

| problem | baseline | phase 1 | phase 3 | phase 3b | phase 3c | phase 3c vs phase 1 | phase 3c vs phase 3b | schedule errors | planner errors | entry timeouts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 93 | 97 | 93 | 93 | 0 | 0 | 0 | 0 | 0 |
| room-example_150 | 162 | 152 | 155 | 150 | 147 | -5 | -3 | 0 | 0 | 0 |
| random-example_400 | 657 | 689 | 681 | 691 | 694 | +5 | +3 | 0 | 0 | 0 |
| bos-example_600 | 308 | 312 | 309 | 307 | 309 | -3 | +2 | 0 | 0 | 0 |
| total | 1225 | 1246 | 1242 | 1241 | 1243 | -3 | +2 | 0 | 0 | 0 |

## Decision

`modify`.

Phase 3c is safe and improves the active congestion cases versus Phase 3b, but it still misses the keep criterion because total throughput is 3 below Phase 1.

## Analysis

What worked:

- Safety remained clean across all selected benchmarks.
- `random-example_400` improved to 694, better than Phase 1, Phase 3, and Phase 3b.
- `bos-example_600` recovered from Phase 3b's 307 to 309, matching Phase 3 and narrowing the gap to Phase 1.
- The strict overload gate is better than the Phase 3b average-above-average trigger for the larger cases.

What did not work:

- `room-example_150` was 147 in this run, below Phase 1 and Phase 3b. The congestion path is disabled for this small case, so this is likely run-level variability rather than a direct effect of the strict gate.
- The total remains below Phase 1.

Interpretation:

For the large active cases, Phase 3c is the best congestion variant so far. It preserves the `random` gain and reduces the `city` harm seen in Phase 3b. However, because the selected four-case total is still below Phase 1, this should remain `modify` rather than `keep`.

Recommended next step:

- Keep the strict overload gate as the best congestion formulation so far.
- Do not move to sparse/global greedy solely from this result.
- Either rerun the smoke/regression set to estimate run variability, or create Phase 3d with a non-congestion structural signal.

Decision rule:

- `rollback`: schedule/planner/entry timeout error appears
- `modify`: safety passes but Phase 1 comparison or Phase 3b comparison does not support keeping the change
- `keep`: error-free, total is at least Phase 1, `random >= 691`, `city >= 307`, and worst-case regression is within `max(5 tasks, 2%)` of Phase 1
