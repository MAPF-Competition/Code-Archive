# Phase 03b Results

## Summary

Phase 3b refines the Phase 3 region congestion penalty by making it local-agent aware and overload-only.

The scheduler passed all safety checks on the selected smoke/regression benchmarks:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

The selective penalty recovered `random-example_400` versus both Phase 1 and Phase 3, but it did not improve the overall result. `city` regressed further versus Phase 3, and the small fallback cases were below the latest Phase 3 run.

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

| problem | baseline | phase 1 | phase 3 | phase 3b | phase 3b vs phase 1 | phase 3b vs phase 3 | schedule errors | planner errors | entry timeouts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 93 | 97 | 93 | 0 | -4 | 0 | 0 | 0 |
| room-example_150 | 162 | 152 | 155 | 150 | -2 | -5 | 0 | 0 | 0 |
| random-example_400 | 657 | 689 | 681 | 691 | +2 | +10 | 0 | 0 | 0 |
| bos-example_600 | 308 | 312 | 309 | 307 | -5 | -2 | 0 | 0 | 0 |
| total | 1225 | 1246 | 1242 | 1241 | -5 | -1 | 0 | 0 | 0 |

## Decision

`modify`.

Phase 3b is safe, and the local-agent-aware penalty fixed the main `random` regression from Phase 3. It is still not strong enough to keep as the current best candidate because total throughput is 5 below Phase 1 and 1 below Phase 3, and `city` moved in the wrong direction.

## Analysis

What worked:

- All safety counters stayed clean.
- `random-example_400` improved from Phase 3's 681 to 691.
- The same/adjacent-region discount appears useful for avoiding false-positive congestion penalties in open/random layouts.

What did not work:

- `bos-example_600` dropped from Phase 3's 309 to 307 and remains below Phase 1's 312.
- Small fallback cases did not preserve the previous Phase 3 run values. Because the congestion path is disabled there, this should be treated as run-level variability rather than a direct effect of Phase 3b.
- The total result is still below Phase 1.

Interpretation:

The congestion signal is not obviously wrong, but it is not yet robust enough to be the mainline scoring strategy. The next change should either disable congestion for city-like narrow maps unless the overload signal is much stronger, or move to a different structural improvement that does not rely on coarse destination-region occupancy.

Recommended next step:

- Do not move to sparse/global greedy yet.
- Try a stricter congestion trigger, such as requiring task-region occupancy to exceed global occupancy by a margin rather than merely being above average.
- Keep the local-agent discount because it helped recover `random`.

Decision rule:

- `rollback`: schedule/planner/entry timeout error appears
- `modify`: safety passes but Phase 1/3 comparison does not support keeping the change
- `keep`: error-free, total is at least Phase 1, `random` and `city` are not worse than Phase 3, and worst-case regression is within `max(5 tasks, 2%)` of Phase 1
