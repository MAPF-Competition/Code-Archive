# Phase 03 Results

## Summary

Phase 3 implements Conservative Region Congestion Greedy in `src/TaskScheduler.cpp`.

The scheduler passed all safety checks on the selected smoke/regression benchmarks:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput was mixed. Phase 3 improved the two small fallback cases versus the recorded Phase 1 numbers, but slightly regressed the two larger cases where the region congestion penalty was active.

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

| problem | baseline | phase 1 | phase 3 | phase 3 vs phase 1 | schedule errors | planner errors | entry timeouts |
|---|---:|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 93 | 97 | +4 | 0 | 0 | 0 |
| room-example_150 | 162 | 152 | 155 | +3 | 0 | 0 | 0 |
| random-example_400 | 657 | 689 | 681 | -8 | 0 | 0 | 0 |
| bos-example_600 | 308 | 312 | 309 | -3 | 0 | 0 | 0 |
| total | 1225 | 1246 | 1242 | -4 | 0 | 0 | 0 |

## Decision

`modify`.

Phase 3 is rule-safe, but not a clear scoring improvement over Phase 1. The total is 4 tasks below Phase 1, and the two cases where the congestion penalty was active both regressed slightly.

The regression is small enough that the idea should not be rolled back as unsafe, but it should not be treated as the current best submission strategy. The next iteration should make the region penalty more selective or move it behind a stricter runtime trigger.

## Analysis

The fallback policy worked as intended for the small cases:

- `maze-example_40` and `room-example_150` do not activate the region penalty because `num_agents < 200`.
- Their scores improved versus the recorded Phase 1 runs, but this should be treated as run-level variability rather than proof that Phase 3 improved small maps.

The active congestion penalty did not improve the larger cases:

- `random-example_400`: -8 versus Phase 1
- `bos-example_600`: -3 versus Phase 1

This suggests the penalty is directionally plausible but too blunt. It penalizes a task's next-goal region based on current occupancy, delayed occupancy, and obstacle ratio, but it does not know whether the selected agent is already near or inside that region. That can accidentally discourage good local assignments.

The next change should be conservative:

- keep the safety guardrails
- keep the no-map-name anti-overfit rule
- either reduce the penalty trigger to higher contention only
- or make the penalty relative to the agent's current region so nearby local work is not punished unnecessarily

Decision rule:

- `rollback`: schedule/planner/entry timeout error appears
- `modify`: safety passes but total or worst-case regression misses the target
- `keep`: error-free, total is at least Phase 1, at least three domains avoid meaningful regression, and no case is worse than Phase 1 by more than `max(5 tasks, 2%)`
