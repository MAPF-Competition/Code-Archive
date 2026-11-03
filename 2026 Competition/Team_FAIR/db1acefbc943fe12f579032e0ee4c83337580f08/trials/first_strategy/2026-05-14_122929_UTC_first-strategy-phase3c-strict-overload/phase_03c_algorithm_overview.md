# Phase 03c: Strict Overload Congestion Gate

## Purpose

Phase 3c keeps the Phase 3b local-agent-aware congestion penalty, but makes activation stricter. Phase 3b recovered `random-example_400`, yet `city` regressed further. That suggests the congestion signal can help, but only when the destination region is clearly overloaded.

The goal is to reduce false positives by using congestion only under stronger evidence.

## Baseline Preserved

Phase 3c keeps the existing safety surface:

- persistent scheduler-owned free agent and free task sets
- preserved incoming `proposed_schedule`
- current/proposed assignments treated as reserved
- stale agents and invalid tasks filtered before assignment
- unopened tasks only
- valid partial schedule on timeout

The implementation still modifies only `src/TaskScheduler.cpp`.

## Strict Overload Gate

Phase 3b considered a region overloaded when its occupancy was above global average. Phase 3c requires a stronger condition:

```text
expected_agents = global_occupancy * region_free_cells

strictly_overloaded if:
  region_occupancy >= global_occupancy * 1.5
  and region_agent_count >= expected_agents + 2
```

The global congestion path activates only if at least one region passes this strict gate.

## Penalty

The same/adjacent-region logic remains:

- same region: penalty `0`
- adjacent region: penalty multiplied by `0.5`
- non-adjacent strict-overload region: full raw penalty

The penalty now uses only the amount above the stricter threshold:

```text
overload = region_occupancy - global_occupancy * 1.5
score = base_distance + min(raw_penalty, max(1, base_distance / 5))
```

Obstacle and delayed-agent terms are included only after the strict overload gate passes.

## Anti-Overfit Constraints

Phase 3c intentionally avoids:

- tuning weights to the four public example scores
- branching on public map/domain names
- changing planner, executor, simulator, task manager, or shared environment state
- moving to sparse/global assignment before the congestion signal is stable

## Expected Effect

Expected behavior:

- keep Phase 3b's `random` recovery if overload is real
- reduce `city` harm by ignoring mild average-above-average congestion
- otherwise fall back toward the Phase 1/3b nearest-greedy behavior
