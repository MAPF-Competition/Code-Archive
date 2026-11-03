# Phase 03b: Selective Region Congestion Refinement

## Purpose

Phase 3b refines Phase 3 instead of moving to sparse/global greedy. Phase 3 was rule-safe, but the region penalty regressed both larger smoke/regression cases where it was active.

The suspected issue is that Phase 3 penalized a task's next-goal region without considering whether the candidate agent was already local to that region. That can discourage good nearby assignments.

## Baseline Preserved

Phase 3b keeps the Phase 1 and Phase 3 safety surface:

- persistent scheduler-owned free agent and free task sets
- preserved incoming `proposed_schedule`
- current/proposed assignments treated as reserved
- stale agents and invalid tasks filtered before assignment
- unopened tasks only
- valid partial schedule on timeout

The implementation still modifies only `src/TaskScheduler.cpp`.

## Selective Penalty

The cost remains nearest-task greedy with an optional capped region penalty:

```text
score = base_distance + min(raw_penalty, max(1, base_distance / 5))
```

Phase 3b changes when and how the raw penalty applies:

- same region: penalty is `0`
- adjacent region: penalty is multiplied by `0.5`
- non-adjacent overloaded region: full raw penalty
- regions at or below global average occupancy: penalty is `0`
- obstacle ratio contributes only when the task region is overloaded

This keeps local work from being punished simply because the destination region is busy.

## Activation

The congestion path only activates when the runtime state is large enough and at least one region is above global average occupancy:

```text
num_agents >= 200
and free_agents >= 16
and available_tasks >= 32
and has_overloaded_region
```

This is based only on runtime structural features. It does not use map names, domain names, or public instance IDs.

## Anti-Overfit Constraints

Phase 3b intentionally avoids:

- tuning weights to the four public example scores
- branching on `maze`, `room`, `random`, `city`, or `bos`
- changing planner, executor, simulator, task manager, or shared environment state
- moving to heap/global assignment before the conservative congestion layer is stable

## Expected Effect

The expected effect is to preserve the safety of Phase 3 while reducing false-positive congestion penalties for local assignments. If this does not recover the larger cases, the congestion idea should remain `modify` and the next step should either disable it behind a stricter trigger or pursue a different structural signal.
