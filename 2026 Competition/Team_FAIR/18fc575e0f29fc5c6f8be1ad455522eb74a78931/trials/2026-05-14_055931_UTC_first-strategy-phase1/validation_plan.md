# Validation Plan

## Repository State

- Repo root: `/server/start-kit`
- Base branch: `main`
- Base commit: `890efaa`
- Strategy branch: `first_startegy`
- Trial timestamp: `2026-05-14_055931_UTC`

## Rule Safety

This trial targets the Task Scheduling Track only.

Allowed implementation scope:

- Prefer `src/TaskScheduler.cpp`.
- Use `inc/TaskScheduler.h` only if persistent scheduler-owned state is required.

Do not modify protected planner, executor, simulator, evaluation, task manager, input/output, shared environment, or default planner files.

Do not mutate `SharedEnvironment`, `task_pool`, `curr_states`, `system_states`, `goal_locations`, or any default component data to steer behavior indirectly. The scheduler should only return a valid `proposed_schedule`.

Validity requirements:

- Keep already opened tasks assigned to their current agent.
- Do not assign the same task to multiple agents.
- Do not assign completed, unrevealed, or missing tasks.
- Return a full schedule vector with one entry per agent.
- If time is nearly exhausted, return the valid partial schedule built so far.

## Phase 1 Scope

Phase 1 implements a safe deterministic scheduler only.

Included:

- Start from `env->curr_task_schedule`.
- Preserve opened tasks.
- Assign only currently free agents.
- Build deterministic ordered lists of free agents and available tasks.
- Use the same distance objective as the default scheduler.
- Add guardrails for duplicate tasks and invalid schedule candidates.
- Add timeout checks.

Excluded:

- Heap-based global greedy.
- Top-K candidate sparse matching.
- Congestion-aware cost.
- Delay/wait heatmap.
- Flow-based assignment.
- Map-specific offline tuning.

## Benchmarks

All baseline and phase runs use the same simulation horizon and output detail:

```bash
-s 1000 --outputScreen 3
```

Smoke cases:

- `example_problems/maze.domain/maze-example_40.json`
- `example_problems/room.domain/room-example_150.json`

Medium cases:

- `example_problems/random.domain/random-example_400.json`
- `example_problems/city.domain/bos-example_600.json`

Metrics:

- `numTaskFinished`
- `numScheduleErrors`
- `numPlannerErrors`
- `numEntryTimeouts`
- `sumOfCost`
- run success/failure

## Acceptance Criteria

- Build succeeds.
- All smoke and medium benchmark commands complete.
- `numScheduleErrors == 0` for all runs.
- `numEntryTimeouts` does not increase versus baseline.
- `numPlannerErrors` does not increase versus baseline.
- `numTaskFinished` should not materially regress. Phase 1 can be kept without improvement if it creates a deterministic, rule-safe base for Phase 2.

## Decision Rule

- `keep`: all acceptance criteria pass.
- `modify`: safety passes, but one or more cases show meaningful throughput regression.
- `rollback`: schedule errors, planner errors, entry timeouts, or invalid behavior appear.
