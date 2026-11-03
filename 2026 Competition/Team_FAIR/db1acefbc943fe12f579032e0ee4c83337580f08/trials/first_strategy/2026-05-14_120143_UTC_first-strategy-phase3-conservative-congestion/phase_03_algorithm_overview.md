# Phase 03: Conservative Region Congestion Greedy

## Purpose

Phase 3 is the first code change after the anti-overfit strategy revision. It deliberately avoids heap/global greedy and instead makes a conservative structural change to the Phase 1 scheduler.

The goal is to keep the nearest-task greedy surface mostly intact while discouraging assignments that send more agents toward already crowded or narrow regions.

## Baseline Preserved From Phase 1

The scheduler still:

- keeps persistent scheduler-owned free agent and free task sets
- preserves incoming `proposed_schedule`
- treats current and proposed assignments as reserved
- removes stale agents and invalid tasks before assignment
- assigns only unopened tasks
- returns a valid partial schedule if the scheduler time budget is exhausted

The implementation still modifies only `src/TaskScheduler.cpp`.

## New Runtime Features

Phase 3 adds a coarse region model computed from `SharedEnvironment`:

- `env->rows`, `env->cols`, and `env->map`
- current agent locations from `env->curr_states`
- current delay state from `State.delay.inDelay`

The region side length is derived from map area and team size:

```text
region_side = clamp(sqrt(map_area * 8 / num_agents), 8, 32)
```

This avoids map-name and domain-name branching. Public example names are not used.

## Cost Function

Phase 1 used only:

```text
score = remaining_task_distance(agent, task)
```

Phase 3 uses the same distance as the base score, then adds a small region penalty only when the active problem is large enough:

```text
score = base_distance + min(region_penalty, max(1, base_distance / 5))
```

The raw region penalty is based on:

- agents currently in the task's next-goal region
- delayed agents currently in that region
- obstacle ratio of the region
- free cell count of the region

The cap keeps the penalty conservative. Distance remains the dominant signal.

## Fallback

For small or low-contention situations, Phase 3 falls back to Phase 1 behavior:

```text
num_agents < 200
or free_agents < 16
or available_tasks < 32
```

This is based on runtime scale, not domain names or public instance IDs.

## Anti-Overfit Rules

This algorithm intentionally avoids:

- branching on `maze`, `room`, `random`, `city`, or `bos`
- parameter fitting to the four public example scores
- heap/global ordering changes before local greedy stability is understood
- modifying planner, executor, task manager, simulator, or shared environment state

The public examples are used only as smoke and regression tests.

## Expected Effect

The expected effect is modest:

- preserve Phase 1 safety
- keep small scenarios close to Phase 1 behavior
- reduce assignments into crowded/narrow regions in larger scenarios
- provide a safer base before later sparse global greedy experiments
