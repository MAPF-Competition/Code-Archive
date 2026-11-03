# Second Strategy Trial Plan

## Summary

This directory records the planned second strategy line for the LoRR 2026 Task Scheduling Track.

The intended workflow is:

```text
current first_startegy branch
  -> split a future second_strategy branch
  -> start from the Phase 3e safety baseline
  -> develop larger structural assignment changes here
```

No branch split is required before creating this document.

Current premise:

- First strategy has effectively converged at Phase 3d for scoring structure.
- Phase 3e is the safe submission baseline on the first-strategy line: Phase 3d nearest-task greedy plus outgoing schedule sanitization.
- Second strategy should not be another small penalty layered onto nearest-task greedy.
- Second strategy should redesign assignment structure while keeping the Phase 3e safety guardrails.

Working name:

> Preprocessed Region-Flow Scheduler

## Why A Second Strategy

First strategy tested low-risk incremental changes around nearest-task greedy. The useful result was not a congestion heuristic, but the guardrail surface:

- preserve valid current/proposed schedules
- filter stale free agents and stale tasks
- reject missing, finished, opened, assigned, or reserved tasks
- avoid duplicate task assignment
- return valid partial schedules on timeout

The rejected experiments are also important:

- coarse congestion penalties were not robust across domains
- simple delay-aware deferral was too blunt
- bounded sparse global greedy changed assignment ordering too aggressively
- direct fallback to default scheduler internals was unsafe because of hidden persistent state

The updated evaluation setting makes a larger structural branch reasonable:

- 12 instances across 7 maps
- team size from `50` to `10000`
- max counter from `3` to `10`
- delay magnitude from `1` to `200` ticks
- delay probability from `0.0005` to `0.02`
- min communication time from `250` to `5000` ms
- errands per task from `2` to `5`
- random and distance-based task distributions
- up to 30 minutes of preprocessing per map

This means the scheduler must be both map-structure-aware and runtime-budget-aware. The public examples are still smoke/regression checks, but the validation set must include large and irregular game terrain, not only the first-strategy core set.

## Algorithmic Strategy

The second strategy keeps Phase 3e guardrails and changes assignment selection.

### 1. Map Preprocessing

Use `TaskScheduler::initialize()` to compute static map data once per map. The online scheduler should not repeatedly rediscover map structure.

Planned preprocessing data:

- cell-to-region mapping using coarse rectangular or map-size-relative regions
- traversable count per region
- obstacle density per region
- region adjacency graph
- doorway/bottleneck estimates from local free-neighbor degree
- coarse distance hints between regions
- optional landmark distance hints for large maps

The goal is not exact all-pairs shortest paths. The goal is cheap online features that remain useful on small maps, warehouses, city maps, and extra-large game terrain.

### 2. Online Assignment

Use `TaskScheduler::plan()` for bounded incremental assignment.

Base behavior:

- start from `env->curr_task_schedule` or preserve incoming valid schedule state
- keep open tasks fixed
- collect assignable agents and available tasks through Phase 3d-style filtering
- build local candidate lists rather than full unbounded global matching
- assign region-local candidates first
- use bounded top-K spillover only for unassigned agents/tasks
- stop early and return a valid partial schedule when the scheduler budget is nearly exhausted

Candidate score:

```text
score(agent, task)
  = remaining_task_distance
  + region_pressure(next_goal_region)
  + bottleneck_pressure(next_goal_region)
  + shadow_contraflow(agent_region -> next_goal_region)
  + observed_delay_or_wait_heat(next_goal_region)
  - bounded_starvation_bonus(task_age)
```

All terms must be scale-normalized. Any term that behaves like a public-instance-specific parameter should be removed or gated more conservatively.

### 3. Runtime Profile Gating

Do not hardcode public map names such as `maze`, `room`, `random`, `bos`, `orz`, `fulfill`, or `iron`.

Instead, derive behavior from runtime and map features:

- number of agents
- number of assignable agents
- available task count
- map area
- traversable ratio
- local obstacle/bottleneck density
- region graph diameter
- min planner communication time
- observed delayed-agent ratio
- current scheduler time remaining

Expected profile behavior:

| Profile | Intended Behavior |
| --- | --- |
| small/pathological | stay close to Phase 3d nearest-task greedy; use region features mostly as tie-breakers |
| medium/industrial | enable region pressure and bottleneck-aware assignment |
| large/extra-large | prioritize region-local assignment, coarse distances, and strict runtime bounds |
| high observed delay | reduce bottleneck pressure and cross-region traffic; avoid overloading delayed/hot regions |
| short communication time | use small candidate lists and preserve planner time |

## Development Phases

### Phase 1: Preprocessing Scaffold

Add preprocessing structures without changing scheduling behavior.

Acceptance:

- build succeeds
- output matches or stays very close to Phase 3e behavior
- no safety counter regressions
- preprocessing time stays within limit on all repo-local examples

### Phase 2: Region-Local Assignment

Use region buckets to prefer local task assignment before cross-region spillover.

Acceptance:

- no schedule/planner/entry errors
- no broad regression on core smoke set
- visible runtime scalability on warehouse, game, and iron examples

Trial directory:

```text
2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment
```

### Phase 3: Shadow Traffic

Maintain an approximate online traffic signal from assigned agents and their next-goal regions.

Use this to penalize:

- overloading the same bottleneck region
- cross-region assignments that oppose the dominant observed flow
- unnecessary long cross-map task pulls

Acceptance:

- improves or stabilizes large/industrial cases
- does not damage small/pathological cases enough to disqualify the branch

Trial directory:

```text
2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic
```

Decision:

```text
keep
```

### Phase 4: Delay And Wait Heatmap

Track observed delay/wait pressure by region using exponential decay.

Inputs can include:

- `State.delay.inDelay`
- delayed-agent ratio
- staged-action queue exhaustion
- repeated lack of progress inferred from current state/counter observations

Acceptance:

- no blunt global deferral of delayed agents
- reduces assignment pressure into hot bottleneck regions
- remains valid when delay parameters are not numerically exposed through `SharedEnvironment`

Trial directory:

```text
2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap
```

Decision:

```text
keep
```

### Phase 5: Large-Map Runtime Tuning

Tune candidate limits and coarse distance fallback around communication-time pressure, not public score fitting.

Acceptance:

- scheduler returns quickly under short `planCommTimeLimit`
- planner still gets enough time for default traffic-flow/PIBT optimization
- extra-large validation runs finish cleanly

Trial directory:

```text
2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning
```

Decision:

```text
keep
```

## Validation Plan

Validation uses repo-local environments. Public examples are regression coverage, not training targets.

### Core Smoke/Regression Set

Always run these first:

```text
example_problems/maze.domain/maze-example_40.json
example_problems/room.domain/room-example_150.json
example_problems/random.domain/random-example_400.json
example_problems/city.domain/bos-example_600.json
```

These protect against regressions in small pathological maps, random grids, and city-like layouts.

### Required Second-Strategy Large Set

Unlike first strategy, second strategy must include large and irregular terrain validation even when it is slower:

```text
example_problems/game.domain/orz-example_1800.json
example_problems/warehouse.domain/fulfill-example_2500.json
example_problems/iron_harvest.domain/iron-example_10000.json
```

Run order:

1. short horizon to check build/runtime/safety
2. medium horizon to check trend and planner time
3. longer horizon when the variant is a serious candidate

Suggested first-pass commands:

```bash
./build/lifelong -i ./example_problems/maze.domain/maze-example_40.json -o outputs/maze.json -s 1000 -c 3
./build/lifelong -i ./example_problems/room.domain/room-example_150.json -o outputs/room.json -s 1000 -c 3
./build/lifelong -i ./example_problems/random.domain/random-example_400.json -o outputs/random.json -s 1000 -c 3
./build/lifelong -i ./example_problems/city.domain/bos-example_600.json -o outputs/city.json -s 1000 -c 3
./build/lifelong -i ./example_problems/game.domain/orz-example_1800.json -o outputs/game_short.json -s 500 -c 3
./build/lifelong -i ./example_problems/warehouse.domain/fulfill-example_2500.json -o outputs/warehouse_short.json -s 500 -c 3
./build/lifelong -i ./example_problems/iron_harvest.domain/iron-example_10000.json -o outputs/iron_short.json -s 500 -c 3
```

For serious candidates, rerun large cases with `-s 5000` or higher and add task trend files:

```bash
./build/lifelong \
  -i ./example_problems/game.domain/orz-example_1800.json \
  -o outputs/game.json \
  -s 5000 \
  -c 3 \
  --taskTrendFile outputs/game.trend \
  --taskTrendInterval 100
```

Apply the same pattern to warehouse and iron when runtime allows.

### Required Metrics

For every run record:

```text
branch / commit
phase
input JSON
simulationTime
preprocessTimeLimit
initialPlanTimeLimit
planCommTimeLimit
numTaskFinished
numScheduleErrors
numPlannerErrors
numEntryTimeouts
average planner time if available
max planner time if available
notes on observed bottlenecks or delay pressure
```

The following must remain zero:

- `numScheduleErrors`
- `numPlannerErrors`
- `numEntryTimeouts`

If any of these are nonzero, the phase is not a candidate regardless of throughput.

## Decision Rules

Keep a phase only if:

- it preserves Phase 3e safety properties
- it does not manipulate default planner/executor/system state
- it does not depend on public map names or public score tuning
- it remains bounded under large task and agent counts
- it leaves enough runtime for the default planner
- it passes the core smoke set and at least short-horizon game/warehouse/iron runs

Reject or modify a phase if:

- small maps regress heavily from over-applied region logic
- large maps timeout or starve the planner
- global ordering changes recreate Phase 4b-style city/bos damage
- delay handling becomes a blunt delayed-agent skip rule
- the implementation needs hidden state from default scheduler internals

Public benchmark totals are useful, but the second strategy should be judged mainly by robustness across map profiles and by clean safety counters.

## Notes For Future Branch Split

When ready to implement:

```bash
cd /server/start-kit
git switch first_startegy
git switch -c second_strategy
```

Then implement only scheduler-track files unless a later plan explicitly expands the scope:

- `src/TaskScheduler.cpp`
- optionally `inc/TaskScheduler.h`

Do not modify:

- `default_planner/*`
- `src/Entry.cpp`
- `src/MAPFPlanner.cpp`
- `src/Executor.cpp`
- `src/CompetitionSystem.cpp`
- `src/TaskManager.cpp`
- start-kit/system timing, input, output, task, plan, or environment internals

The official scheduler output remains only:

```cpp
proposed_schedule[agent_id] = task_id;
proposed_schedule[agent_id] = -1;
```
