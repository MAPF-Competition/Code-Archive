# Phase 03 Shadow Traffic

## Purpose

Phase 3 adds a weak online traffic signal on top of Phase 2 region-local assignment.

The goal is not to make locality more aggressive. Phase 2 already changed candidate order by scanning:

1. current-region tasks
2. adjacent-region tasks
3. global fallback tasks

Phase 3 keeps that structure and only changes how candidates are compared inside each scan. The scheduler still starts from the same Phase 3e safety guardrails and still returns a valid partial schedule when the scheduling budget is tight.

## Shadow Traffic State

Each `plan()` call builds a temporary traffic state from the sanitized schedule:

- target-region load from already assigned tasks
- directed flow count from agent region to next-goal region
- updates after each newly accepted assignment in the same `plan()` call

The state is intentionally local to one scheduler call. It does not persist across timesteps and does not modify `SharedEnvironment`, planner, executor, or system state.

## Candidate Score

Candidate selection still starts from:

```text
estimate_task_distance(agent, task)
```

Phase 3 adds a capped penalty:

```text
score = distance + shadow_traffic_penalty
```

The penalty includes:

- target load: avoid piling too many new assignments into the same target region
- bottleneck load: increase the load penalty when the target region has many low-degree cells
- contraflow: penalize assigning from A to B when the reverse B to A flow is already present
- global cross-pull: small extra cost for long region-grid pulls in the global fallback scan

The total penalty is capped at `32.0`, so distance remains the dominant term.

## Gating

Shadow traffic is enabled only when all of these are true:

- Phase 2 region buckets are enabled
- scheduler communication time is at least `500ms`
- team size is at least `100`
- available task count is at least `100`
- preprocessed region count is at least `4`

This keeps small/pathological maps and short communication profiles close to the Phase 2 safety path.

## Difference From Phase 2

Phase 2 used region buckets only to order candidate scans. Inside each candidate set, it chose the nearest task by distance.

Phase 3 keeps the same candidate sets but prefers tasks that do not add unnecessary regional pressure or oppose already observed assignment flow.

## Delay Heat Is Still Phase 4

This phase does not use `State.delay.inDelay` and does not infer wait heat from progress. Delay-aware pressure needs its own decay model and guardrails, so it remains separate for Phase 4.
