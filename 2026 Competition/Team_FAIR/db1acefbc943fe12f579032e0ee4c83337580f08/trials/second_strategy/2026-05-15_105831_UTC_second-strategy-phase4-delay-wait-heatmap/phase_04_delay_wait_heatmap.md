# Phase 04 Delay And Wait Heatmap

## Purpose

Phase 4 adds an online delay/wait heat signal on top of Phase 3 shadow traffic.

The goal is to reduce new assignment pressure into regions where agents are currently delayed or repeatedly not progressing. This is not a global delayed-agent deferral strategy. The scheduler still assigns eligible free agents and only changes candidate scoring by a capped penalty.

## Heat Sources

The heatmap uses `env->system_states` as the preferred actual-state source because the simulator syncs actual states there. If `system_states` is unavailable or undersized, it falls back to `env->curr_states`.

For every `plan()` call:

- existing heat decays by `0.90`
- delayed actual agents add `+1.0` delay heat to their actual region
- non-delayed assigned agents that remain at the same actual location/orientation while staged actions are still pending add `+0.25` wait heat
- each region heat bucket is capped at `40.0`

The previous actual location and orientation are stored inside the scheduler and reset during `TaskScheduler::initialize()`.

## Candidate Score

Phase 3 scoring was:

```text
score = distance + shadow_traffic_penalty
```

Phase 4 uses:

```text
score = distance + shadow_traffic_penalty + delay_wait_heat_penalty
```

The heat penalty is:

```text
delay_heat(target_region) * 0.15
+ wait_heat(target_region) * 0.10
```

If the target region has a bottleneck ratio of at least `0.20`, the heat penalty is multiplied by `1.25`. The final heat penalty is capped at `16.0`.

Distance remains the dominant term.

## Gating

Heat scoring is enabled only when all of these are true:

- Phase 2 region buckets are enabled
- scheduler communication time is at least `500ms`
- team size is at least `100`
- preprocessed region count is at least `4`
- delayed agents are observed or accumulated heat is above `0.5`

This preserves the Phase 3 short-budget fallback and keeps small/pathological profiles close to the safer nearest-task behavior.

## Safety Constraints

Phase 4 does not:

- modify `SharedEnvironment`, planner, executor, or system state
- use map names
- remove delayed agents from the free-agent pool
- force task deferral
- change the Phase 3e schedule sanitizer
- change the Phase 2 local, adjacent, global fallback structure

The heatmap is only a candidate scoring signal.
