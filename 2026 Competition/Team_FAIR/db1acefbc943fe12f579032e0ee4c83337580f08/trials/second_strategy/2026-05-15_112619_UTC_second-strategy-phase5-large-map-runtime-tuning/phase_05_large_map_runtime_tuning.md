# Phase 05 Large-Map Runtime Tuning

## Purpose

Phase 5 bounds scheduler work on large maps and large teams.

This phase does not tune scoring. It keeps the Phase 4 candidate score:

```text
distance + shadow_traffic_penalty + delay_wait_heat_penalty
```

The only behavioral change is how many candidate tasks can reach exact distance evaluation when the map/team/task profile is large enough to make full scans expensive.

## Runtime Scan Profile

The scheduler builds a runtime scan profile inside `plan()`.

The profile is enabled only when region buckets are enabled and at least one of these is true:

- team size is at least `1000`
- available task count is at least `1000`
- preprocessed traversable cell count is at least `100000`

When enabled, exact distance evaluations are capped per agent:

| Budget | Per-Agent Total | Local | Adjacent | Global | Global Radius |
| --- | ---: | ---: | ---: | ---: | ---: |
| `time_limit <= 750` | 256 | 96 | 128 | 160 | 2 |
| otherwise | 512 | 192 | 256 | 320 | 3 |

For non-large profiles, the Phase 4 scan behavior is preserved.

## Candidate Flow

The assignment flow stays the same:

1. scan current-region candidates
2. scan adjacent-region candidates
3. scan global fallback candidates

Phase 5 changes large-profile scans as follows:

- current-region candidates stop after the local exact-check limit
- adjacent-region scans share one adjacent exact-check budget
- global fallback first checks tasks within a coarse region radius
- if no task is found, a second bounded global pass relaxes the radius
- total exact distance checks stop at the per-agent cap

The helper still applies the existing safety filters before assignment:

- missing task
- finished task
- opened task
- assigned task
- reserved task
- duplicate task

## Safety Constraints

Phase 5 does not:

- change public APIs
- modify `SharedEnvironment`, planner, executor, or system state
- change Phase 3e schedule sanitization
- change Phase 3/4 penalty constants
- add map-name based branches
- enable region logic for `time_limit < 500ms`

The scheduler may still return a valid partial schedule when time expires.
