# Second Strategy Journey

## Executive Summary

Second strategy started from the first-strategy Phase 3e safety baseline and explored a more structural scheduler design.

The first-strategy line had already shown that small additive congestion penalties were unreliable. The useful asset from that line was the safety surface:

- sanitize proposed schedules before assigning anything new
- preserve already-open current tasks
- reject stale, finished, opened, assigned, reserved, or duplicate tasks
- return valid partial schedules under time pressure

Second strategy kept those guardrails and gradually added map-aware assignment structure:

1. preprocess coarse map regions
2. prefer local and adjacent task candidates
3. add temporary shadow traffic pressure
4. add observed delay/wait heat
5. bound exact candidate scans on large profiles

As of Phase 5, the line is a `keep` candidate: safety counters stayed clean in the validation set, core total improved over Phase 4, and large short sanity stayed flat while medium large runs completed cleanly.

## Baseline

Second strategy was branched from first-strategy Phase 3e:

```text
first_startegy / Phase 3e
commit: 9f3a3ad Add Phase 3e schedule sanitizer hotfix
```

Phase 3e was not a scoring improvement phase. It was a submission-safety hotfix for invalid schedule warnings, especially around Maze-style failures. The sanitizer became the base invariant for the whole second-strategy branch.

## Phase 1: Preprocessing Scaffold

Trial directory:

```text
2026-05-15_073445_UTC_second-strategy-phase1-preprocessing-scaffold
```

Purpose:

- compute static map structure once in `TaskScheduler::initialize()`
- avoid rediscovering region information inside every `plan()` call
- keep online assignment behavior close to Phase 3e

Added data:

- coarse rectangular region partition
- cell-to-region lookup
- per-region traversable and obstacle counts
- obstacle density
- average free-neighbor degree
- bottleneck candidate count
- region adjacency

Result:

- safety counters clean
- no intended scoring logic change
- became the foundation for region-local assignment

Decision:

```text
keep
```

## Phase 2: Region-Local Assignment

Trial directory:

```text
2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment
```

Purpose:

- use Phase 1 regions to reduce unnecessary global task pulls
- preserve distance-based choice inside each candidate set

Assignment order:

1. current-region task bucket
2. adjacent-region task buckets
3. full global fallback

Important guardrail:

- `time_limit < 500ms` keeps the safer global path

Result:

```text
Core total:
Phase 1: 1243
Phase 2: 1353
Delta: +110

Large short total:
Phase 1: 169
Phase 2: 209
Delta: +40
```

All final runs had:

```text
numScheduleErrors == 0
numPlannerErrors == 0
numEntryTimeouts == 0
```

Decision:

```text
keep
```

## Phase 3: Shadow Traffic

Trial directory:

```text
2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic
```

Purpose:

- avoid overloading the same target region
- discourage assignments that oppose already observed region flow
- add pressure only as a capped tie-breaking signal

The score became:

```text
distance + shadow_traffic_penalty
```

The penalty was gated by map/runtime scale and capped so it could not dominate distance.

Result:

```text
Core total:
Phase 2: 1353
Phase 3: 1360
Delta: +7

Large short total:
Phase 2: 209
Phase 3: 210
Delta: +1
```

Short communication checks stayed safety-clean.

Decision:

```text
keep
```

## Phase 4: Delay And Wait Heatmap

Trial directory:

```text
2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap
```

Purpose:

- use observed delay and lack of progress as regional pressure
- reduce new assignment pressure into hot bottleneck regions
- avoid blunt global deferral of delayed agents

The score became:

```text
distance + shadow_traffic_penalty + delay_wait_heat_penalty
```

Heat sources:

- `env->system_states[a].delay.inDelay`, with `env->curr_states` fallback
- repeated same actual location/orientation while assigned and staged actions remain

Important guardrail:

- heat tracking and penalty are gated off for profiles where region buckets are off
- short-budget behavior remains close to Phase 3

Result:

```text
Core total:
Phase 3: 1360
Phase 4: 1359
Delta: -1

Large short total:
Phase 3: 210
Phase 4: 217
Delta: +7
```

All final runs had clean safety counters.

Decision:

```text
keep
```

## Phase 5: Large-Map Runtime Tuning

Trial directory:

```text
2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning
```

Purpose:

- bound exact candidate scans on large profiles
- reduce scheduler work without changing scoring weights
- keep planner time available under large-team pressure

Runtime profile activates only for large enough cases:

- team size at least `1000`
- or available task count at least `1000`
- or traversable cell count at least `100000`

When active, Phase 5 caps per-agent exact distance checks and separates local, adjacent, and global scan budgets. The global fallback first uses a coarse region radius, then performs a relaxed bounded pass if needed.

Result:

```text
Core total:
Phase 4: 1359
Phase 5: 1367
Delta: +8

Large short total:
Phase 4: 217
Phase 5: 217
Delta: 0
```

Medium large trend:

```text
orz-example_1800, 1000 steps: 368
fulfill-example_2500, 1000 steps: 551
iron-example_10000, 1000 steps: 318
```

All final runs had:

```text
numScheduleErrors == 0
numPlannerErrors == 0
numEntryTimeouts == 0
```

Decision:

```text
keep
```

## Current Assessment

Second strategy is no longer a small penalty layered onto nearest-task greedy. It is now a guarded region-aware assignment scheduler.

What worked:

- coarse regions were useful as a cheap structure layer
- local and adjacent assignment produced the biggest improvement
- shadow traffic and heat were safe when capped and gated
- runtime limiting preserved large short totals while improving core total

What remains risky:

- public examples are still smoke tests, not hidden-instance proof
- short communication scores are noisy even when safety counters are clean
- warehouse short-horizon scores are not very informative because early completion can be near zero

Recommended next step:

```text
Treat Phase 5 as the second_strategy submission candidate and run long validation before adding new heuristics.
```

Long validation should prioritize:

- `-s 5000` on core maps
- `-s 5000` on game, warehouse, and iron
- selected `-t 250`, `-t 500`, and `-t 5000` communication settings
- selected `-c 10` max-counter runs

Further phases should focus on submission hardening and validation, not new scoring terms, unless a clear reproducible failure appears.
