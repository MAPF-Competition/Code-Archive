# GPU Search Acceleration Plan 2026-04-27

## Summary

The current GPU utilization problem is not mainly a CUDA micro-optimization
problem. Existing local profiling shows that scheduler-side CUDA work is too
small to move end-to-end runtime: the planner spends most of its budget in many
small guide-path / A* style replans, while the scheduler CUDA pair-scoring
kernel contributes only a tiny fraction of total time.

The useful direction is to change search shape:

- fewer tiny CPU searches;
- larger batched GPU queries;
- persistent device data;
- frontier-style expansion instead of per-agent scalar A*;
- guidance-aware distance services that can be reused by scheduler, planner,
  and local repair.

All local benchmark work must keep using GPU0 only:

```bash
CUDA_VISIBLE_DEVICES=0 LORR_BENCH_DEFAULT_VISIBLE_GPU=0 ...
```

## External References

- GPU grid-decomposition MAPF: GPU acceleration works when many agents share a
  grid-search workload and the work is decomposed into parallel regions.
- Massively parallel A*: GPU A* needs many concurrent frontier / priority
  queues and parallel duplicate detection; one tiny A* per launch is a poor
  workload.
- Work-efficient GPU BFS: high GPU throughput comes from expanding compact
  frontiers, not scanning the full graph on every iteration.
- Many-source shortest path on GPU: shortest-path queries become GPU-friendly
  when grouped by source/target batches.
- Traffic-flow / guidance graph MAPF work: lifelong MAPF suffers when all
  agents follow free-flow shortest paths; traffic-aware guide paths and
  highway-like costs can improve throughput on congested maps.
- Parallel LNS / repair: local proposal evaluation can be parallelized, but the
  first implementation should batch proposal scoring and collision screening
  rather than move the full planner loop to GPU.

## Current Repository State

Existing CUDA entry points:

- `CombinedTrackCuda::batch_score_scheduler_frontier`
- `CombinedTrackCuda::batch_plan_scheduler_targets_guided`
- `CombinedTrackCuda::batch_score_planner_goals`
- `CombinedTrackCuda::batch_plan_static_paths`
- `CombinedTrackCuda::batch_plan_guided_paths`
- `CombinedTrackCuda::score_planner_frontier`

Existing useful infrastructure:

- persistent device buffers in `cuda/combined_track_cuda.cpp`;
- map and guidance arrays uploaded once and reused;
- guided planner path batch cache;
- basic H2D/D2H integer counters;
- static frontier BFS and guided relaxation kernels.

Known limitation:

- profile counters do not yet show whether GPU batches are large enough to
  saturate the device;
- without batch shape counters, a low-utilization run is hard to distinguish
  from a genuinely cheap GPU path.

## Optimization Roadmap

### P0: Batch-Shape Profiling

Add RuntimeProfile counters for every CUDA search batch:

- call count;
- agents;
- unique goals / targets;
- tasks;
- map cells;
- output items;
- distance-matrix items;
- static BFS frontier iterations;
- static BFS frontier item sum;
- static BFS frontier peak sum.

Purpose:

- detect tiny batches that cannot saturate GPU;
- identify whether grouping by unique goals is effective;
- quantify H2D/D2H pressure relative to kernel work;
- decide whether the next change should reduce launch count, grow batches, or
  change the search kernel.

### P1: Many-Goal Reverse BFS Service

Improve `batch_plan_static_paths` as the baseline GPU distance service:

- group active agents by unique goal;
- run reverse frontier BFS per unique goal batch;
- extract exact distance and next-hop for all agents;
- use one or a few launches per frontier layer instead of per-agent calls.

Near-term use:

- planner prewarm ranking;
- final-leg diagnostics;
- local repair candidate ranking.

### P2: Work-Efficient Frontier Compaction

The current frontier BFS already avoids full scalar A*, but the next step is to
make frontier queues more GPU-efficient:

- compact active frontier states;
- record frontier occupancy;
- avoid excessive atomics where possible;
- keep distance matrices resident when the same goal batch repeats.

### P3: Guidance-Aware GPU Path Service

Move from unweighted BFS to integer-weighted guidance:

- topology/highway penalty;
- replay-derived congestion penalty;
- optional online congestion delta.

Recommended algorithm:

- quantize weights to small integers;
- start with bucketed delta-stepping;
- keep device-side CSR / directional penalty arrays resident.

### P4: Batch Local Repair Proposal Evaluation

For iron final-leg bottlenecks:

- generate a small set of local repair candidates on CPU;
- use GPU to evaluate distance deltas and collision / blocked-forward risk;
- commit only the best non-worsening proposal on CPU.

Do not move recursive PIBT control flow to GPU.

## Guardrails

- Keep every new acceleration default-off until it passes
  `@1000 -> @3000 -> @5000 -> repeat @5000`.
- Compare against same-batch baselines.
- Do not promote changes that only increase GPU activity without improving
  `numTaskFinished`.
- Do not use GPUs other than GPU0 for local testing.

## 2026-04-27 P0 Implementation Target

First implementation step:

- add batch-shape RuntimeProfile counters in `cuda/combined_track_cuda.cpp`;
- do not change scheduling or planning behavior;
- verify with CUDA unit tests and the standard combined regression tests.

## 2026-04-27 P0 Implementation Status

Implemented batch-shape counters in `cuda/combined_track_cuda.cpp`.

New counter families:

- `combined.cuda.batch.scheduler_frontier.*`
- `combined.cuda.batch.guided_scheduler_targets.*`
- `combined.cuda.batch.planner_goals.*`
- `combined.cuda.batch.static_paths.*`
- `combined.cuda.batch.guided_paths.*`
- `combined.cuda.batch.guided_relaxation.*`

Common fields:

- `.calls`
- `.agents`
- `.goals`
- `.tasks`
- `.cells`
- `.output_items`
- `.matrix_items`

Static path BFS adds:

- `combined.cuda.batch.static_paths.frontier_iterations`
- `combined.cuda.batch.static_paths.frontier_items`
- `combined.cuda.batch.static_paths.frontier_peak`

These counters are RuntimeProfile-only and do not change CUDA execution or
algorithm behavior. They are meant to make low GPU utilization actionable by
showing whether a run is dominated by tiny batches, oversized matrices,
frontier under-occupancy, host-device copies, or cache misses.

Verification:

- `cmake --build build -j 4` passed;
- GPU0-only regression set passed:
  `combined_cuda_static_path_test`,
  `combined_cuda_guided_scheduler_test`,
  `combined_cuda_guided_planner_test`,
  `combined_scheduler_regression_test`,
  `combined_profile_gate_test`,
  `multi_step_plan_test`,
  `combined_executor_idle_regression_test`;
- profile smoke:
  `LORR_PROFILE_OUTPUT=local/profile/cuda_batch_profile_smoke_20260427.json`
  on `combined_cuda_static_path_test` emitted the new
  `combined.cuda.batch.static_paths.*` counters.

Next implementation step:

- use these counters on `iron-example_10000 @1000` to quantify current GPU
  batch occupancy;
- based on that profile, implement the first GPU payoff branch:
  larger many-goal reverse BFS batches or cache reuse for repeated goal sets.

## 2026-04-27 Iron P0/P1 Profile Results

### Baseline profile

Command shape:

- `iron-example_10000.json @1000`;
- GPU0 only;
- combined iron scheduler/planner route enabled;
- `LORR_PROFILE_OUTPUT=local/profile/iron_cuda_batch_profile_1000_20260427.json`.

Result:

| Case | Tasks | Entry timeouts | Planner mean |
|---|---:|---:|---:|
| baseline profile | 462 | 0 | 0.694515 |

Key counters:

| Counter | Value |
|---|---:|
| `combined.planner.huge_instance_guided_candidate_agents` | 14336 |
| `combined.planner.huge_instance_guided_unique_goals` | 14336 |
| `combined.planner.huge_instance_guided_goal_cap` | 224 |
| `combined.planner.huge_instance_guided_batch_skip_goal_cap` | 28 |
| `combined.cuda.batch.*` | 0 |

Interpretation:

- the current iron route initializes CUDA and uploads resident buffers, but the
  actual bounded-planner guided search never enters CUDA;
- each bounded step sees about `512` unique goals, while the guided cap is `8`;
- low GPU utilization is therefore primarily an admission / batching problem,
  not a kernel occupancy problem inside an already-used path.

### P1 chunked guided batch

Implementation:

- added default-off
  `LORR_HUGE_PLANNER_GUIDED_CHUNKED_BATCH_ENABLE`;
- chunks the sorted huge bounded frontier so only the top frontier slice enters
  CUDA;
- controls:
  - `LORR_HUGE_PLANNER_GUIDED_CHUNKED_MAX_CHUNKS`;
  - `LORR_HUGE_PLANNER_GUIDED_CHUNKED_MAX_AGENTS_PER_CHUNK`;
  - `LORR_HUGE_PLANNER_GUIDED_CHUNKED_USE_STATIC_PATHS`.

Guided-relaxation chunk result:

| Case | Tasks | Entry timeouts | Planner mean |
|---|---:|---:|---:|
| chunked guided paths, 1 chunk | 446 | 1 | 0.795782 |

Reason:

- only `4` guided path batches were launched before the run degraded;
- even small chunks still forced guided relaxation over `110131200` matrix
  items;
- this is too expensive and is rejected.

Static frontier chunk result:

| Case | Tasks | Entry timeouts | Planner mean |
|---|---:|---:|---:|
| chunked static paths, 1 chunk | 459 | 0 | 0.704938 |

Key counters:

| Counter | Value |
|---|---:|
| `combined.cuda.batch.static_paths.calls` | 28 |
| `combined.cuda.batch.static_paths.agents` | 224 |
| `combined.cuda.batch.static_paths.goals` | 224 |
| `combined.cuda.batch.static_paths.matrix_items` | 770918400 |
| `combined.cuda.batch.static_paths.frontier_iterations` | 79565 |
| `combined.planner.huge_instance_guided_chunked_agents` | 224 |

Decision:

- keep chunked guided/static batch default-off;
- do not promote: the best safe variant still lost `3` tasks at `@1000`;
- do not increase chunks yet, because the 1-chunk static run already added
  substantial frontier work without improving task completion.

Next direction:

- avoid using GPU next-hop for the whole bounded frontier;
- use GPU only for narrower candidate sets where the result directly affects a
  known bottleneck, especially final-leg repair candidates;
- alternatively add cache/reuse for repeated goal sets before increasing batch
  volume.

## 2026-04-27 Narrow GPU Follow-up

Implemented two narrower mechanisms:

1. Static path batch cache:
   - exact cache key over map hash, agent locations, goal locations, and agent
     goal indices;
   - records `combined.cuda.static_planner_cache_hits` and
     `combined.cuda.static_planner_cache_misses`;
   - behavior preserving: a hit returns the same exact distances and next-hop
     values as the original static BFS.
2. Final-leg-only bounded frontier batch:
   - default-off gate:
     `LORR_HUGE_PLANNER_GUIDED_FINAL_LEG_BATCH_ENABLE=1`;
   - only candidates already on the final task leg are sent to the GPU static
     path service;
   - still uses chunk controls:
     `LORR_HUGE_PLANNER_GUIDED_CHUNKED_MAX_CHUNKS` and
     `LORR_HUGE_PLANNER_GUIDED_CHUNKED_USE_STATIC_PATHS`.

Results on `iron-example_10000.json @1000`, GPU0:

| Case | Tasks | Entry timeouts | Planner mean | Notes |
|---|---:|---:|---:|---|
| latest baseline | 460 | 0 | 0.674210 | no CUDA batch path |
| final-leg batch, `max_chunks=1` | 458 | 0 | 0.683771 | 20 static batches, all cache misses |
| final-leg batch, `max_chunks=2` | 460 | 0 | 0.718849 | 40 static batches, all cache misses |

Observed counters:

- `max_chunks=1`: `160` final-leg agents/goals sent to static path batches,
  `550656000` matrix items, `0` cache hits;
- `max_chunks=2`: `320` final-leg agents/goals sent to static path batches,
  `1101312000` matrix items, `0` cache hits.

Decision:

- keep final-leg GPU batch default-off;
- do not promote it because it failed to beat baseline and added planner cost;
- static path cache is safe to keep, but the current iron final-leg candidate
  stream has no exact repeated goal sets, so cache reuse is not yet the payoff
  path.

Updated next direction:

- GPU should not generate next-hop actions for bounded frontier candidates
  directly;
- the next viable GPU target is a cheaper diagnostic/scoring service:
  batch distance deltas for repair proposals or final-leg candidate ranking,
  while CPU keeps the actual action selection;
- any future GPU path service must reduce matrix size before launch, for
  example by using local windows or corridor-level abstractions instead of
  full-map reverse BFS for every candidate goal.

## 2026-04-27 Final-Leg Repair Proposal Scoring

Implementation target:

- keep the GPU path scoring-only;
- keep candidate sets small and local;
- do not let CUDA choose or commit actions;
- expose enough counters to decide whether proposal scoring is worth promoting
  into a CPU-side repair policy later.

Added default-off gate:

```bash
LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_SCORING_ENABLE=1
```

Controls:

- `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_SCORING_MAX_CANDIDATES`, default
  `64`;
- `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_SCORING_LOCAL_RADIUS`, default
  `128`, with `-1` meaning no radius gate.

Behavior:

- CPU selects only bounded-frontier candidates already on the final task leg;
- CPU builds at most five local proposals per candidate: wait plus the four
  passable adjacent cells;
- CUDA scores each proposal as a local distance-delta heuristic and returns:
  - `scores`;
  - `distance_deltas`;
- planner code only aggregates diagnostics from returned scores. It does not
  modify `use_guided`, `batched_paths`, intended locations, action ordering, or
  reservation decisions.

New CUDA entry point:

- `CombinedTrackCuda::batch_score_final_leg_repair_proposals`

New profile counters:

- `combined.cuda.batch.final_leg_repair_proposals.*`;
- `combined.cuda.final_leg_repair_candidates`;
- `combined.cuda.final_leg_repair_proposals`;
- `combined.cuda.final_leg_repair_valid_scores`;
- `combined.cuda.final_leg_repair_positive_deltas`;
- `combined.planner.huge_instance_final_leg_repair_gpu_scoring_*`.

Expected validation:

- with the gate disabled, behavior must remain unchanged;
- with the gate enabled, task count should remain baseline-equivalent because
  the GPU result is diagnostic-only;
- profile output should confirm the candidate/proposal set is small enough to
  avoid the full-map matrix cost seen in final-leg static path batches.

Validation smoke on `iron-example_10000.json @1000`, GPU0:

| Case | Tasks | Entry timeouts | Planner mean |
|---|---:|---:|---:|
| final-leg repair proposal scoring | 460 | 0 | 0.665470 |

Profile counters:

| Counter | Value |
|---|---:|
| `combined.cuda.batch.final_leg_repair_proposals.calls` | 20 |
| `combined.cuda.final_leg_repair_candidates` | 902 |
| `combined.cuda.final_leg_repair_proposals` | 4449 |
| `combined.cuda.final_leg_repair_valid_scores` | 4449 |
| `combined.cuda.final_leg_repair_positive_deltas` | 1671 |
| `combined.planner.huge_instance_final_leg_repair_gpu_scoring_best_positive_candidates` | 879 |
| `combined.cuda.batch.final_leg_repair_proposals.matrix_items` | 4449 |

Interpretation:

- the scoring-only path stays in the intended small-candidate regime;
- unlike final-leg static path batches, it does not allocate or relax a
  goal-by-map distance matrix;
- this is still diagnostic-only, so promotion requires a separate CPU-side
  policy that uses these scores under the existing per-instance hard gates.

## 2026-04-27 CPU-Side Final-Leg Repair Action Experiments

Added default-off CPU action gate:

```bash
LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_ENABLE=1
```

Controls:

- `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_REQUIRE_BLOCKED`, default
  `1`;
- `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_BUDGET_PER_STEP`, default
  `8`;
- `LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_MIN_DELTA`, default `1`.

Decision boundary:

- CUDA only scores proposals;
- CPU sorts returned proposals by score and applies at most the configured
  per-step budget;
- default behavior only tries repair when the baseline action is `W` or a
  blocked `FW`;
- proactive mode can be tested with `REQUIRE_BLOCKED=0`, but is not promoted.

Results on `iron-example_10000.json @1000`, GPU0:

| Case | Tasks | Entry timeouts | Planner mean | Applied actions | Notes |
|---|---:|---:|---:|---:|---|
| scoring only | 460 | 0 | 0.665470 | 0 | diagnostic only |
| action, best proposal only | 461 | 0 | 0.680305 | 0 | no real action use |
| action, ranked fallback, require blocked | 462 | 0 | 0.685008 | 1 | one blocked/W repair applied |
| proactive ranked, budget 2 | 461 | 0 | 0.676257 | 40 | overwrote non-blocked actions |
| current baseline `@3000` | 1142 | 0 | 0.719935 | 0 | no scoring/action gate |
| ranked fallback, require blocked `@3000` | 1137 | 0 | 0.700353 | 1 | failed hard gate |

Interpretation:

- `require blocked` is safe enough to keep as a default-off experiment, but
  one applied action at `@1000` is too small to justify promotion;
- proactive local Manhattan proposal use is not promising: it applies many more
  actions without improving the score, which suggests it disrupts existing
  orientation / local-yield decisions;
- `REQUIRE_BLOCKED=1` failed the `@3000` hard gate by 5 tasks, so this branch
  does not advance to `@5000`;
- the useful signal from the longer run is negative: the GPU scoring action
  path found only one applicable blocked/W repair even by `@3000`, so iron's
  current loss is not explained by final-leg local one-step repair.

Next direction:

- stop tuning final-leg repair action promotion;
- keep the scoring/action code default-off as diagnostics only;
- return to the higher-frequency iron bottleneck shown in `@3000` profiles:
  bounded window expiration/default fallback and assignment-side churn, not
  local final-leg proposal choice.
