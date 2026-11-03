# Search And CUDA Profile

This document maps the major search-heavy parts of the codebase, summarizes the
current profiling result on `track-combined`, and prioritizes the CUDA
acceleration opportunities.

## How To Reproduce

Build:

```bash
./compile.sh
```

Run a profiled local benchmark:

```bash
./scripts/run_profile.sh \
  ./example_problems/random.domain/random_32_32_20_100.json \
  1000 \
  track_combined_random_32_32_20_100_s1000
```

Notes:

- The reusable profiling path kept in this branch only touches allowed files.
- The helper script sets `LORR_PROFILE_OUTPUT` and does not require protected
  CLI file changes.
- This host still has a startup crash in the protected starter-kit logging
  stack, so practical profiling should be run in a clean evaluation-like
  environment.
- Runtime profile JSON is written to `local/profile/*.profile.json`.

## Search-Heavy Modules

### 1. Task Scheduling Search

Files:
- `src/combined_track_scheduler.cpp`
- `default_planner/scheduler.cpp`
- `cuda/combined_track_cuda.cpp`
- `cuda/combined_track_kernels.cu`

Search shape:
- free-agent x free-task scoring
- repeated shortest-path heuristic queries with `DefaultPlanner::get_h(...)`
- top-k frontier extraction, sorting, greedy assignment

CUDA fit:
- High for dense pairwise scoring
- Medium for ranking / top-k
- Low for the final small greedy assignment

Current status:
- Pair scoring already has a CUDA kernel
- The remaining CPU cost is mostly heuristic-table lookup / initialization and
  ranking glue

### 2. Heuristic Table Expansion

Files:
- `default_planner/heuristics.cpp`

Search shape:
- lazy reverse BFS from goal locations
- lazy BFS from guide paths for distance-to-path tables

CUDA fit:
- Medium to high if restructured as batched frontier expansion
- Better fit when many goals are expanded together
- Poor fit in the current scalar, demand-driven form

### 3. Traffic-Flow Guide-Path Search

Files:
- `default_planner/flow.cpp`
- `default_planner/search.cpp`

Search shape:
- Frank-Wolfe style repeated re-planning until time budget expires
- each `update_traj()` launches a flow-aware `astar()`
- the replan loop can run extremely many iterations inside one planning call

CUDA fit:
- Very high, but only after changing the algorithm shape
- A single tiny A* call is not a good GPU workload
- A batch of many agent re-plans at once is a strong GPU candidate

### 4. PIBT Conflict-Resolution Search

Files:
- `default_planner/pibt.cpp`
- `default_planner/planner.cpp`

Search shape:
- recursive local search through blocking chains
- per-agent successor generation and sorting
- highly branchy and data-dependent

CUDA fit:
- Low to medium
- Possible for batched successor scoring, but the recursive control flow itself
  is a poor match for GPU

### 5. Executor Conflict Screening

Files:
- `src/combined_track_executor.cpp`

Search shape:
- dependency / occupancy checks on staged actions
- local contention checks around next locations

CUDA fit:
- Low for the current implementation
- Not a priority until planner-side costs are reduced

## Current Profile: `track-combined`

Scenario:
- input: `example_problems/random.domain/random_32_32_20_100.json`
- simulation time: `1000`
- output: `numTaskFinished = 0`
- wall clock: about `98.50s`
- max RSS: about `112828 KB`

Profile capture:
- output JSON:
  `local/output/track_combined_profiled_random_32_32_20_100_s1000.json`
- profile JSON:
  `local/profile/track_combined_random_32_32_20_100_s1000_profile.json`

Top scopes by total time:

1. `competition.planner_wrapper`: `97933.112 ms` across `100` calls
2. `combined.planner.plan`: `97891.711 ms` across `100` calls
3. `default_planner.plan.total`: `97817.171 ms` across `100` calls
4. `default_planner.plan.update_guide_paths_once`: `97758.392 ms`
5. `default_planner.flow.frank_wolfe`: `97755.506 ms`
6. `default_planner.flow.update_traj`: `70694.857 ms` across `91961790` calls
7. `default_planner.astar.total`: `22351.019 ms` across `91961790` calls
8. `combined.scheduler.plan`: `39.043 ms` across `101` calls
9. `combined.scheduler.cuda_frontier_scoring`: `2.218 ms` total

Top counters:

1. `default_planner.flow.frank_wolfe.iterations = 91961615`
2. `default_planner.flow.update_traj.calls = 91961790`
3. `default_planner.astar.calls = 91961790`
4. `combined.scheduler.cuda_pairs = 15000`
5. `combined.scheduler.agent_target_heuristic_queries = 13850`
6. `combined.executor.mcp.calls = 100000`

## Bottleneck Analysis

### Primary Bottleneck

The dominant cost is not the scheduler and not the current CUDA frontier
kernel. The dominant cost is the planner-side guide-path optimization:

- `default_planner.plan.update_guide_paths_once`
- inside it, `default_planner.flow.frank_wolfe`
- inside that, repeated `update_traj()`
- inside `update_traj()`, repeated `astar()`

This chain consumes essentially the full planning budget every cycle.

These planner-internal numbers came from an earlier one-off local
instrumentation pass used only for diagnosis. They are retained here as an
analysis artifact, but the protected starter-kit files are not kept modified in
the submission branch.

### Why The Current CUDA Work Has Small Impact

The current scheduler CUDA module is cheap:

- `combined.scheduler.plan`: `39.043 ms` total over the entire run
- `combined.scheduler.cuda_frontier_scoring`: `2.218 ms` total

So even a perfect scheduler kernel cannot move end-to-end runtime much right
now. The main bottleneck is elsewhere.

### What The Profile Suggests

The current code spends the planning budget on many very small re-plans rather
than a few expensive ones. Average `update_traj()` and `astar()` time is tiny,
but the call counts are enormous. That is a classic sign that batching and
reduced launch frequency matter more than micro-optimizing a single call.

## CUDA Priorities

### Priority 1: Batch `update_traj()` / A* Replans

Why:
- largest total cost in the profile
- massive call count
- natural SIMD/SPMD structure once grouped by agent

Recommended direction:
- replace one-agent-at-a-time Frank-Wolfe replans with chunked batches
- score or expand many frontier nodes in parallel
- keep host-side control for convergence / budget checks

### Priority 2: Batched Obstacle-Aware Distance Service

Why:
- both scheduler and planner depend on shortest-path-like heuristics
- reusable across scheduling, guide-path generation, and distance-to-path logic

Recommended direction:
- build a batched distance engine for many `(source, target)` queries
- start with map-static obstacle-aware distances
- use it to replace repeated scalar `get_h(...)` and path-distance lookups

Current status:

- `track-combined` now has a GPU batched static-path layer for planner prewarm
- it groups active agents by unique goal, runs frontier-based batched
  obstacle-aware BFS on the GPU, and extracts exact distances plus next-hop
  hints
- because protected `default_planner/*` files cannot be modified, this layer
  currently wraps the planner from outside instead of replacing the internal
  `update_traj()/astar()` implementation directly
- even with that restriction, it improves the current 1000-step local container
  benchmark from `88` to `90` finished tasks on
  `random_32_32_20_100.json`
- upgrading the implementation from full-matrix relaxation to frontier-based
  BFS did not materially change the current end-to-end 1000-step benchmark:
  it remained at `90` finished tasks with comparable wall time, which suggests
  the dominant remaining bottleneck is still inside the protected planner's
  guide-path loop rather than in this outer batched distance layer

### Priority 3: Path-Distance / Guide-Path Table Expansion

Why:
- `get_source_2_path()` and heuristic expansion are visible, but still
  secondary compared with Frank-Wolfe replanning

Recommended direction:
- batch path-distance frontier expansions by goal or by active guide path
- consider GPU frontier BFS only after query batching is in place

### Priority 4: Scheduler Ranking And Top-k

Why:
- easy to accelerate
- low engineering risk
- but low total payoff compared with planner bottlenecks

Recommended direction:
- keep the current pair-score kernel
- only add GPU top-k or auction-style assignment after planner bottlenecks are
  reduced

### Priority 5: PIBT Successor Scoring

Why:
- branch-heavy and recursive
- poor GPU fit for the control flow itself

Recommended direction:
- only offload the cheap numeric parts
- keep recursion and conflict-chain logic on CPU

## Practical Next Steps

1. Fix the `track-combined` schedule regression first so that `numTaskFinished`
   is no longer `0`.
2. Add a planner-side batching layer around `update_traj()` instead of spending
   more time on scheduler CUDA.
3. Prototype a batched GPU distance / frontier evaluator for many A* replans in
   one launch.
4. Re-run `scripts/run_profile.sh` after each change and compare the top scope
   table, not just the final throughput.

## Current CUDA Memory Strategy

The `track-combined` CUDA wrapper now keeps persistent device buffers for the
current batched kernels instead of calling `cudaMalloc/cudaFree` on every
scheduler or planner-batching invocation.

What is reserved:

- scheduler agent-to-target matrix
- scheduler task target indices
- scheduler task suffix costs
- scheduler lower-bound matrix
- planner agent locations
- planner goal locations
- planner lower bounds

Behavior:

- buffers are pre-sized in `initialize_runtime(...)` using `env.num_of_agents`
- later calls only grow the buffers if a request exceeds the current capacity
- growth is geometric, so repeated small size fluctuations do not keep hitting
  the allocator

Why this helps:

- the current kernels are small, so allocator overhead is a meaningful fraction
  of total CUDA-side time
- the combined branch makes many short batched calls, which benefits more from
  reuse than from raw kernel optimization
- it reduces device-side synchronization and allocator churn before larger
  planner-side batching lands

New profile counters to watch:

- `combined.cuda.device_reallocs`
- `combined.cuda.device_reserved_ints`

These counters should stay near zero after initialization on a stable workload.
