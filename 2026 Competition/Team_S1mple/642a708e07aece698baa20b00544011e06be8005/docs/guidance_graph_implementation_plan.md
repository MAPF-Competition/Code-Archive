# Guidance Graph Implementation Plan

This document describes a practical guidance graph rollout for the current
`track-combined` branch under the League of Robot Runners file-modification
constraints.

## Goal

Improve `numTaskFinished` by injecting map-specific traffic guidance into the
allowed `combined` layer without modifying protected `default_planner/*` code.

The design target is:

- better scheduler lower bounds
- better planner prewarm prioritization
- low extra runtime overhead
- CUDA-friendly data layout

## Design Constraints

- Do not modify protected starter-kit files.
- Reuse existing allowed integration points:
  - `src/combined_track_scheduler.cpp`
  - `src/combined_track_planner.cpp`
  - `cuda/combined_track_cuda.cpp`
  - `cuda/combined_track_kernels.cu`
  - `inc/combined_track_cuda.h`
- Preserve the current `track-combined` batched static-path service as the core
  path query engine.
- Load guidance once and keep it resident on host and device memory.

## Core Abstraction

Define a guidance graph as a directed weighted transition system over the grid.

For each valid move `u -> v`, store:

- `base_cost(u -> v) = 1`
- `guidance_penalty(u -> v) >= 0`
- optional `corridor_risk(u -> v) >= 0`
- optional `online_delta(u -> v) >= 0`

Runtime edge cost:

`cost(u -> v) = 1 + guidance_penalty(u -> v) + beta * online_delta(u -> v) + gamma * corridor_risk(u -> v)`

The first production version should use only `guidance_penalty`.

## Proposed File Layout

Tracked:
- `docs/guidance_graph_implementation_plan.md`
- `inc/combined_track_guidance.h`
- `src/combined_track_guidance.cpp`
- `scripts/build_guidance_graph.py`
- `assets/guidance/<domain>/<map>.json`

Optional later:
- `tests/combined_guidance_graph_test.cpp`
- `tests/combined_guided_path_service_test.cpp`

Private / local only:
- temporary optimization logs under `local/guidance/`

## Data Format

Use a compact per-map JSON asset for the first version.

Suggested schema:

```json
{
  "map_name": "random_32_32_20.map",
  "rows": 32,
  "cols": 32,
  "default_penalty": 0.0,
  "edges": [
    { "from": 17, "to": 18, "penalty": 0.35 },
    { "from": 18, "to": 17, "penalty": 0.10 }
  ],
  "metadata": {
    "generator": "build_guidance_graph.py",
    "version": 1
  }
}
```

At load time, convert this to CSR-like arrays:

- `edge_offsets[cell]`
- `edge_to[edge_id]`
- `edge_penalty[edge_id]`

This is the right shape for both CPU lookup and GPU resident traversal.

## Offline Construction Strategy

### Phase 0: Topology-Only Initialization

Generate a useful first graph without any learning pipeline.

Heuristics:
- penalize entering narrow corridors with high betweenness
- penalize turns into dead-end-like structures
- mildly reward moves aligned with dominant aisle direction
- penalize cross-aisle merges and center intersections

Inputs:
- map topology only

Output quality:
- modest but safe
- good enough to validate the runtime integration

### Phase 1: Replay-Driven Traffic Counts

Use local benchmark replays to estimate contention.

Procedure:
- run current branch on representative instances
- count transition usage and conflict-prone cells
- increase penalties on overused edges
- smooth penalties spatially inside the same corridor

Inputs:
- map topology
- `local/output/*.json`
- optional step logs if available

Output quality:
- more map-specific
- directly aligned with throughput bottlenecks

### Phase 2: Hill-Climbing / Coordinate Search

Do a low-tech offline optimizer over corridor-level penalties.

Procedure:
- parameterize the map by corridor groups, not by individual edges
- perturb one group weight at a time
- keep changes that improve finished-task count

Reason:
- this stays non-learning and easy to control
- it is realistic for only a handful of public domains

## Runtime Integration

### 1. Guidance Load And Residency

Add a `CombinedTrackGuidance` module that:

- loads the map-specific asset during `initialize(...)`
- validates map dimensions and traversability
- builds both host-side and device-side arrays
- keeps device buffers alive for the entire run

This should happen inside:
- `CombinedTrackScheduler::initialize(...)`
- `CombinedTrackPlanner::initialize(...)`

or through a shared one-time runtime init path.

### 2. Scheduler Integration

Current scheduler path:
- compute `agent -> first target` obstacle-aware costs
- add task suffix cost
- rank frontier edges

Guided scheduler path:
- replace plain suffix cost with guidance-aware suffix cost
- optionally compute `agent -> target` via the guided batched path service for
  the top unique first targets
- add one more ranking feature:
  - `guidance_margin = unguided_lb - guided_lb`

Expected effect:
- agents prefer tasks that fit the map's traffic organization, not only raw
  distance

Touch points:
- `src/combined_track_scheduler.cpp`
- `cuda/combined_track_cuda.cpp`

### 3. Planner Integration

Current planner path:
- batch active agents by unique goals
- run frontier-based GPU BFS
- use results to prioritize `DefaultPlanner::get_h(...)` prewarm

Guided planner path:
- swap unweighted BFS for weighted shortest path on the guidance graph
- return:
  - guided exact distance
  - next hop
  - optional unguided distance for diagnostics

Because edge weights become non-uniform, the traversal should evolve from plain
BFS to one of:

- bucketed delta-stepping for small nonnegative integer weights
- multi-queue frontier expansion
- two-level discretized penalties where base move cost stays `1` and guidance
  penalties are quantized

Recommended first implementation:
- quantize `guidance_penalty` into small integers
- use delta-stepping on GPU

Touch points:
- `inc/combined_track_cuda.h`
- `cuda/combined_track_cuda.cpp`
- `cuda/combined_track_kernels.cu`
- `src/combined_track_planner.cpp`

### 4. Executor Integration

Not required for V1.

Possible later use:
- tie-break staged next actions with local guidance bias
- add lightweight penalties for entering recently congested cells

## CUDA Considerations

### Persistent Device Buffers

Keep the current preallocation model and extend it to guidance storage.

Resident buffers:
- adjacency offsets
- adjacency destinations
- edge penalties
- temporary frontier / bucket storage
- per-goal distance arrays
- per-agent extraction buffers

Rule:
- allocate once during runtime initialization
- expand geometrically only when capacity is exceeded

### Kernel Strategy

Unguided path service today:
- frontier-based BFS

Guided path service target:
- delta-stepping or bucketed SSSP over many goals

Good GPU shape:
- many active goal frontiers in parallel
- contiguous CSR adjacency reads
- low host-device synchronization per iteration

Bad GPU shape:
- per-agent tiny Dijkstra launched independently

## Evaluation Plan

### Primary Metrics

- `numTaskFinished`
- wall-clock runtime
- planner time share vs scheduler time share
- GPU time for guided path service

### Diagnostic Metrics

- average guided distance vs unguided distance
- conflict-prone next-hop counts
- corridor usage skew
- fraction of scheduler assignments changed by guidance

### Benchmark Matrix

Start with:
- `example_problems/random.domain/random_32_32_20_100.json`
- `simulationTime = 1000`

Then expand to:
- at least one map from each public domain
- one easy and one congested case per domain

Compare against:
- baseline starter-kit
- current `track-combined` unguided frontier-BFS branch

## Implementation Phases

### V0

Deliverables:
- guidance asset format
- asset loader
- topology-only offline builder
- host-side guidance-aware task suffix scoring

Expected risk:
- low

### V1

Deliverables:
- GPU-resident guidance arrays
- guided scheduler lower bounds
- planner prewarm ranking with guided distances

Expected payoff:
- moderate

### V2

Deliverables:
- weighted GPU path service with delta-stepping
- guidance-aware next-hop extraction

Expected payoff:
- highest on congested maps

### V3

Deliverables:
- replay-driven offline graph tuning
- optional bounded online congestion delta

Expected payoff:
- map-specific throughput gains beyond static topology heuristics

## Recommended First Milestone

Implement V0 and the scheduler-facing part of V1 before touching weighted GPU
search.

Reason:
- it gives a fast signal on whether guidance is improving task assignment
- it avoids a large CUDA rewrite before the data format is validated
- it stays fully within allowed-file modifications

## Success Criteria

Call the first guidance graph rollout successful if it does all of the
following:

- keeps the branch compliant with protected-file rules
- preserves or improves wall-clock runtime
- raises `numTaskFinished` above the current `90`-task local 1000-step result
- shows consistent gains on more than one public-domain instance
