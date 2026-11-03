# Offline Artifacts, Runtime, Telemetry, and Hardware

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Implements: A0, A7, A8 runtime support, A11

## 1. Purpose

ATLAS must span a 32x32 maze and maps near 1800x1912 with 50-10,000 robots.
This is primarily a representation and deadline problem. The runtime chooses
the cheapest exact-enough service for observed structure instead of allocating
the same full-map data per goal or forcing all 32 vCPUs to run every phase.

Offline preprocessing sees the map but not the hidden online task stream. It
builds immutable, map-derived artifacts. Online services consume those
artifacts and publish immutable generations under hard wall-clock budgets.

The framework starts planner/scheduler initialization on one thread and executor
initialization on another. Atlas uses an idempotent initialization state machine
keyed by the map/config fingerprint: one builder publishes each immutable
artifact section, concurrent callers wait only within their shared preprocess
deadline, and timeout cannot expose or later mutate a partial object.

## 2. Map artifact manifest

Proposed files:

```text
atlas/map/map_view.h
atlas/map/map_fingerprint.h/.cpp
atlas/map/topology_builder.h/.cpp
atlas/map/regions.h/.cpp
atlas/map/portals.h/.cpp
atlas/map/landmarks.h/.cpp
atlas/map/structural_guidance.h/.cpp
atlas/map/distance_service.h/.cpp
atlas/map/artifact_manifest.h/.cpp
atlas/runtime/config.h/.cpp
atlas/runtime/deadline.h
atlas/runtime/parallel_for.h/.cpp
atlas/runtime/arena.h/.cpp
atlas/runtime/gpu_service.h/.cu
atlas/telemetry/counters.h/.cpp
atlas/telemetry/schema.h/.cpp
atlas/telemetry/sink.h/.cpp
```

`ArtifactManifest` records:

- schema and Atlas version;
- map rows, columns, free-cell count, and stable map hash;
- agent-size assumptions relevant to resource geometry;
- artifact sections, byte sizes, checksums, and build status;
- selected topology/distance profile and its proof inputs;
- preprocessing wall time and peak memory;
- optional persisted-file path and compatibility key.

An artifact is loaded only after version, dimensions, map hash, section bounds,
and checksum validation. A corrupt or stale artifact is rebuilt inside ATLAS or
the affected optional section is disabled. It never falls back to a legacy
artifact or algorithm.

## 3. Preprocessing pipeline

The initialization deadline is shared by scheduler and planner through one
Atlas `PreprocessBudget`; the framework calling both initialize methods does not
grant two independent budgets.

### P0: mandatory map view

- validate `rows * cols == map.size()` with overflow checks;
- build free-cell dense IDs and inverse map;
- build exact four-neighbor adjacency with row-boundary checks;
- identify connected components;
- construct `OrientedTopology` turn/forward transitions;
- allocate core scratch/counter structures sized to map/fleet bounds.

This phase must finish early enough that Atlas can run even when every optional
artifact is absent.

### P1: structural resources

- articulation points and biconnected structure where tractable;
- corridor width/length and one-cell choke candidates;
- room/region decomposition derived from real traversable adjacency;
- portal boundary cells and exact crossing edges;
- intersections and directed resource IDs;
- legal holding/parking candidates as metadata, not assignments.

Region/portal edges are never inferred through walls. Every coarse edge carries
a reconstructible path of legal base-grid edges.

### P2: lower bounds

- choose deterministic landmarks by topology coverage;
- compute landmark-to-cell distances in parallel batches;
- compute portal-to-portal/local boundary distances;
- optionally build exact oriented goal tables for small profiles;
- validate lower bounds against sampled/exhaustive exact routes.

All lower bounds must be admissible when advertised as such. A weighted guidance
field is stored separately and cannot contaminate the lower-bound API.

### P3: structural guidance

- generate candidate directed lanes only on topology that supports them;
- estimate choke capacities in action ticks including turns;
- detect map symmetries/one-way cycles only when every directed edge remains
  route-complete;
- score static fields with map-only proxies;
- store zero-weight identity and reachability audit data.

Static guidance is not enabled globally from preprocessing quality alone. It is
a per-map online A/B mechanism.

### P4: persistence and warm validation

- serialize immutable artifact sections when file storage is available;
- reload into a fresh view and compare checksums/queries;
- run representative oriented route queries;
- measure section RSS and query latency;
- publish the final immutable `MapArtifacts` handle.

If the deadline interrupts an optional phase, only fully validated sections are
published. Partial files use temporary names and atomic rename after checksum.

## 4. Representation profiles

Profile selection is a deterministic function of map/fleet/query facts, not a
map-name string.

### 4.1 Exact-small

Eligible when an explicit byte/time estimate fits the configured budget:

- dense free-cell IDs and oriented graph;
- exact reverse-oriented tables for active/high-reuse goals;
- complete task candidate costs when fleet/task counts fit;
- full interaction graph and exact repair for bounded components.

The estimate includes `4 * free_cells * bytes_per_distance * cached_goals`,
allocator overhead, search scratch, and fleet queues. It is checked before
allocation.

### 4.2 Cached-medium

- landmark lower bounds plus bounded exact goal tables;
- portal/region resource metadata;
- per-worker reusable A* arenas;
- sparse task candidate graph;
- component-local joint repair.

Cache limits are bytes, not only entry counts.

### 4.3 Hierarchical-large

- portal hierarchy and landmarks proportional to map structure;
- exact local start/goal searches connected through reconstructible portals;
- bounded route/action caches storing suffixes, not full fields per goal;
- tiled spatial bins and interaction generation;
- sparse scheduler candidates;
- no allocation shaped as `map_cells * active_goals`.

Every hierarchical route is replayed on base oriented actions. Coarse distance
or guidance never reaches the executor directly.

## 5. Memory architecture

The published environments provide 32 vCPUs with either a 128-GiB A10G profile
or a 64-GiB CPU profile. Atlas must not assume the larger memory/GPU profile.
It detects the container-visible CPU affinity, memory limit, and CUDA device at
runtime, then registers a lower internal cap that leaves room for framework
state, binaries, CUDA context when present, and transient search. The detected
facts and selected cap are reported.

Rules:

- all size multiplications use checked arithmetic;
- immutable map sections use contiguous arrays and compact IDs;
- worker scratch comes from bounded reusable arenas;
- no per-node heap allocation in A*/joint hot loops;
- caches account exact payload and index bytes;
- publication never keeps unbounded old generations alive;
- executor scratch is preallocated for maximum fleet size;
- telemetry traces have a byte cap and deterministic sampling;
- GPU buffers are separately budgeted and not mirrored unnecessarily on CPU.

High-water telemetry covers RSS, Atlas-accounted bytes, cache bytes, arena
bytes, generation retention, and GPU allocated bytes. A memory cap breach
disables the optional Atlas cache/service that requested it and records the
event; mandatory topology and current valid plan remain available.

## 6. Shared wall-clock budgets

### 6.1 Planning call

The framework calls scheduler and planner sequentially with the same nominal
`time_limit`. Atlas treats `env.plan_start_time + time_limit` as one shared hard
deadline.

`CallBudget` defines:

- hard deadline from framework start;
- safety reserve for return/conversion;
- scheduler soft slice;
- mandatory route/seed slice;
- optional repair/refinement slice;
- elapsed and remaining time read through a monotonic clock.

Unused scheduler time flows to planner. Scheduler overuse cannot make planner
believe it still owns the full nominal limit. Every phase checks a cheap soft
deadline at bounded work intervals and returns its last complete value.

### 6.2 Executor calls

`process_new_plan` and `next_command` receive independent limits. Each reserves
conversion/return margin. `next_command` additionally maintains a preallocated
all-STOP result that needs no allocation or logging.

### 6.3 Work budgets

For reproducibility, algorithms expose both:

- fixed-work mode for tests and mechanism analysis;
- wall-clock mode for production.

Fixed work specifies expansions, component repairs, or candidates, not sleep or
CPU time. Wall-clock mode records completed work so two hosts can be compared
without pretending their search volume was equal.

## 7. CPU runtime

### 7.1 Initial fork-join model

The first parallel implementation uses call-scoped fork-join:

- immutable phase input;
- deterministic contiguous work partitions;
- worker-local arenas and counters;
- explicit join before reduction/publication;
- no global RNG or timing-based winner;
- sequential stable reduction.

This is simple enough to prove while planner and simulator execute concurrently.
If thread creation becomes a measured material cost, a persistent Atlas-owned
pool is a separate gated mechanism with the same phase barriers and race tests.

### 7.2 Worker selection

At initialization Atlas detects available logical CPUs and, where available,
physical/core topology. Online worker count also considers:

- number of route queries;
- number and size of conflict components;
- map representation profile;
- memory bandwidth and arena bytes per worker;
- phase p99 from prior calls;
- remaining call budget.

Initial calibration may sample 1-4 workers on small work, wider counts on
medium/large work, and at most the visible CPU affinity minus the simulator/
executor reserve. These are measured candidates, not fixed production values.
A phase with fewer independent units uses fewer workers. No physical-core or
SMT count is inferred from the published 32-vCPU label.

### 7.3 Determinism and safety

- seeds derive from `(atlas_episode_key, call_id, phase_id, work_id)`, where the
  key hashes immutable episode inputs and an explicit Atlas seed;
- outputs are keyed and reduced in deterministic order;
- shared caches publish complete immutable entries only;
- mutable caches have one writer or sharded ownership;
- thread sanitizer/stress fixtures cover publication and teardown;
- planner initialization timeout cannot leave workers mutating freed state.

CPU utilization is sampled per phase. Low utilization accompanied by no queued
independent work is expected; low utilization with a large ready queue is a
runtime defect.

## 8. GPU service

GPU support is A11, after CPU Atlas reaches a working remote baseline.

### 8.1 Allowed kernels

- regular landmark/portal bound batches;
- robot-task candidate cost lower-bound blocks;
- scoring large batches of already constructed candidates;
- offline optimization of static directed guidance;
- optional batched local neural heuristic only if it is admissible or clearly
  isolated from safety/validity.

### 8.2 Forbidden responsibilities

- final collision verdict;
- official resolver ordering;
- staged-path validation;
- task ownership;
- variable-size branch-heavy joint search control;
- a synchronous tiny batch on small maps.

### 8.3 Execution contract

- initialize CUDA once and query actual device/memory properties;
- preallocate bounded device and pinned host buffers;
- use streams/events to overlap independent CPU work;
- enforce a minimum batch size selected by measured break-even;
- validate GPU output against CPU on sampled calls;
- include host-device transfer and synchronization in the phase timer;
- on unavailable/error/late GPU, run the Atlas CPU service or return a valid
  lower-quality Atlas candidate; never invoke a legacy solver.

GPU adoption requires an end-to-end remote completed-task win. Kernel speedup
alone is insufficient.

## 9. Configuration contract

`AtlasConfig` is resolved once from defaults, map artifacts, hardware facts, and
explicit experimental overrides. It is immutable thereafter.

`agent_size` is a required geometry input. Because the protected environment
currently omits it, A0 must either pin an organizer-guaranteed fixed value or use
a sanctioned explicit source and assert it. The fact that all provided fixtures
contain `1.0` is recorded as evidence, not treated as a hidden default. Expected
delay probability is learned from observations unless an official source is
available; collision safety is independent of that estimate.

For development fixtures, an explicit `1.0` profile/override may be wired with
banner and validation. It is not eligible for final hidden evaluation until the
fixed-value contract or sanctioned source is established. The executor's
next-observation parity counter is a diagnostic alarm, not a configuration
source and not a safety proof.

Every experimental mechanism uses the repository four-point contract:

1. one code gate and banner token;
2. verifier mapping;
3. benchmark environment passthrough;
4. unset/on/off test.

Hot paths read typed config fields, never `getenv`. Numeric values are validated
for range, overflow, consistency, and memory implications. Invalid input fails
closed to the Atlas base mechanism and reports one bounded error; it does not
select `dp_fork`.

Map-profile choices and shipped mechanism pins are reported separately. A map
name may identify a final portfolio pin, but structural auto-selection must log
the measured facts and selected profile.

## 10. Telemetry schema

### 10.1 Streams

```text
[ATLAS:CONFIG]   once: build, map hash/profile, hardware, all gates
[ATLAS:CALL]     sampled/periodic planning-call aggregate
[ATLAS:EXEC]     sampled/periodic executor aggregate
[ATLAS:EPISODE]  once: outcome, conservation, runtime, memory
[ATLAS:TRACE]    optional deterministic agent/component samples
```

Production output is bounded to a small fixed number of summary lines. Detailed
records go to a capped Atlas telemetry file when the harness supplies a path.
No per-tick console output is permitted.

### 10.2 Common fields

- schema/build/config/map IDs;
- Atlas episode key/explicit Atlas seed and simulation tick/call/generation IDs;
- robot/free-cell/task counts and action duration;
- mechanism engagement counts, not merely configured booleans;
- count, sum, fixed histogram, p50/p95/p99 where meaningful;
- phase wall time and completed work;
- deadline tier, error, or truncation reason;
- 64-bit conservation counters.

### 10.3 Required outcome ledger

At minimum:

```text
tasks_completed
errands_completed
productive_action_ticks
delay_blocked_ticks
empty_queue_ticks
order_blocked_ticks
certificate_blocked_ticks
protected_forced_wait_ticks
planner_overtime_ticks
executor_overtime_ticks
```

Spatial-visit cohort ledger:

```text
route_visits_generated
candidate_visits_selected
plan_visits_adopted
new_visits_staged
staged_cohort_visits_completed
```

Execution robot-tick ledger:

```text
staged_front_robot_ticks
candidate_go_robot_ticks
certified_go_robot_ticks
observed_progress_robot_ticks
known_delay_override_ticks
new_delay_override_ticks
unexplained_model_mismatch_ticks
```

The spatial ledger uses stable visit IDs and checks monotone conservation within
each adopted cohort, attributing tail trim/replacement explicitly. The tick
ledger checks its own monotone chain after accounting for STOP and delay. It is
invalid to compare spatial-action counts with GO-tick counts because one motion
action requires `d` successful ticks. A metric named `executed` is measured only
from the next actual simulator observation.

### 10.4 Overhead

- counters use worker-local shards and deterministic aggregate reduction;
- histograms have fixed storage;
- clocks are sampled at phase boundaries, not every inner-loop operation;
- traces are deterministic and byte-capped;
- OFF removes file I/O and expensive scans;
- telemetry A/A measures p99 time, RSS, and completed tasks.

Default counters remain cheap enough to diagnose scored runs. Expensive probes
are explicitly diagnostic and their task counts are never effect evidence.

## 11. A0/A7/A8/A11 gates

### A0

- Atlas core builds without legacy includes;
- dependency scanner rejects forbidden names in compilable Atlas sources and
  build manifests;
- mandatory map/topology construction handles every provided map;
- build/test targets work locally and remotely.

### A7

- exact-small, cached-medium, and hierarchical-large route fixtures agree on
  legal action cost where all apply;
- hierarchy reconstructs only legal base actions;
- large profile stays below registered memory/RSS cap;
- no per-goal full-map allocation appears on extra-large maps;
- route query p99 fits its planning slice.

### A8

- fixed-work result identity across worker counts;
- remote wall time improves with no task regression;
- worker utilization reflects available work;
- peak memory scales within the registered per-worker bound;
- no race/sanitizer failure.

### A11

- CPU/GPU sampled results match within the exact/registered numeric contract;
- transfer-inclusive latency beats CPU above the chosen batch threshold;
- small batches remain on CPU;
- GPU failure returns a valid Atlas result;
- paired end-to-end tasks beat the CPU Atlas arm on a pinned map class.
