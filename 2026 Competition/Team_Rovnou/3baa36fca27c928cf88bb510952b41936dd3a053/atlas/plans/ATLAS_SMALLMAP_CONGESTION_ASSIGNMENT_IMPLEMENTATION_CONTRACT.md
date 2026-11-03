# Small-Map Congestion Assignment: Implementation Contract and Test Matrix

This is the detailed implementation companion to
`ATLAS_SMALLMAP_CONGESTION_ASSIGNMENT_PLAN.md`. It is plan-only and does not authorize code.

## A. Thread ownership

| Object | Writer | Reader | Rule |
|---|---|---|---|
| protected physical state | MAIN/framework | snapshot adapter | deep-copy only |
| `ExecPressureSnapshot` | MAIN executor | scheduler/planner | immutable handle, one acquire |
| `AssignmentWindowSnapshot` | scheduler call | scheduler workers | immutable for full region |
| candidate route profile | one worker/local builder | deterministic reducer | immutable after return |
| `TrafficLoadSnapshot` | coordinator | cost workers | sealed before parallel read |
| matcher state | scheduler coordinator | none concurrently | single writer |
| reassignment batch | scheduler coordinator | bridge | immutable value |
| accepted assignment generation | bridge/planner domain | planner and MAIN | whole generation only |
| plan/command generation | planner | MAIN executor | existing immutable mailbox |

No worker reads `SharedEnvironment`, a live queue, a mutable route cache, or another
worker's partially built row. Per-field atomics are not a generation snapshot.

## B. Immutable data contracts

### B.1 `AssignmentWindowSnapshot`

```text
AssignmentWindowSnapshot {
  snapshot_id
  source_tick
  source_assignment_generation
  map_signature
  robot_count
  planning_start_states[]
  current_assignment[]
  task_snapshots[]
  ownership_ledger
  optional exec_pressure_handle
  topology_version
  cost_model_version
}
```

Construction validates lengths, unique task IDs, legal cells/orientations, and ownership.
It contains values or immutable handles only. A malformed snapshot produces no batch.

### B.2 `AssignmentRouteProfile`

The initial profile covers predicted boundary to first errand only. This matches the
downloaded archive's active `rematch_pickup` mode and avoids inventing later-leg orientation.

```text
AssignmentRouteProfile {
  robot_id
  task_id
  source_state_digest
  task_generation
  reachable
  pickup_eta_ticks
  directed_edge_intervals[]
  profile_digest
}

DirectedEdgeInterval {
  canonical_undirected_edge
  direction
  enter_tick
  leave_tick
}
```

Rules:

- ETA is nominal successful execution ticks, not cells or planning calls;
- committed motion is preserved by predicted-boundary semantics;
- rotations advance ETA but create no directed edge use;
- FW uses the robot's real action duration;
- W advances time only when it is a real input, never fabricated;
- unreachable and deadline-cut are distinct;
- integer arithmetic is overflow checked;
- identity includes source state and task generation.

### B.3 `TrafficLoadSnapshot`

```text
TrafficLoadSnapshot {
  source_assignment_generation
  source_exec_pressure_snapshot_id
  directed_edge_time_load
  total_profile_count
  total_edge_intervals
  digest
}
```

The initial behavior arm uses predicted profiles only. Executor pressure appears only in its
later factorial. Addition is commutative; reduction order cannot change the digest.

### B.4 `CongestionReassignmentBatch`

```text
CongestionReassignmentBatch {
  source_snapshot_id
  source_assignment_generation
  cost_model_version
  old_assignment_digest
  proposed_assignment[]
  releases[]
  claims[]
  expected_task_states[]
  affected_robot_ids[]
  selected_profile_digests[]
  objective_before
  objective_after
  complete
}
```

The bridge converts a complete batch to the existing arbitrary release/claim transaction.
A cycle of length three or more is one whole-vector transition, not pairwise publications.

## C. Deadline and failure table

Every phase receives the same scheduler `Deadline`. It may stop earlier for publication
reserve but never later. Poll before matrix allocation, inside task scans and route profile
construction, in every Hungarian outer/augmenting loop, and before objective, batch, and
publication steps.

| Failure | Result |
|---|---|
| malformed snapshot | no batch, prior assignment retained |
| route unreachable | candidate edge blocked |
| profile deadline cut | incomplete row discarded; no batch |
| no full matching | no batch |
| Hungarian deadline cut | previous complete assignment retained |
| objective overflow | no batch and fatal diagnostic counter |
| stale task/slot/generation | whole transaction rejected |
| task opened during compute | whole transaction rejected |
| suffix identity changed | whole transaction rejected |
| planner cannot route generation | barrier holds at unstarted boundary |

No failure publishes a partial vector, release without claim, or claim without release.

## D. File ownership

Exact names may be adjusted during RED review, but responsibilities stay separated:

```text
atlas/map/map_signature.h
atlas/schedule/assignment_window_snapshot.h
atlas/schedule/assignment_route_profile.h/.cpp
atlas/schedule/traffic_load_snapshot.h/.cpp
atlas/schedule/integer_hungarian.h/.cpp
atlas/schedule/congestion_rematch.h/.cpp
atlas/schedule/congestion_reassignment_batch.h
atlas/runtime/exec_pressure_snapshot.h
atlas/runtime/scoped_worker_group.h/.cpp
atlas/telemetry/assignment_congestion_line.h
atlas/tests/unit/assignment_route_profile_test.cpp
atlas/tests/unit/traffic_load_snapshot_test.cpp
atlas/tests/unit/integer_hungarian_test.cpp
atlas/tests/unit/congestion_rematch_test.cpp
atlas/tests/unit/exec_pressure_snapshot_test.cpp
atlas/tests/unit/assignment_parallel_test.cpp
atlas/tests/integration/congestion_reassignment_publish_test.cpp
atlas/tests/integration/assignment_generation_route_sync_test.cpp
atlas/tests/integration/assignment_command_ownership_test.cpp
```

Existing files are touched only at narrow seams:

```text
atlas/integration/controller_runtime.h/.cpp
atlas/integration/framework_bridge_entry.cpp
atlas/runtime/exec_status.h
atlas/core/plan_generation.h or AssignmentGeneration's eventual core home
```

New files target 200-400 lines, never exceed 800, and keep functions under 50 lines.
Builders return new sealed values; they never mutate published snapshots.

### D.1 Protected and semi-protected actions

Workers do not edit root `Makefile`, protected `scripts/**`, protected guard scripts,
protected framework/simulator files, `harness/**`, `default_planner/**`,
`example_problems/**`, or `results/**`.

Root `CMakeLists.txt` is semi-protected. Adding new production `.cpp` files needs critic
approval. The Atlas-local Makefile discovers framework-free sources/tests automatically.

## E. Four-point gates

| Node | Environment gate | Banner token | Default |
|---|---|---|---|
| A2 | `LORR_ATLAS_ASSIGN_CONGEST` | `atlas_assign_congest` | off |
| A3 | `LORR_ATLAS_ASSIGN_FEEDBACK` | `atlas_assign_feedback` | off |
| A4 | `LORR_ATLAS_ASSIGN_ROUTE_SYNC` | `atlas_assign_route_sync` | off |
| A5 | `LORR_ATLAS_ASSIGN_PAR` | `atlas_assign_par` | off |

For each gate:

1. code gate and effective banner token;
2. owner adds protected `verify_knobs.py` entry;
3. owner adds protected `bench.sh` passthrough;
4. unset/on/off/garbage tests plus a two-arm expectation test.

`lorrh lint knobs` must prove live parsing. Unsupported map/fleet prints the request plus
`eligible=0` and remains inert.

## F. TDD matrix

### F.1 Map and snapshot

- maze signature + 40 robots eligible only with gate on;
- room signature + 150 robots eligible only with gate on;
- maze geometry + 333 robots ineligible;
- unknown 32x32 and 64x64 maps ineligible;
- malformed lengths and duplicate task IDs fail closed;
- opened ownership is preserved.

### F.2 Route profile

- facing changes pickup ETA;
- rotation advances ETA without directed edge use;
- FW uses state `d`, including 3 and 10;
- mid-action predicted boundary is not charged twice;
- opposite overlap is exact integer interval;
- same direction and non-overlap cost zero initially;
- unreachable and deadline-cut remain distinct;
- digest is allocation/order independent.

### F.3 Solver

- integer Hungarian matches brute force on tiny matrices;
- stable ties use robot/task IDs;
- blocked edges never enter a result;
- current edges always permit incumbent matching;
- widening finds a complete match or returns incumbent;
- exact nonlinear objective rejects false linear improvement;
- a three-cycle is one complete permutation;
- task multiset and assigned count are invariant;
- opened tasks and locked robots never move;
- expired deadline returns old assignment byte-for-byte;
- checked overflow returns no batch.

### F.4 Publication and integration

- transaction applies a multi-cycle atomically;
- opening, stale slot/generation/suffix reject the whole cycle;
- rejection preserves live vector byte-for-byte;
- matching plan generation releases barrier;
- stale plan cannot execute released-task work;
- default-OFF actions are byte-identical;
- literal bridge reports zero schedule/planner errors.

### F.5 Executor feedback

- counter increase with unchanged cell is progress;
- cell/orientation change is progress;
- delay never creates congestion pressure;
- W/no-route/idle create no directed motion pressure;
- dependency chains charge root once;
- cumulative deltas close exactly;
- mixed generations are rejected;
- TSan reports zero command/pressure races.

### F.6 Planner consistency

- hint requires matching state/task/assignment generation;
- stale hint is discarded without weakening safety;
- profile digest reaches matching plan receipt;
- certificate stays authoritative;
- executor cannot consume a route hint directly;
- factorial banners name mechanisms independently.

### F.7 Parallel work

- workers 1/2/4 produce byte-identical profiles/batch;
- cancellation and exceptions join all workers;
- no worker touches live environment or mutable cache;
- TSan is clean for output/reduction;
- telemetry refuses `parallel=YES` at peak active one.

## G. Telemetry and engagement

Owner-thread tag:

```text
[ATLAS:ASSIGN_CONGEST]
```

Required fields:

```text
eligible, enabled, map_key, model_version
windows, shadow_windows, deadline_cut_windows
candidate_rows, candidate_edges, profile_complete, profile_unknown
matching_complete, rounds_completed
objective_before_eta, objective_before_overlap, objective_before_switch
objective_after_eta, objective_after_overlap, objective_after_switch
batches_proposed, batches_applied, tasks_moved
assigned_before, assigned_after, opened_moved
source_exec_pressure_snapshot_id, traffic_digest
plan_profile_match, adopted_generation_match, executor_reached
configured_workers, parallel_regions_started, jobs_submitted,
jobs_completed, peak_active_workers
```

Effect engagement requires: eligible+enabled; a complete objective comparison; an applied
batch; fixed cardinality, zero opened moves, and strict opposite-overlap reduction; matching
generation planned and adopted; one affected robot reaching executor command evaluation;
zero unknown residue; and clean deadline/common-ledger gates. Proposal, private objective,
or worker count alone is not engagement.
