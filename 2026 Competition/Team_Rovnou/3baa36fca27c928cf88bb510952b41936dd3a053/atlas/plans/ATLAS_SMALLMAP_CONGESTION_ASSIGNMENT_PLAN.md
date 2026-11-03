# Atlas Small-Map Congestion-Aware Assignment Plan

## 0. Document contract

Status: **PLAN ONLY**. Writing this document was approved; implementing it was not.

This document does not change a production default, authorize a benchmark claim, or
supersede any of these contracts:

- `AGENTS.md`;
- `plans/active.md`;
- `atlas/RULES.md`;
- `atlas/plans/ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`;
- `atlas/plans/ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`;
- `atlas/plans/ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`;
- `atlas/plans/SCHEDULER.md`;
- `harness/CONTRACT.md`.

The requested goal is to investigate whether the small-map scheduler can reduce
congestion by changing **which already-active robot owns which unopened task**, then
coordinate that decision honestly with the planner and executor. The plan does not
promise an overwhelming score improvement. It defines the evidence required before
such language is allowed.

Every implementation node below obeys:

1. one task equals one behavior change;
2. RED test before implementation;
3. one default-OFF gate and complete four-point wiring per mechanism;
4. immutable cross-thread snapshots, never independently published fields;
5. exact map-class pinning, never a global default;
6. effect claims only from same-binary paired ABBA runs;
7. no runtime dependency on `dp_fork`, the files in `~/downloads`, or another planner.

### 0.1 Current repository-state conflict

The operator has reported a successful six-map L0 reconciliation. The current canonical
repository documents still mark M0/L0 as suspended or blocked on lifecycle/quiescence in
several places. This plan treats that as an unresolved authority conflict, not as permission
to choose the more convenient state.

Before any behavior node starts, an owner must make the canonical master plan and
measurement registry agree on one status and point at the receipts. If L0 is still blocked,
only behavior-free shadow instrumentation may proceed. No W1 scheduler mechanism may be
built or measured while the canonical L0 stop remains active.

The implementation baseline must also satisfy, from the exact candidate commit:

```text
git status --short                       -> no unrelated worker changes
make -C atlas test                       -> GREEN
make -C atlas dependency-check           -> GREEN
lorrh lint diff                          -> no protected-path delta
clean Atlas-only build                   -> GREEN without reference trees
```

## 1. Decision summary

### 1.1 Selected order

The implementation order is:

```text
canonical L0 status -> W0 counterfactual owner ledger
-> serial assignment shadow
-> one serial fixed-cardinality congestion-rematch arm
-> executor-feedback factorial, only if nominated
-> planner-consistency factorial, only if nominated
-> deterministic CPU parallelization, only after serial semantics freeze
```

W0 comes first. The current master plan explicitly forbids selecting a route, assignment,
or admission mechanism from a raw wait counter. It requires recoverable headroom and a
named owner. If W0 does not nominate `occupied/contended -> assignment demand`, this plan
stops after the shadow diagnostic.

### 1.2 Initial behavior mechanism

The first eligible W1 behavior is **fixed-cardinality unopened-task rematching with an
opposite-direction edge-time externality**.

It has these invariants:

- the number of assigned robots is identical before and after;
- opened tasks never move;
- locked robots never lose their tasks;
- the task multiset is identical before and after;
- an idle robot is not activated merely to fill a slot;
- the current owner/task edge is always a candidate;
- a deadline cut keeps the entire previous assignment;
- a batch publishes through one all-or-nothing reassignment transaction;
- planner and executor behavior remain unchanged in the first causal arm.

This is intentionally not `fill_only`. S2 already proved that converting idle robots into
long-distance runners increases congestion and can catastrophically harm throughput.

### 1.3 Initial instance scope

The only initial effect instances are:

| key | map | cells | robots | role |
|---|---|---:|---:|---|
| `maze` | `maze-32-32-2` | 1024 | 40 | development and causal screen |
| `room` | `room-64-64-16` | 4096 | 150 | dense small-map effect gate |

`room` is 64x64, not 32x32. The capability ceiling is therefore 4096 cells. Eligibility
requires both a registered map signature and the registered robot count. A dimension or
cell-count check alone is insufficient. In particular, `maze_hi` shares the maze geometry
but has a different fleet and must not engage accidentally.

`random` is a held-out small-map generalization check. It is opened only after one requested
map produces a valid causal WIN. All larger maps remain unsupported by this mechanism.

## 2. Source comparison

### 2.1 Reference receipts

The local reference inspected for this plan is not a runtime dependency:

```text
/Users/ekusiadadus/downloads/TaskScheduler.h
sha256 ccd0def0db668b08aecccbbc68f705417cd2325bc740390948efccfa14a4b2b6

/Users/ekusiadadus/downloads/TaskScheduler.cpp
sha256 c44db5ef5c0d7cdf89fc4fb6ae0a1b04d04683f32c23d1679038e1fb9cf0012f
```

No matching license receipt was found beside those files. Therefore they are a semantic
and behavioral reference only. Atlas code must not copy source text from them. If an owner
later supplies a valid provenance and license, attribution is a separate review item; it
does not weaken the no-link/no-include rule.

### 2.2 Three-way design matrix

| Property | downloaded P11 archive | current `dp_fork` | current Atlas |
|---|---|---|---|
| baseline distance | cell BFS/landmark approximation | cached BFS or map-specific approximation | exact oriented first leg or Atlas field lookup |
| orientation | mostly ignored; optional U-turn term | optional `LORR_SCHED_ORIENT` | first-leg state and committed action are explicit |
| congestion in assignment | directed corridor, region, queue, temporal, junction terms | optional pickup pressure and narrow-cell terms | no active scheduler congestion term |
| global assignment | dense Hungarian for dynamic pre-open rematch | optional Hungarian/min-cost and heap-global paths | greedy assignment plus bounded pair reassignment |
| unopened reassignment | every eligible unopened owner may be rematched | lag/steal policies, optional full rematch | bounded proposals plus atomic transaction |
| opened ownership | protected by framework assumptions | framework-facing checks | explicit `OwnershipLedger` and validation |
| publication | writes proposed schedule vector | framework vector | guarded patch or immutable whole-generation transaction |
| deadline | small-map path ignores online `time_limit` | bounded in some paths, historical overruns elsewhere | one shared absolute deadline; fail closed |
| executor feedback | previous location and W state | several optional pressure signals | immutable `ExecStatus`, but no per-resource scheduler pressure yet |
| planner handshake | implicit shared environment | shared fork state and optional guidance | versioned `AssignmentGeneration` and `PlanGeneration` |
| parallel work | none in the inspected scheduler | some independent optional components | current online scheduler declares one Atlas worker |
| large maps | falls back to `DefaultPlanner` | native map-specific paths | outside this plan |

### 2.3 Corrections to the initial comparison

The earlier comparison was directionally useful but too broad. These corrections are
binding inputs to implementation:

1. Current `dp_fork` is not merely sequential distance-greedy. It already contains
   default-OFF global assignment, Hungarian/min-cost, pickup congestion, orientation, and
   reassignment paths. A new Hungarian implementation is not novel by itself.
2. The downloaded small-map `plan()` explicitly discards `time_limit`. Atlas must not copy
   that behavior; it violates `atlas/RULES.md` section 11.
3. The downloaded default dynamic Hungarian prices every row against the same opened-task
   background. It does not sequentially add the candidate assignments chosen for other
   rows. Therefore it does not solve the full pairwise congestion externality.
4. Its observed-queue feedback calls a robot stalled when its cell did not change. Atlas
   multi-tick FW/CR/CCR can make real counter progress without changing cell. Copying this
   rule would turn legitimate execution into false congestion.
5. Its temporal cuts at raw ETA 16/32/64 are cell-step assumptions. Atlas must use nominal
   successful execution ticks and preserve rotations and action duration `d`.
6. Its route profile is cell-only and orientation-blind. Atlas must build a profile from the
   executor-predicted oriented boundary and the exact task generation.
7. Its large-map fallback is evidence that the design is not a portfolio-wide default.

## 3. Evidence this plan must respect

### 3.1 S2 assignment-volume KILL

`LORR_ATLAS_FILL_ONLY` reduced `no_errand` by 87.6% but harmed throughput across the
measured portfolio. `held_contended` rose from 7.4% to 8.1%, and iron-mini had catastrophic
tail failures. The idle fleet was congestion slack, not unclaimed score headroom.

Consequences:

- no node may call lower idle/no-errand a success;
- no node may increase assignment cardinality in the initial arm;
- fleet admission is a distinct factorial and is not bundled here;
- an applied batch must prove `assigned_before == assigned_after`.

### 3.2 S0e pair reassignment NULL

Atlas already safely moves unopened tasks with an immutable transaction. On the measured
maze cohort, the bounded ETA-driven pair-exchange mechanism engaged and returned NULL.

Consequences:

- transaction safety is reused, not reinvented;
- simple ETA swaps are not re-proposed;
- novelty must come from a measured congestion externality, not a larger candidate cap;
- moved-task count alone is not engagement evidence.

### 3.3 Prior global assignment failures

Existing knowledge records distance-global assignment, Hungarian/min-cost variants,
assignment lookahead, and generic corridor load balancing that were NULL or harmful on
some maps. This does not prove every fixed-cardinality externality is impossible, but it
forbids these shortcuts:

- nearest-task Hungarian presented as a new mechanism;
- assigning more robots and calling the extra motion progress;
- generic sibling-corridor balancing without a W0 owner;
- optimizing assignment distance while ignoring the traffic it creates;
- interpreting a lower private objective as completed-task evidence.

### 3.4 Existing Atlas assets

The implementation must reuse these contracts rather than create parallel versions:

- `OrientedTopology` for legal oriented movement;
- `GoalDistance` and `OrientedAStar` for Atlas route semantics;
- `LaneField` only as structural metadata, never as universal corridor truth;
- `EdgePriceSnapshot` conventions for immutable directed traffic counts;
- `OwnershipLedger` for opened/tentative/available legality;
- `UnopenedReassignmentTransaction` for whole-vector publication;
- `AssignmentGeneration` and `PlanGeneration` for provenance;
- `CommandInputs` for planner-to-executor publication;
- `ExecStatus` for executor-to-planner publication;
- `Deadline` for every bounded loop.

## 4. Hypotheses and falsifiers

### H0: assignment demand owns recoverable contention

W0 must show that a nontrivial part of `occupied_root_*` or equivalent contended wait would
have received GO if the same active fleet had approached different resources or approached
the same resource at different times.

Falsifier: recoverable assignment-owned headroom is below the pre-registered task-equivalent
bar. Result: no behavior code is written.

### H1: fixed-cardinality rematching reduces head-on overlap

Changing only the permutation of already assigned unopened tasks can reduce predicted and
observed opposite-direction edge-time overlap without adding traffic volume.

Falsifier: applied batches do not reduce the exact old/new overlap objective, or the reduced
prediction does not reduce the matching observed root-cause class.

### H2: execution feedback is useful only when it measures observed progress

An executor-derived pressure term may improve assignment only when it is computed from
counter/cell/orientation progress after the command and excludes delays. Location-only
staleness is invalid.

Falsifier: the static arm wins and feedback adds no task effect, or feedback changes pressure
without changing the named executed contention class.

### H3: scheduler/planner consistency may matter

If the scheduler prices one candidate route but the planner systematically chooses another,
the assignment objective is not reaching execution. Sharing an immutable route-price/profile
generation may reduce that mismatch.

Falsifier: selected-profile versus adopted-route agreement is already high, or a shared
profile changes routes without a positive task CI.

### H4: parallelism is a latency mechanism, not a score mechanism

Parallel cost construction is eligible only after serial semantics are frozen. It must
produce the same complete cost rows and assignment when both modes finish.

Falsifier: worker count changes a cost, tie, assignment, transaction, or generation digest.
That is an algorithm change and requires a new effect node rather than an optimization claim.

## 5. End-to-end ownership architecture

### 5.1 Data flow

```text
MAIN executor tick
  observes t -> t+1 counter/cell/orientation progress
  owns staged queues and root-stop classification
  seals immutable ExecStatus / optional ExecPressureSnapshot
                    |
                    v  one acquire per planning window
PLANNER thread: scheduler phase
  freezes AssignmentWindowSnapshot
  builds candidate route profiles and sealed load snapshot
  solves one complete fixed-cardinality permutation
  emits one CongestionReassignmentBatch or no change
                    |
                    v
bridge publication boundary
  revalidates fresh tasks, ownership, suffix identities, and generation
  applies one UnopenedReassignmentTransaction all-or-nothing
                    |
                    v
PLANNER thread: route phase
  consumes the accepted AssignmentGeneration
  later factorial may consume the same profile/price generation
  publishes one PlanGeneration and one CommandInputs snapshot
                    |
                    v
MAIN executor tick
  acquires CommandInputs once for the whole fleet
  executes GO/STOP only; never changes destination or route
```

### 5.2 Thread ownership

Every cross-thread input is one immutable generation. MAIN owns protected execution facts;
the scheduler coordinator owns matching; workers own independent output blocks; the bridge
publishes one complete batch. No worker reads `SharedEnvironment`, a live queue, a mutable
route cache, or a partially built row.

## 6. Immutable data contracts

The exact fields, validation rules, writer/reader table, and batch publication contract are
in `ATLAS_SMALLMAP_CONGESTION_ASSIGNMENT_IMPLEMENTATION_CONTRACT.md`. The required values are
`AssignmentWindowSnapshot`, `AssignmentRouteProfile`, `TrafficLoadSnapshot`, and
`CongestionReassignmentBatch`. All carry source generation and digest; none aliases live
framework or executor storage.

## 7. Initial congestion objective

### 7.1 One mechanism only

The first cost adds one new term: **opposite-direction overlap on the same edge during
overlapping nominal execution intervals**.

It does not initially add:

- same-direction volume;
- destination-region/basin pressure;
- junction counts;
- observed queue pressure;
- fleet admission;
- planner route-price changes;
- Local Guidance or LaCAM changes.

Those are separate factorials. Bundling all downloaded P11 terms would make a score change
unattributable and violate one-change discipline.

### 7.2 Exact system objective

For a complete tentative-task permutation `A`:

```text
J(A) = sum pickup_eta_ticks(robot, A[robot])
     + sum opposite_edge_interval_overlap_ticks(A)
     + sum switch_tax_ticks(robot, old_task, A[robot])
```

All terms use robot-ticks. The initial opposite-overlap conversion is one cost tick per
overlap tick; it is not an arbitrary floating lambda. `switch_tax_ticks` is one nominal
motion duration for a changed unopened owner, representing discarded unstarted work. Exact
values and integer bounds are frozen in the node registry before the first effect run.

The batch is eligible only when:

```text
J(new) < J(old)
opposite_overlap_ticks(new) < opposite_overlap_ticks(old)
assigned_count(new) == assigned_count(old)
task_multiset(new) == task_multiset(old)
opened_moved == 0
```

Each unordered robot pair contributes overlap once. The old assignment is always the valid
incumbent. A tie keeps it. A pure pickup-ETA improvement with unchanged overlap is ineligible:
that is the already-tested global-distance assignment axis, not this mechanism.

### 7.3 Candidate graph

The initial sparse graph uses a named, fixed profile:

- include the current task for every row;
- freeze opened tasks and tasks inside the existing S0e eight-window cooldown;
- include the nearest 24 reachable unopened tasks by Atlas pickup ETA;
- sort by `(pickup_eta_ticks, task_id)`;
- widen deterministically 24 -> 48 -> complete if no full matching exists and deadline remains;
- stop widening before the publication reserve;
- if no complete permutation is found, emit no batch.

`24` is the downloaded archive's candidate count and is a registered starting profile, not
a silent tune. The cooldown reuses the current `ReassignPolicy` value; changing either value
after score observation is a separate node. Maze may reach a complete graph; room remains
bounded unless the measured work receipt proves complete is deadline-safe.

### 7.4 Solver

The serial solver uses deterministic sealed-load linearization:

1. start from the current complete assignment;
2. build a sealed load from locked background plus the incumbent tentative profiles;
3. for each robot/task edge, compute the marginal cost against that sealed load after
   excluding the robot's own incumbent profile;
4. solve one deterministic integer Hungarian assignment over the candidate graph;
5. evaluate the exact nonlinear `J(candidate)` rather than trusting the linearized sum;
6. accept only an exact improvement;
7. rebuild the sealed load from the accepted candidate and allow one registered refinement
   round if deadline remains;
8. retain the best complete assignment at every cut.

Hungarian is a solver implementation, not the claimed mechanism. The mechanism is the
fixed-cardinality opposite edge-time externality. Tie-breaking is stable by robot ID then
task ID. Floating point is prohibited in costs, potentials, comparisons, and digests.

## 8. Deadline and failure contract

Every phase receives the existing scheduler `Deadline`, polls inside unbounded loops, and
keeps the old complete assignment as incumbent. The complete failure table and publication
reserve are specified in the implementation-contract companion. No failure path may publish
a partial vector, release without claim, or claim without release.

## 9. Executor feedback factorial

This section is planned but not part of the first behavior node.

### 9.1 Required observation semantics

MAIN owns the protected before/after observation and classifies progress as:

```text
counter increased OR cell changed OR orientation changed
```

The pressure sample is eligible only when:

- the robot had an adopted/staged motion front that reached the executor;
- the sample is not an external delay tick;
- a non-progressing dependency chain is charged once at its root;
- commanded intent and observed execution remain separate fields;
- the sample names its tick range and command/plan generation.

Cell equality alone is never a stall. A mid-FW counter increment is progress.

### 9.2 Publication shape

`ExecPressureSnapshot` is a complete immutable value owned and sealed by MAIN. It is carried
inside or beside the existing `ExecStatus` handle and acquired once at scheduler entry.

It reports cumulative, generation-tagged resource facts so the planner can derive a delta
without resetting MAIN-owned state:

```text
directed motion demand
observed directed progress
non-delay blocked directed demand
head-on root stops
source tick interval
source command/plan generation
closure residue
```

The initial implementation is limited to eligible small maps. Missing or non-closing
pressure makes the feedback arm inert and invalidates an engagement claim; it never guesses.

### 9.3 Separate gate

Proposed gate:

```text
LORR_ATLAS_ASSIGN_FEEDBACK
banner: atlas_assign_feedback=off|on
default: off
```

The static rematch arm is the control. Feedback may alter assignment costs but not planner
or executor authority. It advances only if the static mechanism has already engaged cleanly
and W0 identifies a live-pressure component not represented by predicted profiles.

## 10. Planner-consistency factorial

This section is also separate from the first assignment arm because the master plan requires
assignment demand and route shape to remain distinguishable.

### 10.1 Receipt before mechanism

First measure, without behavior change:

- scheduler-selected profile digest;
- planner route-head/profile digest for the accepted assignment generation;
- published/adopted/staged generation;
- fraction of affected robots whose planned first-leg route agrees with the selected profile;
- fraction whose first conflicting resource differs.

If agreement is already above the registered bar, no consistency mechanism is built.

### 10.2 Immutable handoff

If nominated, extend `AssignmentGeneration` with immutable, optional metadata:

```text
source_exec_pressure_snapshot_id
cost_model_version
traffic_load_digest
selected AssignmentRouteProfile per affected robot
```

The planner may use a selected profile only when robot state, task generation, assignment
generation, and map signature all match. Otherwise it discards the hint and records why.

The planner remains the spatial authority and the certificate remains the safety authority.
The executor still emits GO/STOP only and never reroutes.

### 10.3 Separate gate and factorial

Proposed gate:

```text
LORR_ATLAS_ASSIGN_ROUTE_SYNC
banner: atlas_assign_route_sync=off|on
default: off
```

Required 2x2 screen after the assignment arm wins:

| assignment congestion | route sync | interpretation |
|---|---|---|
| off | off | baseline |
| on | off | assignment-demand effect |
| off | on | invalid/no-op by design; sync has no priced assignment source |
| on | on | interaction between assignment and route realization |

The combined arm may not inherit the assignment-only effect claim.

## 11. Deterministic CPU parallelization

Parallel work is delayed until the serial cost/profile API, ordering, and digest are frozen.
The first parallel node changes latency only.

### 11.1 Parallelizable work

- candidate pickup-ETA rows;
- independent route-profile construction;
- marginal cost rows against one sealed load snapshot;
- exact objective components reduced from immutable profiles;
- recall-audit rows.

Not parallelized initially:

- ownership reconstruction;
- load-snapshot sealing;
- Hungarian state and augmenting paths;
- acceptance/hysteresis;
- transaction construction or publication;
- assignment/plan generation increments.

### 11.2 Worker model

The initial small-map worker group is scoped to one scheduler call and fully joined before
return. This avoids relying on a framework destructor or leaving a persistent pool live at
process exit.

Rules:

- maximum configured workers is a named small-map constant;
- effective workers are bounded by rows and available CPU count;
- each worker reads the same immutable `AssignmentWindowSnapshot` and load snapshot;
- each worker owns its output block and local telemetry shard;
- work distribution may use an atomic row index, but answers never depend on acquisition order;
- the coordinator concatenates, sorts, validates, and seals returned blocks;
- cancellation stops new rows; running rows poll the shared deadline;
- every started thread is joined on success, deadline, and exception;
- no detached thread, live environment pointer, or shared mutable route cache is allowed.

### 11.3 Determinism gate

For the same frozen snapshot, worker counts 1, 2, and 4 must produce identical:

- candidate edge list;
- route-profile digest per edge;
- cost matrix;
- Hungarian result;
- exact objective;
- reassignment batch bytes;
- telemetry totals, except timing and worker-engagement fields.

If real runtime deadlines cause serial and parallel modes to finish different work, the
parallel arm is no longer a pure optimization. It must stop and reopen as a separate effect
node.

### 11.4 Parallelism proof

Proposed gate:

```text
LORR_ATLAS_ASSIGN_PAR
banner: atlas_assign_par=off|on, atlas_assign_workers=<effective>
default: off
```

The existing runtime reporter recognizes only actual engagement. The owner-thread final
record must provide:

```text
configured_workers
parallel_regions_started
jobs_submitted
jobs_completed
peak_active_workers
```

`parallel=YES` requires completed work and `peak_active_workers > 1`. CPU count, a created
pool, or framework planner/main concurrency is not proof.

## 12. Implementation nodes

Each row is a separate approval and commit. A later row may not start merely because an
earlier row compiled.

| Node | One change | Behavior | Exit |
|---|---|---|---|
| P0 | reconcile canonical L0/master/registry status and baseline receipts | none | one authoritative status; baseline green |
| P1 | extract shared map signature/eligibility primitive from LLLG-specific location | none | LLLG bytes/config unchanged; exact maze/room fleet pins |
| W0 | common counterfactual wait-owner ledger | none | unknown=0; assignment-owned recoverable headroom passes bar |
| A0 | reference comparison fixtures and Atlas route-profile types | none | semantic goldens, no reference dependency |
| A1 | static opposite edge-time shadow objective | none | exact closure and predicted old/new deltas; actions byte-identical |
| A2 | serial fixed-cardinality rematch vertical slice | assignment only | legal applied batch, objective down, cardinality fixed |
| A3 | executor progress/pressure snapshot | assignment input only | same-run pressure closure; static-vs-feedback factorial |
| A4 | assignment profile receipt and optional planner route sync | route interaction only | profile/adopted-route mismatch falls; 2x2 factorial |
| A5 | deterministic parallel row/profile construction | latency only | worker-count byte identity and real parallel engagement |
| A6 | held-out `random` generalization | no new code | same binary/profile, no HARM |
| S0 | per-map adoption decision | config/pin only | owner-approved evidence and four-point complete |

P1 is a refactor because `MapSignature` currently lives under `joint/lllg`; scheduler code
must not depend on an unrelated planner mechanism. It moves the shared primitive to an Atlas
map/core boundary and proves the existing LLLG gate unchanged.

## 13-16. Implementation contract, files, TDD, and telemetry

The exact file split, protected owner actions, four-point table, RED test matrix, telemetry
schema, and engagement equation are in
`ATLAS_SMALLMAP_CONGESTION_ASSIGNMENT_IMPLEMENTATION_CONTRACT.md`. That companion is part
of this plan. It does not authorize implementation independently.

## 17. Measurement ladder

### 17.1 Correctness floor

Before score runs:

```text
make -C atlas unit
make -C atlas contract
make -C atlas integration
make -C atlas tools
make -C atlas dependency-check
make -C atlas tsan
clean Atlas-only GCC 11 build
```

The clean build must succeed with the downloaded files, `dp_fork`, and other reference
trees absent from its include/link/runtime search paths.

### 17.2 A/A floor

Maze is no longer assumed deterministic. Run same-binary A/A on each exact key and register
the task-delta floor plus scheduler-time variance before A/B. A cold first run is not silently
mixed with warm runs.

### 17.3 Shadow gate

Run A1 on maze and room with actions byte-identical OFF/ON. Require:

- profile and objective closure;
- zero unknown;
- bounded work inside the scheduler half-window;
- nonzero predicted opportunity on at least one requested map;
- default-OFF output identity.

If predicted opportunity is zero, A2 is KILL without implementation.

### 17.4 Causal effect gate

For each requested map independently:

- same binary for both arms;
- exact registry instance and hashes;
- 8 paired delay seeds in ABBA order;
- both arms assert their banner and eligibility;
- paired task delta, 95% t-CI, exact sign test;
- no schedule/planner error;
- `busy_after_deadline=0`, `late_windows=0`;
- common ledger and M0 close;
- named W0 cause decreases without equal loss moving to another class;
- assignment cardinality remains fixed in every applied batch.

### 17.5 Dominance language

Two distinct verdicts are retained:

- **ship-eligible WIN**: ordinary paired task CI is entirely above zero and sign gate passes;
- **dominant mechanism**: pre-registered multiplier test also passes.

The recommended mechanism-level dominance bar is `ON - 1.10 * OFF`, evaluated with the
registered multiplier statistics. It requires the entire 95% CI above zero. The repository's
portfolio 2x objective remains a separate higher-level gate and is not weakened by this 1.10x
mechanism receipt.

No result may be called dominant merely because its private overlap objective fell.

### 17.6 Cross-controller comparison

Only after the Atlas OFF/ON arm is a valid causal WIN may the fixed candidate be compared
with `dp_fork`. That comparison fixes instance, scheduler/planner/executor profile, toolchain,
and seeds, and reports Atlas/dp_fork as a cross-controller result rather than attributing the
whole difference to this scheduler node.

## 18. KILL and stop conditions

Immediate KILL for the current node:

- W0 does not nominate assignment-owned recoverable contention;
- shadow opportunity is zero;
- assignment count changes;
- any opened task moves;
- task multiset changes;
- an incomplete matrix or vector publishes;
- transaction rejection is ignored or partially applied;
- objective arithmetic overflows or contains floating/non-finite values;
- schedule/planner errors appear;
- deadline, provenance, common-ledger, or M0 gate fails;
- mechanism engages only in private computation and never reaches executor;
- one requested map has statistically supported HARM under the proposed shared pin.

Node-local stop and investigate:

- predicted overlap falls but observed root contention does not;
- tasks improve while the named wait class worsens;
- planner route/profile mismatch exceeds the registered bar;
- feedback pressure fails exact closure;
- worker count changes serial semantics;
- parallel speedup comes from doing less work;
- cold/warm or cross-session build identity differs.

Per-map pins permit maze and room to reach different verdicts. A room WIN does not turn maze
on, and a maze NULL does not erase a room WIN. A HARM map remains explicitly off.

## 19. Commit and review discipline

Each node follows:

```text
1. record exact hypothesis, gate, map scope, and KILL condition
2. add RED test and run it to failure
3. commit test only when the node contract requires a visible RED receipt
4. implement the smallest mechanism
5. run focused GREEN tests
6. run full Atlas guard stack
7. inspect git diff and protected-path lint
8. commit explicit paths with `<type>: <description>`
9. hand back; do not begin the next node without approval
```

No `git add -A`, shared-index surgery, fixed remote/worktree name, or concurrent benchmark
directory is allowed. Each remote measurement gets a unique session directory and verifies
one source commit and one binary inside every comparison.

## 20. Completion definition

This plan is not complete when code compiles or when Hungarian returns a permutation.

The initial scheduler mechanism is complete only when:

- canonical L0/W0 prerequisites are closed;
- all TDD and four-point gates pass;
- serial fixed-cardinality behavior is legal and deadline-safe;
- an applied generation reaches planner, executor, and observed accounting;
- maze and room each have an honest paired verdict;
- every HARM remains pinned off;
- evidence survives a clean checkout;
- no reference tree is required;
- the owner records ship/KILL/NULL per map.

Executor feedback, planner route sync, and CPU parallelization remain separate completion
claims. They cannot be reported complete because the initial serial scheduler node wins.
