# Atlas Native dp_fork Superset Implementation Plan

Status: **PLAN ONLY / NOT STARTED**

Target: Atlas controller only

Incumbent and scored control: `dp_fork`

Production dependency on `src/dp_fork/`, `default_planner/`, `Code-Archive/`, or
`./lllg`: forbidden

Initial objective: make Atlas statistically exceed `dp_fork` on every canonical
development map without losing the current Atlas wins on `maze` and `ironmini`.

## 0. Document contract

This document is an implementation plan, not an effect claim and not authorization to
implement all nodes as one change. Each behavior node below is a separate task requiring:

1. a separate owner approval;
2. one default-OFF mechanism;
3. a RED test before implementation;
4. the four-point knob contract;
5. a focused commit and clean diff;
6. same-binary `lorrh ab` evidence before any performance conclusion.

The human owns map strategy and shipping. The implementation worker owns exactly the
approved node. A node that fails its KILL condition stays OFF; the plan does not tune it
until it appears to win.

This plan composes, but does not supersede:

- `plans/active.md` and `atlas/RULES.md`;
- `ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`;
- `ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`;
- `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`;
- `ATLAS_VS_DPFORK_ROOT_CAUSE_AUDIT.md`;
- `ATLAS_SMALLMAP_LLLG_RECOVERY_PLAN.md`;
- `ATLAS_CONGESTION_PRICING_ARCHITECTURE.md`;
- `ATLAS_MACRO5_STATIC_GUIDANCE_SA_IMPLEMENTATION_PLAN.md`.

Where those documents disagree, the executable rules and measurement registry win. A
concurrent uncommitted plan is context, not an authorization or a completed dependency.

## 1. What "completely exceed dp_fork" means

No implementation plan can guarantee a score. It can define a falsifiable completion
gate. This campaign is complete only when all of the following hold:

```text
for each canonical map m:
    paired_delta_s(m) = tasks_atlas_s(m) - tasks_dpfork_s(m)
    lower_95_ci(paired_delta(m)) > 0
    exact_two_sided_sign_p(m) <= 0.10

and:
    all truth, provenance, deadline, schedule, planner, and ledger gates pass
    normalized portfolio lower CI > 0
    no map is omitted because it is inconvenient
```

The first comparison horizon is the registered 3000-tick canonical run, eight paired
seeds, ABBA order, one binary. A later submission/evaluation horizon is a separate gate;
a 2000-tick local screen cannot certify it.

Intermediate gates are intentionally weaker:

- **mechanism WIN:** Atlas candidate beats the current Atlas arm on its registered map;
- **parity:** Atlas/dp_fork ratio lower CI is at least 0.95 on that map;
- **superiority:** Atlas beats dp_fork with the strict per-map gate above;
- **portfolio complete:** every canonical map reaches superiority.

A node may ship as a per-map Atlas improvement before Atlas reaches dp_fork parity, but
it may not be described as closing the dp_fork gap.

## 2. Current evidence and its limits

The owner supplied this current local single-seed, 2000-tick screen:

| map | dp_fork | Atlas | Atlas/dp_fork | status |
|---|---:|---:|---:|---|
| maze | 187 | 197, LLLG on | 1.05 | screening win; LLLG has separate ABBA support |
| room | 338 | 210, LLLG on | 0.62 | loss; LLLG itself has separate ABBA support |
| random | 1,169 | 944 | 0.81 | screening only |
| fulfill | 4,060 | 2,614 | 0.64 | screening only |
| ironmini | 284 | 364 | 1.28 | screening only |
| orz | not rerun | not rerun | about 0.74 historical | stale diagnostic |

Equal-weight screening portfolio changed from about `-17%` to about `-12%` after the two
LLLG pins. This is useful routing evidence, not a statistical verdict.

The measurement registry separately records valid LLLG ABBA results:

- `maze`: `+9.70%`, CI entirely positive, 8/8;
- `room`: `+38.38%`, CI entirely positive, 8/8.

These establish that Atlas's small-map windowed joint search is valuable. They do not
show that Atlas already has dp_fork's scheduler distance service, persistent globally
priced trajectories, map-specific fleet shaping, or large-map route admission.

The current architectural diagnosis therefore remains:

```text
Atlas strengths:
  immutable command publication, exact geometry, temporal order, GO/STOP ownership,
  corrected causalPIBT, LLLG on registered small maps, conservation telemetry

dp_fork strengths:
  cheap fleet-wide distance queries, persistent guide trajectories, live directional
  flow objective, static guidance artifacts, map-specific caps/admission, deterministic
  parallel guide construction on the compute-bound class
```

The goal is not to replace Atlas with dp_fork. It is to reproduce the useful algorithms
behind Atlas-owned immutable interfaces, then retain Atlas-only mechanisms that win.

## 3. Layer-by-layer keep, port, and reject decision

| layer | keep from Atlas | reimplement from dp_fork concepts | do not port |
|---|---|---|---|
| scheduler | assignment identity, SchedulePatch, legality, transactional publication | O(1) small-map distance estimate, ALT/portal lower bound, fixed-cardinality fleet admission | fill-only volume, global nearest-task rematch, mutable shared scheduler state |
| route/field | oriented topology, exact route search, cache identity, immutable price epochs | persistent per-agent guide trajectory, lane/static/flow-aware A* objective, guide reuse | raw shortest-route following, globally enabled crowd price, live-mutated shared fields |
| joint | Atlas cell-based causalPIBT, LLLG, fairness, exact certificate | trajectory-distance view consumed by the existing PIBT interface | another one-step tie-break, dp_fork recursive globals, flow-blind LNS |
| executor | Atlas stage/order/certificate/GO-STOP and executed-action ledger | nothing unless identical-plan replay proves a material deficit | `default_planner` executor link or spatial rerouting in executor |
| parallel | immutable command snapshots and deterministic publication | independent route jobs over one sealed input; later independent Macro-5 workers | background mutation of a published plan, shared RNG/cache writes, async adoption |
| dispatch | exact map signatures and per-profile pins | room/orz fleet policies, random static artifact, fulfill trajectory profile | dimension-only activation, global default inferred from one map |

### 3.1 Why the scheduler is not copied wholesale

`dp_fork` first reduces candidate cost to a cheap field/ALT lookup. Atlas currently
performs Manhattan preselection and may run oriented A* for retained candidate pairs.
The immediate missing mechanism is cheap distance supply, not a more elaborate matcher.

Atlas already has transactional unopened-task reassignment, and the registered global
distance/reassignment arm was NULL. `fill_only` engaged fully and was HARM. Therefore:

1. port distance service parity first;
2. keep cardinality fixed;
3. reconstruct exact routes only for accepted assignments;
4. reopen congestion-aware rematching only if a shadow regret ledger proves headroom.

### 3.2 Why the planner is the primary transfer surface

Both planners now use a cell-based causalPIBT shape. The decisive difference is the
potential it descends:

- dp_fork constructs persistent trajectories with lane, static, opposite-flow, and
  vertex-flow terms, then ranks cells by distance to those trajectories;
- Atlas usually descends an independent goal field, with LLLG only on two exact small-map
  signatures and several pricing/route mechanisms still gated or incomplete.

The primary parity mechanism is therefore an Atlas-native **TrajectoryService**, not a
PIBT rewrite.

### 3.3 Why the executor remains unchanged

Existing conservation evidence says most staged Atlas motion completes. The large loss is
before staging: assignment, route supply, global path shape, and joint selection. Executor
work begins only if an identical accepted-plan replay shows a material task or completion
deficit. Without that receipt, executor replacement is a KILL.

## 4. Target architecture

```text
framework observation
  -> immutable LiveSnapshot + AssignmentGeneration + ExecStatusSnapshot
  -> exact MapProfile by registry signature
  -> AtlasDistanceService
       small: reverse cell fields, O(1) query
       large structured: ALT + portal lower bound
       exact route: only after assignment acceptance
  -> optional FleetAdmissionPolicy
  -> legal scheduler patch
  -> immutable TrajectoryProblem
       accepted assignment identity
       observed and committed robot states
       persistent prior trajectory bank
       lane/static artifact versions
       sealed directional flow epoch
  -> TrajectoryService
       reuse valid suffixes
       rebuild invalid/missing paths
       bounded global objective relaxation
  -> existing Atlas RouteGuide / LLLG views
  -> existing Atlas causalPIBT or registered LLLG
  -> complete certified PlanGeneration
  -> existing Atlas temporal order and executor
```

Production Atlas must neither include nor link dp_fork. The reference implementation is
used only to derive differential fixtures and algorithm contracts. Atlas types own all
runtime state.

## 5. Atlas-native module boundaries

The plan uses existing modules where they already express the correct contract. New files
are introduced only when an existing file would exceed its responsibility or size bound.

```text
atlas/distance/{distance_service,small_field_index,landmark_index,portal_index}.{h,cpp}
atlas/guide/{trajectory_bank,directional_flow,static_action_field,trajectory_search,trajectory_service}.{h,cpp}
atlas/guide/{trajectory,trajectory_objective,trajectory_telemetry}.h
atlas/runtime/{map_profile,fleet_admission,route_worker_pool}.{h,cpp}
```

Narrow integration edits are expected in:

- `atlas/schedule/greedy_scheduler.{h,cpp}` to consume a distance interface;
- `atlas/integration/controller_runtime.{h,cpp}` to build immutable epochs and select
  the registered map profile;
- `atlas/joint/route_guide.h` or its existing producer to consume accepted trajectories;
- Atlas build/test registration owned by the Atlas subproject.

Protected framework, root Makefile, `default_planner/**`, `scripts/**`, and harness files
remain owner actions. The implementation worker reports required owner diffs but does not
apply them.

All new production files remain below 800 lines, normally 200-400. Functions stay below
50 lines and use immutable value publication. A builder may mutate private scratch while
constructing a value; no published object exposes mutation.

## 6. Core data contracts

### 6.1 Distance service

```cpp
struct DistanceEstimate { int lower_bound; DistanceSource source;
                          ArtifactVersion version; bool exact; };
class AtlasDistanceService {
public:
    DistanceEstimate estimate(int from_cell, int goal_cell) const;
    RouteResult exact_route(const RouteRequest&, WorkBudget&) const;
};
```

Required properties:

- no route search or allocation in `estimate()`;
- small-map queries are O(1) after build;
- ALT/portal estimates never overestimate exact cell distance;
- exact route generation is deadline/cap bounded and returns no partial route;
- artifact and map hashes are carried in every answer;
- the scheduler cannot silently mix estimates from different map versions.

### 6.2 Persistent trajectory bank

Each robot's accepted trajectory records:

```text
robot id; assignment generation; task/errand identity
source observed state; committed residual; cells/actions; cursor/suffix
objective, artifact, and flow versions; validity/invalidation reason
```

The bank is published as one immutable generation. A suffix survives only while its task,
source state, residual action, map profile, and objective versions remain compatible. No
time-only eviction may invalidate a correct route, and no stale task route may survive an
assignment generation change.

### 6.3 Directional flow epoch

The flow epoch counts directed departures from accepted trajectories, not unexecuted search
proposals. It closes exactly:

```text
sum(directed_departures) == sum(valid trajectory cell transitions)
unknown == 0
epoch map/assignment/profile versions match every consumer
```

The objective begins with the dp_fork-compatible integer terms:

```text
opposite_flow(u,v,d) = (out[u,d] + 1) * out[v,opposite(d)]
vertex_flow(v)       = sum_d out[v,d]
```

The two terms are separate ablations. Vertex volume is not silently bundled with the
opposite-flow term because prior Atlas crowd pricing was harmful.

### 6.4 Static action field

Static guidance is an Atlas-format, map-hashed, orientation/action-dependent artifact. It
is loaded once, validated fully, then published immutable. A missing, corrupt, mismatched,
or unsupported artifact makes the arm inactive and produces an explicit refusal receipt.

The initial random artifact may be regenerated from the documented algorithm or converted
once into Atlas's tracked format with provenance and license review. Production may not
open `src/dp_fork/ggo/rand_64.w` by path.

### 6.5 Fleet admission

Fleet admission changes which robots may receive **new** tasks; it never removes physical
robots or ignores them in planning/certification. Opened tasks remain locked. The first
implementation intentionally matches the simple deterministic reference policy so the
mechanism can be isolated:

```text
eligible robot ids: stable registered prefix
ineligible robots: no new assignment, still physical obstacles, still planned safely
```

A dynamic need-based admission policy is a different future node. It may not be bundled
with the static cap.

## 7. Map-specific implementation matrix

### 7.1 Maze: protect the current Atlas win

Current route: Atlas LLLG pin.

Policy:

- no dp_fork transplant is enabled by default;
- maze participates in every cross-map non-regression run;
- new field/trajectory/fleet nodes must be byte-inert unless separately approved;
- Macro-5 is governed by its own plan and cannot be bundled here.

Exit: current LLLG tasks and all truth gates are non-inferior. Any maze regression kills
the candidate's maze pin; it does not justify disabling LLLG globally.

### 7.2 Ironmini: protect the current Atlas win

Current diagnosis: Atlas's direct-field path works on the open industrial map. Tighter
distance and indiscriminate route supply have historically concentrated traffic and can be
harmful.

Policy:

- retain the direct-field planner;
- no ALT/static/trajectory policy is inherited globally from orz or fulfill;
- use ironmini as the scale and non-regression control;
- deterministic parallel route construction is tested only if route work becomes the
  measured owner, never merely because CPUs are available.

Exit: no candidate may ship globally after harming ironmini.

### 7.3 Room: LLLG plus controlled fleet shaping

Observed ratio after LLLG is still about `0.62`. dp_fork's distinguishing current policy
is a 100-agent active fleet cap, while Atlas schedules the full 150-agent fleet.

Node order:

1. **ROOM-CAP:** static Atlas fleet admission, reference point 100, default-OFF;
2. **ROOM-DIST:** O(1) scheduler candidate estimates, exact routes only after acceptance;
3. **ROOM-TRAJ:** globally priced persistent trajectories consumed alongside the existing
   LLLG plan selection, never replacing it silently;
4. only if residual assignment regret remains, run the already planned fixed-cardinality
   congestion rematch shadow before opening its solver.

Required factorial:

```text
LLLG on, cap off  -- current control
LLLG on, cap on   -- cap effect
LLLG off, cap on  -- diagnosis only, not a shipping candidate
```

KILL:

- active count changes but contention/starvation and tasks do not improve;
- cap merely converts assigned robots into obstructing idle bodies;
- LLLG engagement falls or crossing conflicts rise;
- any assignment is removed after pickup.

### 7.4 Random: static guidance plus global trajectory objective

Observed ratio is about `0.81`. dp_fork currently combines a static `rand_64.w` artifact,
live FW retention, and local-phi tie shaping. Atlas does not have an equivalent accepted
global trajectory on this map.

Node order:

1. **RANDOM-TRAJ-BASE:** persistent trajectory bank and consumer with all congestion terms
   zero, used only as a differential control;
2. **RANDOM-FLOW:** opposite-flow term in trajectory A*;
3. **RANDOM-STATIC:** Atlas-format static action field in the same objective;
4. **RANDOM-VOLUME:** vertex-flow term only if a 2x2 factorial proves it adds value beyond
   opposite flow and static guidance;
5. local-phi is considered only after the core terms, because it is a small tie effect and
   cannot substitute for a missing global objective.

The raw trajectory control is not a shipping candidate: previous shortest-route following
was harmful. It exists to prove that any win comes from the objective, not from route
following by itself.

KILL:

- static artifact loads but charged edges or executor-reaching decisions remain zero;
- trajectory concentration rises while the private objective claims improvement;
- a term wins only by increasing deadline cuts;
- random improves while maze/ironmini regress under an accidental global activation.

### 7.5 Fulfill: make lanes and flow act on the same persistent route

Observed ratio is about `0.64`. Atlas already has a validated alternating lane builder, but
dp_fork feeds lane and directional flow costs into complete guide trajectories before PIBT.

Node order:

1. **FULFILL-DIST:** remove exact candidate-route work from the scheduler hot loop;
2. **FULFILL-TRAJ:** persistent trajectories with the existing Atlas lane field in their
   A* cost;
3. **FULFILL-FLOW:** opposite-direction flow term over the accepted trajectory bank;
4. **FULFILL-VOLUME:** vertex term only as an isolated factorial;
5. deterministic batch construction only after the serial objective reaches parity.

The current 2500-agent screen does not engage dp_fork's 6000-agent cap, so copying that cap
cannot explain or close this observed gap. `fill_only`, route-supply volume, and universal
guide following are explicitly forbidden by their existing KILLs.

KILL:

- the route bank increases route count rather than improving route shape;
- same-direction lane traffic is charged as congestion and forced into detours;
- `held_contended` rises while `no_errand` falls, reproducing fill-only;
- lane coverage or connectivity differs between control and candidate without being the
  registered mechanism.

### 7.6 Orz: topology-aware distance plus fleet and guide admission

The current value is not freshly measured; the historical ratio is about `0.74`. A fresh
same-binary baseline is a prerequisite.

dp_fork's distinguishing policy is cap 1200, guide-share 80, admission fill, and ALT-backed
large-map estimates. Atlas previously showed near-total route lookup misses and enormous
search work on this class.

Node order:

1. **ORZ-BASELINE:** fresh provenance-closed Atlas/dp_fork comparison;
2. **ORZ-CAP:** isolated static fleet admission at the reference boundary;
3. **ORZ-ALT:** landmark lower bound for scheduler candidate pricing;
4. **ORZ-PORTAL:** portal hierarchy only if ALT recall or route detour remains insufficient;
5. **ORZ-ADMISSION:** bounded guide-share/admission so expensive exact route work reaches
   the right robots;
6. **ORZ-TRAJ:** persistent topology-aware trajectories with directional pricing.

Iron's true-map ALT collapse does not ban ALT on orz; it bans a global large-map policy.
Orz must pass its own exact-signature gate, while iron remains unchanged.

KILL:

- the cap's task gain is bought by deadline overrun or stranded tasks;
- ALT violates lower-bound parity or increases corridor concentration;
- guide admission changes route volume without improving executor-reaching progress;
- portal preprocessing exceeds the registered memory profile or mismatches the map hash.

## 8. Implementation nodes

Every node below is a separate approval and commit. Support-only nodes may land without a
behavior gate only when they are unreachable from production and tested as pure libraries.

### P0: comparison and provenance prerequisite

Owner actions only:

- register the live Atlas engine/controller and banner expectations in the protected
  harness configuration;
- ensure every new gate has benchmark environment passthrough;
- calibrate A/A under the exact resource key;
- require exact map/agent/task/delay/binary/source hashes;
- reject dirty or mixed-build runs.

Exit: `lorrh ab` can compare Atlas and dp_fork in one binary and refuses silent-inert,
different-build, or different-instance arms.

### D0: distance differential fixtures

RED first:

- small-field answers against exact BFS on maze/room/random;
- ALT lower-bound inequality against sampled exact distances on orz;
- portal lower-bound and disconnected-component cases;
- stable answers across build order and thread count;
- zero allocation/search calls in the query hot path.

GREEN: framework-free Atlas distance modules only. No production behavior.

### D1: scheduler cheap-distance consumer

Gate: proposed `LORR_ATLAS_SCHED_DISTANCE`, default OFF.

Behavior: candidate pre-rank and chain estimate use `AtlasDistanceService`; exact oriented
route reconstruction remains only after assignment acceptance.

Engagement:

```text
candidate_estimate_queries > 0
candidate_exact_routes_avoided > 0
accepted_exact_routes == accepted route demand
candidate_recall against the old exact top-K recorded
executor-reaching assignment count > 0
```

KILL: recall falls below the pre-registered bar, legality differs, p99 grows, or tasks do
not improve on the target map.

### F0: static fleet admission primitive

Gate: proposed `LORR_ATLAS_FLEET_CAP`, default 0/off.

RED first:

- opened tasks stay owned;
- ineligible robots receive no new tasks;
- all robots remain physical planner/certificate obstacles;
- unset and cap >= fleet are byte-identical;
- schedule publication remains generation-consistent.

First effect nodes: room, then orz. Values are reference points, not global defaults.

### T0: immutable trajectory bank

Pure support node, production unreachable.

RED first:

- suffix reuse after observed progress;
- invalidation on assignment, residual, map, field, or price-version change;
- no invalidation on unrelated robot changes;
- immutable generation publication;
- route and transition closure.

### T1: trajectory objective and serial search

Pure support node, production unreachable.

RED first:

- lane/static/opposite-flow/vertex terms each change a known path independently;
- self-flow is excluded exactly once;
- integer overflow saturates or refuses, never wraps;
- deadline cap returns no partial route;
- same seed/input yields identical bytes;
- reference-compatible micro-fixtures without production linkage.

### T2: accepted TrajectoryService

Gate: proposed `LORR_ATLAS_TRAJECTORY`, default OFF.

Behavior: construct/reuse a complete accepted bank, then feed the existing Atlas RouteGuide
consumer. A deadline cut retains the previous compatible complete bank or falls back to the
current Atlas field; it never publishes a partial mixed generation.

Engagement must reach execution:

```text
required, reused, rebuilt, unreachable, cut, missing close exactly
trajectory-selected actions > 0
trajectory-selected actions published > 0
trajectory-selected actions staged > 0
trajectory-selected actions observed-progress > 0
```

The private path score is diagnostic only.

### T3: directional flow objective

Gate: proposed `LORR_ATLAS_TRAJECTORY_FLOW`, default OFF and dependent on T2.

First arm contains opposite-flow only. Vertex volume is T4, a separate node. Flow reads a
sealed bank generation. The initial relaxation order is deterministic serial Gauss-Seidel;
a parallel Jacobi rewrite is not smuggled into this node.

KILL: flow residue, stale epoch, concentration increase, deadline regression, or no task
gain despite engagement.

### T4: vertex-volume factorial

Gate: proposed `LORR_ATLAS_TRAJECTORY_VOLUME`, default OFF and dependent on T3.

This node exists because dp_fork's objective contains the term, but Atlas's prior crowd
price was harmful. It ships only if the 2x2 factorial proves incremental value beyond
opposite flow and static/lanes. Otherwise it is registered KILL and T3 remains valid.

### G0: static action artifact

Gate: proposed `LORR_ATLAS_STATIC_GUIDE`, default OFF.

First profile: exact registered random map. RED tests cover hash, dimensions, action values,
missing/corrupt data, deterministic load, and objective engagement. No fallback to a nearby
file or map name.

### A0: bounded guide admission

Gate: proposed `LORR_ATLAS_GUIDE_ADMISSION`, default OFF.

First profile: orz only. It allocates existing route work; it may not increase the total
route-supply budget. RED tests pin stable selection, fairness rotation, assignment locks,
and no starvation of permanently omitted robots.

### P1: deterministic route worker pool

Gate: proposed `LORR_ATLAS_ROUTE_THREADS`, default 1.

Dependency: the serial objective already wins and route construction is measured as its
budget owner.

Contract:

- one immutable input snapshot;
- one output slot per robot/request;
- private search scratch and RNG per worker;
- stable reduction and publication order;
- `threads=1` and `threads=N` byte-identical accepted banks;
- worker stop/join before publication and final telemetry.

Speedup or CPU utilization alone is not a WIN. The node must increase accepted valid route
work and tasks without changing answers.

### X0: post-parity Atlas-only search

This is not opened until D/F/T/G/A nodes reach dp_fork parity. Candidate work includes the
separate Macro-5 plan and extending LLLG to a newly registered map. Online SA/LNS remains
closed until its required correlation, oracle-uplift, writeback, and survival probes pass.

It may not be used to compensate for an unclosed distance/trajectory defect.

## 9. Telemetry and closure

New counters must distinguish planned intent from executor-reaching behavior.

### Distance line

```text
[ATLAS:DIST] source=small|alt|portal queries=... exact=... avoided=... recall=... cuts=... version=... closes=1
```

### Fleet line

```text
[ATLAS:ADMISSION] eligible=... ineligible=... assigned=... opened_locked=... cap=... profile=... closes=1
```

### Trajectory line

```text
[ATLAS:TRAJ] gen=... required=... reused=... built=... unreachable=... cut=... missing=...
             selected=... published=... staged=... progressed=... flow_epoch=... artifact=... closes=1
```

### Parallel line

```text
[ATLAS:ROUTE_PAR] threads=... jobs=... joined=... serial_digest=... parallel_digest=... equal=1
```

Every cumulative final record is emitted only from its owning thread after the lifecycle
quiescence contract. A heartbeat is never accepted as an episode total. Any residue or
ownership ambiguity makes the run invalid rather than selecting the favorable instrument.

## 10. TDD and verification ladder

Each node follows this order:

1. write focused unit RED and run it alone;
2. implement the smallest Atlas-owned code to make it GREEN;
3. add integration RED at the literal bridge/publication boundary;
4. run Atlas unit, contract, integration, Python-tool, dependency, and protected-diff guards;
5. run TSan for any ownership/publication/worker change;
6. verify gate unset is byte-identical to the current Atlas arm;
7. verify unset/on/off/garbage and banner identity;
8. local canonical screen for engagement and KILL only;
9. `lorrh ab` on the registered map;
10. only after a WIN, request a separate per-map pin node.

Required tests cover pure units; scheduler/planner/publication integration; canonical-profile
E2E truth gates; allocation, expansion, memory, and p99 contracts; and telemetry observer effect.

Coverage is measured on touched Atlas modules and must remain at least 80%. A broad aggregate
number cannot hide an untested new objective branch.

## 11. Effect and adoption ladder

For a candidate mechanism on one map:

```text
Step 1: Atlas current vs Atlas candidate
        proves the mechanism itself helps

Step 2: winning Atlas candidate vs dp_fork
        measures remaining parity gap

Step 3: candidate enabled on its exact map pin, disabled elsewhere
        cross-map non-regression

Step 4: fresh six-map Atlas-vs-dp_fork portfolio
        checks complete superiority
```

Every arm uses one binary and asserts:

- controller and mechanism banner tokens;
- source commit and binary hash;
- exact instance/map/task/agent/delay hashes;
- resource profile;
- no schedule/planner errors;
- no deadline/late-window failure;
- common ledger closure;
- mechanism engagement at the executor boundary.

Short-horizon screens route work. They never authorize a pin if the registered 3000-tick or
long-horizon gate disagrees.

## 12. KILL ledger carried into this plan

The following are not reopened by renaming them:

- fill idle robots or increase assignment/route volume as a throughput mechanism;
- global nearest-task or unopened-task reassignment without measured residual regret;
- raw crowd price enabled on every map;
- price in a PIBT tie-break instead of the objective;
- unpriced shortest-route following;
- guide every robot regardless of congestion/admission;
- flow-blind LNS or an objective validated only against itself;
- sequential priority perturbation called parallel search;
- background mutation of a live/published plan;
- thread count or CPU utilization called a score effect;
- executor rewrite without identical-plan headroom;
- global policy copied from an iron/orz/warehouse proxy;
- use of M0/live heartbeats without race-free final ownership;
- comparison of different binaries, source commits, or instance identities.

## 13. Recommended execution order

The order maximizes causal information and protects current wins:

```text
P0 comparison/provenance
  -> D0 distance fixtures
  -> F0 ROOM-CAP
  -> D1 ROOM-DIST
  -> T0/T1 trajectory foundations
  -> T2/T3 FULFILL-TRAJ/FLOW
  -> T2/T3/G0 RANDOM-TRAJ/FLOW/STATIC
  -> fresh ORZ baseline
  -> F0 ORZ-CAP
  -> D1 ORZ-ALT, then portal only if needed
  -> A0 ORZ admission
  -> P1 parallel route build only where measured compute-bound
  -> six-map parity gate
  -> X0 Atlas-only beyond-parity search
  -> six-map superiority gate
```

Why room cap comes before a broad planner build: it is a small isolated difference between
the current arms and can cheaply disprove a large part of room's gap. Why fulfill/random
trajectory work comes next: those maps expose the missing global objective directly. Why
orz comes after the distance foundation: its scale makes a wrong interface expensive and
hard to diagnose. Why SA/Macro-5 comes last: search cannot repair a missing or harmful
cost-to-go, and the current rules require separate preconditions.

## 14. Exit states

### Partial success

One or more map-specific Atlas pins improve with positive CI, but at least one map remains
below dp_fork. Report exactly which layer and map remain; do not report portfolio completion.

### Parity

Every map's Atlas/dp_fork lower ratio CI is at least 0.95, but one or more task-delta CIs
touch zero. Atlas is non-inferior, not superior.

### Complete success

Every canonical map has positive paired Atlas-minus-dp_fork CI, all gates close, and the
normalized portfolio CI is positive. Only this state satisfies this document's objective.

### Campaign KILL

The copied mechanisms engage but do not improve their claimed loss classes or tasks, or
required combinations repeatedly harm protected maps. Preserve the Atlas wins, register the
ceiling, and escalate to the separately gated beyond-parity architecture. Do not force a
global transplant to satisfy the document title.

## 15. Final architectural decision

The intended result is a strict superset, not a hybrid binary dependency:

```text
Atlas shell and safety
  + Atlas LLLG on proven small-map signatures
  + dp_fork-class cheap distance supply
  + dp_fork-class persistent globally priced trajectories
  + dp_fork-class per-map fleet/admission policies
  + deterministic parallel construction only where it changes delivered work
  + later Atlas-native Macro-5/SA only after its independent gates
```

`dp_fork` stays frozen as the scored control until the complete superiority gate passes.
There is no global switch to Atlas merely because a subset of maps wins. Submission profile
selection remains an owner decision after the evidence exists.
