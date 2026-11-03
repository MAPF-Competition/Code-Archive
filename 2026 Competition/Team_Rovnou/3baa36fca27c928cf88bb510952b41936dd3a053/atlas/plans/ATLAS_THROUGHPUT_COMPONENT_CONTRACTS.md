# ATLAS Throughput Component Contracts

Parent contract: `ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`

Measurement contract: `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`

Rule contract: `../RULES.md`

Status: v5; G0a-j/G1 and P4a-fulfil closed; G0k per-run; M1 active

## 1. Purpose

This document defines the scheduler, planner, executor, distance, congestion,
and resource contracts for the Atlas refoundation. It separates three things
that previous plans mixed:

1. the planner chooses a spatial action sequence at the slow cadence;
2. the executor stages that sequence and changes only its timing;
3. the simulator observation, not planner intent, proves execution.

Rovnou and `dp_fork` are read-only evidence sources. Production code and final
artifacts are Atlas-owned and do not include or link either tree.

## 2. Canonical 2026 boundary

### 2.1 Planner output

For each robot the planner publishes a finite row of grid-level actions:

- `FW`: enter the adjacent cell in the current orientation;
- `CR`: rotate clockwise in the current cell;
- `CCR`: rotate counter-clockwise in the current cell;
- `W`: a temporal wait hint at the current spatial state.

The planner never outputs fractional movement, counter increments, GO, or STOP.
It plans from the executor-provided predicted state after the accepted residual
queue. A robot already mid-action remains committed to that action.

`FW/CR/CCR` require `d` successful GO ticks. W does not advance a motion
counter. If explicitly staged, protected W is consumed by one actual W tick;
normally it is retained as a temporal hint and removed from the spatial queue.

### 2.2 Executor authority

`PlanIngress` may adopt a prefix, choose a commit cut, or replace an explicitly
supersedable unstarted suffix when generation and residual identity match. It
may not change the order or destination of the accepted `FW/CR/CCR` sequence.

At every execution tick `TickExecutor` outputs exactly one of GO or STOP. It may
pause, delay, or re-time actions using temporal dependencies, current real
positions, counters, geometric safety, and observed delay. It never chooses a
different cell or rotation.

### 2.3 Wait-hint contract

Planner `W` rows are interpreted during plan ingestion:

1. preserve every planner slot index, including W, before spatial normalization;
2. simulate the planner's nominal action schedule at action granularity;
3. derive ordered visits to shared cells, edges, portals, and corridor tokens;
4. retain W-derived ordering as a versioned `TemporalHintGraph`;
5. stage only the spatial `FW/CR/CCR` sequence by default;
6. stage an explicit W only when the selected Atlas profile declares that the
   exact wait duration is part of its spatial-contract realization.

Dropping a W without retaining its ordering information is invalid. Inventing a
new spatial action from a W is executor rerouting and is invalid. Temporal order
uses planner slots, never the compressed motion index; otherwise a W changes the
meaning of every later visit in a deep prefix.

Temporal claims are incremental across replans. When a visit survives the new
generation, its claim identity, age, resource-queue position, and planner slot
survive too. Revocation requires a task transition, route change, observed
deviation, valid suffix supersession, or another explicit causal reason.
Revoke-and-reappend of all claims is forbidden because it reorders work already
in flight and creates temporal thrashing.

### 2.4 Predicted state

After adoption the executor returns one predicted state per robot. Prediction
applies the committed action, retained residual, and newly accepted prefix under
nominal progress. It preserves orientation and action counters. Future random
delays are not guessed. Prediction identity includes the staged generation and
commit cut so the next planner cannot plan from an unrelated suffix.

### 2.5 Observation boundary

Queue completion and execution are reconciled only after the next protected
simulator state is observed. A planned or commanded action is never counted as
executed merely because the executor emitted GO.

## 3. Immutable map and live data

### 3.1 `MapArtifacts`

One immutable artifact owner is created during preprocessing. It contains:

- map checksum, dimensions, compact free-cell index, and components;
- oriented FW/CR/CCR adjacency;
- obstacle distance, local width, articulation, door, and corridor metadata;
- region partition, portals, overlay graph, and portal capacity metadata;
- landmarks and profile-specific reverse distance tables;
- static lane candidates;
- optional Atlas-format baked directional guidance;
- schema version, section checksums, and exact byte accounting.

No robot, task, delay, queue, or live congestion state is stored in it.

### 3.2 `LiveSnapshot`

One dynamic snapshot is built per planning window and shared by scheduler and
planner. It holds a `shared_ptr<const MapArtifacts>` plus:

- actual robot states;
- predicted planning-start states;
- current action, counter, orientation, and delay observations;
- revealed ordered tasks and accepted assignment ownership;
- residual queue identity, route cursor, and temporal-hint version;
- planning tick, action duration, and absolute deadline identity.

The map and task chain are not copied independently by the two entries.

### 3.3 Units

Distinct types are required for cell/oriented-state/robot/task/region/portal,
generation/snapshot/route/visit, bytes/work/deadline, and task/action/robot-tick
counts. A conservation equation may compare only one unit.

## 4. Cell potential, distance, and route service

### 4.1 Interfaces

```cpp
class CellPotentialService {
 public:
  PotentialProfile profile_for(const MapKey&) const;
  PotentialResult rank_cells(CellId goal,
                             std::span<const CellId> candidates,
                             WorkBudget&,
                             AbsoluteDeadline&) const;
};

class DistanceService {
 public:
  LowerBound lower_bound(const StateKey&, CellId goal) const;
  ChainLowerBound chain_lower_bound(const StateKey&,
                                    std::span<const CellId>) const;
  RouteResult route(const RouteRequest&, WorkBudget&) const;
  BatchRouteResult route_batch(std::span<const RouteRequest>,
                               WorkBudget&) const;
};
```

The services have different responsibilities. `CellPotentialService` gives one
coherent cell-to-goal ranking for the five causalPIBT candidates. It does not
generate actions. `DistanceService` reasons in oriented state space and
reconstructs legal FW/CR/CCR suffixes. Lower-bound calls are allocation-free.
Route searches use persistent, generation-stamped scratch. F1 implements
`route_batch` sequentially in stable request order for F1 parity. P2 may
parallelize it only through the P0 deterministic batch contract.

Both services receive the one absolute planning-window deadline and typed work
budgets. A check precedes every field/scratch/cache allocation and occurs inside
every unbounded expansion loop. A local operation cannot create a private later
deadline. Deadline or work exhaustion returns an explicit status without
publishing a partial route or a mixed-scale candidate rank.

### 4.2 Transition model

Exact route search uses oriented states and FW/CR/CCR transitions. Each action
has nominal cost `d` ticks. Goal-cell arrival accepts any orientation unless an
explicit downstream constraint says otherwise. Congestion prices are
nonnegative secondary costs and cannot invalidate an admissibility claim.

### 4.3 Small profile

When an explicit byte proof fits:

- reverse oriented fields are built for reusable active goals;
- `uint16_t` is used only after a diameter proof, otherwise `uint32_t`;
- cache admission uses reuse estimate, build cost, and exact entry bytes;
- reconstruction requires strict progress;
- equal-cost rotation may hold the field value only while orienting toward a
  uniquely progress-decreasing FW successor;
- the known stay/rotation Bellman fixed point is a mandatory RED fixture.

No loop detector is accepted as the primary cure for a non-progressing field.

The joint cell potential is a reverse four-connected cell distance. It excludes
orientation by design. Orientation remains in exact route reconstruction and in
the action compiler, not in the primary cell claim score.

### 4.4 Medium profile

Medium profiles combine compact free-cell indexing, bounded reverse-field LRU,
static landmarks, and local exact search for selected requests. Eviction cannot
invalidate published routes because route actions or versioned route storage own
their suffixes.

### 4.5 Hierarchical profile

Large or topologically sparse maps use regions and portals:

1. locate local entry and exit portals;
2. search the static overlay with admissible portal/landmark bounds;
3. perform bounded local oriented search at both ends;
4. reconstruct and persist the suffix region by region;
5. repair only invalid local segments.

Per-goal state is bounded by relevant portals plus local suffix data. No backend
may allocate `O(map_cells * active_goals)`.

Large-map causal ranking also uses the overlay: portal/landmark lower bounds plus
bounded local exact refinement. Manhattan-only ranking is a deadline-safe
migration bridge, not an accepted hierarchical profile, because walls and
topological bottlenecks can reverse its successor order.

### 4.6 Profile composition

The first registered combinations are deliberately disjoint:

- small/dense: reverse or bounded fields plus corridor lanes;
- open random: fields plus full-path flow prices and optional baked guidance;
- hierarchical game/industrial: portal routes plus portal prices;
- fulfilment/warehouse: the separately registered industrial profile, because
  their proven lane penalties and supply bottlenecks are not interchangeable.

Portal routing is not implicitly combined with dense lane/flow fields. A cross-
profile composition is a new node with its own route-validity and task gate.

### 4.7 `RouteStore`

A persistent route stores source snapshot, assignment identity, oriented action
suffix, resource sequence, cursor, residual digest, price/policy version,
invalidation reason, age, and repair count. Planning cadence alone does not
invalidate it. Task transition, spatial deviation, policy-version change, or
bounded age may request repair.

Every request closes exactly once as reused, built, repaired, unreachable,
deadline-cut, or missing. Accepted writeback is reconciled through plan ingress
and staged execution. A route that is computed but never published or survives
less than its registered horizon is not counted as supplied.

## 5. Scheduler contract

### 5.1 Evidence boundary

Existing measurements close several assignment heuristics, not the entire
scheduler axis. Deadhead minimization and selected congestion-aware matchers
regressed on measured maps; spreading on the incumbent default path and hidden-
regime chain assignment are not globally proved closed.

The initial objective is therefore Pareto dominance: incumbent-class completed
tasks at substantially lower asymptotic and wall cost, with stronger ownership
safety. A scheduler score-gain claim requires its own fixed-planner/executor A/B.

### 5.2 Ownership

Opened assignments and valid locked assignments are preserved. Candidate work
contains only free robots and revealed unowned tasks. Publication is one guarded
`SchedulePatch` against the source snapshot. Deadline or identity failure keeps
the previous complete legal vector.

### 5.3 Sparse candidate graph

`CandidateIndex` uses cell/region/portal buckets, top-k lower bounds, cross-
region edges, current tentative assignments, reverse task coverage, and a small
deterministic audit sample. `k` is a per-profile policy, not one global cap.

Candidate recall is measured against a wider graph. Missing reachable tasks
expand candidate generation before the matcher is made more sophisticated.

### 5.4 Cheap chain cost first

The base edge cost uses allocation-free chain lower bounds, first-progress
latency, required turns, region/portal demand, churn, wait age, and stable IDs.
Exact first-leg or chain routes are requested only for selected refinement
edges. A scalar distance gain cannot outweigh a predicted task closure.

### 5.5 Matcher escalation

S0 first implements deterministic sparse greedy/auction behavior that always
owns a complete assignment. Cost scaling or min-cost flow is forbidden until a
recall-correct audit demonstrates measurable assignment regret and a task-causal
mechanism. Deadline expiry returns the best complete legal vector.

### 5.6 Scheduler superiority

With planner and executor fixed, Atlas scheduler must show:

- zero ownership/schedule errors;
- completed tasks not below the baseline beyond the per-key floor;
- bounded candidate work and registered p99 at 10,000-robot scale;
- lower or equal planning share than the incumbent scheduler;
- no starvation of reachable unowned tasks.

Only a positive task CI permits a scheduler score-gain claim.

## 6. Planner contract

### 6.1 Internal intent versus published action

The main joint decision is cell-space causalPIBT. It does not rank actions and it
does not put orientation into the primary goal-distance key. For robot `i` at
cell `u`, the candidate set is the four traversable neighbors of `u` plus `u`.
The candidates use one coherent `h(cell, goal)` profile. Equal distance is
resolved by forward-cell preference, then a deterministic counter-based stream
keyed by robot, rollout step, and candidate cell.

The selected neighbor becomes `CellIntent` and is claimed before an action is
compiled. This is not a lossy facing filter:

1. selecting `u` compiles to W;
2. selecting the cell currently ahead compiles to FW;
3. selecting a side neighbor compiles to the one CR/CCR that turns toward it;
4. a 180-degree target uses the registered deterministic first-turn policy;
5. the neighbor claim remains reserved while the robot turns toward it;
6. every published row is already FW/CR/CCR/W;
7. the executor never sees or interprets a cell intent.

The refuted orientation-native ranker stays sealed. It may reopen only with a
new mechanism, the fixed-point RED test, and a paired win over the cell-intent
form. Exact oriented route generation remains mandatory in every form.

If an exact potential cannot answer all candidates within budget, the planner
selects one fallback profile for the entire robot and re-scores all candidates.
Comparing an exact value for one cell with Manhattan/portal bounds for another is
invalid. An unreachable and an unknown result are distinct.

### 6.2 Explicit-stack PIBT

The joint kernel is non-recursive. Frames contain agent, inherited priority,
candidate cursor, blocker, requester-claim checkpoint, reservation delta, guide
cursor, and resource claim. Work is bounded by frames, candidate expansions,
and resolution calls.

At the start of a priority-inheritance chain, the root origin is marked
unclaimable by descendants. Failure semantics match the reference causalPIBT:
an inherited robot that cannot vacate claims its own cell and stays decided; the
requesting robot releases only its failed candidate and tries the next one.
Rolling back the decided lower robot would be a different algorithm and is not
silently substituted. A committed/mid-action robot is a constrained body, not a
freely pushable cell occupant.

Occupancy, decision, blocked-origin, claim, checked, and frame storage is owned
and reused by a generation-stamped arena. A rollout step clears only touched
cells/robots. Allocating or zeroing `O(map_cells)` arrays per step is forbidden,
even when a local small-map task screen looks acceptable.

After claims are selected, non-recursive `ForwardVacateCheck` validates each FW
dependency.
An FW remains only if its destination is empty or its current occupant has a
valid forward-vacate chain. Failure demotes the dependent front without changing
its destination. This check belongs to the planner before publication. The
executor may later STOP the action, but may not solve the spatial dependency by
choosing another cell.

Priority is lexicographic: committed action, task closure, errand completion,
resource inheritance, wait age, route progress, then rotating stable ID. Opaque
weighted priority tuning requires executor-reaching counters and an ablation.

### 6.3 Components

F2 discovers action-tube/resource interaction components and solves them
sequentially in stable order. A later P2 node may introduce parallel solving
only after a deterministic resource-token/calendar partition. An over-budget
component retains its best certified prefix and reports an explicit unresolved
reason.

### 6.4 Rolling prefix

Depth is derived from communication cadence, execution tick, and `d`, then
limited per robot by residual depth, route confidence, delay/congestion risk,
task transition, and registered map cap. A plan identifies a commit cut:

- committed front and actions before the cut are immutable;
- replacement after the cut is allowed only when source digest and predicted
  boundary state match;
- otherwise the generation is rejected without queue mutation.

Cadence-derived depth greater than two is coupled to a temporal-order profile.
The order graph is built from true planner slots before W normalization. A deep
profile without temporal order is invalid and cannot be selected by a
submission map profile. Temporal order at shallow depth may be task-null without
ceasing to be the prerequisite for a safe deep prefix.

### 6.5 Planner superiority

Planner isolation fixes scheduler and executor for both arms. Atlas planner must
show legal action rows, no systematic all-W with reachable work, bounded route
supply, and the registered map-class task ratios. Full-stack task counts are
informational until S0 supplies the Atlas scheduler.

Liveness means observed counter/cell/errand/task progress. In-place rotations do
not reset a stuck streak. A closed occupied-goal ring with no vacancy is an
honestly reported unresolved/no-vacancy configuration; it is not evidence that
rerouting or spinning solved the fixture.

## 7. Executor contract

### 7.1 Plan ingress

`PlanIngress` validates generation, row boundaries, commit cut, source residual,
and public-plan digest. It builds the spatial staged queues and
`TemporalHintGraph` atomically. On mismatch it keeps the old valid queues.

### 7.2 Tick execution

For each tick:

1. reconcile protected staged queues and the latest observed counters;
2. mark externally delayed robots forced STOP;
3. form candidate GO for nonempty staged fronts;
4. apply temporal ordering hints;
5. certify the fleet GO subset against official geometric resolution;
6. emit GO/STOP only;
7. wait for the next observation before popping/completing telemetry.

The executor may never replace FW with a different motion, change a destination,
or start a new action while the current counter is nonzero.

Planner claims and PIBT inheritance never cross this boundary. The executor can
enforce W-derived temporal order and select a safe GO subset, but cycle-breaking
that requires a new spatial cell is necessarily a new planner generation.

### 7.3 Executor headroom is conditional

The existing platoon-tax kill is valid for the measured orz/maze regime and
current planner distribution. It is not a global theorem: random and warehouse
had higher eligible ceilings, and a new planner changes staged traffic. Executor
headroom is remeasured after F2 and P4. No executor rewrite begins unless the new
eligible population crosses its pre-registered reopening bar.

### 7.4 Executor superiority

Recorded identical plans and delays are replayed through both executors. Atlas
must provide:

- zero invalid spatial edits and official-resolution parity;
- completed tasks not below baseline beyond the calibrated floor;
- no greater forced-wait rate unless required by geometry/delay;
- bounded p99 below the tick budget;
- correct predicted states and closed queue/tick ledgers.

Safety/observability dominance plus task non-inferiority is a valid executor
win. A positive task CI is required to claim executor score gain.

## 8. Congestion and guidance

### 8.1 Executed-load truth

Resource load separates intended, staged, commanded, and next-observation-
confirmed use. Full-path rerouting uses executed history; a one-step penalty
that can only stop an agent is a sealed failed mechanism.

### 8.2 Corridor lanes

Lanes require connectivity proof, bounded soft costs, direction hysteresis,
starvation bounds, and escape capacity. Pins are per map, not per broad name:
maze favors a soft lane regime; fulfilment and warehouse evidence must remain
separate because their strong-penalty conclusions differ by layout and run.

### 8.3 Flow and portal prices

Open-map flow prices live in the full route cost so an agent can reroute. Portal
profiles price portal resources. Dense flow and portal composition is not
assumed. Every price update is bounded, versioned, and deadline-aware.

Workers receive `shared_ptr<const EdgePriceSnapshot>` and return immutable
`PricedRouteResult` plus sorted edge-use deltas. `FlowReducer` merges by stable
batch/agent/route identity. One bounded sequential update creates a new snapshot
between blocks or outer iterations; workers never mutate the live snapshot.
Full-fleet stale-price Jacobi is not assumed equivalent to the measured
Gauss-Seidel form. Block size and cadence are registered behavior knobs.

### 8.4 Static guidance

Atlas may load an Atlas-format baked directional field produced during legal
preprocessing. It is schema/checksum validated, default-OFF, and pinned per map.
An existing field from another controller is evidence, not a production link.

### 8.5 Persistent repair

Guides are repaired locally by invalidation, task transition, measured stall,
and age. The supply ledger accounts for required, reused, built, repaired,
deadline-cut, unreachable, and missing routes.

### 8.6 Guidance names are contracts

Three mechanism classes remain distinct:

- static guidance is a checksum-pinned offline artifact;
- persistent local repair rewrites invalid `RouteStore` segments and survives
  across planning windows;
- soft time reservation proposes conflict costs from an immutable temporal
  snapshot and needs deterministic reduction.

A configuration enum without a production route-cost consumer is not a
mechanism. Existing shared-state `LocalPhi` code is the third class, not a proof
that the second exists, and cannot be called parallel until its update semantics
are explicitly changed and remeasured.

## 9. Parallel, memory, GPU, and preprocessing

### 9.1 Persistent worker pool

The pool is initialized once from the available CPU set and a named reserve for
framework/executor work. Parallel nodes cover route batches, candidate costs,
independent components, guide repair, price-snapshot route solves, and sampled
audits.

T=1/T=N byte identity is required in fixed-work test mode. Production wall-time
mode may finish more deterministic batches at T=N; the accepted result must be
the same stable prefix of batch IDs, not a timing-dependent merge.

### 9.2 Immutable reduction

Workers return immutable results sorted by `(batch_id, object_id)`. There is no
shared RNG, unordered concurrent insertion, or worker mutation of global flow,
cache, route, or assignment state. Counter-based streams are keyed by object.

### 9.3 Memory profiles

The exact registered limits live in the measurement registry. Every cache
atomically reserves bytes before allocation and reports current/peak/admitted/
evicted/rejected bytes. OOM stops the profile; it never selects legacy code.

### 9.4 GPU

GPU work begins only after CPU phase telemetry proves a homogeneous batch
bottleneck. A service needs a CPU twin, preallocated buffers, transfer/launch/
synchronization timing, and an end-to-end task win. The final build selects one
Atlas backend; missing required GPU/artifacts fails visibly.

### 9.5 Offline preprocessing

Preprocessing may build topology, regions, portals, landmarks, reverse tables,
lane candidates, static guidance, scratch layouts, and worker shards from the
known map. Artifacts carry schema, map checksum, parameters, bytes, and section
checksums and stay inside the allowed artifact budget.

### 9.6 Offline versus online optimization

Offline CMA/SA may parallelize independent fitness evaluations and emit only a
versioned static artifact. Online search is a different contract: a single
state-dependent Metropolis chain is sequential, while independent chains are a
best-of-K selector. No online engine is built until its candidate score has
greater than 0.40 correlation with realized outcome, oracle best-of-K uplift is
at least 10%, accepted writeback reaches staging at least 80% of the time, and
the route/action survives two windows absent causal invalidation. Passing these
probes permits an experiment, not shipment; a positive task CI remains required.

## 10. Telemetry contracts

Production ledgers use separate units and identities:

- assignment tasks: available, assigned, unassigned, invalidated;
- route legs: required, reused, built, repaired, unreachable, cut, missing;
- plan actions/visits: generated, published, adopted, staged, residual, trimmed,
  rejected, completed;
- robot ticks: forward, rotation, explicit W, external delay, dependency STOP,
  empty queue, model veto;
- task cycles: reveal-to-assign, assign-to-first-progress, errand service,
  inter-errand transition, closure.

The 2x headroom ledger assigns every non-delay lost opportunity to exactly one
owner: no assignment, missing route/potential, insufficient published prefix,
planner contention/vacate failure, executor STOP on a staged front, external
delay, or legal non-closing motion/turn service. It closes separately at task,
window, action, and observed robot-tick units; categories never overlap.

Temporal-order telemetry retains planner slot, compressed spatial index, order-
cut reason, published/staged/completed/superseded counts, and policy/depth
identity. This prevents a W from silently shifting the claimed temporal order.

Always-on summaries include phase p50/p95/p99, deadlines/late windows, worker
utilization, bytes/RSS, route coverage, queue survival, recall, and task cycles.
Detailed traces are bounded, sampled, default-OFF, and A/A decision-identical.

Required liveness summaries include `rotations_while_stuck`, consecutive
no-counter-progress, no-cell-progress, no-errand-progress, causal push failures,
root-cycle vetoes, forward-vacate demotions, potential `unknown/unreachable`, and
fallback-profile selections. None is named `executed` until next-observation
reconciliation confirms it.

## 11. Migration-only differential fixtures

The Atlas legacy-name scan covers every compilable file under `atlas/`, including
contract tests. Therefore a source fixture that includes a reference controller
cannot live there.

Temporary differential drivers live in an owner-controlled external quarantine
such as `tests/atlas_migration/`, are excluded from Atlas/deletion build graphs,
and generate provenance-pinned golden vectors. Atlas tests consume only the
goldens and contain no legacy includes or symbols. The quarantine is sealed or
removed at V2; the Atlas goldens and independent invariants remain.
