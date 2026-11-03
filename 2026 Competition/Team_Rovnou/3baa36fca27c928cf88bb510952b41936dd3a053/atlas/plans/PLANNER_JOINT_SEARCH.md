# Joint Search: Certified Rolling Horizon

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Depends on: [Planner foundation](PLANNER_FOUNDATION.md)
Implements: A3, A5, A6, A8, A9

## 1. Purpose

Independent oriented routes are necessary but unsafe. This layer turns them
into a rolling, jointly executable plan without constructing a fleet-wide dense
time-expanded graph.

The central design is:

```text
persistent route supply
  -> exact tube interaction graph
  -> deterministic seed prefix
  -> local conflict-component repair
  -> exact resolver certificate
  -> immutable PlanGeneration
```

The first implementation certifies one spatial action per robot. Multi-action
horizons, local search, parallel replicas, and annealing are added only after
that vertical slice runs remotely.

## 2. Plan representation

Proposed files:

```text
atlas/joint/resource.h
atlas/joint/action_visit.h
atlas/joint/interaction_graph.h/.cpp
atlas/joint/order_constraints.h/.cpp
atlas/joint/reservation_calendar.h/.cpp
atlas/joint/priority_seed.h/.cpp
atlas/joint/tube_priority_repair.h/.cpp
atlas/joint/component_solver.h/.cpp
atlas/joint/rolling_horizon.h/.cpp
atlas/joint/resource_coordinator.h/.cpp
atlas/joint/neighborhoods/*.h/.cpp
atlas/core/plan_generation.h
```

### 2.1 Spatial route and temporal realization

A `Route` is a spatial action sequence. A `TimedVisit` is the planner's
realization hypothesis:

```text
robot_id
route_action_index
action
start_tick
successful_tick_index
TubeState before/after
BoxMotion for this tick
resource_signature
```

The executor may delay a visit but cannot change its spatial action. Therefore
`PlanGeneration` separates:

- `route_suffixes`: spatial contract;
- `commit_prefix`: actions safe to adopt now;
- `order_constraints`: relative visit order inferred during planning;
- `predicted_states`: estimates, explicitly not promises;
- `speculative_suffix`: useful route supply beyond the certified prefix.

Only the commit prefix is safety-critical. Speculative actions may be trimmed or
repaired before staging.

### 2.2 Front and candidate generations

`front_generation` is immutable after publication. A planner call creates a new
`candidate_generation` from one `EpisodeSnapshot`. Adoption requires:

- snapshot generation matches the expected planner input;
- all committed actions in the live executor are preserved;
- task/errand ownership is still valid;
- every commit-prefix tick passes Atlas resolver validation;
- every staged spatial action is a prefix of the selected Atlas route;
- the candidate objective is not worse under the configured adoption rule.

Publication is one atomic handle swap. A deadline cannot expose a half-built
calendar or a partially modified route vector.

## 3. Exact interaction model

### 3.1 Two-stage conflict detection

The protected simulator's swept-square result is authoritative. For speed,
ATLAS uses:

1. a conservative spatial/resource prefilter;
2. exact `BoxMotion` and `atlas::resolve` checks for every surviving candidate.

The prefilter may over-connect components but may never hide an exact collision.
It includes each cell touched by the swept rectangle and neighboring resources
within the safety-square margin.

### 3.2 Resource keys

Resources are explicit and typed:

- cell occupancy interval;
- directed forward traversal;
- in-cell rotation interval;
- portal/choke traversal;
- optional local intersection group.

A resource key is a planning acceleration, not the collision law. Two visits
sharing no key may be assumed independent only after a construction proof shows
the key expansion covers every possible exact box overlap for the configured
agent size.

### 3.3 Tick expansion

Each high-level motion action (`FW`, `CR`, `CCR`) expands to `d` successful tick
motions. A planner `W` is temporal metadata unless deliberately staged; an
executor `STOP` or stochastic delay shifts later visits without consuming the
current spatial action.

During candidate simulation, ATLAS carries the full `TubeState` and calls the
same `next_state`/`resolve` kernel used by the executor. It does not approximate
a 3-tick forward as a cell teleport. Tests cover all `d` in the supported range,
even though the provided instance JSONs in this checkout use 3.

## 4. No global mutable TPG

The 2026 problem needs temporal ordering, but a location-indexed, fleet-wide,
ever-growing TPG is not the Atlas architecture.

`OrderConstraint` is versioned and visit-specific:

```text
before = (robot, route_action_index)
after  = (robot, route_action_index)
resource
generation
expiry visit
reason
```

Constraints are created only inside an interaction component. They expire when
the relevant visits are consumed or the generation is replaced. The graph is
stored as component-local compact adjacency and is acyclic by construction. A
cycle is not "released" because the official resolver vetoes dependency cycles;
it triggers route/order repair.

The executor receives only the active frontier needed for staged visits. It
does not scan all historical constraints per tick.

### 4.1 Parallel scalability

TPG-like construction scales because:

- interaction components are found from immutable proposed visits;
- independent components build constraint graphs independently;
- worker outputs contain no shared node IDs beyond stable visit keys;
- merge is a deterministic concatenation sorted by component key;
- cross-component constraints are impossible by the conservative interaction
  graph proof; any boundary contact merges the components before solve.

If one component contains most of the fleet, component parallelism naturally
collapses. ATLAS then uses sequential deterministic seed plus optional
neighborhood replicas inside that component; it never pretends the TPG itself
scales linearly.

### 4.2 Small-map behavior

On maze/room maps the interaction graph may be nearly connected. The profile
uses one compact graph, exact resource calendars, and deterministic local
repairs. It avoids thread launch and merge overhead, but retains the same visit
and resolver contracts. Small maps are not routed through an open-map shortcut.

## 5. A3: one-action certified seed

The first remotely runnable joint planner has a deliberately small contract.

### 5.1 Inputs

- current immutable robot states including counters;
- one persistent oriented route per assigned robot;
- task criticality/opened status;
- latest staged-queue state;
- exact grid and action duration;
- call deadline.

### 5.2 Priority tuple

Robots are ordered by a stable lexicographic key:

```text
(committed action first,
 opened task before unopened,
 queue starvation urgency,
 next-errand completion within prefix,
 accumulated blocked age,
 deterministic rotating fairness epoch,
 robot id)
```

The fairness epoch is derived from simulation tick and fixed config, not a
global RNG. It prevents permanent low-ID starvation while preserving replay.

### 5.3 Seed procedure

1. committed robots request progress on the committed action unless delayed;
2. other assigned robots request the first action of their route;
3. unassigned/route-missing robots request `W`;
4. known delayed robots request `W`;
5. run the exact resolver over the whole vector;
6. turn vetoed noncommitted requests into planned wait/order metadata;
7. run `certify` so the surviving command vector is accepted verbatim;
8. publish one action per route plus predicted one-tick states.

This is not yet an optimized conflict solver. Its purpose is to prove the
state/action bridge, exact legality, staged queue, and remote wiring before more
search is added.

## 6. A5: multi-action rolling horizon

### 6.1 Horizon selection

The minimum useful commit coverage is derived from communication cadence:

```text
coverage_ticks >= ceil(min_communication_ms / execution_tick_ms) + safety_ticks
```

The spatial action count depends on `d`, committed counters, and predicted
stops. It is not a fixed number of cells. The planner may build a longer
speculative suffix, but only the deadline-safe certified prefix is adopted.

Deep commitment is not assumed beneficial. Prefix length is increased only when
empty-queue loss falls without reducing remote tasks. The known random-map
regression from deep commit is treated as a warning, not ignored.

### 6.2 Tick simulation loop

For each simulated tick until the horizon or deadline:

1. request progress for committed actions;
2. at action boundaries, fetch the next route action;
3. apply active order constraints and known delay scenario;
4. resolve the whole fleet/component request exactly;
5. record accepted progress, completions, and newly committed actions;
6. advance route indices only when an action completes;
7. add conservative interactions for the next tick;
8. stop with a valid shorter prefix when the soft deadline is reached.

The baseline scenario assumes no new stochastic delay but preserves currently
known delays. Optional robust scenarios are a later mechanism and cannot block
the vertical slice.

## 7. A6: Tube-Priority Repair

`TubePriorityRepair` (TPR) repairs only a conflicting component and only a
bounded route suffix.

### 7.1 Repair operations

In increasing cost:

- change temporal order between two legal visits;
- choose an existing alternative route bundle;
- insert an explicit planner `W` hint at an action boundary;
- run bounded oriented search with resource penalties from the component;
- replan a small set of interacting suffixes together.

It never changes a mid-action committed prefix. It never introduces a spatial
action absent from an Atlas route reconstruction.

### 7.2 Priority inheritance

When robot A's requested tube is blocked by robot B waiting, A may pass urgency
to B for the bounded repair call. The dependency uses exact wait-motion overlap,
not cell equality. The inheritance stack is cycle-checked. A detected cycle is
resolved by alternative route/order/wait repair; it is not emitted as a legal
simultaneous cycle.

Recursion is represented by an explicit bounded stack to avoid large-fleet
stack overflow. Search budgets are charged to the component, and failure
returns the last certified component seed.

### 7.3 Component exact search

For small components under a configured state bound, ATLAS may run exact
time-expanded search/SIPP over oriented action-boundary states and tube-safe
intervals. The result is accepted only after replay through the exact resolver.

Exact mode is especially useful for one-cell doors, rotations, and short maze
interactions. It is never invoked fleet-wide solely because the map is small.

## 8. Objective and adoption

Candidate plans are compared lexicographically:

```text
1. projected completed tasks within horizon
2. projected completed errands within horizon
3. certified productive action ticks
4. minimum and total staged coverage
5. negative empty-queue robot-ticks
6. negative resolver-veto / dependency-stop ticks
7. negative route churn and reassignment churn
8. negative action ticks / turns as bounded tie-breakers
9. stable candidate key
```

No weighted scalar may allow distance improvement to trade away a projected
completion. The projection is calibrated against executed outcomes; if its
rank correlation is weak, improvement search is killed rather than retuned
indefinitely.

## 9. Deterministic parallel search

### 9.1 Work decomposition

The call uses fork-join phases:

1. parallel route supply/refresh;
2. parallel conservative interaction-edge generation by spatial tile;
3. deterministic component union/relabel;
4. parallel component seed/repair;
5. deterministic fleet merge and exact global certificate;
6. optional parallel candidate neighborhoods;
7. deterministic adoption.

Every phase has an immutable input generation and worker-local output arena.
The phase barrier is explicit. No worker survives the planning call unless a
later measured runtime design proves persistent pools are safe and necessary.

### 9.2 Fixed-work reproducibility

With a fixed work budget, result bytes must match for worker counts 1, 2, 8,
and the selected large profile. Wall-clock deadline mode may complete different
numbers of optional neighborhoods; it must still choose deterministically from
the completed set by stable key.

### 9.3 Core allocation

The runtime chooses workers from physical/logical topology, fleet size,
component count, query count, and measured phase cost. Initial bounds are:

- small: 1-4;
- medium: 4-12;
- large: 12-24 planning workers;
- retain deadline margin for framework/executor and OS work.

These are calibration candidates, not ship constants. The official contract
guarantees 32 vCPUs, not a fixed physical-core/SMT topology. Atlas queries the
actual affinity/topology at runtime, reserves capacity for the concurrently
running simulator/executor, and measures memory-bandwidth saturation. "All CPUs
busy" is not an acceptance criterion.

### 9.4 A8R: directed resource-time coordination

Local component repair cannot prevent thousands of individually good routes
from converging on the same door, aisle, or intersection. A separate optional
coordinator produces the live `GuidanceView` consumed by route search.

The model is sparse and explicit:

```text
load(resource, tick_bucket) = number of proposed Atlas visits
capacity(resource, tick_bucket) = geometry/topology-derived service estimate
price(resource, tick_bucket) >= 0
```

Resources distinguish directed traversal, rotation occupancy, cell occupancy,
and portals. Buckets are measured in execution ticks and include action duration;
there is no single global or region scalar.

One deterministic Jacobi-style round is:

1. freeze the current immutable price table;
2. reroute the selected robot batch independently under those prices;
3. aggregate worker-local sparse visit loads in stable resource order;
4. reduce loads deterministically;
5. project each overloaded resource price upward and underloaded price toward
   zero using a registered step rule;
6. build and exactly certify the resulting joint candidate;
7. retain the best completion-first generation seen so far.

Prices are route-generation guidance, never safety constraints. Zero prices
must reproduce base route bytes. A high price cannot make an obstacle legal or
erase a required turn. Capacity is calibrated from executed service and exact
tube fixtures; if the price only displaces congestion without improving
completed tasks, A8R is killed for that map class.

Small maps normally use exact component ordering and keep A8R off. It is enabled
there only when telemetry identifies multiple viable routes and a material
overloaded-resource population. This avoids paying an iterative global layer on
a maze where no alternate corridor exists.

## 10. A9: local search and annealing

SA/ALNS is an optional refinement layer after A8. It cannot be the validity
path.

### 10.1 Eligible neighborhoods

- reorder visits inside one conflict component;
- reroute 1-8 suffixes around an overloaded explicit resource;
- swap route alternatives with different resource signatures;
- scheduler-plan joint reassignment of unopened tasks;
- destroy/repair the worst executed-loss component from the last generation.

### 10.2 Candidate isolation

Each candidate receives:

- immutable base generation;
- deterministic seed derived from episode/call/component/candidate IDs;
- worker-local scratch and calendar delta;
- fixed work quota or soft deadline;
- exact replay/certificate before reduction.

Candidates never mutate the seed or each other. This permits parallel replicas
without a shared annealing state.

An optional delay-scenario evaluator may replay only the top legal candidates
through exact tick physics under deterministic sampled delay streams. Event
probability is learned from observed episodes unless officially supplied;
distribution names and active duration bounds come from the environment. The
evaluator ranks robustness of route/order choices but does not alter the exact
no-delay safety certificate. It is disabled until delay-attributed executed
loss is large enough to support a win.

### 10.3 Acceptance

The default is best-improving deterministic reduction. Metropolis acceptance is
allowed only for a registered mechanism whose score uses the completion-first
tuple, whose temperature is resolved once, and whose remote map-class gate is
positive. Since prior within-run SA mechanisms were NULL, ATLAS starts with SA
disabled and requires new causal evidence from Atlas's own conflict ledger.

## 11. TDD contract

Required RED fixtures:

- same-direction train accepted by the exact resolver;
- head paused mid-FW and follower progression geometry;
- 2x2 dependency cycle vetoed;
- perpendicular crossing and rotation/forward overlap;
- one-cell door where temporal order is the only legal solution;
- committed mid-FW robot cannot be rerouted;
- delay pauses progress without consuming route action;
- a frozen leader causes certificate fixed-point demotion;
- one-action seed equals official resolver over randomized fleets;
- multi-tick replay preserves action counters and route cursors;
- order constraints are acyclic, generation-scoped, and expire;
- interaction prefilter has no false negatives against exhaustive exact pairs;
- component merge equals monolithic exact replay;
- fixed-work outputs match across worker counts;
- zero resource prices reproduce base routes and deterministic load reduction;
- price updates conserve aggregated visit demand and remain nonnegative;
- delay-scenario replay is deterministic and preserves spatial route actions;
- exact small-component search returns the known optimum;
- deadline exit returns the last complete certified generation.

Existing parity/red-team tests remain mandatory. Tests must include positive
accepted motion and real conflicts; an all-wait implementation cannot pass.

Glue such as thread-count banner formatting uses guards/smoke, not synthetic
algorithm tests.

## 12. Telemetry and causal ledger

Per planning call, bounded metrics include:

- route supply requested/refreshed/reused/missing;
- interaction edges and component size histogram;
- largest component share;
- proposed, resolver-accepted, certified, adopted, staged action counts;
- constraints created/expired and active-frontier size;
- repair attempts by operation and certified wins;
- projected tasks/errands/productive ticks;
- prefix coverage p10/p50/p90 and zero-coverage robots;
- route churn and generation rejection reasons;
- phase wall time, worker active time, barrier wait, deadline exit;
- optional neighborhood candidates built/certified/adopted;
- directed resource load/capacity/price, reroutes, and executed service;
- delay scenarios evaluated and robustness-rank calibration.

Executor feedback attributes every lost intended tick to delay, empty queue,
stale generation, order constraint, exact collision, or executor timeout. The
planner may optimize only loss categories with a measured population large
enough to support the requested gain.

## 13. Remote gates

### A3 gate

- zero official forced-wait mismatch for the certified one-action batch;
- nonzero FW/turn progress and errand completion;
- no committed-action replacement;
- no executor or planner timeout in smoke.

### A5 gate

- staged coverage exceeds one action for a material robot population;
- empty-queue ticks fall versus A3;
- route survival spans multiple planning calls;
- task throughput does not regress on maze/random/warehouse screen.

### A6 gate

- targeted exact-collision/order loss falls in executor-observed telemetry;
- repair cost remains within registered call budget;
- paired task result beats A5 on the pinned map class.

### A8 gate

- parallel fixed-work identity passes locally;
- wall time improves on remote with trace off;
- no memory/RNG race under stress.

### A8R gate

- proposed and executed load agree at the named resource boundary;
- the registered overloaded-resource population is material;
- zero-price identity and deterministic reduction remain green;
- overload/stop loss falls without increasing unreachable or empty queues;
- paired completed tasks beat A8 on the pinned map class.

### A9 gate

- optional refinement engages and adopts exactly certified candidates;
- its completion-first score predicts realized outcomes;
- it provides a paired completed-task win, not merely a better internal
  objective.

Failure retains the last passing Atlas generation/mechanism. It never activates
`dp_fork` or `rovnou` inside Atlas.
