# ATLAS 2026: Atlas-only Lifelong MAPF Controller

Status: architecture and implementation contract
Scope: Combined track, 2026 rules only
Baseline: `dp_fork` only
Implementation root: `atlas/` only

Executable competition contract: [RULES.md](RULES.md).

Current execution order: [Throughput Refoundation](plans/ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md)
and [active handoff](../plans/active.md). This file remains authoritative for
architecture, independence, and final ownership boundaries. `RULES.md` controls
2026 simulator semantics; the measurement registry controls effect claims. A
module plan may refine an interface, but it may not bypass those contracts.

## 0. Decision

ATLAS is not an executor optimization layered on `dp_fork`. It is a new combined
controller whose scheduler, planner, executor, state model, offline artifacts,
runtime, telemetry, tests, and integration adapters are owned under `atlas/`.

The existing P0/P0.5 work established two facts:

1. `atlas/geom` and `atlas/exec` can reproduce the protected 2026 simulator's
   swept-square state transition and agent-ID-ordered resolver.
2. Releasing extra executor GO commands is not a sufficient score mechanism on
   the large-open orz gate. The measured executor-only ceiling was below the
   pre-registered bar.

Therefore the retained geometry/resolution kernel is a correctness foundation,
not the performance thesis. ATLAS seeks score through the number, continuity,
and quality of spatial routes that actually reach the executor. The executor is
kept bounded and exact so planner work is not destroyed at execution time.

This document supersedes the earlier ATLAS executor-first interpretation. It
does not claim that an Atlas-only controller already beats `dp_fork`; that must
be established by the remote gates in `plans/REMOTE_ROLLOUT.md`.

## 1. Non-negotiable boundaries

### 1.1 Independence

- Algorithmic code may include the C++ standard library and other `atlas/`
  headers only.
- Compilable Atlas source, build manifests, and production adapters must not
  include or reference `dp_fork`, `rovnou`, or `default_planner`. Planning
  documents may name the experimental baseline and deleted trees.
- The final Atlas submission must compile when those three implementation trees
  are absent.
- ATLAS never calls another planner, scheduler, or executor as a fallback.
- A previously certified Atlas plan may remain active when a new Atlas search
  misses its deadline. That is continuity inside ATLAS, not a legacy fallback.
- Empty or unsafe work degrades to Atlas-generated `W` / `STOP`, never to a
  different implementation.

Protected framework types are translated only in adapters under
`atlas/integration/`. The final build omits the root translation units that
define `Entry`, `MAPFPlanner`, `TaskScheduler`, and `Executor` methods and
compiles their Atlas-owned definitions from
`atlas/integration/framework_*_entry.cpp` instead. Only the root build
source-list selection remains outside `atlas/`; no final controller wrapper or
algorithm is placed in `src/`.

### 1.2 Comparison without coupling

`dp_fork` is an experimental control, not an ATLAS dependency. Two build
profiles are required during development:

| profile | purpose | legacy dependency |
|---|---|---|
| `lifelong-atlas` | Atlas-only smoke, deletion gate, final submission | none |
| `lifelong-ab` | harness-owned same-binary process-start A/B selection | root wrapper only |

The A/B wrapper chooses one complete controller before initialization. Once the
Atlas arm is selected, no legacy object is constructed and no mid-run switch is
possible. This development fixture is not a fallback path. The final submission
uses only `lifelong-atlas`, does not link the selector, and remains buildable
after all legacy implementation trees are removed.

### 1.3 2026 problem axioms

Every design decision starts from these rules, not from a 2024 solver:

- Motion actions `FW`, `CR`, and `CCR` require `d` successful `GO` ticks.
  Delays or executor `STOP` commands pause the counter, so their elapsed
  wall-clock duration can exceed `d`.
- Planner `W` is a temporal hint, not a spatial route edge. The executor may
  translate it into ordering constraints or stage it; in the protected
  simulator one staged `W` is consumed by one wait tick. Executor `STOP` pauses
  the current staged action without consuming it.
- All provided instance JSONs in this checkout currently set `d = 3`; the
  implementation must support the published range 3 through 10 and must not
  bake in 3.
- Once an action starts, the robot is committed until completion. `STOP` pauses
  its counter and cannot change the spatial action.
- A forward action occupies continuous intermediate positions. Collision is
  open-overlap of axis-aligned safety squares, including obstacle and boundary
  sweeps, not discrete vertex/swap MAPF.
- The protected resolver is an agent-ID-ordered dependency DFS. It accepts
  requested motion when possible, falls back to wait, and vetoes dependency
  cycles. Planner legality must be tested against this exact resolver.
- Delays are revealed online and force pause. They do not change the staged
  spatial path.
- The executor may retime but may not reroute the planner's staged path.
- A temporal claim that remains causally valid preserves its identity, age, and
  relative queue position across replans. Revoke-and-reappend is not a neutral
  rebuild; it destroys committed ordering and is forbidden.
- A task is an ordered chain of errands. Before its first errand it can be
  reassigned; after opening it is bound to that robot until completion.
- New tasks are revealed as tasks finish. Throughput, not one-shot makespan, is
  the objective.
- Scheduler and planner run at the slower planning cadence from executor-
  predicted start states while the simulator continues consuming the previous
  staged queues. A new plan is therefore an appended spatial suffix, not a
  command for the current physical tick.
- The executor is called every execution tick from actual physical states and
  may alter timing only. It cannot change the planner's normalized
  `FW/CR/CCR` sequence.
- Planner, scheduler, and executor wall-clock overruns consume simulation ticks.
  A mathematically better plan that arrives late can score worse.
- Every effect comparison resolves a canonical instance key and proves identical
  instance/map/task/fleet/tick/delay provenance across arms. A missing key or
  fallback filename makes the run invalid.

### 1.4 Interface gaps that A0 must close

The protected `SharedEnvironment` exposes `max_counter` but does not expose the
`agentSize` value read by the driver and used by the official collision model.
Every provided fixture uses `1.0`, but that observation is not an interface
guarantee. A0 must obtain an official fixed-value guarantee or a sanctioned
configuration path and assert it at initialization. Exact production geometry
must not silently assume an unknown size.

An `agent_size=1.0` development profile and explicit override may be useful for
provided fixtures, but neither is proof of the hidden-instance value. A next-
tick differential monitor can compare an Atlas command prediction with the next
observed `system_states` and separate known delay, protected resolver demotion,
and unexplained model mismatch. It is diagnostic only: it observes after the
decision and cannot supply the missing size or certify the command that was
already issued.

Delay distribution names and active delay bounds are exposed, but event
probability is not. Expected-delay costs must therefore use observed online
statistics or an explicitly supplied sanctioned parameter; safety never depends
on that estimate. The framework also exposes no planner RNG seed. Atlas derives
its deterministic key from immutable episode inputs plus an explicit Atlas seed,
not from an unavailable simulator seed.

## 2. Performance thesis

The primary quantity is completed tasks over the episode. Internal objectives
must be calibrated against that quantity; path length is only a bounded
tie-breaker.

The competition score is not the sum of raw tasks across maps. For instance
`i`, the score contribution is
`tasks_submission(i) / tasks_virtual_best(i)`, and the track score is the sum of
those per-instance ratios. Consequently:

- task counts are compared only within the same instance/configuration;
- Atlas-vs-`dp_fork` development results report paired task delta and ratio per
  instance;
- a portfolio aggregate is an unweighted sum/mean of per-instance normalized
  ratios, never a raw task total dominated by long/high-throughput instances;
- a 2x claim is meaningful only on an instance where the paired lower bound
  clears 2x and the virtual-best ceiling still leaves that headroom;
- final ship decisions protect near-ceiling instances because each contributes
  independently to the score.

ATLAS targets the following causal chain:

```text
valid assignments
  -> oriented route supply for every admitted robot
  -> directed resource-time load feedback
  -> jointly certifiable short prefixes
  -> deep, continuously replenished staged queues
  -> high executed productive-tick ratio
  -> short errand turnaround
  -> task completions
```

The project must reject shortcuts in this chain. More planned moves are not a
win if they do not reach the staged queue. More GO commands are not a win if
tasks do not improve. Better path cost is not a win if congestion or planning
timeouts reduce completions.

The end goal is first place, but no architecture document can promise it. The
operational gates are:

1. establish correctness and nonzero throughput with the Atlas-only vertical
   slice;
2. reach parity with `dp_fork` per map class;
3. exceed `dp_fork` with paired confidence intervals;
4. pursue 2x only where a measured loss ledger shows enough remaining headroom.

## 3. Controller structure

```text
protected SharedEnvironment
          |
          v
 atlas/integration/snapshot_adapter
          |
          v
 immutable EpisodeSnapshot -------- MapArtifacts (offline, immutable)
          |                                  |
          +-----------+----------------------+
                      |
        +-------------+-------------+
        |                           |
 TaskAssignmentEngine        RollingHorizonPlanner
        |                           |
        +----------- PlanRequest ---+
                                    |
                     immutable PlanGeneration
                                    |
                          AtlasExecutor
                                    |
                 staged queues + GO/STOP commands
                                    |
                          protected simulator
```

### 3.1 Published immutable values

The cross-module contract is value-oriented:

- `EpisodeSnapshot`: map identity, tick, action duration, actual physical states,
  executor-predicted planning-start states, delay observations, task pool,
  accepted assignments, and staged queue heads.
- `AssignmentGeneration`: complete robot-to-task vector, ownership proof,
  objective summary, and generation ID.
- `PlanGeneration`: route suffixes, certified commit prefix, resource calendar,
  predicted end states, objective tuple, and generation ID.
- `MapArtifacts`: topology, components, oriented distance service, portal graph,
  structural guidance, and artifact version.
- `ExecutionSnapshot`: queue cursors, current action reconciliation, plan age,
  and last certified command set.

Published objects are immutable after construction. Mutable search scratch is
per-call or worker-local, never shared across generations. A single owner may
advance executor queue cursors because they are not published as planner state.

### 3.2 Proposed directory ownership

```text
atlas/
  core/          actions, states, snapshots, tasks, deadlines, result types
  geom/          exact swept-box physics (existing)
  exec/          exact resolution/certification plus production executor
  map/           topology, portals, resources, guidance, distance services
  route/         oriented single-agent search and persistent route suffixes
  joint/         prefix synthesis, conflict components, repair, reservations
  schedule/      ownership ledger, ETA model, sparse assignment
  runtime/       deterministic fork-join, arenas, CPU/GPU services
  telemetry/     bounded counters, histograms, sampled traces, schema
  integration/   framework adapters only
  tests/         algorithmic/constraint tests and simulator parity tests
  plans/         implementation contracts
  Makefile       Atlas-only build/test entry
```

Files should normally remain 200-400 lines and must remain below 800. Headers
define compact value types and interfaces; nontrivial algorithms move to `.cpp`
files instead of growing header-only monoliths.

## 4. Planning model

### 4.1 State and time

The planning state is not just a cell. At an action boundary it is
`(cell, orientation)`. During execution it is
`(cell, orientation, committed_action, counter, delay_observation)`.

Spatial route search operates over oriented action-boundary states. Joint
feasibility expands those actions into `d` tick tubes. A mid-action robot has a
frozen prefix: the planner may retain the committed action or stop its progress,
but it cannot replace it with a turn or another forward.

### 4.2 Rolling horizon

ATLAS maintains two generations:

- `front`: already adopted and safe to execute;
- `candidate`: built from the latest immutable snapshot.

The planner returns a valid seed early, then spends remaining budget on bounded
improvement. Adoption is atomic and versioned. If a candidate is stale or fails
validation, `front` remains active. Route suffixes survive planning calls and
are repaired locally instead of regenerated fleet-wide by default.

### 4.3 Joint feasibility

The planner does not build a global dense time-expanded graph. It constructs
individual route supply, finds interaction components through exact action
tubes, and schedules/repairs only those components. Independent components can
be solved in parallel and reduced deterministically.

The exact resolver is the final prefix oracle. A plan cannot be called
committable merely because a vertex/swap table accepts it.

Detailed contracts:

- [Planner foundation](plans/PLANNER_FOUNDATION.md)
- [Joint search and parallel refinement](plans/PLANNER_JOINT_SEARCH.md)

## 5. Scheduler and executor roles

The scheduler optimizes marginal task completion time over ordered errand
chains, while respecting opened-task ownership. It supplies enough useful work
to the planner without admitting robots whose routes cannot be sustained. It is
described in [Scheduler](plans/SCHEDULER.md).

The executor owns staged queues and exact per-tick realization. It reconciles
mid-action states, certifies command batches, handles known delays, and reports
where planner intent was lost. It does not invent a new spatial move. It is
described in [Executor](plans/EXECUTOR.md).

The executor-only P0.5 hypothesis remains closed for orz. Reopening it requires
the previously registered planner-caused population shift; executor complexity
is not added merely because CPU is available.

## 6. Small, medium, and extra-large maps

One algorithmic contract is used across maps, but representation and budgets
adapt from measured structure and fleet size.

| regime | route service | joint solver | worker policy |
|---|---|---|---|
| small/pathological | exact oriented tables or exact on-demand search | full interaction graph, exact repair for small components | few workers; prove launch overhead is worthwhile |
| medium | cached goal/portal distances, local exact suffixes | componentized rolling horizon | bounded by ready independent work |
| large/extra-large | portal hierarchy plus bounded local search; no goal x full-map cache | regional components with boundary reconciliation | topology-aware planning budget with executor capacity reserved |

Map size alone does not choose the profile. The resolver uses free-cell count,
robot count, interaction-component distribution, choke density, query volume,
and measured per-call budget. A 32x32 maze with many coupled agents may require
more joint-search effort than a large sparse map, while still benefiting from
single-thread exact distances.

The runtime must not force 32 busy workers. Unproductive threads steal memory
bandwidth and deadline margin. CPU saturation is a diagnostic, not an objective.

## 7. Parallelism, local guidance, SA, and GPU

### 7.1 Deterministic CPU parallelism

Parallel work is restricted to units with immutable inputs:

- route queries by robot or goal batch;
- independent conflict components;
- candidate neighborhoods or replicas;
- offline topology/distance tiles;
- scheduler candidate-cost batches.

Workers write only local arenas. Results are sorted by stable keys and reduced
with a fixed lexicographic comparator. No global RNG, shared open list, or
timing-based winner is permitted. The executor is bounded independently from
planner workers.

### 7.2 Local guidance

Guidance is an additive route-generation prior over explicit directed resources
and local congestion forecasts. It may bias a legal oriented search but may not
replace reachability or exact transition cost. Choke-local capacity and directed
lane fields are separate features; a single global scalar congestion price is
not the architecture.

Every guidance source needs a zero-weight identity arm, engagement counters,
and a map-local adoption decision. Static fields are built offline; live fields
are derived from current Atlas routes/states, never from a legacy planner trace.

### 7.3 Annealing and neighborhood search

SA/ALNS is not in the first runnable path. It becomes eligible only after:

- a deterministic seed is already valid and close to the deadline-safe quality
  floor;
- the executed-loss ledger identifies repairable conflict components;
- candidate scoring predicts completions better than path cost;
- there is remaining wall-clock budget after the seed.

Neighborhoods operate on assignment swaps, route suffixes, or ordering inside a
conflict component. Each candidate is independently re-certified before
adoption. Acceptance is lexicographic on projected completions and errand
turnaround, with distance bounded as a tie-break. A remote NULL/KILL closes that
neighborhood for the affected map class.

### 7.4 A10G

The GPU is a batch service, never the safety authority. Candidate uses are:

- large batches of portal/landmark lower bounds;
- task-to-robot cost blocks;
- scoring thousands of already legal candidate suffixes;
- offline static-guidance optimization.

Final route reconstruction, dependency resolution, and command certification
remain on CPU. GPU work must be asynchronous with preallocated pinned buffers,
have a minimum batch threshold, and lose to the CPU path gracefully inside
ATLAS when transfer or launch cost is too high. GPU support is not implemented
until CPU telemetry proves a batchable bottleneck and a remote A/B beats CPU.

## 8. Telemetry contract

Telemetry is designed before optimization, but it is bounded and default-OFF
where expensive. Counters measure the latest boundary they claim:

- scheduler: assignments accepted/reassigned/opened, task candidate recall;
- route: queries, expansions, cache hits, route survival;
- joint: proposed actions, certified prefix actions, repair components;
- executor: staged queue depth, GO/STOP, delay, resolver veto, empty queue;
- outcome: errands and tasks completed, turnaround, productive agent-ticks;
- runtime: wall time by phase, deadline exits, worker utilization, memory high
  water, GPU transfer/kernel time.

Conservation is checked in two unit-consistent ledgers. Spatial visits use a
stable `(generation, robot, route_action_index)` ID:

```text
route visits generated
>= visits selected into a candidate
>= visits returned in the adopted PlanGeneration
>= new visits staged by the executor
>= visits completed from that staged cohort
```

Execution uses robot-ticks, because one spatial visit normally needs `d`
successful ticks:

```text
robot-ticks with a staged front action
>= candidate GO robot-ticks
>= Atlas-certified GO robot-ticks
>= progress observed in next actual system_states
```

Known STOP reasons and newly revealed delay overrides account for the gaps. A
predicted-state comparison is never labelled "executed" until the next actual
`system_states` observation confirms it. Cohorts and robot-ticks are not mixed
in one inequality.

Counts use 64-bit integers. Histograms are fixed-bucket or streaming sketches.
Per-agent traces are deterministic samples and never used for score claims.
Schema and overhead gates are specified in
[Offline/runtime](plans/OFFLINE_RUNTIME.md).

## 9. Implementation DAG

Each node is one mechanism with one gate. Algorithmic nodes follow RED -> GREEN
-> local guard -> remote mechanism check. Glue nodes use compile/guard/smoke
instead of artificial unit tests.

| node | deliverable | remote exit |
|---|---|---|
| A0 | independent build/test boundary and canonical controller contracts | builds with legacy trees excluded |
| A1 | exact state/action model and oriented topology | parity/constraint suite green for d=3..10 |
| A2 | single-agent oriented route planner with persistent suffix | legal routes and nonzero goal reach in smoke |
| A3 | one-action joint prefix synthesis through exact resolver | zero invalid prefix; nonzero joint FW |
| A4 | minimal valid scheduler, production executor, thin adapters | Atlas-only remote run completes tasks |
| A5 | multi-action rolling horizon and atomic generations | queue depth and route survival improve without timeout |
| A6 | conflict-component repair and resource calendar | executed congestion loss decreases |
| A7 | scalable distance hierarchy and structural guidance | large maps fit memory and retain route quality |
| A8 | deterministic parallel route supply/components | same result at fixed work; lower wall time |
| A8R | directed resource-time coordination over Atlas routes | overloaded executed resources fall without route starvation |
| A9 | anytime local/ALNS refinement | task CI beats seed on pinned map class |
| A10 | sparse chain-aware scheduler | assignment/turnaround loss decreases and tasks improve |
| A11 | measured GPU batch service | end-to-end remote win after transfer costs |
| A12 | portfolio pins, deletion build, submission audit | Atlas-only binary beats selected dp_fork gates |

Nodes A0-A4 form the first vertical slice. A5-A12 are not prerequisites for
running remotely. This ordering prevents months of infrastructure from hiding a
planner that cannot execute one correct oriented route.

A0 is decomposed into independently reviewable changes in
[A0 vertical slice](plans/A0_VERTICAL_SLICE.md). It is not one broad commit.

## 10. Testing policy

Tests are mandatory where a wrong result violates an algorithm or a 2026 rule:

- orientation and row-boundary transitions;
- CR/CCR/FW duration and committed-action pause/resume;
- real-position and swept-square collision boundaries;
- official resolver ordering, dependencies, cycles, obstacles, and delays;
- ordered errands and opened-task assignment legality;
- route optimality on small fixtures and preservation of frozen prefixes;
- joint reservation/certification and deterministic parallel reduction;
- executor queue reconciliation and predicted states.

Tests are not manufactured for banners, logging strings, build targets, or thin
field-copy adapters. Those use compile checks, four-point knob guards, schema
validation, deletion builds, and remote smoke. No unit test may claim a score
effect. Remote paired completed-task evidence is the only effect gate.

At least 80% line/branch coverage is required for constraint kernels and small
algorithm modules. It is not used as a reason to test trivial glue or generated
code.

## 11. Configuration and adoption

All experimental mechanisms are default-OFF and use the repository four-point
contract: one gate plus banner, verifier entry, benchmark passthrough, and
unset/on/off test. Values are resolved once at initialization into immutable
`AtlasConfig`; hot paths do not call `getenv`.

Adoption is per map class or explicit portfolio branch. No positive result on
one map becomes a global default without cross-map non-regression evidence.
Configuration selects Atlas modules; it cannot select a legacy implementation.

## 12. Definition of done

ATLAS is implementation-complete only when all of the following hold:

- the scheduler, planner, and executor used by the final binary are under
  `atlas/`;
- compilable Atlas source/build manifests contain no legacy include or symbol
  reference;
- an isolated Atlas-only build succeeds with `dp_fork/`, `rovnou/`, and
  `default_planner/` excluded;
- all protected-simulator parity and algorithmic contract tests pass;
- all remote map classes complete with zero invalid schedules, zero invalid
  staged-path edits, zero resolver parity mismatches, and no systematic timeout;
- telemetry overhead is below its registered budget with detailed tracing off;
- paired comparisons use `dp_fork` as the only baseline and distinguish screen,
  mechanism proof, and ship verdict;
- the final submitted profile contains no A/B wrapper and no runtime fallback.

Performance-complete is a separate state. It requires the remote evidence in
`plans/REMOTE_ROLLOUT.md`; local green tests alone never satisfy it.

## 13. Detailed contracts

- [Planner foundation](plans/PLANNER_FOUNDATION.md)
- [Joint search](plans/PLANNER_JOINT_SEARCH.md)
- [Scheduler](plans/SCHEDULER.md)
- [Executor](plans/EXECUTOR.md)
- [Offline preprocessing and runtime](plans/OFFLINE_RUNTIME.md)
- [Remote rollout and acceptance](plans/REMOTE_ROLLOUT.md)
- [A0 vertical slice](plans/A0_VERTICAL_SLICE.md)
