# A0-A4 Vertical Slice: Correct Before Clever

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Evidence protocol: [Remote rollout](REMOTE_ROLLOUT.md)

## 1. Scope

This document decomposes the first remotely runnable Atlas-only controller into
one-change units. It is a correctness/wiring program, not a score claim.

The exit product is a Combined-track controller that:

- assigns only legal revealed tasks;
- plans oriented `FW/CR/CCR` routes from executor-predicted start states;
- preserves committed mid-action motion;
- produces one exactly certified joint action prefix;
- stages only a legal prefix of residual queue plus new Atlas plan;
- emits bounded `GO/STOP` commands every execution tick;
- runs when `dp_fork/`, `rovnou/`, and `default_planner/` are absent;
- completes at least one task in local/remote smoke without correctness errors.

Anything beyond this list belongs to A5 or later. No SA, ALNS, GPU kernel,
resource pricing, fleet admission, or performance pin is part of this slice.

## 2. Frozen 2026 truth table

### 2.1 Two timescales

| boundary | state/input | output | rule |
|---|---|---|---|
| scheduler/planner update | executor-predicted planning-start states, tasks, residual-queue provenance | assignment plus high-level action suffix | slow asynchronous call under one shared deadline |
| executor plan processing | actual states, previous staged queues, new plan | staged spatial prefix plus predicted states | may trim/retime, never reroute |
| executor tick | actual including mid-action/delay state and staged fronts | one GO/STOP per robot | called every 100-ms simulation tick budget |
| protected simulator | commands plus newly realized delays | next actual states | exact geometry/resolver remains authoritative |

The planner runs while the simulator continues executing the previous queues.
Its plan starts after the predicted residual queue, not at the physical state
observed when planning began. Adoption must reconcile both generations.

### 2.2 Actions and commands

| item | duration/consumption | spatial effect |
|---|---|---|
| `FW` | `d` successful GO ticks | translates gradually by `1/d`, snaps to next cell on completion |
| `CR` / `CCR` | `d` successful GO ticks | rotates in place, snaps orientation on completion |
| planner `W` | temporal hint | no spatial route edge; may encode ordering |
| staged `W` | one actual wait tick in current protected simulator | queue entry consumed, no counter progress |
| executor `STOP` | one execution tick | pauses current staged action; queue entry remains |

Once the counter is nonzero, the current `FW/CR/CCR` is committed. A different
action request cannot replace it. Delay and STOP affect elapsed time, not the
number of remaining successful ticks.

### 2.3 Geometry

- real position during FW is fractional and depends on counter/max-counter;
- rotation does not translate;
- the safety body is an axis-aligned square and does not rotate;
- robot/robot, robot/obstacle, and boundary overlap are checked every tick;
- discrete vertex/swap legality is insufficient;
- official agent-ID dependency resolution and cycle veto are part of the
  contract, not an optimization choice.

Existing `atlas/geom` and `atlas/exec/resolution_kernel.h` remain the truth
foundation and retain differential tests against the protected simulator.

### 2.4 Tasks

- assignment vector length equals robot count;
- task is revealed, unfinished, and assigned at most once;
- before the first errand, an assigned task may be reassigned;
- after `idx_next_loc > 0`, task and robot ownership are locked until completion;
- errands are visited in the given order;
- completing a task reveals further work;
- scheduler is called before planner and both use the same assignment generation.

### 2.5 Score

Online algorithms maximize task completions for the current instance. Experiment
reports never sum raw task counts across instances. Development uses paired
Atlas-vs-`dp_fork` task deltas/ratios per instance; competition portfolio score
is the sum of per-instance virtual-best ratios.

### 2.6 Published evaluation envelope

The vertical slice must not encode the provided example values as universal:

| parameter | published range/contract |
|---|---|
| robots | 50-10,000 |
| motion-action max counter | 3-10 successful ticks |
| delay duration | 1-200 ticks, uniform or Gaussian sub-range |
| delay event probability | 0.0005-0.02, Bernoulli or Poisson |
| simulation horizon | 3,000-60,000 ticks |
| minimum planner communication | 250-5,000 ms |
| errands per task | 2-5 ordered locations |
| execution tick | 100 ms |
| offline preprocessing | at most 30 minutes per revealed map; online tasks hidden |
| hardware | 32 vCPUs; 64-GiB CPU or 128-GiB/A10G profile |

Arrays, counters, deadlines, and memory estimates use these bounds with checked
arithmetic. Worker count, physical-core topology, GPU presence, and effective
container memory are detected rather than inferred from a map name or example.

## 3. Confirmed blockers

### B0: missing `agentSize`

`src/driver.cpp` reads `agentSize` and passes it to the protected action model,
but `SharedEnvironment` does not expose it to scheduler/planner/executor. All
provided fixture JSONs use `1.0`; that is evidence, not a hidden-instance
contract.

Allowed resolution paths, in order:

1. organizer/start-kit guarantee that evaluated `agentSize` is fixed at `1.0`;
2. a sanctioned parameter source available unchanged in evaluation;
3. no final exact-geometry claim and no final submission.

A development-only explicit profile/override must be validated and printed in
the configuration banner. A next-observation parity monitor is required as an
alarm, but cannot infer the missing size or certify the previous tick. It does
not convert path 3 into a valid submission.

### B1: capped certificate is not proven fixed

The current capped branch performs another drop and final resolve but does not
verify that the returned surviving command vector equals that final decision.
Dropping a mover may create a new frozen blocker.

Before production use:

- construct a RED cascading-demotion fixture;
- preserve byte behavior for uncapped calls;
- after cap, re-resolve the reduced vector;
- if any survivor is vetoed, return verified all-W/all-STOP;
- assert `resolve(returned).decided == returned` on every exit;
- differential-check the returned vector in the official simulator.

### B2: no framework-free unit suite

All current Atlas tests reach framework oracle/header code. `atlas/Makefile`
compiles every test with root includes and `src/Grid.cpp`. This is a contract
suite, not proof that Atlas algorithms compile independently.

Required split:

```text
atlas/tests/unit/       stdlib + atlas headers/sources only
atlas/tests/contract/   protected simulator differential oracle
```

`make -C atlas unit` must not add `../inc`, protected sources, Boost, or a legacy
implementation include. `make -C atlas contract` keeps the existing oracle.

### B3: local protected files are contaminated

The current checkout has measurement dependencies in files overwritten by the
evaluation service. A normal local full build is not an independence proof.
Deletion validation must overlay the pristine protected start-kit first and
then build without all legacy implementation trees.

## 4. Build profiles and ownership

### 4.1 Atlas source boundary

All controller logic lives under:

```text
atlas/core
atlas/map
atlas/route
atlas/joint
atlas/schedule
atlas/exec
atlas/runtime
atlas/telemetry
atlas/integration
```

Compilable Atlas sources and build manifests contain no legacy include or
symbol. Documentation may name the baseline.

### 4.2 Framework entry definitions

The Combined-track framework calls methods declared on `Entry`, `MAPFPlanner`,
`TaskScheduler`, and `Executor`, but C++ does not require their definitions to
live in the root source files. The final definitions live in:

```text
atlas/integration/framework_combined_entry.cpp
atlas/integration/framework_mapf_entry.cpp
atlas/integration/framework_scheduler_entry.cpp
atlas/integration/framework_executor_entry.cpp
```

The final build omits `src/Entry.cpp` and the three incumbent/root component
method-definition translation units, avoiding duplicate definitions and the
root Entry's default-planner utility includes. Controller implementation stays
inside `atlas/`.

Two different build products are required:

- `lifelong-ab`: development-only, links complete control and Atlas arms, makes
  one process-start choice, and satisfies same-binary A/B requirements;
- `lifelong-atlas`: final/deletion product, compiles the Atlas-owned framework
  method definitions and links no selector or legacy implementation symbol.

The A/B product is not submitted. The Atlas product cannot switch controller on
timeout. Retaining an already certified Atlas queue or returning STOP is Atlas
continuity, not fallback.

### 4.3 Worker/owner boundary

`atlas/Makefile` and `atlas/**` are Atlas-worker scope. Root `Makefile` and build
source-list configuration are owner wiring under the repository protection
rules. The development A/B selector may also require owner changes to the root
method-definition units, but the final Atlas product does not compile them. An
Atlas algorithm change never edits owner files opportunistically.

## 5. Change graph

```text
T0 test split --------------------+------------------------------+
                                  |                              |
C0 canonical core types ----------+--> M1 oriented topology --> R1 route
       |                          |                         |      |
       +--> C1 config/deadline    |                         +--> J1 joint seed
       +--> C2 telemetry          |                              |
                                  +--> X1 certificate fix ------+--> E1 executor
                                                                 |
S1 scheduler (C0, R1) -------------------------------------------+--> I1 runtime
                                                                       |
                                                           I2 root build profiles
                                                                       |
                                                           V0 deletion + smoke
```

Each label below is one change and one focused commit. Dependencies may be
implemented in parallel only when their files and interfaces are already frozen.

## 6. One-change implementation nodes

### T0: unit/contract build split

Files:

- `atlas/Makefile`;
- `atlas/tests/unit/`;
- `atlas/tests/contract/`.

Work:

- preserve every existing test in the contract target;
- add auto-discovery separately for unit and contract;
- make each target fail when its discovery set is empty;
- add a framework-free compile-boundary smoke under `tests/unit/` so T0 proves
  the include/link boundary without pretending to test an algorithm;
- make `test` run unit then contract;
- add `standalone` and source-scoped `dependency-check` target skeletons;
- keep generated build outputs out of source discovery.

Verification: compile/target guards, not algorithmic TDD. Exit only when
`unit`, `contract`, and the root contract entry each execute the intended set.

### C0: canonical action/state values

Files:

- `atlas/core/action.h`;
- `atlas/core/robot_state.h`;
- minimal compatibility update to `atlas/geom/action_tube.h`.

RED:

- enum round-trip for `FW/CR/CCR/W/NA`;
- all orientations and row-boundary FW;
- `d=3..10` counter completion;
- mid-FW/CR/CCR pause/resume;
- distinct planner-W, staged-W, and STOP semantics.

GREEN: one canonical `Act` and one state representation. Existing geometry and
resolver parity must remain unchanged.

### C1: immutable config and shared deadline

Files:

- `atlas/runtime/config.h/.cpp`;
- `atlas/runtime/deadline.h`;
- `atlas/integration/initialization.h/.cpp`.

Work:

- resolve environment/config once;
- validate ranges and print one bounded banner;
- give a development `agent_size` override the full configuration contract:
  typed gate/source, banner/expect token, verifier mapping, benchmark
  passthrough, and unset/explicit/invalid guard;
- share `plan_start_time + time_limit` across scheduler then planner;
- make planner/executor concurrent initialization idempotent and publish only
  complete immutable objects;
- represent unresolved `agent_size` explicitly rather than silently defaulting.

Verification: compile, unset/on/off configuration guard, deadline smoke, and
concurrency stress. No score test and no artificial RED test for banner text.

### C2: boundary-correct telemetry core

Files:

- `atlas/telemetry/counters.h/.cpp`;
- `atlas/telemetry/schema.h/.cpp`.

Work:

- 64-bit bounded counters and fixed histograms;
- separate spatial-visit cohort and execution robot-tick ledgers;
- no per-tick console or allocation;
- next-observation parity state for diagnostic comparison;
- bounded CONFIG/CALL/EXEC/EPISODE output.

Verification: conservation fixtures for the two ledgers, schema/overflow guard,
OFF-path silence, and overhead smoke. Do not test formatting for coverage.

### X1: cap-safe certificate

Files:

- `atlas/tests/unit/certificate_cap_test.cpp`;
- `atlas/exec/certificate.h`.

RED first: a fleet in which the configured cap is reached and a later resolve
can demote another survivor. Assert fixed-point equality, not only collision
absence.

GREEN: uncapped output remains identical; capped output is a proven fixed point
or verified all-W. Existing randomized official certificate tests remain green.

### M1: oriented topology

Files:

- `atlas/map/map_view.h`;
- `atlas/map/oriented_topology.h/.cpp`;
- `atlas/tests/unit/oriented_topology_test.cpp`.

RED first: four directions, CR/CCR, obstacle, boundary, disconnected component,
and exhaustive tiny maps. No task, congestion, or robot reservation logic.

GREEN: immutable `4 * free_cells` transition service with checked compact IDs.

### R1: single-agent oriented route

Files:

- `atlas/route/route.h`;
- `atlas/route/oriented_astar.h/.cpp`;
- `atlas/tests/unit/oriented_astar_test.cpp`.

RED first: straight, one/two-turn, obstacle detour, goal-at-start, unreachable,
mid-action frozen prefix, and exact tiny-grid optimum in successful motion ticks.

GREEN: deterministic legal route suffix from predicted planning-start state.
No robot-robot safety claim yet.

### J1: one-action joint seed

Files:

- `atlas/core/plan_generation.h`;
- `atlas/joint/priority_seed.h/.cpp`;
- `atlas/tests/unit/priority_seed_test.cpp`;
- matching official contract fixture.

RED first: train, perpendicular crossing, official cycle veto, rotation overlap,
known delay, committed action, and randomized fleet parity.

GREEN: one proposed motion per robot, exact certificate, stable digest, and
predicted one-tick result. It may wait; it may not reroute.

### S1: minimal legal scheduler

Files:

- `atlas/schedule/ownership_ledger.h/.cpp`;
- `atlas/schedule/greedy_scheduler.h/.cpp`;
- `atlas/tests/unit/scheduler_legality_test.cpp`.

RED first: unique revealed task, invalid/finished task, opened ownership lock,
unopened reassignment, ordered next errand, unreachable task, and full vector
under deadline.

GREEN: deterministic valid greedy assignment from predicted states. Matching,
admission, and chain optimization are later mechanisms.

### E1: staged queue and production command core

Files:

- `atlas/exec/staged_queue.h/.cpp`;
- `atlas/exec/executor.h/.cpp`;
- `atlas/tests/unit/executor_queue_test.cpp`;
- official executor contract fixture.

RED first:

- normalized returned queue is a prefix of old+new;
- residual head cannot be skipped;
- committed queue head must match current action;
- planner W/order metadata and optional staged W are distinct;
- queue advances only on observed motion completion;
- known delay and empty queue STOP;
- every returned GO vector is a fixed-point certificate;
- emergency deadline path is all STOP.

GREEN: bounded queue processing, command generation, and predicted state. No
TPG optimization or executor throughput claim.

### I1: Atlas controller runtime and adapters

Files:

- `atlas/integration/controller_runtime.h/.cpp`;
- `atlas/integration/snapshot_adapter.h/.cpp`;
- `atlas/integration/planner_adapter.h/.cpp`;
- `atlas/integration/scheduler_adapter.h/.cpp`;
- `atlas/integration/executor_adapter.h/.cpp`;
- `atlas/integration/framework_combined_entry.cpp`;
- `atlas/integration/framework_mapf_entry.cpp`;
- `atlas/integration/framework_scheduler_entry.cpp`;
- `atlas/integration/framework_executor_entry.cpp`.

Work:

- copy protected values into immutable Atlas snapshots;
- name actual and predicted vectors explicitly;
- publish complete plan generations atomically while executor ticks continue;
- reconcile plan digest/order metadata at adoption;
- convert back only at the framework boundary.

Verification: compile, conversion contract, planner/executor overlap stress, and
local all-STOP then task-completing smoke. Adapter field copies do not require
artificial RED tests.

### I2: owner-only root build profiles

Files are the root build configuration and, for the development A/B product
only, the Combined-track selector source. This node is not implemented by an
Atlas worker.

Exit:

- development A/B binary has explicit engagement assertions;
- final Atlas binary contains no selector/legacy include;
- `nm`/link-map and dependency scan show no legacy symbol in final product;
- final source list uses Atlas-owned Entry/component method definitions and
  omits all four incumbent/root definition units.

### V0: pristine deletion build and smoke

In an isolated tree:

1. overlay pristine protected files;
2. omit all three legacy implementation trees;
3. run `make -C atlas unit`, `contract`, `standalone`, and dependency scan;
4. build `lifelong-atlas` only;
5. run staged-validation smoke on maze, random, warehouse, and one large map;
6. require zero schedule error, staged-prefix error, model mismatch, hard
   timeout, and OOM;
7. close both conservation ledgers;
8. confirm at least one completed task where the horizon permits it.

Smoke tasks prove wiring/correctness only. They are not an Atlas-vs-`dp_fork`
effect result.

## 7. Telemetry boundary definitions

### 7.1 Spatial visits

Every adopted spatial action has a stable
`(generation, robot, route_action_index)` ID. Count separately:

- generated route visits;
- candidate-selected visits;
- adopted plan visits;
- newly staged visits;
- trimmed visits with reason;
- completed visits observed from location/orientation change.

Only matching cohorts are compared. Residual actions from an older generation
are not counted again as newly staged.

### 7.2 Execution robot-ticks

Count separately:

- nonempty staged-front robot-ticks;
- candidate GO;
- Atlas-certified GO;
- next-observation successful counter/location/orientation progress;
- STOP due to empty/order/certificate/known delay/deadline;
- newly revealed delay override;
- unexplained model mismatch.

One spatial action normally contributes `d` successful progress ticks. Spatial
visit counts and robot-tick counts never share a monotone inequality.

### 7.3 Scheduler acceptance

The scheduler records proposed assignments. Accepted ownership is confirmed
from the next synchronized environment generation; a proposal is not called
accepted merely because the scheduler returned it.

## 8. TDD boundary

RED-first is mandatory for:

- action/counter/commitment physics;
- orientation and topology;
- geometry/resolver/certificate contracts;
- route correctness/optimality on bounded fixtures;
- task ownership legality;
- joint prefix safety;
- staged queue and predicted-state behavior;
- deterministic parallel reduction when parallelism is introduced.

Compile/guard/smoke is used for:

- Makefile target discovery;
- configuration parsing and banner plumbing;
- telemetry formatting and sinks;
- thin adapters and Atlas-owned framework entry definitions;
- source dependency scans;
- container/build profiles.

No test claims a throughput or score effect. That begins only after V0 through
the remote protocol.

## 9. Stop conditions

Stop the vertical slice and report the exact blocker when:

- the hidden/evaluation `agentSize` contract remains unresolved at final-build
  time;
- capped certificate output cannot be proven fixed before the executor deadline;
- a committed action or residual staged head would need rerouting;
- pristine deletion build finds a legacy source/link dependency;
- protected staged-prefix validation rejects Atlas output;
- planner/executor publication exposes a partial/stale generation;
- correctness requires modifying a protected framework file.

Do not route around these failures with `dp_fork`, `rovnou`, disabled staged
validation, or a trace-only success claim.

## 10. Definition of vertical-slice complete

- T0 through I2 are individually reviewed and green;
- V0 passes from a clean isolated tree;
- current Atlas contract/parity suite remains green;
- framework-free unit target is genuinely framework-free;
- all official action/task/dual-timescale invariants above are pinned;
- both telemetry ledgers close with trace detail disabled;
- local/remote Atlas-only smoke completes valid work;
- no performance or first-place claim has been made.

Only then may A5 rolling-horizon depth or any score mechanism begin.
