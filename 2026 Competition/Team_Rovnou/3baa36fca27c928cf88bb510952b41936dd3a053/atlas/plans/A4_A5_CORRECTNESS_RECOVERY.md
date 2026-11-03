# Atlas A4/A5 Correctness Recovery Plan

Status: **authoritative recovery plan; implementation requires a separate approval**

Scope: Atlas-only Combined controller for the 2026 competition rules.

Baseline: `dp_fork` only. `rovnou` is neither a dependency nor a comparison arm.

Legacy policy: Atlas must remain runnable after deleting both legacy planner trees. There is no
runtime fallback to either solver. Safety may produce STOP, but fallback is not an acceptance
mechanism.

## 0. Document Authority and Worker Entry

This is the implementation-order source of truth until corrected A4 is re-entered. The document
hierarchy is:

1. repository `AGENTS.md` for worker, TDD, protected-path, and commit rules;
2. this recovery plan for current phase order and gates;
3. `R0_STATUS_AND_EVIDENCE.md` for the current accepted state;
4. `../IMPLEMENTATION_PLAN.md` for the Atlas architecture and non-negotiable boundaries;
5. module plans for the implementation details of the active recovery phase.

`A0_VERTICAL_SLICE.md`, the original A4/A5 order, and any Rovnou plan are not worker entry points.
When a module plan conflicts with this recovery plan, this recovery plan wins. Root
`plans/active.md` must point workers here before parallel work begins.

## 1. Decision and Status Correction

The previous statement that the A4 remote-functional gate had passed is withdrawn.

The current Atlas vertical slice can enter the protected simulator and finish a few tasks, but it
does not satisfy the already documented A4 exit contract. The failure is not adequately explained
by a depth-one planning horizon. There are independent correctness, publication, deadline, queue
ownership, and liveness defects that must be repaired before A5 throughput work is eligible for
evaluation.

This document temporarily supersedes any instruction to proceed directly from A4 to A5 in:

- `atlas/plans/PLANNER_JOINT_SEARCH.md`
- `atlas/plans/REMOTE_ROLLOUT.md`
- `atlas/plans/EXECUTOR.md`

Those documents remain useful design references. The ordering and gates in this recovery plan are
authoritative until A4 is re-established.

### 1.1 Evidence that invalidates the old A4 claim

| Run | Result | Why it fails A4 |
|---|---:|---|
| Atlas maze, 40 agents, 500 ticks | 5 tasks, 5 schedule errors | A4 requires zero schedule errors |
| Atlas maze, 40 agents, 2000 ticks | still 5 tasks, still 5 schedule errors | permanent liveness stall |
| Atlas random, 400 agents, 1500 ticks | 0 tasks | planner remains unavailable for long intervals |
| Atlas random, 400 agents, 3000 ticks | 9 tasks, 11 schedule errors | both correctness and throughput failure |
| `dp_fork` maze, 40 agents, 500 ticks | 48 tasks | comparison only; not an Atlas acceptance threshold |

Additional observations:

- Maze forward execution fell from 2,208 forward agent-ticks in the first 500 ticks to only 201
  additional forward agent-ticks over the next 1,500 ticks.
- Atlas used forward action ticks for about 11.0% of the first maze run, then about 3.0% over the
  full 2,000 ticks. `dp_fork` used about 67.5% in its 500-tick comparison.
- Random produced roughly 1,208 planner-timeout log events in 1,500 ticks, with the first planner
  result arriving around tick 228.
- The JSON timeout counter cannot currently establish timeliness: its backing counter is not
  maintained on the relevant path.

These are shape failures. Tuning horizon length, annealing budget, thread count, or map pins before
repairing them would produce uninterpretable results.

### 1.2 Reproducibility defect

The successful local executable was not reproducible from the claimed integration commit alone.
An archive build of the integration commit failed because the root build graph did not include the
required Atlas include/source wiring. Local success depended on dirty root build files, and the
runtime build stamp pointed at an earlier commit.

No benchmark result is admissible until a clean archive of the exact tested commit builds and emits
an exact provenance stamp.

## 2. Non-Negotiable Competition Contracts

The recovery must model the 2026 system directly.

### 2.1 Oriented actions

The planner state is `(cell, orientation)`. Legal high-level actions are:

- `FW`: translate one cell in the current orientation;
- `CR`: rotate clockwise in place;
- `CCR`: rotate counter-clockwise in place;
- `W`: a planner timing hint, not a substitute for executor STOP.

Each action requires `d` successful GO ticks. Once an action has started, its spatial action is
committed. STOP pauses its counter and may not replace or reroute it.

### 2.2 Geometric execution

Safety is defined by the protected simulator's continuous next-tick positions and axis-aligned
square safety bubbles. A discrete vertex/swap abstraction is insufficient as a production safety
contract. Atlas must retain bit/parity-tested geometry and resolution kernels as the oracle-free
implementation of this contract.

### 2.3 Dual timescales

The planner publishes spatial routes and intended temporal order at the slower planning cadence.
The executor is the only component allowed to retime staged routes every execution tick. It may
issue GO or STOP, but it may not invent a different spatial path.

### 2.4 Task ownership

A task can be newly assigned only when revealed and unallocated. Once opened, it cannot be moved to
another robot. Completion and release are performed by the protected main-thread task manager while
planning can be running concurrently. Atlas must therefore publish assignment changes as a guarded
patch, not as an unconditional stale full-vector replacement.

### 2.5 Time is score

Planner, scheduler, and executor wall-clock time advances the evaluation. A result returned after
its budget is not a slow success. It is an execution outage. All algorithms must be interruptible at
bounded work units and must return a useful prefix before their absolute deadline.

## 3. Root-Cause Model

The recovery treats the following as separate defects. All must be closed.

### D1. Stale whole-vector schedule publication

The bridge creates an all-`-1` schedule vector from a planning snapshot and later overwrites every
shared element. While planning runs, the protected main thread can complete a task and clear the
corresponding shared element. The stale planner then reintroduces that finished task. This explains
the observed schedule errors.

Required correction: Atlas internally owns immutable full assignment generations, but the public
shared vector receives only a validated `SchedulePatch` for agents that were free in the applicable
generation. Active entries are never rewritten by a stale planner result.

### D2. No real planning deadline

The scheduler and planner ignore the supplied time limit. Unlimited oriented A* is run across too
many robot-task pairs, and paths are recomputed on every call. The controller can spend hundreds of
simulation ticks busy.

Required correction: one absolute deadline, deterministic phase budgets, bounded candidate sets,
persistent route supply, and a mandatory return tier that completes before the deadline.

### D3. Split queue ownership

`ControllerRuntime` claims residual queue ownership in unit tests, but the production bridge uses a
different executor core and reconstructs state from protected staged queues. Consequently, tests of
the runtime queue lifecycle do not prove the production behavior, and an A5 implementation in the
wrong owner may have no effect.

Required correction: one execution runtime on the main execution thread is the sole Atlas owner of
queue metadata, dependency order, cursor, and plan-generation adoption. Protected staged actions
remain the physical source of truth.

### D4. Depth-one coverage gap

With a 10-tick communication interval and `d=3`, one planned action can cover at most three motion
ticks before the queue empties. Multi-action rolling horizons are necessary to remove this coverage
ceiling.

They are not sufficient: the 2,000-tick maze run stops progressing almost entirely, which cannot be
explained by the normal seven-tick depth-one gap.

### D5. No joint liveness repair

Independent route heads are demoted by the resolver/certificate, but no rejected component is
rerouted or backtracked. The computed priority is telemetry only; the protected/static resolution
order still determines the outcome. A narrow corridor can therefore enter a repeatable all-W fixed
point.

Required correction: bounded priority inheritance/backtracking plus action-tube interaction repair.
Committed actions remain immutable. Only not-yet-started suffix actions may be changed by the
planner at the next generation.

### D6. False observability

Current headline counters can report zero entry timeouts while the planner is unavailable for most
ticks. There is no complete conservation ledger from generated route to completed action.

Required correction: measure each boundary and expose the real wall-clock/busy-tick outage.

## 4. Target Architecture

Atlas is split into a slow planning domain and a fast execution domain with immutable generation
handoff.

```text
protected task observations
          |
          v
  PlanningRuntime (planner thread)
    Scheduler -> Route Supply -> Joint Repair -> PlanGeneration
          |                         immutable shared_ptr
          +---- SchedulePatch ----> guarded publication
                                    |
                                    v
  ExecutionRuntime (main execution thread)
    adopt generation -> reconcile protected staged queue
    -> dependency/certificate -> GO/STOP -> protected simulator
                                    |
                                    v
                         executed feedback + telemetry
```

### 4.1 `PlanningRuntime`

Responsibilities:

- capture a versioned immutable planning snapshot;
- maintain the Atlas assignment ledger and route cache;
- produce a bounded schedule patch;
- produce multi-action, orientation-correct route candidates;
- run joint interaction repair within a deadline;
- publish an immutable `PlanGeneration` through a single mailbox.

It must not mutate executor queues or protected staged actions.

### 4.2 `ExecutionRuntime`

Responsibilities:

- run only on the execution/main thread;
- observe protected current state, counters, delays, and staged actions;
- adopt one immutable `PlanGeneration` after framework synchronization;
- verify generation, route digest, and committed-action compatibility;
- stage the accepted spatial prefix exactly;
- own dependency/certificate state and issue GO/STOP;
- attribute every rejection, STOP, completion, and generation mismatch.

There must be no second residual-action queue in `PlanningRuntime` or the bridge. Cached route
suffixes are planning hints only and are reconciled against executed feedback before reuse.

### 4.3 Immutable handoff types

The interfaces should converge on the following concepts; exact C++ names may vary only if the
semantics remain explicit.

```cpp
struct PlanningSnapshot {
  uint64_t observation_generation;
  Tick observed_tick;
  std::vector<RobotExecutionState> robots;
  AssignmentLedger assignments;
  TaskPoolView revealed_tasks;
};

struct SchedulePatchEntry {
  AgentId agent;
  TaskId expected_current_task;
  TaskId proposed_task;
  uint64_t observation_generation;
};

struct PlanGeneration {
  uint64_t generation;
  Tick source_tick;
  RouteDigest digest;
  std::vector<SpatialActionPrefix> prefixes;
  TemporalDependencies dependencies;
};
```

All published objects are immutable after construction. Mutation is confined to newly constructed
local builders and the single-thread-owned execution state.

### 4.4 Schedule patch commit rule

For each patch entry, publication succeeds only if all are true:

1. the agent was eligible for assignment in the captured observation;
2. the live shared entry still equals `expected_current_task`;
3. the proposed task is still revealed and unallocated;
4. no other accepted patch claims the task;
5. the protected task manager has not completed, opened elsewhere, or invalidated the task.

Failure skips that entry and records a reason. It never rewrites the whole vector and never restores
a task cleared by the main thread.

### 4.5 Deadline service levels

Every planning invocation derives one absolute deadline from the framework start time and supplied
budget. Internal phases use remaining time, not independent relative timers.

Return tiers, in priority order:

1. **Tier 0:** preserve the last reconciled safe spatial suffix;
2. **Tier 1:** refresh route heads for agents whose suffix is invalid or empty;
3. **Tier 2:** extend rolling horizons and update temporal dependencies;
4. **Tier 3:** repair conflicted components;
5. **Tier 4:** optional improvement search.

Each work unit checks the deadline before starting and after completion. A configured safety margin
must cover publication and framework handoff. No tier may invalidate a completed lower tier.

### 4.6 Bounded route supply

The scheduler may not route every free robot to every task online. It uses:

- offline map decomposition and oriented distance lower bounds;
- spatial task buckets and a bounded candidate count per free robot;
- persistent `(start oriented state, goal)` route cache with explicit invalidation;
- batched or parallel route queries only when deterministic ownership is clear;
- incremental suffix reuse after executed-prefix reconciliation.

CPU parallelism is applied to independent candidate/repair components using a fixed worker pool.
The main-thread executor stays bounded and does not wait for worker work.

### 4.7 Rolling-horizon coverage

The minimum useful execution coverage is derived, never hardcoded:

```text
execution_ticks_per_plan = ceil(min_communication_ms / tick_ms)
minimum_actions = ceil(execution_ticks_per_plan / action_duration_d)
```

The actual prefix adds a bounded uncertainty/repair margin and adapts to observed executor drain.
It preserves an already committed action and starts planning at its predicted completion state.

Planner `W` actions are retained only when they encode a temporal dependency that the executor can
identify. Ordinary waiting is represented by STOP, so repeated W cannot conceal an empty or dead
route supply.

### 4.8 Joint liveness layer

The joint layer operates on connected interaction components constructed from action-tube conflicts
over the proposed horizon.

Processing order:

1. accept independent prefixes in parallel;
2. build the conflict/dependency component graph;
3. run priority inheritance/backtracking on conflicted components;
4. invoke bounded local exact repair for small pathological components;
5. return the best certified prefix before the deadline;
6. expose unrepaired components explicitly instead of converting them silently to endless W.

Priority includes wait age, task completion proximity, corridor ownership, and inherited blocker
priority. Agent ID is a deterministic final tie-breaker, not the primary policy.

The local exact mode models orientation, CR/CCR, action duration, committed action state, and
geometric action tubes. It is intentionally component-local; global joint search over 10,000 agents
is not a target.

## 5. TDD Scope

Tests are required first for algorithms and competition contracts. Tests are not required for
comments, prose, or banner formatting. Runtime-gate plumbing still receives its required two-arm
contract test.

### T0. Clean-build and provenance gate

This is a release guard rather than an algorithm unit test.

- export the exact candidate commit to a clean directory;
- apply only the sanctioned pristine framework overlay;
- build Atlas without either legacy tree;
- assert the build stamp/source digest equals the candidate commit;
- run dependency scan across the transitive build graph, not only `atlas/**`.

Expected RED now: clean integration archive fails to build.

### T1. Schedule publication race

Deterministic interleaving fixture:

1. planning snapshot observes agent A assigned to task T;
2. protected/main-thread update completes T and clears A to `-1`;
3. stale planner generation tries to publish;
4. assert A remains `-1` and T is never reintroduced;
5. assert a disjoint still-free agent can receive a valid new task.

Also cover duplicate task claims, opened tasks, closed tasks, generation mismatch, and partially
applicable patches.

### T2. Deadline and bounded-work contract

Use an injectable monotonic clock and deterministic work-cost source.

- 400 robots and at least 600 candidate tasks;
- force expiration in scheduler, route supply, and joint repair separately;
- assert Tier 0/1 result is returned before the safety margin;
- assert completed lower-tier work is preserved;
- assert no work begins after deadline exhaustion;
- assert task/agent iteration counts respect configured caps.

### T3. Single queue owner and generation adoption

- adopt a matching generation exactly once;
- reject a stale generation without changing staged actions;
- preserve a mid-FW committed action and its counter;
- trim only the unstarted suffix;
- reject a digest mismatch;
- reconcile completed prefix actions exactly once;
- prove the production bridge calls the same `ExecutionRuntime` tested here.

### T4. Deterministic liveness fixtures

At minimum:

- one-cell corridor with opposing agents;
- doorway/room bottleneck;
- head-on approach with a side pocket;
- rotation blocking a translational action;
- committed mid-action leader plus delayed follower;
- three-or-more-agent cyclic dependency under the real geometric resolver.

For each fixture, show the one-step independent seed reaches the known stall and the repair layer
produces bounded certified progress without changing committed spatial actions.

### T5. Multi-action prefix contract

Run with `d=3` and `d=10`.

- prefix covers at least one communication interval when a route exists;
- predicted oriented state matches action replay;
- residual mid-action state is preserved across replanning;
- W dependency hints and executor STOP remain distinguishable;
- staged-prefix validation and protected ActionModel replay agree;
- queue conservation closes after adoption, execution, and replacement.

### T6. Differential execution contract

Replay adopted prefixes through both Atlas parity kernels and the protected simulator oracle in
contract tests. Assert equality of next states, real positions, collision resolution, CCR behavior,
and forced waits for representative/random fleets.

## 6. Telemetry and Conservation

Telemetry is part of correctness, not post-hoc tuning. Detailed traces are default-OFF; bounded
headline counters are always available. Executor counters measure actions that reached the executor,
not horizon-wide intent.

### 6.1 Planning telemetry

- invocation start/end tick and wall-clock latency;
- simulation ticks for which planning remained busy;
- deadline tier reached and safety-margin remainder;
- robots/tasks/candidates/routes processed;
- route-cache hit/miss/invalidation counts;
- components repaired, unresolved, or skipped by deadline;
- first useful plan availability.

### 6.2 Scheduler telemetry

- patch entries proposed, applied, skipped, and stale;
- skip reasons: live-value mismatch, task unavailable, duplicate, generation mismatch;
- completed-task reintroduction prevented;
- assignment generation and ledger reconciliation counts.

### 6.3 Executor telemetry

- queue depth p50/p95/max and empty-queue robot-ticks;
- staged-front robot-ticks by FW/CR/CCR/W;
- GO and STOP by delay, geometry, dependency, empty queue, mismatch, and safety fallback;
- resolver veto/demotion and certificate rounds;
- mid-action committed robot-ticks;
- plan generation accepted/rejected and digest mismatch;
- per-component and global all-W streaks.

### 6.4 Conservation equations

The following ledgers must close per run:

```text
generated actions
  = rejected before publication + published actions

published actions
  = rejected at adoption + staged actions + superseded unstarted actions

staged actions
  = completed actions + current committed/front actions + retained suffix actions

schedule patch proposals
  = applied + skipped-live-change + skipped-invalid + skipped-duplicate
```

Non-zero unexplained residue is a correctness failure, not a telemetry warning.

## 7. Implementation Sequence

Each phase is one reviewable mechanism. No phase is bundled with score tuning. A behavior mechanism
is default-OFF until its gate passes, with the required four-point wiring: code gate/banner,
`verify_knobs.py`, benchmark environment passthrough, and unset/on/off test. Adoption is per map
class; no mechanism becomes a global default from a smoke result.

### 7.0 Parallel Work Protocol

Parallelism is allowed inside a recovery phase, not across its acceptance barrier. Work for a later
phase may prepare a read-only review or an interface proposal, but its production code may not be
merged until the previous phase is GREEN.

Every parallel wave follows these rules:

- each worker receives one bounded mechanism and an exclusive file set;
- the failing contract test is committed before production implementation begins;
- test authors do not edit the implementation under test in the same node;
- one integration owner alone edits `atlas/integration/**` and shared build manifests;
- framework/protected paths, root `Makefile`, and evaluation scripts are never worker-owned;
- workers use separate worktrees or otherwise isolated branches;
- commits stage explicit paths; `git add -A` is forbidden in a shared checkout;
- an independent verifier reruns the phase gate from the candidate commit, not from a dirty tree;
- no worker reports task-count or performance effects outside the registered R7 protocol.

Merge barriers are strict:

```text
phase RED contract
  -> pure/module implementation GREEN
  -> integration-owner wiring
  -> local correctness fixture
  -> conservation and provenance checks
  -> phase CLOSED in R0_STATUS_AND_EVIDENCE.md
  -> next phase production work
```

R1 may use four lanes after R0 closes:

| Lane | Exclusive scope | Merge prerequisite |
|---|---|---|
| race-test | schedule publication race unit/integration tests | none; must land RED first |
| schedule-core | `atlas/schedule/schedule_patch.*`, ownership-ledger changes | race test is RED |
| adversarial verifier | stale generation, duplicate task, completion interleavings | core candidate exists |
| integration owner | `atlas/integration/framework_bridge_entry.*` publication seam | core and adversarial tests GREEN |

R2 and R3 can later parallelize only their framework-free leaves: R2 owns deadline and route-supply
services; R3 owns immutable generation/mailbox and execution-state types. Their bridge wiring is
serialized through the integration owner. R4 rolling-horizon and R5 joint-liveness production code
must not start before the R3 single-owner runtime gate closes.

### R0. Evidence freeze and reproducible build

Deliverables:

- mark A4 as failed in the active handoff/status document;
- preserve the cited failing logs and exact commands as artifacts;
- commit complete Atlas build graph wiring owned by the integration owner;
- add clean archive/deletion build gate and transitive dependency scan;
- emit exact source provenance in every run.

Exit: clean candidate archive builds and runs without legacy directories or dirty files.

### R1. SchedulePatch publication

Deliverables:

- immutable internal assignment generation;
- guarded per-agent patch publication;
- task uniqueness/live-state validation;
- race fixture and task-ledger telemetry.

Exit: all race tests GREEN and local maze/random runs have zero schedule errors.

### R2. Deadline and route-supply service

Deliverables:

- one absolute invocation deadline;
- deterministic phase/safety margins;
- bounded task candidate generation;
- persistent route cache and safe suffix reuse;
- useful Tier 0/1 return path;
- real latency/busy-tick counters.

Exit: synthetic deadline tests GREEN; random first plan is returned within one registered planning
window; no work continues past the deadline.

### R3. Runtime ownership consolidation

Deliverables:

- separate `PlanningRuntime` and `ExecutionRuntime`;
- immutable generation mailbox;
- generation/digest reconciliation;
- one production queue metadata owner;
- removal of duplicate residual queue semantics.

Exit: production-path integration test proves that the tested execution runtime owns adoption and
reconciliation; queue ledger closes.

### R4. Multi-action rolling horizon

Deliverables:

- duration/cadence-derived prefix depth;
- committed-action-aware start prediction;
- incremental extension of retained safe suffixes;
- dependency-bearing W normalization;
- adaptive bounded horizon based on drain and deadline.

Exit: executor receives materially more than one action where routes exist, empty-queue ticks fall,
and no correctness gate regresses.

### R5. Joint liveness repair

Deliverables:

- action-tube interaction components;
- priority inheritance and bounded backtracking;
- component-local exact repair for small pathological cases;
- wait-age/fairness update from executed outcomes;
- explicit unresolved-component reporting.

Exit: deterministic corridor/doorway fixtures make bounded progress and corrected long maze runs do
not enter persistent all-W fixed points.

### R6. Telemetry closure and overhead audit

Deliverables:

- all boundary counters and conservation ledgers;
- default-OFF sampled detailed trace;
- p50/p95/p99 planner and executor compute;
- observer-effect A/A check.

Exit: ledgers close, telemetry overhead is bounded, and turning detailed trace off restores the
non-observed path.

### R7. Local, remote, then comparative evaluation

Local correctness ladder:

1. maze 500 ticks;
2. maze 2,000 ticks;
3. random 1,500 ticks;
4. random 3,000 ticks.

Remote Atlas-only ladder after local gates:

1. maze and room;
2. random;
3. fulfillment;
4. orz and iron.

Only after corrected A4/A5 passes is `dp_fork` used as the sole comparative baseline with the same
binary, paired ABBA order, registered seeds, identical limits, confidence interval, and sign test.
No Rovnou comparison is required.

## 8. Acceptance Gates

### 8.1 Corrected A4 re-entry

All local ladder runs must satisfy:

- zero schedule errors;
- zero staged-prefix validation errors;
- zero simulator/parity mismatches and framework collision corrections attributable to Atlas;
- zero hard timeout, exception, OOM, or generation-conservation failure;
- planner p99 within its registered budget and zero busy-after-deadline invocation;
- first useful random plan no later than one planning window;
- no global all-W streak longer than two planning windows while reachable unfinished work exists;
- maze 2,000 task count strictly exceeds maze 500 and actions continue in the final quarter;
- assignment, action, and queue ledgers close.

This gate proves function and liveness. It does not prove leaderboard performance.

### 8.2 A5 coverage screen

- adopted queue depth is materially greater than one action on nontrivial routes;
- empty-queue robot-ticks drop relative to corrected A4;
- planner deadline and executor p99 remain within budget;
- completed tasks do not regress outside the pre-registered tolerance;
- all A4 correctness gates remain GREEN.

If deeper queues increase coverage without increasing completed tasks, reduce or kill the mechanism
instead of tuning around the result.

### 8.3 Performance claim gate

A performance claim requires paired remote results against `dp_fork`, not unit tests or a single
smoke run. Report per-map tasks, delta, 95% confidence interval, sign-test probability, timeouts,
compute percentiles, and correctness counters. Portfolio adoption is per map class.

## 9. Stop Conditions

Stop the active mechanism immediately when any occurs:

- schedule error, staged-prefix error, parity mismatch, or unexplained collision correction;
- clean archive/deletion build failure;
- planner starts work after its safety deadline or misses its return tier;
- queue/assignment/action conservation does not close;
- a stale plan generation mutates live staged state;
- deterministic liveness fixture exceeds its registered progress bound;
- executor diagnostics exceed tick budget or perturb an A/A run materially;
- remote execution is attempted before the local correctness ladder is GREEN.

All-STOP is permitted only as a safety response. It is not a successful fallback and cannot satisfy
a liveness or performance gate.

## 10. File and Ownership Boundaries

- Production Atlas algorithm code remains inside `atlas/**`.
- Atlas must compile after removing both legacy solver directories.
- Protected simulator/framework behavior is not changed to accommodate Atlas.
- Root build/entry wiring is performed only by the designated integration owner and kept minimal.
- Worker changes do not edit protected paths, root `Makefile`, framework sources, or evaluation
  scripts.
- Current uncommitted rolling-horizon work is not accepted by this plan merely because it exists.
  It must be reviewed after R1-R3 contracts are present and then rebased conceptually onto the
  single-owner execution architecture.

Expected Atlas module shape:

```text
atlas/
  core/          canonical immutable states, actions, generations, ledgers
  map/           topology, decomposition, offline indices
  route/         oriented route supply and persistent cache
  schedule/      assignment ledger and SchedulePatch construction
  joint/         interaction graph, priority inheritance, local repair
  exec/          action tubes, certificate, ExecutionRuntime
  runtime/       deadline, worker pool, immutable mailbox, config
  telemetry/     bounded counters, conservation, sampled trace
  integration/   thin sanctioned framework adapters
  tests/
    unit/        algorithm and state-machine contracts
    contract/    protected simulator parity
    integration/ real bridge and concurrency interleavings
    e2e/         clean-build and smoke gates
```

## 11. Review Checkpoint

This plan authorizes no implementation by itself. The status ledger names the current approved
subnode. R1 begins only after R0 evidence, provenance, policy-compliant deletion build, and the
Atlas-only smoke are committed and independently verified from the same candidate commit.
