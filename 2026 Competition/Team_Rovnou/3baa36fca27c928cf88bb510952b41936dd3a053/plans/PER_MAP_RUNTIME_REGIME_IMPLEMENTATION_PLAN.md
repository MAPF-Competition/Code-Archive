# Per-map runtime-regime implementation plan

Status: proposed, implementation not started
Authored against: `e82e0fe` plus an unrelated dirty pre-open-rematch worktree
Campaign namespace: `REGIME26`

## 0. Contract and separation from the PlanViz plan

This is a new performance campaign. It has no dependency on
`plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md` and must be executable from a clean,
human-selected `dp_fork` baseline even if none of that plan's nodes are merged.

In particular, this campaign does not require or implement:

- PlanViz provenance, timestamp validation, or cumulative-throughput labeling;
- `TaskManager` timestamp initialization;
- generation-safe schedule publication;
- pre-open-rematch cap repair or the current pre-open batch WIP;
- dynamic lag-clock repair;
- OP5 completion;
- room door penalties, least-queued-door routing, or fleet parking.

The only shared facts are public map geometry and live runtime measurements. No
result in this campaign may be derived from PlanViz arrow visibility or from the
mixed `results/latest` directory.

The current worktree is not an implementation base. `src/TaskScheduler.cpp` and
the pre-open-rematch files already contain someone else's uncommitted work. Each
node below must start in its own clean worktree/`lorrh` node from the baseline
chosen by the human. Do not merge or copy that WIP merely to start this campaign.

## 1. Objective

Use the measured runtime split to improve throughput without crossing the
per-window deadline:

1. exploit small-map scheduler/planner slack only with bounded mechanisms whose
   lifelong effect is measured;
2. remove Boston's Manhattan candidate-recall error without doing an unbounded
   all-pairs BFS warm-up;
3. reduce large-map serial scheduler/FW wall time while preserving incumbent
   decisions or Gauss-Seidel semantics;
4. eliminate iron's guide-par tail overruns without reducing the number of guide
   paths that actually become committed planner output.

This is not a generic "use all 32 cores" campaign. Parallel work is admissible
only when the binding phase and its semantic equivalence are demonstrated.

## 2. Evidence accepted at campaign entry

The 3000-tick `LORR_PROF=1` table establishes four actionable regimes:

| Regime | Maps | Measured constraint | Campaign target |
|---|---|---|---|
| slack, topology-bound | maze, random, room, room-syn | planner uses roughly 0.2-8.7% of the window | bounded assignment refinement only; no generic anytime search |
| Boston boundary | bos-600 | scheduler is cheap but planner is about 875 ms; task prefilter is Manhattan | exact graph candidate recall with a strict scheduler deadline |
| serial flow-bound | bos, orz, fulfill | FW dominates a roughly 0.8-0.94 s one-core planner | semantics-preserving speculative parallel FW |
| parallel guide-bound | ironmini/iron | guide A* already uses about 24 cores; p95 near deadline and max 2.8 s | tail containment, not more workers |

The following are observations, not sufficient ship evidence:

- unused milliseconds on a small map do not imply that another search objective
  improves lifelong throughput;
- a visually shorter assignment does not imply more completed tasks;
- a lower FW wall time does not imply equivalent flow quality;
- a public bos-600 profile does not prove hidden bos-2000 deadline behavior.

## 3. Rejected axes that this campaign must not reopen

The knowledge ledger already contains negative measurements. They are constraints
on the design, not suggestions for another dose sweep.

1. Do not implement full global/min-cost deadhead matching for random. Existing
   engaged arms lost about 4-7%; stronger deadhead minimization reduced
   throughput monotonically.
2. Do not revive maze ETA-defer/general assignment lookahead. Its removable
   capacity was measured small and the live treatment was refuted.
3. Do not add another room door wait/rotation/occupancy/metering penalty. Those
   mechanism classes are null or strongly negative.
4. Do not replace Gauss-Seidel FW with arbitrary Jacobi batches. The frozen-flow
   batch changed solution quality and lost 4/4 on the measured arm.
5. Do not turn FW off and spend the time on restart/SA search. Both sequential
   and genuine parallel reallocations lost.
6. Do not use OP5 as evidence for the maze screenshot. It is a separate existing
   campaign and lacks a scored remote verdict in this plan.

## 4. Global implementation rules

Every behavior node below is one mechanism, default OFF, and one focused commit.
For a new knob, the same node must include the four-point contract:

1. one real code gate and truthful `[Knobs]` token;
2. a `scripts/verify_knobs.py` entry;
3. `scripts/bench.sh` environment passthrough;
4. unset/on/off coverage, including explicit override precedence.

The scripts and guard files are protected. A worker may implement the pure core,
normal tests, and allowed hook; the owner must land protected four-point wiring
in the same evaluated node. A node is not runnable or complete before that owner
portion exists.

Root `tests/*_test.cpp` targets are explicitly registered in `CMakeLists.txt`,
which is semi-protected. Start RED with a direct standalone compile when
possible; permanent CTest registration requires critic/owner approval and is
part of the node's integration handoff.

Additional rules:

- TDD: add the failing unit/integration test, record RED, then implement GREEN.
- Pure cores return a new result/patch; they do not mutate the input schedule,
  flow, or cache during search. The hook applies one validated patch at commit.
- No raw `getenv` inside candidate, A*, BFS, or flow hot loops. Resolve once.
- Every numeric value has a named constant plus strictly range-checked env parse.
- Logs are process-summary aggregates, not per-tick spam; stdout remains <=20
  lines.
- A new activity metric reports applied/validator-survived/committed work, not
  horizon-wide proposals.
- OFF must be byte-identical in deterministic integration fixtures.
- Effect claims come only from `lorrh ab`: same binary, explicit `off` and `on`
  arms, both `--expect`, ABBA pairs, delta, 95% CI, and sign p.
- Adoption is a separate per-map pin commit. No global default flip.

## 5. RR-0 — clean baseline and regime receipt

Type: measurement receipt, no production-code change.

Before any behavior node, the owner selects one clean baseline commit and records:

- commit, compiler, instance registry key, ticks, seeds, host, cores, and memory;
- effective `[Knobs]` line;
- scheduler/planner/executor mean, p95, p99, and max;
- `guide_astar`, `frank_wolfe`, and rollout phase time;
- guide required/processed/committed counts;
- planner timeout count, schedule error count, tasks, CPU time, and RSS.

Required instances are `maze`, `random`, `room`, `bos`, `orz_lo`, `ironmini`,
`fulfill`, and `fulfill_hi`. The hidden-scale Boston claim needs an owner-created,
registered `bos_hi` fixture; a worker must not modify protected fixtures or
silently synthesize an unregistered problem. Until `bos_hi` exists, Boston code
can be implemented and tested on `bos`, but it cannot be called hidden-safe.

RR-0 fails if a run is dirty, a named instance resolves by fallback, an expected
knob is absent, or the profile and score files do not share the same run receipt.

## 6. AS-1 — same-call exact assignment 2-opt

Target: random first, Boston second.
Gate: `LORR_ASSIGN_2OPT`, default OFF on every map.

### Mechanism

Refine only assignments created in the current scheduler call, before
`record_assignments`, reassignment, goal publication, or planner invocation.
This is deliberately not a later task swap and does not use a lag clock.

1. Snapshot `(agent, assigned_task)` for newly assigned agents.
2. For each pair, evaluate the current and swapped pickup costs with exact
   `fast_dist`/BFS tables. Internal task-chain cost cancels in a two-task swap,
   so it must not be approximated or double-counted.
3. Select a deterministic set of disjoint improving pairs, bounded by a named
   maximum swap count and the existing scheduler deadline.
4. Build a new schedule patch; validate unique tasks, legal agent ids, unopened
   tasks, and strict positive total gain.
5. Publish once. If the deadline fires before selection completes, publish no
   2-opt patch and keep the incumbent schedule.

Why it is distinct from killed global matching: it starts from the incumbent
greedy schedule, changes only a small disjoint subset, uses exact pair regret,
and incurs no guide-path churn because the planner has not seen either version.
It can repair a Boston 425/89-style crossing without replacing the fleet's
spread-producing assignment policy.

### Files

- new `src/dp_fork/assignment_2opt.h` — framework-light immutable core;
- new `tests/assignment_2opt_test.cpp` — algorithm unit tests;
- new `tests/assignment_2opt_integration_test.cpp` — scheduler-call contract;
- minimal allowed hook in `src/TaskScheduler.cpp`;
- owner four-point edits in protected verification/bench files.

Keep the new header below 400 lines and each selection/validation function below
50 lines.

### RED tests

1. A four-agent matrix with one unique improving pair returns the expected new
   schedule without mutating the input.
2. Two competing swaps choose the deterministic best disjoint set.
3. Duplicate task output is rejected atomically.
4. Opened/non-new assignments are never candidates.
5. Deadline-before-completion returns the exact incumbent schedule.
6. Equal cost and negative gain are no-ops.
7. unset/on/off gate arms and OFF-path schedule identity.
8. Multi-call integration confirms that only current-call assignments change.

### Live activity receipt

At the next scheduler observation, summarize:

- patches published;
- swapped agent-task pairs still present after framework validation;
- rejected/rolled-back pairs;
- exact pickup-cell reduction for surviving pairs.

A visual reduction with zero surviving pairs is an inert mechanism, not a pass.

### AB gates

Run separate `lorrh ab` campaigns:

- random: `off` versus `on`, 3000 ticks, at least 12 paired seeds;
- bos: `off` versus `on`, 3000 ticks, at least 8 paired seeds.

Force `global_assign`, `mincost_flow`, `steal_all`, pre-open batch, and legacy
pre-open rematch OFF in both arms so this is the sole assignment difference.

Ship on a map only if:

- schedule errors and planner timeouts do not increase;
- surviving swaps are nonzero;
- scheduler p95 stays within the map's joint deadline envelope;
- completed-task delta has a positive 95% CI and sign-test support.

If random loses or is null, kill only the random pin; that does not decide the
Boston arm. A distance-gain-only result is a KILL for that map.

## 7. BO-1 — Boston exact graph TOP-K candidate index

Target: Boston only.
Gate: `LORR_BOS_GRAPH_TOPK`, default OFF.
Value: strictly bounded `LORR_BOS_GRAPH_TOPK_K`.

AS-1 can swap tasks already selected by someone, but it cannot recover a free
task omitted from every agent's Manhattan `TOP_K=16`. BO-1 addresses only that
candidate-recall error.

### Mechanism

For the current free-task snapshot, construct an immutable graph-exact K-nearest
pickup index with a multi-source, multi-label BFS:

- each task pickup is a source labeled by task id;
- each walkable cell keeps at most K distinct `(distance, task_id)` labels;
- deterministic order is `(distance, task_id)`;
- an agent queries its cell, skips tasks already consumed by earlier greedy
  agents, and exact-scores the remaining labels with the incumbent cost;
- if K labels are exhausted, the builder is incomplete, memory validation
  fails, or the scheduler deadline is reached, fall back to the incumbent
  Manhattan candidate path for that call.

This changes candidate recall, not agent order, greedy consumption, task-chain
scoring, or later reassignment.

Expected Boston memory at K=16 is bounded by `cells * K * label_size`; allocate
only after checked multiplication and a named memory limit. Never request the
47,768-by-47,768 all-pairs table.

### Files

- new `src/dp_fork/graph_task_topk.h`;
- new `tests/graph_task_topk_test.cpp`;
- new `tests/graph_task_topk_integration_test.cpp`;
- minimal candidate-source hook in `src/TaskScheduler.cpp`;
- owner four-point wiring.

### RED tests

1. A wall-detour fixture where Manhattan excludes the true nearest task; graph
   TOP-K must match brute-force BFS.
2. Duplicate pickup cells preserve distinct task ids and deterministic order.
3. Disconnected tasks never appear in another component.
4. Consumed labels fall through to the next exact label.
5. Overflow/memory/deadline failure returns the incumbent candidate source.
6. OFF output is byte-identical.
7. Integration compares every returned candidate against brute-force exact
   ranking on a small Boston-like wall fixture.

### AB gates

Run BO-1 alone on `bos`; AS-1 must be OFF. Require:

- nonzero Manhattan-miss/exact-recovery events and nonzero recovered tasks that
  are actually published;
- no schedule errors/timeouts;
- scheduler plus planner p95/p99 remains inside the compute deadline;
- positive completed-task CI.

After BO-1 and AS-1 independently pass Boston, composition is a new node and a
new `lorrh ab` comparison. Do not infer composition from the two solo results.

## 8. FU-1 — default-equivalent task-chain cache for fulfill

Target: fulfill and fulfill-hi.
Gate: `LORR_SCHED_CHAIN_CACHE`, default OFF.

The default scheduler recomputes every task's internal errand-chain distance for
every free agent while its p95 reaches the 490 ms slice. The internal chain is
agent-independent. Cache that term without changing assignment semantics.

### Mechanism

Implement an allowed `dp_fork` wrapper; do not edit or depend on submitted
changes under protected `default_planner/**`.

1. Build `next_cache = build(previous_cache, current_task_snapshot)` as a new
   object. Key by task id plus an immutable locations fingerprint.
2. Compute exact internal chain cost once per new/changed task with the same
   `get_h` semantics as the default scheduler.
3. Iterate free agents and free tasks in the same deterministic order and use
   `get_h(agent,pickup) + cached_internal_cost`.
4. Return a new schedule and next free-pool state, then publish once.
5. On cache validation failure or deadline, retain the same partial-assignment
   contract as the default scheduler; never assign from stale cache data.

The gate selects the wrapper from initialization. Do not switch between the
default scheduler's hidden persistent sets and the wrapper's sets mid-run.

### Files

- new `src/dp_fork/scheduler_chain_cache.h`;
- new `tests/scheduler_chain_cache_test.cpp`;
- new `tests/scheduler_chain_cache_integration_test.cpp`;
- minimal route selection in `src/TaskScheduler.cpp`;
- owner four-point wiring.

### RED tests

1. Cached and reference full-scan costs and chosen tasks match exactly.
2. Repeated agents hit the chain cache without recomputing internal legs.
3. A task-id reuse with changed locations invalidates its entry.
4. Completed/removed tasks disappear from the next cache.
5. Tie ordering and multi-round free-pool results match the reference.
6. Deadline partial output is legal and contains no duplicate task.
7. OFF route matches the incumbent default route.

Unit coverage for the new core must exceed 80%; integration must cover at least
initial burst, steady completion, new task reveal, deadline, and cache invalidation.

### AB gates

Run explicit OFF/ON arms on `fulfill` and `fulfill_hi` with every assignment
quality knob OFF. Require:

- identical semantic choices in deterministic replay fixtures;
- cache hits after the first agent and no stale-cache validation errors;
- at least 30% scheduler p95 reduction on the 5000-agent proxy;
- no increase in combined timeout/schedule errors/RSS;
- completed-task CI is non-negative on `fulfill` and positive, or a predeclared
  deadline-recovery win, on `fulfill_hi`.

Timing improvement alone does not authorize a pin if fewer tasks finish.

## 9. FW-0 — speculative-parallel feasibility receipt

Type: diagnostic decision gate; no behavioral ship.

Before implementing FW-1, use a clean profiled run to estimate, per FW pass:

- original Gauss-Seidel agent order;
- flow-read tile footprint per A* search;
- old/new trajectory write tiles;
- fraction of searches whose reads remain untouched by earlier commits;
- attainable batch width and predicted serial rerun fraction.

The receipt may be implemented as a bounded, default-OFF diagnostic node if the
current logs are insufficient. It must aggregate once at process exit and must
not alter search order or flow. Do not call an opportunity count an executor
effect.

Pre-registered GO to FW-1: Boston has median commutable width >=4 and predicted
serial reruns <=40%. Orz/fulfill are secondary screens. If Boston fails this
mechanism screen, do not build FW-1 merely because cores are idle.

## 10. FW-1 — ordered speculative FW with Gauss-Seidel equivalence

Target order: bos, then orz, then fulfill. Iron is excluded.
Gate: `LORR_FW_SPEC_PAR`, default OFF.
Values: validated thread count, batch width, and tile size.

Arbitrary Jacobi batches are banned because they read stale flow and change the
one-pass equilibrium. FW-1 instead uses optimistic ordered execution with
conflict validation.

### Mechanism

1. Preserve the exact incumbent agent order.
2. Launch a bounded lookahead batch of guide A* searches against one immutable
   flow snapshot. Each worker has private scratch and records the coarse tiles
   whose dynamic flow values it reads. The tracker must cover every mutable
   vertex and directed-edge cost consulted by A*, including both endpoint tiles
   for an edge crossing a tile boundary. Static guidance does not need a
   version; any shared mutable cost that cannot be tracked blocks this design.
3. Maintain a monotonic version per flow tile. A committed old/new trajectory
   update increments every vertex/edge tile it writes, again including both
   endpoints of boundary edges.
4. Commit candidates in original order. If none of a candidate's read-tile
   versions changed, its result saw exactly the values sequential Gauss-Seidel
   would have seen and can be committed.
5. If any read tile changed, discard that candidate and rerun it serially on the
   current flow before commit.
6. If the deadline fires, keep the last fully consistent prefix and discard all
   uncommitted speculative results. Never partially apply one agent trajectory.

Coarse tiles may cause false conflicts and extra reruns; they must never cause a
false non-conflict. The A* hot loop receives a pre-resolved optional tracker; it
must not query env variables or allocate per expansion.

For Boston's small-map exact heuristic tables, pre-create goal map entries and
use the existing goal-lock discipline. Parallel unordered-map insertion is
forbidden.

### Files

- new `src/dp_fork/fw_spec_gate.h`;
- new `src/dp_fork/fw_tile_versions.h`;
- new `src/dp_fork/fw_spec_parallel.h`;
- new `tests/fw_spec_parallel_test.cpp`;
- optional tracker parameter in allowed `src/dp_fork/search.*`;
- minimal dispatch in allowed `src/dp_fork/flow.cpp`;
- owner four-point wiring.

### RED tests

1. Disjoint-corridor searches commit in parallel and produce byte-identical
   trajectories, flow arrays, and order to sequential Gauss-Seidel.
2. An overlapping read/write tile forces serial rerun and then matches the
   sequential result.
3. Writes outside a read footprint do not force a rerun.
4. Thread counts 1/2/4 produce identical committed output.
5. Deadline during speculation commits only a valid deterministic prefix.
6. Search failure leaves the incumbent trajectory and flow consistent.
7. OFF path is byte-identical and performs no tile tracking.
8. ThreadSanitizer fixture is clean.

### Live activity receipt

Report only aggregate values:

- speculative searches completed;
- parallel results actually committed;
- serial conflict reruns;
- deadline-discarded results;
- guide paths committed into the planner output;
- CPU/wall, RSS, and version-tracker memory.

`workers>1` with zero parallel commits is inert and fails.

### AB gates

Use the same binary and keep `FW_JACOBI`, `FW_MULTISTART`, `FW_REALLOC`, and
restart/refine mechanisms OFF in both arms.

Boston GO requires:

- >=60% of completed speculative results committed without rerun;
- planner p95 improves by >=20% and p99 remains below deadline;
- no timeout, schedule-error, invalid-action, or RSS regression;
- positive completed-task 95% CI.

Only after Boston passes may orz and fulfill be tested as separate map campaigns.
A map with high conflict rate is a KILL for that map, not a reason to weaken
conflict validation.

## 11. IR-0 — iron guide-par tail decomposition

Type: existing-instrumentation measurement, no new behavior.

Run `ironmini` with the shipped guide-par configuration and
`LORR_GUIDE_PAR_PROF=on`. Join each >1 s planner event to its `[GPARPROF]` record
and classify tail time as:

- prewarm;
- parallel search/straggler or lock wait;
- thread create/join gap;
- serial apply (`remove_traj`, `add_traj`, `update_dist_2_path`);
- work after the guide phase.

Use `iron` for the final scale receipt when the box memory limit permits. Do not
infer the 10k-agent tail solely by multiplying ironmini time or RSS by five.

Decision:

- search/straggler dominant: first sweep existing thread/batch/nolock knobs; do
  not add a second parallel engine;
- serial apply dominant: proceed to IR-1;
- prewarm/map allocation dominant: open a separate allocation node, not IR-1;
- no stable dominant phase across repeated runs: stop and improve the receipt.

## 12. IR-1 — deadline-bounded guide-par apply prefix

Conditional target: iron only, and only if IR-0 attributes the tail to serial
apply.
Gate: `LORR_GUIDE_APPLY_GUARD`, default OFF.

### Mechanism

After a parallel guide batch returns, apply results in deterministic agent order.
Check the planner deadline between agents. Each agent update is a transaction:
remove old trajectory, install new trajectory/node, add its flow, and update its
distance-to-path state completely. If there is insufficient time to begin the
next agent, discard that and every remaining computed result. A half-applied
trajectory is impossible.

The existing `built/processed` value must count only fully applied results. The
profile may separately report computed-but-discarded work, but ship decisions use
committed guide paths and final tasks.

### Files and RED tests

- new `src/dp_fork/guide_apply_guard.h` pure transaction/prefix helper;
- new `tests/guide_apply_guard_test.cpp`;
- small hook in `src/dp_fork/parallel_guide.h`;
- owner four-point wiring.

Tests cover deadline before first apply, between agents, an apply failure,
deterministic order, complete flow invariants after every prefix, OFF identity,
and committed-count accuracy.

### AB gates

Run OFF/ON on `ironmini`, then `iron`. Require:

- the observed timeout count drops to zero;
- p99/max no longer exceeds the planner deadline envelope;
- committed guide paths do not fall enough to reduce completed tasks;
- completed-task CI is non-negative on ironmini and positive or deadline-recovery
  supported on iron;
- RSS does not exceed the baseline high-water mark by more than 10%.

If IR-0 does not select this branch, IR-1 remains unimplemented.

## 13. Independent evaluation and composition matrix

Each solo node compares directly with RR-0. No node may use another candidate as
its control.

| Node | Maps | Must force OFF |
|---|---|---|
| AS-1 | random, bos | global/mincost/steal/pre-open/BO-1 |
| BO-1 | bos | AS-1, global/mincost/pre-open |
| FU-1 | fulfill, fulfill-hi | global/mincost/scheduler extras |
| FW-1 | bos, then orz/fulfill | Jacobi/multistart/realloc/restarts/refine |
| IR-1 | ironmini, iron | FW-1 and unrelated planner experiments |

If two solo nodes pass the same map, their composition is one new node with one
new ABBA receipt. The likely compositions are:

- Boston: AS-1 + BO-1, then optionally + FW-1;
- fulfill: FU-1 + FW-1;
- iron: IR-1 only.

Never sum solo deltas or claim an expected composed gain.

## 14. Ship nodes

A successful mechanism remains env-gated OFF until a separate, focused ship
change flips exactly one map-class pin in `map_config.h` and updates its map
tests. Each pin commit must include:

- the `lorrh ab` receipt path and exact verdict;
- explicit `LORR_<KNOB>=off` kill-switch test;
- unknown-map default OFF;
- no change to any other map configuration;
- full diff review before commit.

Recommended pin order is Boston, fulfill, iron, then random only if its own AS-1
receipt wins. Maze and room receive no pin from this campaign.

## 15. Verification stack per behavior node

1. RED unit test for the pure core.
2. GREEN unit test plus >=80% coverage of new core branches.
3. Integration test through the real scheduler/planner hook.
4. unset/on/off and banner/expect verification.
5. full repo-native test suite and knob lint.
6. deterministic OFF identity fixture.
7. sanitizers for threaded nodes.
8. `lorrh ab` E2E with explicit arms and same binary.
9. file-level `git diff` review; commit only the node's files using
   `<type>: <description>`.

Local/unit GREEN means implementation-wired, not performance-proven. A profiled
wall-time improvement means mechanism-positive, not throughput-positive. Only a
passing E2E ABBA receipt permits a ship node.

## 16. Execution order

```text
RR-0 clean receipt
  |-- AS-1 same-call exact 2-opt --------> random AB / bos AB
  |-- BO-1 Boston graph TOP-K -----------> bos AB
  |-- FU-1 fulfill chain cache ----------> fulfill + fulfill_hi AB
  |-- FW-0 commutativity screen
  |     `-- FW-1 speculative GS ---------> bos, then orz/fulfill AB
  `-- IR-0 iron tail decomposition
        `-- IR-1 apply guard only if selected -> ironmini, then iron AB

solo PASS -> separate composition node -> separate per-map pin node
```

The five branches after RR-0 are logically independent and may be implemented in
separate clean worktrees. Their source hooks may overlap, so they must not edit
the same dirty checkout concurrently.

## 17. Explicit non-actions

- Do not edit `plans/active.md`; this document does not take ownership of the
  current Atlas campaign.
- Do not touch protected framework/evaluation paths as a worker.
- Do not fix `env->curr_timestep` or dynamic reassignment here.
- Do not reuse the current pre-open batch WIP as AS-1 or BO-1.
- Do not call an exact-distance or pair-regret reduction a throughput win.
- Do not extrapolate bos-600 or ironmini-2000 linearly to hidden scale.
- Do not tune several knobs in one node.
- Do not ship a global default or an unmeasured map pin.
