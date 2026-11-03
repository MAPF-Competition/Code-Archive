# Scheduler: Chain-aware Valid Assignment

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Depends on: [Planner foundation](PLANNER_FOUNDATION.md)
Implements: minimal scheduler in A4, full scheduler in A10

Implementation status (2026-07-13, after S0e): the publication gap is CLOSED.
`UnopenedReassignmentTransaction` moves a tentative task as one whole-fleet
vector, validated against a single fresh snapshot, all or nothing; the executor
holds every affected robot at the first unstarted boundary until a plan built
against the new assignment generation arrives. Verified against the PRISTINE
protected `TaskManager`: the same exchange published as two per-slot writes IS a
schedule error, and as one transaction it is not.

Section 6.4 is therefore SHIPPED AND DEFAULT-OFF, on a MEASURED verdict rather
than a plan:

| | |
|---|---|
| correctness / implementation | **CLOSED** |
| effect on `maze` | **ENGAGED NULL** -> map-class KILL. 8 paired seeds, A/A floor 0 tasks, 95% CI [-12.50, +3.00]; the mechanism moved 118 tasks and the framework recorded zero schedule errors |
| effect on `maze_hi` | **BLOCKED** -- `scripts/bench.sh` is protected and has no `maze_hi` problem name |
| four-point (b)(c) | **OWNER ACTION** -- `LORR_ATLAS_REASSIGN` is not in the protected registries |

Evidence, self-verifying from 32 raw arm logs: `atlas/plans/evidence/s0e_reassignment/`.

AND THE MEASUREMENT MOVED THE CONTRACT. **The fleet is SATURATED** -- every robot
already holds a task, so there is never an unassigned destination to move a task
TO. A reassignment that requires a free robot has no candidates at all: filtering
destinations down to the genuinely unassigned took the proposal count to ZERO on
both maze keys. On a saturated fleet the **pair exchange is the entire
mechanism**, and it is exactly the case a per-slot patch provably cannot express.
Section 6.4's transaction is not a fastidious way to do a simple thing; it is the
only way to do the only thing there is to do.

## 1. Purpose

The scheduler returns one task ID or `-1` for every robot. Its job is not to
minimize pickup distance. It should maximize the rate at which ordered task
chains finish, while supplying assignments that the Atlas planner can actually
route and execute.

The minimal A4 scheduler exists to make Atlas remotely runnable. A10 replaces
its greedy choice with sparse chain-aware matching only after the planner and
executor can expose honest execution costs.

## 2. 2026 legality contract

The protected task manager enforces these rules:

- the assignment vector has exactly one entry per robot;
- a task ID must refer to a currently revealed, unfinished task;
- one task may appear at most once;
- a robot whose current task has `idx_next_loc > 0` must retain that task;
- a task with `idx_next_loc > 0` may only remain with its current robot;
- a task with `idx_next_loc == 0` has not opened and may be reassigned;
- `-1` is a valid no-assignment value.

The scheduler is called first in each planning update and reasons from the
executor-predicted planning-start states, not the robots' current physical
positions. New tasks and newly free robots describe changes since the previous
planning episode. The schedule and planner therefore share one generation and
one planning-call deadline.

ATLAS validates these rules before returning. It does not rely on the protected
manager to repair invalid entries, because that silently changes the planner's
goal set.

## 3. Data model

Proposed files:

```text
atlas/core/task.h
atlas/schedule/ownership_ledger.h/.cpp
atlas/schedule/task_chain_cost.h/.cpp
atlas/schedule/candidate_index.h/.cpp
atlas/schedule/greedy_scheduler.h/.cpp
atlas/schedule/sparse_assignment.h/.cpp
atlas/schedule/admission_policy.h/.cpp
atlas/schedule/scheduler.h/.cpp
```

### 3.1 Task snapshot

`TaskSnapshot` is immutable and contains:

```text
task_id
reveal_tick
assigned_robot
next_errand_index
ordered_locations
opened = next_errand_index > 0
```

The integration adapter deep-copies task values from `SharedEnvironment` into
the episode snapshot. Core scheduler code never stores framework `Task*` or an
iterator into `task_pool`.

### 3.2 Ownership ledger

`OwnershipLedger` is reconstructed from the accepted current schedule and task
snapshot each call. It classifies:

- `locked`: opened task and its owning robot;
- `tentative`: assigned but unopened and therefore reassignable;
- `available`: revealed, unfinished, and not locked;
- `free`: robot without a locked task;
- `invalid_snapshot`: inconsistent duplicate/missing ownership.

An inconsistent input produces a conservative legal schedule preserving every
provable opened assignment and assigning `-1` elsewhere. It also emits a fatal
diagnostic for development; it never guesses a second owner.

## 4. Completion-time cost

### 4.1 Ordered chain estimate

For robot `r` and task `q`, the base completion estimate is:

```text
ETA(r,q) =
  route_time(robot state -> q[next])
  + sum route_time(q[i] -> q[i+1])
  + predicted resource wait
  + planning/execution risk margin
```

The first leg uses the full oriented predicted planning-start state and the
residual-queue provenance that produced it. It does not append a second copy of
an already staged/committed action. Later legs minimize over feasible
arrival/departure orientations or use route-service terminal metadata. All
errands remain in original order.

The estimate carries an uncertainty interval and provenance:

- exact oriented route;
- portal/landmark lower bound;
- cached chain leg;
- congestion correction;
- unreachable or deadline-truncated.

An unproven lower bound is not treated as an exact ETA when comparing close
candidates.

### 4.2 Throughput value

Tasks have equal scoreboard value, so finishing a shorter chain can reveal the
next task sooner. The default comparator is lexicographic:

```text
(expected completion tick,
 probability route supply is available,
 predicted conflict exposure,
 unopened reassignment churn,
 robot/task stable key)
```

The full fleet objective minimizes the ordered vector of task completion times
or an equivalent completion-count integral. It does not reward raw distance
progress after all projected completions equally.

No learned or weighted score is adopted without calibration against completed
tasks and errand turnaround.

### 4.3 Congestion and capacity

Congestion enters through explicit route resources:

- choke/portal load;
- directed edge pressure;
- interaction-component size forecast;
- current staged-queue coverage;
- executor-observed stop rate on the candidate route region.

It is not one global density scalar. On corridor maps, task assignment may
prefer a slightly longer route that uses a different door. On open maps, this
term should be near zero unless live route interactions support it.

## 5. A4 minimal valid scheduler

The first Atlas-only remote run uses deterministic valid greedy assignment:

1. preserve every locked opened assignment;
2. collect free robots and available/unopened tasks;
3. build a spatial index of task next errands;
4. for each free robot in a rotating stable order, inspect a bounded nearest
   candidate set using Atlas lower bounds;
5. request an exact oriented first-leg route for the best few;
6. choose the lowest completion estimate not already used;
7. return `-1` when no legal reachable task exists;
8. validate size, task existence, uniqueness, and opened ownership.

This algorithm may be suboptimal, but it must be standalone, legal, deadline
bounded, and capable of producing task completions. A4 does not wait for a full
matching implementation.

## 6. A10 sparse assignment

### 6.1 Candidate graph

Building every robot-task cost is potentially quadratic at 10,000 robots.
`CandidateIndex` creates a sparse bipartite graph:

- small maps/fleets: complete graph when the measured cost fits the budget;
- medium: spatial/portal buckets plus top-k lower-bound candidates;
- large: regional candidates, cross-region portal candidates, and a small
  global exploration sample;
- always include the current tentative assignment for churn comparison;
- expand k adaptively for unmatched robots or undersubscribed tasks.

Candidate generation runs in parallel over immutable robot/task batches.
Worker results are sorted and deduplicated before cost evaluation.

### 6.2 Recall audit

A sparse graph can hide the best assignment. Each planning call or sampled call
audits a deterministic subset of robots against a wider/exact candidate set.
Telemetry reports:

- whether the selected edge remained in the wider top-k;
- cost regret of the sparse best edge;
- unmatched robots with reachable omitted tasks;
- regional boundary misses.

If recall falls below the registered bar, the candidate graph expands before
changing the matching algorithm.

### 6.3 Matching solver

The base A10 solver is deterministic sparse min-cost matching/min-cost flow:

- locked assignments are removed from the optimization and reinserted exactly;
- each free robot has capacity one;
- each available task has capacity one;
- a no-assignment edge has an explicit opportunity cost;
- integer/rationalized costs preserve the lexicographic completion ordering;
- ties use stable robot/task IDs.

For very large graphs, a deterministic auction or cost-scaling implementation
may replace the exact solver if it returns a valid anytime solution early. The
solver keeps the best complete assignment found so far; a deadline cannot
return a partial vector.

### 6.4 Reassignment of unopened tasks

Unopened assignments may move, but churn consumes planner work. Reassignment is
allowed only when:

- the task is still at `idx_next_loc == 0`;
- the new completion estimate improves beyond a registered hysteresis;
- the old robot has not entered a committed action that is only useful for that
  task, unless the joint planner can safely reuse or discard its suffix;
- the result passes full ownership validation.

Hysteresis is a mechanism with a map-local gate, not a hidden magic number.

The incumbent custom scheduler is a behavioral reference, not an Atlas runtime
dependency. Its bounded lag-triggered pass is engaged by default on map classes
that use that custom path, including the current maze policy, unless explicitly
disabled. That proves the reference score path includes reassignment; it does
not attribute a reported score delta without a same-binary OFF/ON ablation.

#### 6.4.1 Atomic publication contract

Reassignment is a whole-generation transaction, never two independent slot
patches. The immutable transaction contains:

```text
assignment_generation
source releases:      (robot, task, expected current assignment)
destination claims:   (robot, task, expected current assignment)
expected task states: (task, idx_next_loc, assigned robot)
source plan/residual digests for every affected robot
registered policy generation
```

At publication, the bridge takes one fresh task/assignment snapshot and creates
a new local assignment vector. It validates all releases and claims together:

- every moved task still has `idx_next_loc == 0`;
- every source and destination assignment matches its expected value;
- no task occurs twice and no opened ownership changes;
- the full resulting vector passes Atlas ownership validation;
- every affected task-specific unstarted suffix can be replaced under the same
  new `PlanGeneration` and temporal-claim generation.

Only the fully validated vector may replace the accepted generation. A stale
slot, a task opening during scheduler computation, a duplicate, or a suffix
identity mismatch rejects the entire transaction and preserves the old accepted
schedule. A sequence of per-agent writes is invalid even if its final vector
would have been legal, because intermediate duplicate or ownerless states can
escape to the planner.

#### 6.4.2 Planner/executor boundary

An action already in progress remains committed and is never removed or changed.
The planner starts the replacement suffix from that action's predicted end state.
Only unstarted actions that were generated for the released tentative task may
be superseded. Resource/temporal claims owned by that suffix are replaced in the
same generation; revoke-and-reappend of otherwise valid claims is forbidden.

If the planner or ingress cannot prove this replacement for every affected
robot, reassignment is ineligible for that window. The executor may retime the
new accepted spatial suffix with GO/STOP, but it may not select a different task
or destination.

The protected controller applies the accepted schedule before it attempts plan
ingress. These are adjacent boundaries, not one atomic protected callback. An
affected robot whose accepted assignment generation is newer than its staged
plan generation therefore enters a reassignment barrier: it completes or pauses
an already committed front as required by safety, but it must STOP at the first
unstarted boundary. Only ingress of the matching `PlanGeneration` releases the
barrier. An ingress timeout retains the prior queue physically but may not allow
the released task's unstarted suffix to execute.

#### 6.4.3 Policy boundary

The first implementation is bounded and default-OFF. It evaluates only a
registered set of lagging or materially suboptimal tentative owners, applies a
registered completion-ETA improvement hysteresis and cooldown, and ships only
through a map-class pin. Reoptimizing every unopened task every window is a
separate mechanism with a separate gate; it cannot be smuggled in as a larger
candidate cap.

## 7. Scheduler-planner handshake

The framework calls scheduler before planner, but Atlas can share immutable
in-process services through an Atlas-owned `ControllerContext`.

The handshake is bounded:

1. scheduler constructs `AssignmentGeneration` using route lower bounds and
   cached execution feedback;
2. planner attempts route supply for that generation;
3. if a selected task is unreachable or causes a severe capacity violation, the
   planner records a rejection reason for the next call;
4. an optional later mechanism permits one bounded scheduler repair before the
   planner deadline, but never an unbounded alternating loop.

The scheduler does not mutate planner routes. Both consume the same immutable
map artifacts and publish versioned generations.

## 8. Fleet admission and parking

Leaving a robot unassigned can reduce congestion but also wastes capacity. No
global hard cap is part of the baseline.

`AdmissionPolicy` is eligible only when the executed-loss ledger shows that
additional assigned robots reduce completed tasks through a specific resource
population. It may then choose `-1` for a bounded subset using:

- task supply and chain ETA;
- explicit regional/choke capacity;
- observed empty-queue versus congestion loss;
- cost of moving to/from a legal holding region;
- fairness and reactivation hysteresis.

Parking is a planner route to a legal low-interference cell, not a scheduler
teleport. Parked robots remain physical obstacles. Dynamic admission requires a
per-map A/B gate and is not justified solely by low CPU utilization or a 2024
winner's fleet cap.

## 9. Small-map policy

For small maps:

- build the complete candidate graph when it fits the measured deadline;
- use exact oriented first-leg costs and cached exact chain legs;
- preserve all opened tasks;
- prefer exact matching over approximate regional decomposition;
- include door/choke load in ETA when the map topology exposes it;
- use few workers to avoid overhead and deterministic timing noise.

Maze and room tests explicitly cover multiple robots competing for tasks across
one-cell doors. A task-nearest rule that sends all work through one door is not
accepted as the small-map architecture.

## 10. Parallelism and GPU

CPU-parallel work:

- lower-bound candidate generation by robot batch;
- exact route-cost queries by edge batch;
- chain-leg preprocessing by distinct ordered pair;
- recall audits;
- independent regional subproblems followed by a deterministic boundary merge.

The matching ownership state remains single-writer. Workers return immutable
edge blocks; they do not claim tasks concurrently.

GPU eligibility is limited to dense, regular cost blocks where transfer can be
amortized. The GPU may calculate landmark/portal bounds or score a batch of
candidate edges. It may not own task validity, matching state, or final
assignment. Small maps always use CPU.

## 11. TDD contract

Required RED tests:

- correct assignment vector length;
- duplicate task rejection;
- missing/finished task rejection;
- opened robot cannot switch task or become unassigned;
- opened task cannot move to another robot;
- unopened task can be reassigned legally;
- ordered chain cost uses every remaining errand in order;
- orientation and committed-action cost affect the first leg;
- unreachable candidates are not assigned;
- greedy A4 output is always valid under randomized task pools;
- exact tiny matching returns the known completion-time optimum;
- sparse matching equals complete matching on bounded fixtures;
- candidate recall audit detects a deliberately hidden best edge;
- deterministic equality across worker counts;
- deadline returns the last complete valid assignment;
- reassignment hysteresis never moves an opened task;
- source release and destination claim publish atomically;
- two-way swaps and longer reassignment cycles never create duplicate tasks;
- a task opening during asynchronous scheduling rejects the whole transaction;
- stale source/destination assignment identity rejects the whole transaction;
- a committed current action survives while only its unstarted suffix changes;
- a suffix or temporal-claim mismatch preserves the old accepted generation;
- schedule acceptance followed by ingress timeout STOPs before stale suffix work;
- matching plan ingress releases only the affected assignment-generation barrier;
- bridge integration through the protected validator has zero partial updates;
- planner rejection feedback applies only to the matching generation.

Tests use Atlas-owned task/state fixtures. A small differential adapter test may
feed schedules into the protected validator, but core scheduler tests do not
include `TaskManager.cpp` or legacy solver code.

## 12. Telemetry

Default counters and histograms:

- task pool counts: locked, tentative, available;
- free, assigned, unassigned, and reassigned robots;
- invalid snapshot/output reasons;
- candidate edges before/after pruning;
- lower-bound versus exact-cost queries;
- chain length and estimated completion ETA;
- sparse recall/regret audit;
- matching iterations, complete solutions, and deadline exits;
- route-unreachable/capacity rejection feedback;
- reassignment eligible, proposed, transaction-accepted, and observed-accepted;
- reassignment rejection by opened-race, assignment identity, duplicate claim,
  suffix identity, deadline, and hysteresis;
- predicted pickup/completion ETA gain, cooldown, and unstarted suffix discarded;
- reassignment-barrier robots, STOP ticks, ingress releases, and stale-suffix vetoes;
- opened-task retention, tentative-owner age, and unopened churn;
- scheduler wall time and worker utilization;
- realized time to first errand and task turnaround by assignment-cost bucket.

Telemetry must distinguish scheduler-produced unassignment from planner route
failure and executor empty queues. A counter at the scheduler boundary cannot
claim an action reached execution.

## 13. Remote gates

### A4 gate

- zero protected schedule corrections/errors;
- nonzero assignment, errand, and task completion on each smoke map;
- no scheduler timeout;
- planner receives the same accepted assignment generation;
- Atlas-only deletion build and remote smoke pass.

### A10 mechanism gate

- candidate recall clears its pre-registered threshold;
- matching completes within the scheduler budget;
- projected ETA correlates with realized turnaround;
- unopened churn stays bounded;
- route supply/queue coverage does not regress;
- paired task count beats A4/current Atlas scheduler on the pinned map class.

### S0e unopened-reassignment gate

- register the exact canonical instance path through `atlas/tools/instances.tsv`;
- use one remote binary, OFF/ON arm banners, ABBA order, paired seeds, fixed
  ticks, and the key-specific A/A noise floor from the measurement registry;
- require zero schedule/planner errors, deadline violations, partial
  publication, opened-task movement, duplicate ownership, stale-suffix
  execution, and ledger failure;
- require accepted transactions to be observable in the next accepted schedule
  and require planner/ingress generation identity to match that schedule;
- judge effect by completed tasks and realized time to first errand;
- compare against the incumbent reference arm only after the Atlas OFF/ON causal
  contrast is valid;
- treat an informal `maze-B` score as context only until its exact fixture,
  ticks, seeds, binary provenance, and arm configuration are registered.

### Ship gate

An A10 scheduler branch ships per map only when it beats the Atlas greedy arm
and the complete Atlas controller beats `dp_fork` on the registered remote
protocol. Scheduler internal objective improvements are not score evidence.
