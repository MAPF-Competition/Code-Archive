# Executor: Exact Realization, Not a Second Planner

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Depends on: [Joint search](PLANNER_JOINT_SEARCH.md)
Implements: production executor in A4 and bounded refinements in A5/A6

## 1. Role

The executor owns the spatial staged queues and emits one `GO` or `STOP` per
robot per tick. It may preserve, trim, or append a prefix of Atlas planner
actions as permitted by the framework. It may retime those actions. It must
never choose a different spatial action.

P0.5 showed that an executor-only platoon release is not the large-open score
mechanism. The production executor is therefore intentionally bounded:

- exact reconciliation with current/mid-action state;
- safe, deep-enough Atlas queue staging;
- exact known-state command certification;
- low and predictable per-tick cost;
- honest feedback about where planner intent was lost.

Complexity is added only when executor-observed loss clears a registered
population gate.

## 2. Framework realities

### 2.1 Two state vectors

The framework exposes:

- `system_states`: actual physical simulator states now;
- `curr_states` / `start_states`: executor-predicted planning start states.

The planner builds a new suffix from predicted states while the old staged queue
continues executing. `EpisodeSnapshot` must carry both explicitly. A field named
only `states` is forbidden at the integration boundary.

### 2.2 Staged-path validation

For each robot the protected validator normalizes away `W`/`NA` and requires:

```text
returned_staged_actions
is a prefix of
normalize(previous_staged_actions) + normalize(new_plan_actions)
```

Consequences:

- a residual old action cannot be skipped to stage a newer spatial action;
- the executor may truncate a tail;
- new Atlas actions may be appended after the residual queue;
- planner `W` hints need not be staged; they can become Atlas order metadata;
- if Atlas deliberately stages a `W`, the protected simulator consumes that
  queue entry after one actual wait tick; it is not a `d`-tick motion;
- the executor cannot replace one route with another during plan processing.

### 2.3 Queue consumption

The simulator keeps a non-W action at the queue front until location or
orientation changes at action completion. `GO` advances its counter; `STOP`
pauses. Therefore Atlas queue cursors advance on observed completion, not when a
forward begins and not when `GO` is issued.

## 3. Proposed modules

```text
atlas/exec/staged_queue.h/.cpp
atlas/exec/queue_reconciler.h/.cpp
atlas/exec/order_frontier.h/.cpp
atlas/exec/incremental_certificate.h/.cpp
atlas/exec/predictor.h/.cpp
atlas/exec/executor.h/.cpp
atlas/integration/controller_runtime.h/.cpp
atlas/integration/executor_adapter.h/.cpp
```

Existing `action_tube.h`, `resolution_kernel.h`, and `certificate.h` remain the
truth primitives. `platoon_tax.h` remains a diagnostic artifact and is not a
production command policy.

## 4. Shared planner/executor handoff

Planner and simulator execution overlap in wall-clock time. Atlas uses one
process-local `ControllerRuntime` owned by the integration layer:

- planner thread publishes immutable `PlanGeneration` handles;
- executor thread is the single writer of queue/cursor state;
- scheduler/planner read immutable execution feedback snapshots;
- publication uses an atomic immutable handle or a short non-hot-path mutex;
- no worker thread mutates executor queues.

The framework `Plan` cannot carry Atlas metadata. Before returning, the planner
publishes a generation containing:

- normalized per-robot action vectors;
- a stable plan digest;
- order constraints and predicted states;
- source snapshot/generation IDs.

`process_new_plan` recomputes the digest from the received `Plan` and adopts
metadata only on an exact match. A mismatch does not invoke another solver; it
keeps the valid residual Atlas prefix or stops safely and records the reason.

## 5. `process_new_plan`

### 5.1 Inputs and validation

Inputs are the current actual states, old staged queues, received Atlas plan,
accepted assignment snapshot, matching `PlanGeneration`, and sync deadline.

Validate before staging:

- vector sizes equal robot count;
- every action enum is recognized;
- generation digest matches normalized `Plan` actions;
- source task/errand generation remains compatible;
- the old queue head agrees with any mid-action `current_action`;
- old and new spatial sequences replay legally from the correct predicted
  boundary state;
- proposed output is a prefix of old normalized queue plus new normalized plan.

Any failure is agent-local when possible. Preserve a provably valid residual
prefix for unaffected robots and stage nothing new for an invalid robot.

### 5.2 Reconciliation algorithm

For each robot:

1. read actual `system_state` and old queue;
2. if `counter_count > 0`, require queue front to equal `current_action`;
3. find the plan generation's expected residual/cursor using visit IDs;
4. retain the longest old prefix still consistent with the generation;
5. append the longest new Atlas prefix that fits the coverage and deadline;
6. strip planner `W`/`NA` from the spatial queue;
7. install matching active order-frontier entries;
8. replay the result from actual state with exact action physics;
9. truncate before the first invalid or uncertified suffix;
10. return a new immutable queue view to the framework vector.

The algorithm never mutates a published `PlanGeneration`. It constructs a new
executor-owned queue state and swaps it only after validation.

### 5.3 Coverage policy

The target queue coverage comes from the planner's certified commit prefix and
communication cadence, measured in execution ticks. The executor does not use a
fixed action-count window that ignores `d` or a partially completed action.

Coverage is capped by:

- number of actions in the old+new legal prefix;
- generation's certified prefix;
- process-new-plan soft deadline;
- memory bound per robot;
- maximum staleness accepted by the planner contract.

Long speculative suffixes are not staged merely because they exist.

### 5.4 Predicted states

The returned predicted state is computed from actual physical state plus the
installed queue, not copied from a stale planner object.

`Predictor` simulates:

- exact counters and committed actions;
- active Atlas ordering constraints;
- known current delays;
- optimistic absence of future random delay, clearly tagged as an assumption;
- exact resolver decisions for simultaneous ticks;
- queue advancement only at action completion.

Simulation stops when installed queues are consumed, a certified prediction
horizon ends, a deadlock is detected, or the soft deadline is reached. If it
cannot safely predict an appended suffix, that suffix is trimmed before queue
publication. Returned states include their prediction tick and generation so
the next planner can detect staleness.

## 6. `next_command`

### 6.1 Candidate commands

Build an Atlas action request for every robot:

- empty queue -> `W` and `STOP`;
- known delayed -> `W` and `STOP`;
- active order predecessor not completed -> `W` and `STOP`;
- otherwise -> current queue-front action and candidate `GO`;
- mid-action -> only its matching committed queue-front action may request GO.

`GO` is a command; the resolver input is the corresponding spatial action. A
candidate turn and candidate forward are both certified geometrically.

### 6.2 Certification

Run the Atlas exact resolver/certificate on current actual states and the
candidate action vector. Emit `GO` only where the final certified action equals
the queue-front/committed action. Emit `STOP` elsewhere.

Dropping one mover to wait can block a follower, so a one-pass subtraction is
not sufficient. The production incremental certifier preserves the fixed-point
semantics of `certificate.h` and owns preallocated scratch sized at initialize.

The existing capped branch in `certificate.h` is not a production safety claim
until a cascading-demotion fixture proves its returned vector is itself a fixed
point. A deadline exit that has not reached a verified fixed point demotes the
unverified remainder, up to and including all STOP. It must not return a vector
merely because one final resolver pass was computed.

The A0 correction is deliberately conservative: after reaching `max_rounds`,
re-resolve the reduced vector; if any survivor is still vetoed, replace every
remaining non-`W` command with `W`, resolve the all-wait vector as a postcondition,
and return it with `capped=true`. A later incremental certifier may retain a
larger proven subset, but only if every returned survivor has been rechecked as
a fixed point before the deadline.

### 6.3 Deadline ladder

The hard rule is that an executor timeout causes all robots to wait. ATLAS uses
a soft deadline strictly before the framework limit:

1. fast path: previously certified command set remains valid for unchanged
   states/frontier;
2. normal path: exact fixed-point certificate;
3. bounded path: conservative certificate over affected interaction components
   with all other candidates demoted;
4. emergency path: preallocated all-`STOP` vector.

Every path returns exactly `N` commands before the hard deadline. A bounded path
may lose throughput but cannot issue an uncertified GO. Work caps are derived
from measured p99, not environment reads in the hot path.

### 6.4 Delays unknown at decision time

The simulator can reveal a new stochastic delay after `next_command` returns and
force that robot to wait. Atlas cannot know that event. It certifies against
known delays and current state; the protected resolver then safely propagates
any newly introduced wait conflict.

Telemetry distinguishes:

- Atlas STOP from empty queue/order/certificate;
- known-delay STOP;
- command GO later overridden by a newly revealed delay;
- protected resolver demotion after the delay realization.

For diagnostic model parity, `next_command` may retain the previous actual
state, certified request, and Atlas one-tick prediction. At the next executor
call it compares that prediction with the newly observed `system_states`, after
accounting for observable delay and protected demotion effects. This monitor is
post-decision evidence only. It cannot infer `agentSize` uniquely and cannot
retroactively certify the previous command.

ATLAS does not stop every robot against the hypothetical possibility that any
robot might be delayed.

## 7. Active order frontier

The executor does not maintain a historical location queue. It receives
visit-specific constraints from `PlanGeneration` and tracks only constraints
whose before/after visits are staged and not consumed.

Operations are bounded:

- lookup by current visit ID;
- decrement predecessor count on observed action completion;
- expire all nodes from an obsolete generation not referenced by residual
  queues;
- detect impossible cycles during plan processing, never in the tick hot path;
- report blocked duration per resource and generation.

An order constraint may delay a spatial action but cannot replace it. The exact
certificate remains authoritative even after all predecessors clear.

## 8. Internal safe degradation

These are the only allowed degradation paths:

- retain the already installed Atlas residual queue;
- stage a shorter prefix of the new Atlas plan;
- demote candidate GO to STOP;
- return all STOP before a deadline;
- report a predicted state at the end of a shorter certified prefix.

None calls `dp_fork`, `rovnou`, or `default_planner`. There is no mid-episode
controller switch and no hidden legacy emergency route.

## 9. Small and large fleet behavior

Small fleets/maps:

- exact full-fleet certificate;
- compact vector scans;
- no thread launch in `next_command`;
- full active-frontier validation during plan processing.

Large fleets:

- preallocated structure-of-arrays state conversion;
- spatial bins reused across certificate passes;
- affected-component incremental checks only after equivalence is proven;
- no per-tick heap allocation, logging, `getenv`, or map-wide clearing;
- deterministic sequential resolution order matching the official kernel.

The official resolver's agent-ID order constrains parallelism. Geometry and bin
construction may be parallelized only if the final neighbor/order sequence is
bit-identical. The resolver DFS itself remains sequential unless a differential
proof establishes an equivalent parallel algorithm. Executor correctness is
not traded for core utilization.

## 10. TDD contract

Required RED tests:

### 10.1 Queue processing

- returned queue is a normalized prefix of old+new actions;
- residual old action cannot be skipped;
- W/NA hints do not alter spatial sequence;
- mid-FW/CR/CCR queue head must match committed action;
- legal append, tail trim, stale generation, and digest mismatch;
- predicted state replays exact `d=3..10` counters;
- prediction begins from actual state plus residual queue;
- action completion, not GO issuance, advances the queue;
- process deadline publishes either the old or one complete new queue state.

### 10.2 Tick commands

- empty queue, known delay, blocked predecessor, and clear frontier;
- turns as well as forwards require certification;
- same-direction train, frozen leader, crossing, obstacle, and official cycle;
- fixed-point demotion when a newly waiting robot blocks a follower;
- a cascade requiring more passes than the configured cap cannot leak an
  uncertified survivor;
- newly revealed delay counterfactual is safely handled by official resolver;
- command vector always has N initialized entries;
- emergency path returns all STOP before simulated hard deadline;
- randomized fleet commands yield zero forced waits when no new delay occurs;
- parity against official simulator over current and mid-action states.

### 10.3 Concurrency

- executor sees only complete immutable generations;
- stale planner publication cannot replace a newer queue generation;
- planner reads an immutable execution feedback snapshot;
- stress test under planner/executor overlap has no race or use-after-free.

Tests must exercise accepted GO commands; an always-STOP executor cannot pass.
Banner/log formatting and thin framework conversions use compile/schema/smoke
guards rather than artificial RED tests.

## 11. Telemetry

Per process-new-plan call:

- old, retained, appended, trimmed, and installed spatial actions;
- queue depth before/after p10/p50/p90 and empty count;
- generation digest match/mismatch and staleness;
- committed-head mismatches;
- order constraints installed/expired/rejected;
- predicted ticks/actions and prediction truncation reason;
- processing wall time and deadline tier.

Per execution tick, aggregated:

- candidate GO by `FW/CR/CCR`;
- certified GO and certificate drops;
- STOP by empty/order/known-delay/certificate/emergency;
- protected forced waits after issued GO;
- newly revealed delay overrides;
- next-observation model parity and unexplained mismatch;
- certificate rounds, affected component size, p50/p99 microseconds;
- executor hard/soft deadline events;
- queue action completions and plan age.

Detailed per-agent lines are sampled and default-OFF. The production OFF path
does not call a logger from the hot loop.

## 12. Gates

### A4 correctness gate

- all existing Atlas parity/red-team tests remain green;
- staged-prefix validation never throws;
- schedule/plan generation digests match;
- no committed action is replaced;
- zero baseline resolver mismatch without new delays;
- executor hard timeout count is zero;
- Atlas-only remote smoke completes tasks.

### Performance guard

- executor p99 stays below its pre-registered fraction of the 100 ms tick;
- telemetry OFF overhead is below the A/A noise/overhead bar;
- queue depth is sufficient to span communication cadence;
- executor STOP population is reported before any optimization is proposed.

### Reopening executor optimization

The orz platoon branch stays closed until a planner change raises the registered
eligible stopped-forward population above its existing reopen threshold. A new
executor mechanism on another map requires its own population, ceiling, and
paired completed-task gate. Available CPU alone is not a reason to reopen it.
