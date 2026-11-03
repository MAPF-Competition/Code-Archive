# Atlas 2026 Executable Rules

Status: canonical Atlas rule digest

Scope: 2026 Combined controller only

This file is the first design input for Atlas. It records the public competition
boundary, the protected simulator behavior that actually executes submissions,
and the stricter Atlas contracts required to remain correct under replanning.
Performance plans may refine algorithms; they may not weaken these rules.

## 1. Authority and conflict handling

Use evidence in this order:

1. public 2026 competition rules define the participant boundary;
2. protected Start-Kit code defines executable behavior where prose is
   ambiguous or incomplete;
3. contract tests pin the protected behavior used by Atlas;
4. Atlas plans may impose stricter invariants but cannot grant extra authority.

When public prose and protected behavior differ, document the difference and
test the protected behavior. Never silently choose the interpretation that is
more convenient for an algorithm. A Start-Kit upgrade reopens every affected
contract test.

## 2. Tasks and scheduling

- An errand requires one assigned robot to visit one target cell.
- A task is an ordered chain of errands.
- A robot has at most one open task.
- Before its first errand is completed, a task may be reassigned only when the
  protected task manager still considers that reassignment valid.
- After the first errand is completed, the task is open and remains bound to the
  same robot until every errand is completed.
- New tasks are revealed as tasks close. The stream is lifelong; the objective
  is completed tasks before the episode ends.
- The scheduler receives executor-predicted planning-start states, newly
  revealed tasks, newly free robots, and current ownership.
- A schedule update is a guarded patch over the source snapshot. Invalid,
  duplicate, stale, unrevealed, open, or completed task assignments are rejected
  without corrupting valid assignments.

Scheduler quality is measured from accepted assignments, not proposals. A
distance or regret counter uses the state and task pool from the exact source
snapshot on which the assignment was accepted.

## 3. Dual timescale

The controller operates on two clocks:

- planning updates are slower, periodic, and wall-clock bounded;
- execution ticks are faster and occur every simulator tick.

The scheduler runs before the planner in a planning update. The simulator can
continue consuming previously staged work while a new plan is computed. A new
plan is therefore a suffix proposal from an executor-predicted boundary, not a
command for the current physical tick.

The executor is invoked every execution tick from actual physical state. It may
change timing only. Planner, scheduler, and executor computation consumes wall
time; overruns can force old work or STOP and reduce score.

## 4. Planner actions

The planner publishes a finite row per robot containing only:

- `FW`: move forward to the adjacent cell in the current orientation;
- `CR`: rotate 90 degrees clockwise in the current cell;
- `CCR`: rotate 90 degrees counter-clockwise in the current cell;
- `W`: wait at the current spatial state and/or provide a temporal hint.

The planner does not publish fractional movement, micro-actions, counters, GO,
or STOP. Orientation is part of state. A cell-level internal intent is legal
only when it is compiled into a valid action row before publication.

## 5. Action counters and commitment

`FW`, `CR`, and `CCR` require `d` successful execution ticks. `d` is the state's
max counter and must not be hardcoded; supported instances may use 3 through 10.

Once a motion action starts:

- its current action is committed until its counter reaches `d`;
- GO advances the counter by one;
- STOP or an external delay leaves the counter unchanged;
- a different requested motion cannot replace the committed action;
- completion resets the counter and updates cell or orientation.

Mid-action state is physical state. Planning, prediction, geometry, queue
reconciliation, and telemetry must preserve the current action and counter.

### 5.1 Verified `W` exception

The public prose groups W with actions of duration `d`, but the protected
implementation treats it differently:

- W does not advance a motion counter;
- W pauses an already committed motion;
- an explicitly staged W at the queue front is consumed after one actual W tick;
- the default executor normally uses planner W as a temporal hint and stages
  only `FW/CR/CCR`.

Atlas follows this executable behavior and pins it with a contract test. No plan
may state that every action, including staged W, consumes `d` successful ticks.

## 6. Plan ingestion and the staged queue

The staged action queue is the spatial contract between planner and executor.

- Accepted `FW/CR/CCR` order and destination cannot be changed by the executor.
- Plan ingress may adopt a prefix, trim a window, or replace an explicitly
  supersedable unstarted suffix only when generation, residual digest, commit
  cut, and predicted boundary state match.
- A committed front and work before the commit cut are immutable.
- Mismatch keeps the previous complete legal queue; it never performs a partial
  mutation or selects another controller.
- Planner W values are interpreted before spatial normalization. Atlas retains
  their true planner-slot ordering in a versioned temporal graph or explicitly
  stages W. Silently dropping the ordering is invalid.

### 6.1 Persistent temporal claims

Temporal order is load-bearing for deep prefixes. Replanning must be
incremental:

- a surviving visit/resource claim keeps stable identity, age, relative queue
  rank, and source slot across planning windows;
- a claim is revoked only by task transition, route change, observed deviation,
  explicit supersession after the commit cut, or another recorded causal
  invalidation;
- replanning must not revoke every robot and append all claims again;
- W removal must not compress planner slots before order construction.

Rebuilding all claims each window sends replanned robots to the back of shared
resource queues and creates temporal thrashing even when every spatial route is
legal.

## 7. Predicted and actual state

After plan ingestion, the executor returns one predicted state per robot at the
accepted queue boundary. Prediction includes location, orientation, committed
action, counter, residual generation, and commit cut. It assumes nominal
progress and does not predict future random delay.

The next planner starts from predicted state. Tick execution and reconciliation
use actual state. A planned, published, staged, or GO-commanded action is not
called executed until the next protected observation confirms counter, cell, or
orientation progress.

## 8. Executor authority

At every tick the executor emits exactly GO or STOP per robot. It may:

- pause or resume the staged front;
- enforce temporal hints and dependency order;
- account for known delay and current mid-action state;
- choose a safe simultaneous GO subset.

It may not:

- choose a different cell or rotation;
- reorder the accepted spatial sequence;
- replace a committed action;
- resolve a spatial cycle by inventing a route.

Spatial push, cycle breaking, alternate-cell choice, and rerouting are planner
responsibilities. The executor changes when accepted work executes, not where
the robot goes.

## 9. Geometry and protected resolution

During FW a robot occupies continuous intermediate positions. Its safety body
is an axis-aligned square that does not rotate with orientation. Obstacles are
solid unit squares; the boundary is solid.

A collision occurs through open geometric overlap between robot safety squares
or between a robot square and obstacle/boundary geometry. Discrete vertex and
edge-swap MAPF checks are not the executable collision model.

The protected resolver applies its actual agent ordering and dependency/cycle
rules to requested actions and may demote motion to W. Atlas geometry,
certificate, and next-state prediction must remain parity-tested against that
resolver. A planner may be more conservative only when a registered task A/B
supports the cost; it may never be less safe.

The driver supplies robot size to the protected action model but the current
planner interface does not expose it. `agent_size=1.0` is fixture evidence, not
a hidden-instance guarantee. Production geometry requires an official fixed
value or sanctioned source; otherwise evaluation eligibility remains explicit.

## 10. Delays

- Delay events are external and revealed online.
- A delayed robot is forced to STOP for the event duration.
- Delay pauses the committed action and does not change its staged path.
- A robot already in delay does not trigger a new delay event.
- Future delay is unknown to the planner and executor.
- Safety cannot depend on an estimated delay probability.

Observed delay statistics may influence a default-OFF performance policy, but
known delay, newly revealed delay, resolver demotion, and unexplained model
mismatch remain separate telemetry classes.

## 11. Deadline and failure behavior

- One planning window has one absolute deadline shared by scheduler and planner.
- Checks occur before large allocation and inside unbounded loops.
- Deadline expiry returns a complete legal result or preserves prior valid
  state; it never publishes a partial vector.
- Scheduler timeout retains the prior valid assignment.
- Planner timeout continues existing staged work; an empty queue waits.
- Executor ingress timeout retains the prior queue.
- Executor tick timeout produces STOP until a decision is available.

`busy_after_deadline`, `late_windows`, component timeout, and missing deadline
telemetry invalidate an effect row regardless of task count.

## 12. Benchmark and instance identity

Every effect comparison is fail-closed and records:

- canonical requested instance key;
- resolved input path and existence check;
- input file hash;
- map dimensions and map hash;
- agent count, task source identity, tick horizon, and delay seed;
- binary/source stamp, host/toolchain, arm banner, and artifact version.

Both arms must match every field except the registered mechanism. Missing files,
fallback resolution, globbing `latest*`, empty outputs, stale slots, different
instances, or different horizons make the row `INVALID`. A benchmark command
must return the CSV/logs produced by that invocation, never files discovered
nearby after it finishes.

## 13. Score and telemetry truth

The effect metric is protected-simulator `numTaskFinished` on the same instance.
Path cost, distance, movement, contention, CPU use, and internal objectives are
diagnostic only.

Counters name the latest boundary they actually observe:

```text
generated -> published -> adopted -> staged -> commanded -> observed
```

Units and cohorts cannot be mixed. In particular, deriving average shortest
task distance by dividing two averages is valid only when the detour metric is
the aggregate `sum(actual) / sum(shortest)` over the same completed-task cohort.
Replay-derived metrics are invalid until replay matches every protected snapshot
boundary.

## 14. Atlas ownership

- Production scheduler, planner, executor, artifacts, and telemetry are
  Atlas-owned.
- `dp_fork` is the scored read-only baseline, not a runtime dependency.
- Reference implementations may generate quarantined migration goldens but are
  not linked into the Atlas submission profile.
- There is no legacy fallback. Deadline continuity may keep a previously
  accepted Atlas plan; that is not a fallback.
- Protected framework/simulator sources are not modified by Atlas mechanisms.

## 15. Required rule tests

At minimum, contracts cover:

- every intermediate counter for FW/CR/CCR, pause, resume, and commitment;
- staged W one-tick consumption and W pause of committed motion;
- planner-slot preservation across W normalization;
- incremental temporal-claim survival and causal revocation;
- predicted state versus actual state separation;
- geometric boundary/obstacle/robot overlap and protected resolver parity;
- delay pause and no future-delay assumption;
- task ownership/opening/completion races;
- executor no-reroute and plan identity;
- canonical instance identity and stale-artifact rejection;
- deadline fail-closed behavior and all conservation ledgers.
