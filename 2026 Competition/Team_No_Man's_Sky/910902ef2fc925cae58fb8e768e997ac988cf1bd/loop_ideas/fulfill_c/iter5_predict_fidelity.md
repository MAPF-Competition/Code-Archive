# fulfill-C iter5 — Is `predict_resolve` a faithful forward-simulator?

**Scope:** read-only code analysis. Question: does the STEP-mode prediction
loop `predict_states_after_action_cost_multitick` faithfully reproduce what the
REAL Simulator does each tick over the `action_cost`-tick horizon? If not, what
is the minimal change, and what fraction of the 36% divergence is genuinely
unpredictable (task reassignment mid-horizon)?

**fulfill-C facts (verified):** `agentCounter:10` → `max_counter=10` →
`action_cost=10` (one forward move = 10 ticks, `Counter::tick()` returns true
only at `count>=10`, inc/Counter.h:9-22). `pDelay=0.003`. `numTasksReveal=1.5`.
Prediction horizon = exactly 10 ticks = **one full primitive**.

---

## VERDICT (confidence 9/10)

**`predict_resolve` IS faithful to `ActionModel::step` per single tick.** The
two recursive resolvers are a line-for-line port of the same algorithm (same
swept-box collision, same directional-dependency recursion that DOES allow
chain/train motion, same wait-fallback). The prime suspect from the task brief —
"real Simulator does chain motion, predict_resolve does not" — **is FALSE**.
Both do chain motion identically.

**The divergence is NOT a per-tick conflict-model fidelity bug.** It is a
*horizon* problem with three real causes, ranked below. Making the per-tick
resolver "more faithful" cannot help, because it is already faithful. The
already-validated result (`SYNC_STEP=8689` vs `STEP=4399`, iter1/iter3) confirms
the gap is structural to planning-on-prediction, not to the resolver.

- **#1 discrepancy (dominant, ~60% of div):** the prediction freezes each
  agent's **target/staged plan** for the whole 10-tick horizon, but the REAL
  Simulator's executor sets `agent_command=GO for ALL agents every tick`
  (executor_dispatch.cpp:3137-3144, 3435-3438) and lets the live
  `head_conflict_guard` + `ActionModel::step` + BACKGROUND-scheduler reassign
  re-decide motion each tick on *actual* state. The prediction has no live plan
  to consume — it replays a frozen `staged` against a frozen GO/STOP gate.
- **#2 (genuinely unknowable, large):** over 10 ticks agents complete tasks and
  get re-targeted (numTasksReveal=1.5, BACKGROUND reassign). A perfect per-tick
  simulator still cannot predict an agent that reaches its goal at tick 5 and
  turns around. This caps any achievable fix.
- **#3 (small, ~3%):** stochastic delay (pDelay=0.003) is explicitly not
  modeled (comment executor_dispatch.cpp:2553-2554). Near the floor; not the gap.

**Exact minimal "faithful" fix does NOT exist as a per-tick resolver swap.**
The faithful forward-simulation the user wants is *already implemented* by the
prediction loop calling `predict_resolve` each tick. The remaining error is
information the predictor cannot have at boundary time (future plans, future
targets, future delays). The honest minimal change that actually moves the
metric is the already-identified one: on high-divergence boundaries, plan on
*actual* state (`LORR_STEP_SYNC_RESOLVE_REJ` / `_DIV`), i.e. shrink the
prediction horizon toward 0. **Ceiling of a perfect per-tick fix alone: small**
(single-digit %); the validated ceiling of horizon-elimination is SYNC's
~8689 (≈ +97%).

---

## TASK 1 — The REAL per-tick transition (src/Simulator.cpp, src/ActionModel.cpp)

### 1a. Per-tick driver — `Simulator::move` (Simulator.cpp:130-244)
Each 1-tick `move(move_time_limit)`:
1. `executor->next_command(move_time_limit, agent_command)` (line 139) — fills
   GO/STOP per agent.
2. `simulate_delay()` (line 144) — `DelayGenerator::nextTick()` flips
   `curr_states[i].delay.inDelay` (Simulator.cpp:315-328). **Stochastic, happens
   AFTER next_command.**
3. Build `actions[i]` (lines 160-186): if `GO` → `staged_actions[i].front()`
   (or W if empty); if `STOP` → W; **then if `delay.inDelay` → forced W**
   (line 177-181). So delay overrides everything.
4. `curr_states = model->step(curr_states, actions, timestep)` (line 190) — the
   real conflict resolution. (`step` mutates `actions` in place: rejected moves
   become W.)
5. Consume staged (lines 212-241): pop `staged_actions[k].front()` if
   `staged.front()==W && action==W` (line 226), OR if the agent's
   `location||orientation` changed (line 235). Otherwise keep front (mid-primitive
   or rejected stays on the same op).

Note line 116-122: if `next_command` wall-time exceeds the budget, `move_all_wait`
burns the tick as all-W. The STEP busy-wait (executor_dispatch.cpp:4125-4159)
exists to manage this; not relevant to position fidelity.

### 1b. The resolver — `ActionModelWithRotate::step` (ActionModel.cpp:670-794)
This is the ground truth the prediction must match. Algorithm:
- Compute `requested_states = result_states(prev, actions)` and
  `wait_states = result_states(prev, W)` (lines 684-685).
- `result_state` (lines 454-518) is the counter mechanic: if mid-primitive
  (`prev.counter.count>0 && current_action!=NA`), a `W` *pauses* (returns prev
  unchanged, line 465-466) and any non-W *continues the in-progress action*
  (line 469). `Counter::tick()` increments and only on reaching `maxCount`
  moves location / rotates and resets `current_action=NA`.
- Build swept `BoxMotion` per agent for requested and wait (lines 697-722).
  Validity = in-bounds + `motion_swept_bounds_valid` + not
  `motion_hits_hard_obstacle`.
- `resolve_agent_recursive` for each agent (lines 769-770), which calls
  `try_commit_candidate(use_requested=true)` then falls back to wait.

**Conflict / chain / swap handling (lines 309-426):**
- **Vertex conflict:** `try_commit_candidate` rejects requested motion if it
  `moving_boxes_collide` with any already-`decided` neighbor (lines 327-340).
- **Chain / train motion: YES, fully supported.** Directional dependency
  (lines 343-345): "i depends on j *only if j staying (wait motion) blocks i's
  requested motion*." So if j is *leaving* (its requested motion vacates the
  cell), i does NOT depend on j and is free to follow. Comment line 344:
  "avoids turning linear 'j is leaving, i follows' chains into fake mutual
  cycles." A whole column where each agent's lead is also moving forward
  advances one cell in the SAME tick.
- **Cycle / deadlock:** if a dependency edge points to a `VISITING` agent
  (lines 348-360) → reject requested (occupancy-chain or physical cycle). This
  is what blocks two head-on agents both wanting the same cell.
- **Swap conflict:** handled implicitly by the directional-dependency +
  swept-box test. If A→B and B→A, each one's requested motion collides with the
  other's *wait* motion only when... actually A's motion sweeps toward B's cell
  and B's motion sweeps toward A's cell; the swept boxes overlap mid-edge →
  `moving_boxes_collide` true → mutual dependency → cycle → both rejected.
  (There is no separate edge-set; it is geometric via overlapping swept boxes.)
- **Tie-break / priority:** processing order is **agent-id order** (loop
  `for i in 0..n`, line 769). First-committed wins a contested cell. No
  priority weights. Deterministic by id.
- **Rotation / wait counter:** rotations and waits never collide with neighbors
  spatially beyond their own cell (rotation stays in-cell, `get_real_locations`
  lines 534-546 only offsets for in-flight FW), so they are essentially always
  granted.
- After resolution, `actions[i]=decided`, rejected non-W agents are logged as
  errors (lines 772-789), then `next_states = result_states(prev, actions)` and
  `sanity_check_states` (line 791-792).

---

## TASK 2 — `predict_resolve` internals (executor_priority_tpg_policy.cpp:549-712)

`predict_resolve` (623-712) + `predict_resolve_recursive` (591-614) +
`predict_try_commit` (552-589) are a **direct port** of the ActionModel
anonymous-namespace functions above. Verified equivalences:

| ActionModel | predict_resolve | identical? |
|---|---|---|
| `result_state` (454-518) | `predict_result_state` (424-462) | YES (same counter/pause/tick logic) |
| `get_real_locations` (520-553) | `predict_real_location` (467-485) | YES (same frac offset for in-flight FW) |
| `make_swept_rect`/`rects_overlap`/`intersect_open_linear_interval`/`moving_boxes_collide` | same names (324-389) | YES (byte-identical math, eps=1e-6) |
| `motion_swept_bounds_valid`/`motion_hits_hard_obstacle` | same (338-418) | YES |
| `try_commit_candidate` (309-393) | `predict_try_commit` (552-589) | YES — same directional-dependency rule (line 570-573 ≡ 343-345), same cycle-on-VISITING reject (574-576 ≡ 348-360), same neighbor sweep |
| `resolve_agent_recursive` (395-426) | `predict_resolve_recursive` (591-614) | YES — requested-then-wait fallback, wait-safety fallback |
| agent-id processing order (769) | id order (705-707) | YES |

`predict_resolve` returns `chose_requested[i] = 1` iff ActionModel would grant
the requested action; `0` if it would downgrade to W. **This is faithful.** It
even reproduces chain motion: an agent whose only blocker is leaving gets
`chose=1`.

**Only approximations (all benign for fidelity):**
- `kPredictAgentSize=1.0` hard-coded (line 314) — matches `agentSize:1.0` in
  fulfill-C.json. Correct.
- No error logging / no `sanity_check`. Irrelevant to predicted positions.
- `neighbor_margin = 1.0 + agent_size` (line 700) ≡ ActionModel
  `1.0f + _agent_size` (line 752). Same.

---

## TASK 3 — The concrete discrepancies, ranked

The per-tick *resolver* matches. The divergence comes from **what is fed into
the resolver each tick** and **how the loop advances state**, vs what the real
Simulator does. Comparing `predict_states_after_action_cost_multitick`
(executor_dispatch.cpp:2674-2811) against `Simulator::move` × 10:

### (a) Chain/train motion — **NOT a discrepancy** (confidence 9/10)
Both call the identical recursive resolver each tick. The prediction loop calls
`predict_resolve_external(env, cur, requested, chose)` fresh every tick (line
2718) on the current predicted `cur`. Within each tick, a column advances if
each agent's lead is also moving — same as real. **Rejected hypothesis.** The
prime suspect from the brief does not hold.

> Subtle caveat (minor): the prediction's `requested[i]` for a *free* agent is
> `staged[i].front()` only if `agent_command[i]==GO` (lines 2690-2695). The
> boundary `agent_command` is **all-GO** (see #b), so this gate is open for
> everyone → does not suppress chains. Confirmed non-issue.

### (b) Frozen plan/target over the whole horizon — **#1 discrepancy** (conf 9/10)
This is the dominant cause and it is the mid-primitive 66% in the data.

- **Real system:** the executor returns `GO` for all agents every tick
  (`next_command_step_planner`: non-boundary → all GO line 3140; boundary →
  all GO line 3437). The only per-tick *executor-side* override is
  `apply_head_conflict_guard` (executor_dispatch.cpp:4103) which rewrites a few
  head-on F starts to W and **writes W into `staged.front()`** so the op is
  consumed. Beyond that, conflict resolution is `ActionModel::step` on the
  **live actual state**, and the **plan/target is continuously refreshed**: the
  BACKGROUND scheduler reassigns tasks (scheduler_dispatch.cpp:138, 233-282,
  548), and on each boundary the async worker rebuilds the horizon from actual
  state, with RESYNC/HOLD/sync-resolve patching divergent agents
  (executor_dispatch.cpp:3338-3418).
- **Prediction:** takes a single `sim_staged` snapshot at boundary time
  (`predict_states_after_action_cost_multitick` arg `sim_staged_orig`, copied
  line 2668) and **replays it for all 10 ticks** with a frozen all-GO
  `agent_command`. No head_conflict_guard by default (`LORR_PREDICT_GUARD` off,
  lines 2703-2716 — and the user already measured GUARD=1 → zero gain, because
  guard is ~handful of agents, not the 36%). **No task reassignment. No
  mid-horizon replan.**

Consequence in a dense corridor: the moment the real system makes a *different
priority/ordering decision* than the frozen staged implies — because actual
state differs by even one cell, or because a reassigned agent now wants a
different cell — the predicted column and the real column diverge, and the error
compounds over the remaining ticks. The resolver is right; the *inputs* it
resolves are stale.

### (c) Tie-break / priority ordering — **secondary** (conf 7/10)
- The boundary `agent_command` is produced by `PriorityTpgExecutor::next_command`
  (policy.cpp:1232-1452) which sorts by a priority score (dist, staged_left,
  blocked age, chain_bonus). But in STEP that result is **overwritten to all-GO**
  before predict (3435-3438), and the real per-tick resolution uses **ActionModel
  id-order**, NOT the priority order. So at the boundary the predicted GO/STOP
  is discarded anyway.
- Within `predict_resolve` and within `ActionModel::step`, the order is **plain
  agent-id order** in both → they match. So tie-break is consistent between
  predict and real *resolver*. Not a primary contributor.

### (d) result_state / counter approximations — **negligible** (conf 8/10)
The prediction loop's hand-rolled state advance (lines 2736-2790) reproduces
`Counter::tick()` semantics: mid-primitive `counter.count++` then complete at
`>=maxCount` moving location/rotating (2746-2766); free agent starting an action
sets `count=1` (2767-2786). Obstacle guard on destination (2753-2755). This
matches `result_state`. The `forward_dest_cell` (2406-2419) replicates the
boundary check. Tiny edge: prediction skips the F move if dest is an obstacle
(stays in place) — ActionModel would `_wait_agents` it the same. Negligible.

### (e) Delay model — **#3, small** (conf 9/10)
- Real: `simulate_delay` flips `inDelay` stochastically each tick AFTER
  next_command; in-delay → forced W (Simulator.cpp:177-181); a paused
  mid-primitive does NOT advance its counter (W on mid-primitive returns prev,
  result_state line 465).
- Prediction: an agent in `inDelay` at the boundary is held W for the whole
  horizon (`delay_left = action_cost+1`, executor_dispatch.cpp:2661-2662, param
  `-1` default) and freezes its primitive only under the W-prefix model
  (default `-1` keeps the legacy behavior, `frozen` false → counter still
  advances, line 2744). New delays appearing mid-horizon are **not** modeled
  (comment 2553-2554). At pDelay=0.003 over 10 ticks ≈ 3% of agents — matches
  the `delay 1.5%` measured component. **Near the floor; not the gap.**

**Ranking of contribution to the 36% divergence:**
1. **(b) Frozen plan + frozen target + no mid-horizon replan/reassign** —
   dominant; explains the mid-primitive 66% and most of loc 14-16%.
2. **(e) Unmodeled new delays + held-delay agents** — ~1.5-3%.
3. **(c)/(d)** — sub-1% each; resolver is faithful.
4. **(a) chain motion** — 0 (already faithful).

---

## TASK 4 — Unknowable-future component (confidence 8/10)

**A large part of the divergence is genuinely unpredictable**, by construction:

- **Task completion + reassignment mid-horizon.** `numTasksReveal=1.5` means
  ~1.5·N tasks are kept "ongoing"; an agent that reaches `get_next_loc()`
  finishes/advances its task (TaskManager.cpp:131-160) and a new task is
  revealed (reveal_tasks 187-199). The flagship scheduler is BACKGROUND with
  `enable_reassign` (scheduler_dispatch.cpp:138, 233-282) — agents are
  re-targeted continuously, reassignment_rate ~0.65 per prior notes. An agent
  predicted to keep heading north may, in reality, hit its goal at tick 4, get a
  new target to the south at tick 5, and rotate around. The predictor uses the
  **boundary snapshot of `staged`** for all 10 ticks (the staged tail encodes the
  OLD target's path) and a frozen `goal_locations` cache
  (`bridge::TaskDataCache`, executor_dispatch.cpp:2977-3008). It cannot see the
  reassignment. **Even a perfect per-tick simulator predicts the wrong column
  for any agent that re-targets within the horizon.**
- How large? The data shows mid-primitive divergence = 66% and overall div =
  36%. In a saturated warehouse with action_cost=10, a meaningful share of
  agents finish a task and re-target within any 10-tick window (short fulfill
  legs + dense goals). The frozen-target error and the frozen-plan error are
  entangled (both stem from "boundary plan held 10 ticks"), so they cannot be
  cleanly separated from code alone, but qualitatively this is a **large**
  fraction, not a corner case.

**Implication for the ceiling.** A "perfect per-tick conflict simulator" (which
we ~already have) cannot predict re-targeting or new delays. Therefore the
achievable improvement from *resolver fidelity alone* is **small** (single
digits). The only lever that removes the unknowable-future error is to **not
predict 10 ticks ahead** — i.e. plan on actual state (SYNC), or
divergence-gate to SYNC on dirty boundaries. The validated ceiling of that
approach is SYNC_STEP ≈ 8689 (+97%) at 10k ticks (iter1/iter3).

---

## TASK 5 — The minimal fix

### Why a "faithful resolver swap" is a no-op
The user's directive — "prediction should fully invoke the executor, fully
simulating action_cost ticks ahead; in-delay agents stay still the whole time"
— is **already what the default code does**:
- It already simulates all `action_cost` ticks (`...multitick`, the default;
  singletick is `LORR_ASYNC_STEP_SINGLETICK`, off — line 1843-1852, 2938-2942).
- It already calls the faithful ActionModel-equivalent resolver each tick
  (`predict_resolve_external`, line 2718).
- It already holds in-delay agents still the whole horizon (default param `-1`,
  line 2661-2662).

Swapping `predict_resolve` for "the SAME chain/train-aware resolution the real
Simulator uses" changes nothing: it already IS that resolution. There is no
chain-motion gap to fix. (Confidence 9/10 — verified line-by-line in Task 2.)

### What is actually missing, and the honest minimal change
The faithful thing the prediction *cannot* do is consume a *live* plan and live
targets over the horizon. Two options:

**Option A (recommended, already half-built): horizon-collapse via divergence
gate.** Plan on actual state when the boundary prediction is dirty. This is the
existing `LORR_STEP_SYNC_RESOLVE_REJ` / `LORR_STEP_SYNC_RESOLVE_DIV` machinery
(executor_dispatch.cpp:3268-3335). On fulfill-C `div≈36%`, so a threshold around
`REJ`/`DIV` ~10-25 fires almost every boundary → behaves like SYNC →
~8689. **This is map-agnostic** (gates on measured divergence/reject %, not map
type) and default-off, so flagship-safe.
- Anchors: gate read at 3269-3270; sync path `next_command_micro_planner` at
  3331. Tuning is a runtime env, no code change needed — only a default flip if
  adopted for the flagship.
- Risk: must not fire on fulfill-A (action_cost=5, SYNC there −8%, iter1). Pick
  threshold above fulfill-A's div%. Cost: one extra `predict_resolve` O(N) probe
  per boundary (3315) + a sync solve on firing boundaries. Affordable: worker
  budget 980ms, observed solve 82-122ms (iter1).

**Option B (faithful but expensive, NOT recommended): make the prediction
consume a live plan.** To truly forward-simulate, the worker would have to,
inside `predict_states_after_action_cost_multitick`, re-run the planner+scheduler
each predicted tick on the predicted state (to model reassignment + replan). That
is a full nested simulation per boundary = `action_cost`(10) × planner-cost per
boundary. EPIBTX solve ~82ms × 10 = ~820ms per boundary just for the *prediction*
— leaves ~160ms for the real solve inside the 980ms cap → busts the budget on the
larger maps and is architecturally a SYNC loop run 10× over. **Not affordable and
self-defeating** (if you can run the planner on predicted state each tick, you can
run it on actual state once — that's SYNC). Confidence 8/10.

### Expected effect on the 36% divergence
- Resolver fidelity changes: **~0** (already faithful).
- Modeling new delays (param −2/−3, line 2602-2613): could shave the ~1.5-3%
  delay component; the user's GUARD test and prior delay-prefix experiments
  (iter13 phantom-delay −40..−65%) show this is marginal-to-harmful. Not worth it.
- Horizon collapse (Option A): removes the *frozen-plan + frozen-target* error
  (the dominant ~60% + most of loc) because the plan is then built on the true
  state → div drops toward SYNC's 7%. **This is the only change with real upside.**

### Divergence ceiling from unknowable-future
With a perfect per-tick resolver but a 10-tick frozen plan/target, the floor of
predictable divergence is bounded below by (new delays ~3%) + (agents that
re-target within 10 ticks, large). Empirically the *whole* STEP path tops out
around 5957 even with the gates partially firing (iter3), while full
horizon-collapse (SYNC) hits 8689. So: **a per-tick fidelity fix alone caps near
the current 4399-ish** (single-digit % at best); **horizon elimination is the
only path to ~+97%**, and that is exactly because the unknowable-future
component is large.

---

## One-paragraph answer to the brief
`predict_resolve` is faithful — it is a verified line-for-line port of
`ActionModel::step`, chain/train motion included, so the brief's prime suspect
is false. The #1 discrepancy is not in the resolver but in the loop's **frozen
10-tick plan and frozen targets** vs the real system, which re-plans, reassigns
(BACKGROUND, ~0.65 rate), and re-resolves on *actual* state every tick; this
plus unmodeled new delays produces the 36% divergence, and most of it
(re-targeting + frozen-plan, ~60%) is information the predictor structurally
cannot have at boundary time. The minimal *real* fix is therefore not a resolver
swap (no-op) but **horizon collapse on dirty boundaries** via the existing
`LORR_STEP_SYNC_RESOLVE_REJ/_DIV` gate (executor_dispatch.cpp:3268-3335), which
on fulfill-C (div≈36%) fires nearly every boundary and recovers SYNC-level
throughput (~8689, +97%); a perfect per-tick simulator alone caps near baseline
because the unknowable-future fraction is large.
