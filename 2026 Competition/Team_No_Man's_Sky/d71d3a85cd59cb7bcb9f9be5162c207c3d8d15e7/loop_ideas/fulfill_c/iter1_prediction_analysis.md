# fulfill-C STEP regression — prediction & budget mechanism analysis (iter1)

> Read-only, code-as-source-of-truth analysis of WHY EPIBTX `PlannerMode::STEP`
> collapses on fulfill-C (warehouse, 10000 agents, action_cost=10, plan_budget
> 3000ms): ~9023 tasks (sub #36) vs ~12-13k for SYNC_STEP / older PMSEPIBTX
> submissions, vs ~17k competitor. Complements `iter1_history_mining.md` (which
> mined measured numbers + gate verdicts). This doc traces the prediction code,
> the eval-server timing model, and the dijkstra budget, and ranks fixes.
> Every claim cites file:line. Confidence noted where I could not verify by run.

---

## 0. Map facts (verified)

- fulfill-C JSON `agentCounter = 10` → `env->max_counter` = `action_cost` = **10**
  (`example_problems/warehouse.domain/fulfill-C.json:8`).
- fulfill-A JSON `agentCounter = 5` → action_cost = **5** (`fulfill-A.json:8`).
- **A and C are the SAME map, SAME 10000 agents, SAME delay config**
  (`fulfill-A.json` vs `fulfill-C.json` lines 2-19 identical except `agentCounter`).
  The ONLY structural difference is action_cost 5 vs 10. So whatever breaks C and
  not A must scale with action_cost.
- fulfill-C bench params: `sim_ticks=25000`, `plan_budget_ms=3000`
  (`scripts/benchmark.py:497-502`). fulfill-A: `plan_budget_ms=5000`.
- Flagship default IS STEP: `planner.mode = PlannerMode::STEP`
  (`solution/src/utils/config.hpp:1129`); the executor block confirms
  "Flagman = PlannerMode::STEP" (`config.hpp:1494`). So this is a real submission
  regression, not an experimental toggle.

### 0a. The TWO time budgets are different things (root of the confusion)
- `plan_budget_ms` (3000) = `planCommTimeLimit` = `-t` = `min_comm_time`
  (`src/driver.cpp:59`, `inc/CompetitionSystem.h:59`). This is the **PLANNER
  thread's** communication budget. The planner runs on a *separate thread*
  (`src/CompetitionSystem.cpp:243-246`, `planner_wrapper`).
- `actionMoveTimeLimit` (default **100**) = `simulator_time_limit` =
  `move_time_limit` = `env->action_time` (`src/driver.cpp:44`,
  `inc/CompetitionSystem.h:60`, `src/CompetitionSystem.cpp:298`). This is what the
  **EXECUTOR** gets per `simulator.move()` call (`CompetitionSystem.cpp:256`).
- **The STEP async worker lives inside the EXECUTOR** (it is launched from
  `Executor::next_command` → `launch_async_step_solve_after_guard`,
  `executor_dispatch.cpp:4122`). So the worker's wall-clock is governed by
  `action_time`-paced executor ticks, **NOT** the 3000ms planner budget. The
  3000ms is mostly irrelevant to the EPIBTX solve that actually drives STEP.

---

## A. PREDICTION CORRECTNESS for action_cost=10

### A1. Which predictor is default
- `launch_async_step_solve_after_guard` chooses the predictor at
  `executor_dispatch.cpp:2938-2942`:
  ```
  if (async_step_singletick_predict())  predict_states_after_action_cost(...)        // naive 1-tick
  else                                  predict_states_after_action_cost_multitick(...) // mini-sim
  ```
- `async_step_singletick_predict()` default = **false** (env
  `LORR_ASYNC_STEP_SINGLETICK` unset → `enabled=false`,
  `executor_dispatch.cpp:1843-1852`). **So the default is the multitick
  mini-simulator** (`predict_states_after_action_cost_multitick`,
  `executor_dispatch.cpp:2634-2815`).

### A2. What the multitick predictor simulates per tick (`executor_dispatch.cpp:2634-2815`)
It runs a `for t in [0, action_cost)` loop (line 2674), and per tick:
1. Builds `requested[i]`: mid-primitive → forced continuation (2677-2684);
   in-delay → W (2685-2688); else GO+staged.front() (2689-2695).
2. **Optionally** runs the real `head_conflict_guard` — but only if
   `LORR_PREDICT_GUARD=1`, which is **default OFF** (2623-2632, 2703-2716). So by
   default head-on F→W guard rewrites are **NOT** simulated in the prediction.
3. Calls `predict_resolve_external` (2718-2719) — the ActionModel oracle. This
   resolves **sweep collisions / swap / chain-block** for that tick
   (`executor_priority_tpg_policy.cpp:719-725` → `predict_resolve`).
4. Applies the chosen action, advances counter, consumes staged per
   Simulator's rules (2721-2811).

**Per-tick faithfulness:** location/orientation/counter ARE advanced per tick with
the ActionModel oracle for inter-agent conflicts — so it is far from naive
extrapolation. **Where it loses fidelity** (each is a per-tick error that COMPOUNDS
over `action_cost` ticks):
- **(F1) Delays are not stochastically modeled.** Comment 2553-2554 + code
  2655-2666: an agent already in delay at snapshot is held W for the **whole
  interval** (`delay_left = action_cost + 1` when `delay_prefix_param == -1`, the
  default — `predict_delay_prefix_param()` default `-1`, 2574-2583). NEW delays
  that fire mid-interval (Simulator's `simulate_delay()` runs every tick,
  `src/Simulator.cpp:144,156`) are **never** predicted. With pDelay=0.003 over 10
  ticks × 10000 agents, ~300 delay-onsets per boundary go unmodeled → those agents
  predicted moving but actually frozen.
- **(F2) head_conflict_guard not applied** (default, F2 above). On the warehouse
  long-corridor map, head-on F encounters are common; the real executor rewrites
  them F→W (`executor_dispatch.cpp:4103`), but the prediction lets them "pass
  through" via the oracle → predicted positions overshoot.
- **(F3) The oracle is a single-tick resolver, re-run each tick on the predicted
  state.** Any error in tick `t`'s predicted state feeds tick `t+1` → errors
  accumulate. At action_cost=10 the chain is 10 deep vs 5 deep at fulfill-A.

### A3. How prediction error scales with action_cost (the core mechanism)
- The predictor advances exactly `action_cost` ticks (loop bound `t < action_cost`,
  line 2674). **fulfill-C does 10 ticks of mini-sim; fulfill-A does 5.** Every
  unmodeled event (F1 delay onset, F2 head-on, congestion the oracle mis-resolves)
  has **2× the ticks to diverge** on C vs A, and the divergences **compound** (a
  wrong position at tick k corrupts the resolve at tick k+1..9).
- Concretely the position-mismatch a SYNC planner would never see: the worker
  plans the next horizon on `roll[]` (the predicted T+10 state), but the real
  state at the next boundary differs. The boundary code measures this as
  `pred_loc_mismatch` / `divergence_count` (`executor_dispatch.cpp:3162-3190`) and
  `LORR_PREDICT_QUALITY=1` logs the decomposition (3194-3222). History note
  measured async-STEP `pred_loc_mismatch ≈ 9%` and `rejF ≈ 21%` on rand-A (cost5);
  at cost10 on a denser 10k-agent warehouse this is expected materially worse
  (not directly measured for fulfill-C — `iter1_history_mining.md:74-82` confirms
  no fulfill row in the predict-trace CSVs; **confidence 6/10 on the exact
  magnitude, 9/10 on the direction/mechanism**).
- **There is NO code that scales the predictor differently for large action_cost.**
  The loop, the W-prefix delay model, and the budget cap all key off action_cost
  *linearly* — none "shortens" or "corrects" for the fact that a 10-tick
  projection is intrinsically 2× less reliable than a 5-tick one. The horizon
  re-plan period is also tied 1:1 to action_cost (see B / §C-b).

### A4. Horizon depth vs projection depth — a structural mismatch
- The EPIBTX horizon returned to the Simulator is only **`epibt.depth = 3`
  primitives** deep per agent (`config.hpp:1134`;
  `get_action_horizon`→`expand_desires_to_action_horizon` emits exactly
  `get_operation_depth` ≤ depth actions, `operations.cpp:206-224`).
- The Simulator consumes **one primitive per action_cost-tick block**, and the
  worker re-launches every boundary, so depth=3 is *more than enough* coverage —
  the horizon length is **not** the bottleneck. The bottleneck is purely the
  **quality of the launch state** (the 10-tick prediction), because the planner's
  reservation coordination is built on a future snapshot that is 10 ticks stale.

---

## B. WORKER BUDGET / TIMING on the eval server

### B1. The eval/bench timing model (verified against the unmodifiable harness)
- Master loop: `curr_states = simulator.move(simulator_time_limit)` every tick
  (`src/CompetitionSystem.cpp:256`), `simulator_time_limit = 100ms`. **No sleep
  between ticks** — `move()` returns and the loop immediately calls it again.
- `Simulator::move(move_time_limit)` (`src/Simulator.cpp:130-190`): calls
  `executor->next_command(move_time_limit, ...)` (139), measures
  `diff = process_time - move_time_limit` (141), and **for every full
  `move_time_limit` (100ms) that the executor overran, executes one
  `move_all_wait(1)` = ALL AGENTS W = one dead tick** (146-157). This is the
  dead-tick mechanism.

### B2. How the worker actually gets wall-time (the busy-wait — verified)
- In STEP mode, `Executor::next_command` runs a **per-tick busy-wait on EVERY
  tick** (the enclosing `if` at `executor_dispatch.cpp:4117` is mode-gated, not
  boundary-gated; only the `launch` at 4121-4123 is boundary-gated):
  ```
  tick_deadline = tick_start_time + (action_time - 5)   // = 95ms
  while (now < tick_deadline) { if (!worker.is_running()) break; }   // 4155-4159
  ```
  So between two boundaries (action_cost = 10 ticks) the main thread spins up to
  10 × 95ms = **~950ms of real wall-clock**, but **breaks early the moment the
  worker goes idle**. This is what gives the background worker its wall-time on a
  no-sleep simulator.

### B3. Worker is NOT starved on fulfill-C; it finishes early and under-uses budget
- Worker deadline (budget) = `action_cost * action_time - 20` = **980ms** for
  fulfill-C (`executor_dispatch.cpp:2904-2905`, `cap_budget_ms`). With LNS off
  (flagship: `async_step_lns_enabled()` = false because planner.type == EPIBTX not
  EPIBTX_LNS, `async_step_planner.cpp:27-45`), the worker does **plain EPIBTX
  double-pass** (`async_step_planner.cpp:432-446`), NOT an LNS loop-to-deadline.
- Plain `EPIBTX::solve()` is a **single sweep through `order`** (build each robot
  once); the deadline only acts as a safety `break` (`epibtx.cpp:2667,2695`), not
  as a "run until" target. So the double-pass **terminates early** — the code's
  own comment says "~40-50ms on warehouse 5000 agents"
  (`executor_dispatch.cpp:4132`); for 10000 agents it is larger but still well
  under 980ms (**confidence 7/10 — not directly measured for fulfill-C; the
  `[STEP_LNS]` heartbeat `worker_ms(avg/max)` would confirm**).
- **Consequence:** because the worker finishes early, `poll()` at the next
  boundary (`executor_dispatch.cpp:3228`) almost always succeeds, so the 995ms
  `wait_until` (3247-3251) does NOT fire and there is **NO mass dead-tick storm**
  on fulfill-C. The 980ms cap is **not the limiter on solve quality** for plain
  EPIBTX (it returns before using it). **So the "decouple cap from action_cost so
  solve gets full time" angle does NOT help the plain-EPIBTX flagship** — solve is
  not budget-bound here. (It WOULD matter if LNS were on; it is not.)

### B4. Where the 980ms cap DOES bite: the dijkstra-HM recompute (the live lever)
- Flagship defaults (`config.hpp:1301-1316`): `dijkstra_lambda = 6.0`
  (congestion-Dijkstra HM REPLACE is **ON**), `dijkstra_warehouse = true`,
  `dijkstra_recompute_every = 5`, `dijkstra_budget_ms = 40` **but un-capped on
  warehouse** (`async_step_planner.cpp:369-381`, `warehouse_uncap` → uses
  `remaining/3`).
- Pre-solve recompute budget = `max(30ms, remaining/3)` of the worker deadline
  (`async_step_planner.cpp:361-382`). `remaining` ≈ 980ms at boundary →
  **compute_budget ≈ 327ms**. If the cap were tied to the real 3000ms plan_budget
  instead, the warehouse Dijkstra would get **~1000ms** → roughly **3× more target
  rows covered per recompute**.
- `DynamicHeuristicMatrix::recompute` is **deadline-bounded and prioritized**: it
  builds as many target rows as fit before `dijkstra_deadline`, ordered by
  importance×staleness (`dynamic_heuristic_matrix.cpp:158-331`, esp. priority
  238-258, `cap`/batch 260-331). So **more budget = more warehouse targets get a
  congestion-aware heuristic = better routing on the long-corridor map.** Under-
  budgeting (327ms) on a 10k-agent warehouse means many targets fall back to the
  static HM (no congestion awareness) → worse coordination exactly where fulfill-C
  is hardest. The +24.4%/+12.8% fulfill-B/A gains attributed to dijkstra_warehouse
  (`config.hpp:1297-1314`) were measured with `--threads 16`; **on the eval box the
  thread count and the 327ms slice jointly cap coverage** (`async_step_planner.cpp`
  comment 1314 explicitly notes single-thread → "low coverage → graceful").
  **Confidence 6/10** that this is a *material* fulfill-C contributor — it is a
  real under-budget vs available 3000ms, but the dominant driver is A2/A3
  prediction staleness (the only thing that differs A↔C).

### B5. The action_cost=10 ↔ boundary-period interactions (verified, mostly benign)
- Boundary period = action_cost = 10 (no override; `LORR_STEP_PERIOD` default 0 →
  `boundary_period = action_cost`, `executor_dispatch.cpp:3121-3128`). **So the
  worker re-plans only once per 10 ticks** — half as often as fulfill-A (every 5).
  Combined with A3 (10-tick projection), the plan a STEP agent follows for ticks
  1-9 of each block was computed on a state predicted 10 ticks back → **the plan is
  effectively "open-loop" for 10 ticks**, vs 5 for A. This is the cleanest
  expression of why C ≫ A regression.
- `wait_until` budget = `action_cost*action_time - 5` = **995ms** (3247-3248) —
  only reached if poll misses (rare, B3). If it ever fires, the boundary tick
  blocks ~995ms → `diff = 995-100 = 895` → ~8-9 dead ticks via `move_all_wait`
  (`Simulator.cpp:146-157`). So a *cold/overloaded* boundary is very expensive at
  cost=10 (8-9 dead vs ~4 at cost5), but this is a tail event, not the steady
  state.
- Per-tick busy-wait cap = `action_time - 5` = 95ms (4154) keeps steady-state
  non-boundary ticks under `move_time_limit` → **0 dead ticks in steady state**
  (the 5ms margin, comment 4142-4146). Verified benign.

**B summary:** the worker is NOT starved (finishes early, poll usually hits). The
980ms cap does NOT under-budget the plain-EPIBTX *solve* (not budget-bound), but it
**does** under-budget the **warehouse congestion-Dijkstra recompute** (327ms vs a
potential ~1000ms). The dominant fulfill-C pathology is **A2/A3: a 10-tick stale
open-loop prediction** that EPIBTX's reservation coordination is then built on,
re-planned only every 10 ticks.

---

## C. CONCRETE FIX PROPOSALS (ranked)

Acceptance lens: must not regress fulfill-A/B (parity STEP↔SYNC,
`iter1_history_mining.md:67-68`) or dense (RESYNC catastrophe / HOLD net-negative,
`history:108-123`). All proposals default-OFF / reversible.

### RANK 1 — `LORR_STEP_SYNC_RESOLVE_REJ` (reject-fraction gate) — the principled, untested lever
- **Change:** already implemented, default-OFF (`executor_dispatch.cpp:1913-1922`,
  applied 3299-3328). Set e.g. `LORR_STEP_SYNC_RESOLVE_REJ=10..20`: on a boundary,
  if >N% of free agents' first horizon action would be ActionModel-rejected on the
  *actual* state, **drop the stale-prediction horizon and recompute SYNC on actual
  state** via `next_command_micro_planner` (3330-3334).
- **Mechanism:** directly attacks A2/A3 — when the 10-tick prediction has decayed
  enough that the plan is infeasible, fall back to the SYNC path that #32 proved
  healthy on fulfill-C (+89% vs #31, `history:18`). On clean boundaries keeps the
  cheap async horizon → no cost on A/B/dense (their reject% stays low; their
  feasible plans are kept).
- **Why #1:** it is the one map-agnostic gate the design intended as the real fix
  and that was **NEVER benchmarked anywhere** (`history:137-143, 227-232`). It
  targets exactly the +0.320 fulfill-C gap without the wholesale STEP→SYNC switch's
  small losses on A/bos/rand-A (`history:202`).
- **Suggested sweep:** REJ ∈ {5,10,15,20,30} on fulfill-C, with fulfill-A + iron as
  the no-regression controls (expect C → ~11820/0.678, A/iron ≈ unchanged).
- **Risk:** if REJ too low → degenerates toward full-SYNC (pays A/bos small losses);
  if too high → no-op. DIV gate (`_DIV`, 1892-1901) is the position-divergence
  sibling; sweep jointly. **Confidence 7/10** this recovers most of the gap (it is
  literally "be SYNC when the prediction is bad").

### RANK 2 — Shorten the open-loop window: `LORR_STEP_PERIOD < action_cost`
- **Change:** set `LORR_STEP_PERIOD=5` (or 3) on fulfill-C
  (`executor_dispatch.cpp:3121-3128`, already implemented, default 0=action_cost).
  Re-plan every 5 ticks instead of every 10 → the plan is at most 5 ticks
  open-loop, halving the A3 staleness window → C behaves more like A.
- **Mechanism:** the predictor still projects `action_cost=10` ticks (the projection
  horizon at `launch` is `action_cost`, line 2674 — **NOT** `boundary_period`), so
  this alone re-plans more often but still launches on a 10-tick prediction. To get
  the full benefit the **projection** must also shorten — see RANK 3.
- **Risk / caveat (important):** at action_cost=10, a non-boundary tick that becomes
  a boundary (period 5 → boundary at tick 5 mid-primitive) launches the worker
  while many agents are **mid-primitive** (counter 1-9). The predictor handles
  mid-primitive (forced continuation, 2677-2684) and the launch state is fine, but
  re-planning mid-primitive means the new horizon's first primitive must match the
  in-flight one or the Simulator's consume rule stalls. **Needs verification that
  staging a fresh horizon mid-primitive doesn't desync** (the staged-apply at
  3359-3388 clears+rewrites staged unconditionally; mid-primitive agents would get
  a horizon starting from a position they haven't reached). **Confidence 4/10 —
  plausible but with a real correctness risk; test small.**

### RANK 3 — Decouple the PREDICTION horizon from action_cost (shorten projection)
- **Change (new, needs a flag):** in `launch_async_step_solve_after_guard`
  (`executor_dispatch.cpp:2890`, `action_cost` local) and the multitick predictor
  (`executor_dispatch.cpp:2674`, `for t < action_cost`), introduce
  `LORR_STEP_PREDICT_TICKS=K` (default = action_cost → byte-identical) and project
  only `min(K, action_cost)` ticks, paired with `LORR_STEP_PERIOD=K` so the worker
  re-plans on the boundary it actually predicted to. At K=5 on fulfill-C the
  projection is 5 ticks (A3 error halved) and re-plan is every 5 ticks.
- **Mechanism:** this is the *structural* fix for A3 — it makes the cost=10
  prediction as reliable as the cost=5 one, removing the differentiator between C
  and A. Unlike RANK 2 alone, the launch state is genuinely a 5-tick projection.
- **Risk:** more frequent solves → more worker CPU; on the no-sleep sim the per-tick
  busy-wait (B2) already gives wall-time, but solve count doubles → must confirm
  worker still finishes before the (now shorter, K×100−20=480ms) deadline. Also the
  mid-primitive re-plan concern from RANK 2 applies. **Confidence 5/10** — cleanest
  in theory, most code + most validation needed; do AFTER RANK 1 confirms the
  direction.

### RANK 4 — Give the warehouse Dijkstra its real budget (decouple recompute cap from action_cost)
- **Change (new, needs a flag):** the dijkstra pre-solve budget is `remaining/3` of
  the **980ms worker deadline** (`async_step_planner.cpp:361-382`). The real
  per-plan budget on the eval server is 3000ms (the planner-thread comm budget).
  Add `LORR_EPIBTX_DIJKSTRA_DEADLINE_MS=N` (default 0 = current behavior) that lets
  the warehouse recompute run to `now + N` (e.g. 1000ms) instead of `remaining/3`
  ≈ 327ms — using the slack that the no-sleep busy-wait (B2) leaves between
  boundaries. Bound by the actual boundary period so it never induces dead ticks.
- **Mechanism:** ~3× more warehouse target rows get a congestion-aware heuristic per
  recompute (`dynamic_heuristic_matrix.cpp:260-331`) → better routing on the long
  corridor where fulfill-C congests. Independent of the prediction fix → stackable.
- **Risk:** if the recompute eats into the busy-wait window such that the *solve*
  then runs late and poll misses → dead ticks. Must keep
  `recompute_budget + expected_solve_ms < boundary_wall_window`. Also only touches
  warehouse (gated by `dijkstra_warehouse && WAREHOUSE`, `async_step_planner.cpp:373`)
  → zero risk to dense/simple/tunnel. **Confidence 5/10** it's a *secondary* gain
  (B4); do it as a stacking experiment, not the primary.

### RANK 5 — Model in-delay agents' finite delay in the prediction (`LORR_PREDICT_DELAY_PREFIX=-3`)
- **Change:** already implemented, default `-1` (hold whole interval). Set `-3`
  (data-driven E[remaining] − age, `executor_dispatch.cpp:2596-2615`, `delay_age`
  tracked at 3838-3849). At cost=10, holding an in-delay agent W for the **full 10
  ticks** (2661-2662) over-freezes it — real delays are 2-8 ticks
  (`fulfill-C.json:12-13`), so the agent moves again mid-interval. `-3` releases it
  after expected remaining → predicted position tracks better → fewer A1 mismatches.
- **Mechanism:** targets F1 (delay fidelity), which is one component of A2. Note the
  comment warns phantom NEW-delay modeling was −40..−65% (2572-2573) — this is ONLY
  for agents already in delay (deterministic), which is safe.
- **Risk:** low (default-off, deterministic, position-only — "improves POSITION, not
  planning" per 2566). Likely a small gain; cheap to sweep. **Confidence 5/10** for
  a measurable-but-minor improvement.

### Explicitly DO-NOT (already disproven, `iter1_history_mining.md:108-123, 199-201`)
- `LORR_ASYNC_STEP_RESYNC=1` → **−99.5% catastrophe** (patches divergent set to W →
  mass idle). Do not use.
- `LORR_STEP_PRED_FALLBACK_HOLD=1` → net −3.2% (helps tunnel, hurts dense). Skip.
- `LORR_STEP_SYNC_SMALLMAP_CELLS` → reverted as a forbidden size-based hybrid;
  irrelevant to large fulfill-C anyway.
- Wholesale flagship STEP→SYNC_STEP → recovers C but pays fulfill-A −8%, bos −5.5%,
  rand-A −3.9% (`history:202`); RANK 1 is the targeted alternative.

---

## D. Bottom line (ranked)

1. **Root cause is prediction staleness, scaled by action_cost.** The default
   multitick predictor (`executor_dispatch.cpp:2634-2815`) projects exactly
   `action_cost=10` ticks ahead and the worker re-plans only every 10 ticks
   (`3121-3128`), so on fulfill-C every plan is **open-loop for 10 ticks** on a
   state that does not model new delays (F1) or the head-conflict guard (F2,
   default-off), and the errors compound over 10 ticks. fulfill-A is identical but
   only 5 ticks → that is the entire A↔C differentiator (same map/agents/delays).
2. **The worker is NOT budget-starved** on fulfill-C: plain EPIBTX double-pass
   finishes well under the 980ms cap (not deadline-bound), poll usually succeeds,
   no steady-state dead-tick storm. So "give the solve the full 3000ms" does NOT
   help the plain-EPIBTX flagship.
3. **The 980ms cap DOES under-budget the warehouse congestion-Dijkstra** (327ms vs
   a possible ~1000ms) → fewer congestion-aware target rows → secondary routing
   loss (RANK 4 lever).
4. **Best first experiment: `LORR_STEP_SYNC_RESOLVE_REJ` sweep on fulfill-C** (the
   principled, never-run gate) — be SYNC when the 10-tick prediction is infeasible,
   stay async when it's clean → recovers toward the #32 SYNC 11820/0.678 without the
   wholesale-switch losses. Then stack RANK 3 (shorten projection) and RANK 4
   (Dijkstra budget) if more is needed.

**Threshold/acceptance note:** these are mechanism hypotheses; none is benchmarked
here (builds/benches forbidden locally). The single highest-value, code-ready,
never-measured lever is RANK 1. Recommend it as the iter1 implement+test target.
