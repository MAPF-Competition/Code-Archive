# fulfill-A vs fulfill-C — every difference + STEP-collapse root-cause analysis

Date: 2026-06-12. Scope: P/Combined-track **EPIBTX STEP flagship** (planner=EPIBTX,
mode=STEP, executor=PRIORITY_TPG, scheduler=TOPK_HUNGARIAN/BACKGROUND, guidance=DISABLE).
Source of truth = code, every claim cited file:line. Read-only; no builds/benches run
(forbidden locally). Where I could not run a counter-experiment I say so explicitly.

## 0. TL;DR ranked root causes (detail in §5)

1. **(most likely) `action_cost`-coupled prediction horizon: STEP predicts the world
   `action_cost` ticks ahead and trusts that plan for `action_cost` ticks with no resync.**
   At ac=10 (fulfill-C) the predict-and-trust window is **2× longer** than ac=5
   (fulfill-A) in *both* directions (deeper rollout error + longer stale-trust). Default
   `LORR_ASYNC_STEP_RESYNC=0` and `LORR_ASYNC_STEP_SINGLETICK=0` → full multitick rollout,
   no per-tick correction. Confidence 8/10.
2. **Physics + fewer ticks set a hard floor but NOT at 0.517.** ac=10 halves cell-rate
   and fulfill-C has 25k vs 30k ticks → naive movement capacity ≈ 0.42× fulfill-A. But
   the competitor does 17454 on fulfill-C (~2× the naive-physics estimate), so the gap
   between us and competitor is **fixable solver quality, not physics**. Confidence 8/10.
3. **window_size collapses 11→4** (executor consumes only 4 cells of horizon/boundary on
   fulfill-C vs 11 on fulfill-A). Lower lookahead utilization, but the planner still
   emits a full op-depth horizon so this is secondary. Confidence 6/10.
4. Worker-budget / dead-tick idle-collapse — *unlikely* on fulfill-C (dense, large δ
   between boundaries → worker overlaps, see §4). Confidence 7/10 that this is NOT it.
5. Dijkstra/HM under-coverage — not action_cost-specific; same map as fulfill-A which
   scores 1.000, so HM coverage is fine. Confidence 8/10 that this is NOT it.

---

## 1. Every difference between fulfill-A and fulfill-C (VERIFIED)

JSON (`example_problems/warehouse.domain/fulfill-A.json` vs `fulfill-C.json`), line-by-line:

| field          | fulfill-A | fulfill-C | same? |
|----------------|----------:|----------:|:-----:|
| mapFile        | warehouse_long_corridor_large.map | same | ✅ |
| agentFile      | fulfill-example_10000.agents | same | ✅ |
| teamSize       | 10000 | 10000 | ✅ |
| taskFile       | fulfill-example_10000.tasks | same | ✅ |
| numTasksReveal | 1.5   | 1.5   | ✅ |
| **agentCounter** | **5** | **10** | ❌ |
| agentSize      | 1.0   | 1.0   | ✅ |
| delayConfig    | seed0/min2/max8/poisson/pDelay0.003/gauss0.5/0.22 | identical | ✅ |

benchmark.py `TEST_SYSTEM_PARAMS` (`scripts/benchmark.py:496-514`):

| param          | fulfill-A | fulfill-C | same? |
|----------------|----------:|----------:|:-----:|
| **sim_ticks** (-s)      | **30000** | **25000** | ❌ |
| **plan_budget_ms** (-t) | **5000**  | **3000**  | ❌ |
| map_type       | WAREHOUSE | WAREHOUSE | ✅ |

**Exactly THREE differences:** `agentCounter` 5→10, `sim_ticks` 30000→25000,
`plan_budget_ms` 5000→3000. The map, agent start positions, task stream, reveal
ratio, and delay model are byte-identical. fulfill-A scores 1.000, fulfill-C ~0.517.

Map facts: 140×500 = 70000 cells, **38643 free**, 31357 walls (verified by counting
`.` in the .map). 10000 agents → 25.9% of free cells occupied (dense).

benchmark.py passes ONLY `-s`, `-t`, `-p 1800000`, `-d 3`, `-c`, `-o`
(`scripts/benchmark.py:1700-1722`). It does NOT pass `-a` (actionMoveTimeLimit), so
**action_time = 100 ms** (driver default `src/driver.cpp:44`).

---

## 2. ACTION_COST semantics — what agentCounter=10 means mechanically (VERIFIED)

`agentCounter` → `Simulator.max_counter` (`src/driver.cpp:236` reads it;
`src/CompetitionSystem.cpp:299` sets `env->max_counter = simulator.get_max_counter()`).
Every agent State is seeded `State(loc,0,0,max_counter)` (`inc/Simulator.h:31`), so
`counter.maxCount = agentCounter` (`inc/Counter.h:8`).

**Counter mechanic** (`inc/Counter.h:9-22`): `tick()` increments `count`; returns `true`
(and resets `count=0`) ONLY when `count >= maxCount`.

**`ActionModelWithRotate::result_state`** (`src/ActionModel.cpp:454-518`) — the physical truth:
- A `FW` command: `next.counter.tick()`. The agent's `location` advances by
  `moves[orientation]` ONLY on the tick where tick() returns true, i.e. on the
  **maxCount-th consecutive tick** (`src/ActionModel.cpp:472-483`). For the other
  `maxCount-1` ticks the agent stays in `current_action=FW`, `location` unchanged.
- Same for `CR`/`CCR` rotations (`:484-510`): orientation changes only on the
  maxCount-th tick.
- **Mid-primitive lock** (`:461-470`): once `counter.count > 0` and
  `current_action != NA`, only a `W` can pause it; any other command is overridden
  to continue `current_action`. **A `W` while mid-primitive early-returns WITHOUT
  ticking the counter** (`:465-468`) — the agent freezes mid-edge (fractional
  position preserved), it does not lose progress but does not gain it.
- `get_real_locations` (`:520-553`): a mid-FW agent occupies a *fractional* cell
  position `frac = count/maxCount` along its orientation — the swept-box collision
  model (`moving_boxes_collide`) treats it as physically straddling two cells for the
  whole primitive.

**So `action_cost=10` means: each FORWARD or ROTATE primitive takes exactly 10
simulator ticks; the agent is in a "mid-primitive" straddling state for 10 ticks,
and its grid `location`/`orientation` only updates on the 10th tick.** vs ac=5 where
it's every 5 ticks. Throughput accounting: an agent completes a cell-move every 10
ticks (ac=10) vs every 5 (ac=5) → **half the cell-rate**.

`Simulator::move` staged-action consumption (`src/Simulator.cpp:212-241`): a staged
action is popped ONLY when `location` or `orientation` actually changed
(`:235`) or it was a W that the agent waited (`:226`). So one staged FW stays at
`front()` for all 10 ticks — the executor must keep issuing GO and the Simulator
keeps feeding the same FW until the primitive completes.

---

## 3. THROUGHPUT CEILING — physics vs fixable solver quality

Raw movement-capacity model (cells an agent could traverse over the whole run, ignoring
congestion/rotation):
- fulfill-A: 30000 ticks / 5 ticks-per-cell = **6000 cell-moves/agent** budget.
- fulfill-C: 25000 ticks / 10 ticks-per-cell = **2500 cell-moves/agent** budget.
- Ratio fulfill-C / fulfill-A = 2500/6000 = **0.417**.

`actions_per_call` (driver's own print, `src/driver.cpp:241-242`):
`ticks_per_call = ceil(plan_budget/100)`; `actions_per_call = ticks_per_call*10/ac /10`.
- fulfill-A: ticks_per_call=50, actions_per_call = 50/5 = **10.0 cells per planner call**.
- fulfill-C: ticks_per_call=30, actions_per_call = 30/10 = **3.0 cells per planner call**.

So if fulfill-A finishes ~21000 tasks, a **pure-physics** projection for fulfill-C is
≈ 0.417 × 21000 ≈ **8800 tasks**. The competitor lands **17454** — about **2× the naive
physics floor**. Therefore:
- The ~0.42 physics factor explains why fulfill-C's *absolute* number is much lower than
  fulfill-A's — that part is NOT a solver bug.
- But 17454 >> 8800 proves the physics floor is soft; a good solver extracts ~2× the
  naive estimate (agents are not the bottleneck — coordination/throughput-per-tick is).
- If our fulfill-C ≈ 0.517 of competitor → we finish ≈ 0.517 × 17454 ≈ **9000 tasks**,
  i.e. essentially **at the naive-physics floor**. That is the signature of a solver
  whose per-tick coordination has collapsed to "agents mostly move at base speed with
  little congestion-relief gain" — the EXTRA throughput a strong coordinator buys
  (the competitor's 2× over floor) is what we are leaving on the table.

**Quantified gap:** competitor 17454, us ~9000 → ~8400 tasks (~48%) is *fixable solver
quality*; the drop from fulfill-A's ~21k to a ~17k achievable ceiling (~0.42×, scaled by
the better tick-efficiency a good solver keeps) is *physics*. The 0.517 score is NOT
"just physics" — at least ~8k tasks are recoverable.

(Caveat: fulfill-A "~21000" and competitor "17454" are from the task prompt; I could not
find a local fulfill-C CSV — fulfill runs are eval/remote-only. Local proxy is `rand-B`
which mirrors the ac=10/3000ms profile, see §4.)

---

## 4. EXECUTOR HORIZON CONSUMPTION at action_cost=10

### 4a. The flagship is STEP, and STEP is driven by the EXECUTOR, not the main planner.
Config default `planner.mode = PlannerMode::STEP` (`solution/src/utils/config.hpp:1129`).
In STEP, the main planner returns an EMPTY plan
(`solution/src/planner/planner_dispatch.cpp:1155-1169`): "вызовы планировщика выполняет
executor (раз в action_cost тиков для STEP)". staged_actions are written via side-channel.

### 4b. window_size = min_comm / (action_time * max_counter) + 1
`PriorityTpgExecutor::initialize` (`executor_priority_tpg_policy.cpp:739-743`) and
`compute_min_plan_steps` (`shared_env_bridge.cpp:288-294`) both use this formula:
- fulfill-A: 5000 / (100×5) + 1 = **11**
- fulfill-C: 3000 / (100×10) + 1 = **4**

(matches `loop_ideas/scheduler_strack/03_warehouse_gap.md` map table, independently derived.)

But in STEP the PRIORITY_TPG `process_new_plan` window-loop is NOT the operative path —
the operative path is `next_command_step_planner`. Still, the EPIBTX horizon depth is
fixed by **operation length** (`expand_desires_to_action_horizon`,
`solution/src/planner/epibt/operations.cpp:206-225` → `get_operation_depth`), NOT by
window_size. So the planner emits a full multi-cell horizon regardless; window_size only
caps how much of it the SMART/MICRO `process_new_plan` stages. ⇒ window_size 11→4 is a
*secondary* effect for the STEP flagship (the planner does not under-produce horizon).

### 4c. The STEP boundary loop — where ticks are spent (`executor_dispatch.cpp:3105-3438`)
`boundary_period = action_cost` (`:3120-3128`). `is_step_boundary = (ts % action_cost == 0)`
(`:3130`).
- **Non-boundary ticks** (`:3137-3144`): **ALL agents get `GO`**. They consume their
  staged horizon. With ac=10 there are 9 such ticks between boundaries (ac=5 → 4 ticks).
  A FW staged at front() is held GO for all 10 ticks by Simulator (§2) — so the executor
  does NOT waste ticks holding a FW; it correctly lets the primitive complete. No
  empty-staged starvation per se, EXCEPT when staged becomes empty (then Simulator gives
  W, `src/Simulator.cpp:164-167`).
- **Boundary tick** (`:3146-3438`): poll async horizon (`:3228`); if not ready and warm,
  block `wait_until` for `wait_budget = ac*action_time-5` = **995 ms (fulfill-C)** vs
  **495 ms (fulfill-A)** (`:3244-3251`). Then re-stage the fresh horizon
  (`:3338-3388`).

### 4d. The prediction rollout — THE action_cost-coupled hazard
On each boundary the worker is launched on a **predicted state `action_cost` ticks in the
future** (`launch_async_step_solve_after_guard`, `:2929-2942`). Default
`LORR_ASYNC_STEP_SINGLETICK=0` (`:1843-1851`) → uses
`predict_states_after_action_cost_multitick` (`:2634-...`), which **simulates ALL agents
forward `action_cost` ticks** (`:2674` `for t in 0..action_cost`), each tick running
head_conflict_guard + `predict_resolve_external` (ActionModel sweep oracle, `:2718`).
- At ac=10 this is a **10-tick** forward simulation of 10000 agents; at ac=5 it's 5-tick.
  Forward-sim error compounds with horizon length → predicted boundary state at ac=10 is
  roughly **2× less accurate** than at ac=5.
- `last_pred` is stored (`:2952-2962`) and on the NEXT boundary compared to actual
  (`:3162-3192` → `divergence_count`, `pred_loc_mismatch`).
- Default `LORR_ASYNC_STEP_RESYNC=0` (`:1873-1881`): the per-agent "divergent → drop
  stale horizon to W" patch (`:3353-3388`) is **OFF**. And the sync-resolve gates
  (`:3267-3335`) are default-off (thresholds <0). ⇒ **the boundary plan, built from a
  10-tick-ahead prediction, is applied wholesale and trusted for the next 10 ticks with
  no correction.**

So for ac=10 the "predict 10 ahead, plan, execute 10 blind" cycle has both a deeper
prediction (more error) and a longer blind-execution window than ac=5's "predict 5, plan,
execute 5 blind". Divergent agents whose first horizon action ActionModel rejects get a W
in the Simulator (no error, but lost motion) — and stay mis-planned for the whole 10-tick
window.

### 4e. Worker-budget / dead-tick idle-collapse — likely NOT the fulfill-C cause
The `StepLnsBudgetController` block (`:2100-2119`) documents an idle-collapse where, on
SPARSE maps (δ≈0 wall-time between boundaries), `wait_until` blocks main for ~the whole
budget → `Simulator::move` converts block>move_tl into dead W-ticks (maze-A −96%,
room-B −72%). fulfill-C is the OPPOSITE regime: 10000 agents → large δ wall-time between
boundaries → worker overlaps δ, poll succeeds, ≈0 dead ticks (same comment: dense → "+11-16%,
0 dead"). cap_budget = ac*action_time-20 = **980 ms** on fulfill-C — large, but absorbed by
the dense δ. So budget-starvation is unlikely the fulfill-C collapse driver.

---

## 5. SYNTHESIS — ranked causes + isolating experiments

**#1 (primary): action_cost-coupled predict-and-trust window.**
Mechanism (§4d): STEP predicts `ac=10` ticks ahead (2× deeper rollout error vs ac=5) and,
with RESYNC/sync-resolve OFF by default, executes that plan for 10 ticks with no
correction. On a dense warehouse with cross-traffic in narrow aisles, 10-tick-ahead
prediction of 10000 agents is structurally lossy; mispredicted agents get downgraded to W
by the ActionModel oracle and stay stuck for the window. This directly explains a collapse
to ~physics-floor throughput (the coordinator's value-add evaporates when its plan is built
on a stale/wrong predicted state). It is THE thing that scales adversely with `agentCounter`
and is map-independent in the bad direction (so fulfill-A on the SAME map is fine at ac=5).
- **Isolating experiment A (cleanest):** on fulfill-C set `LORR_STEP_PERIOD=5` (shorten
  boundary period below action_cost, `:3121-3128`) — replans/resyncs every 5 ticks instead
  of 10. If throughput jumps toward competitor, the predict-and-trust-window is confirmed.
  Counter: `LORR_STEP_PERIOD=2` (near-SYNC) should help even more if this is the cause.
- **Isolating experiment B:** `LORR_ASYNC_STEP_RESYNC=1` (drop stale horizon for divergent
  agents, `:3353`). If fulfill-C improves, stale-trust is the driver.
- **Isolating experiment C:** `LORR_PREDICT_QUALITY=1` (`:3198`) on fulfill-C vs fulfill-A
  to read the `[PRED] loc/ori/delay/mid/div %` decomposition. Expect div% on fulfill-C ≫
  fulfill-A. This *measures* the prediction error directly (read-only diagnostic).

**#2: physics + fewer ticks (real but bounded).** §3: ~0.42× capacity is genuine and
explains the lower absolute number, but the competitor's 17454 proves ≥~8k tasks are
recoverable — so physics is NOT the 0.517 explanation, only a partial floor.
- **Isolating experiment:** compare our fulfill-C finished-tasks to competitor 17454. If we
  are ~9000 (≈physics floor) the deficit is coordination, not physics (expected).

**#3: window_size 11→4 (secondary).** Executor stages fewer horizon cells per boundary
(SMART/process_new_plan path), but the EPIBTX op-horizon is produced in full (§4b), so the
STEP planner is not horizon-starved. Lower priority.
- **Isolating experiment:** `LORR_STEP_PERIOD` sweep already covers the effective-lookahead
  axis; a dedicated window override is not exposed for the STEP path.

**#4: worker-budget idle-collapse — ruled-down.** §4e: dense regime, worker overlaps δ,
≈0 dead ticks. Read `[STEP_LNS] dead_ticks~=` heartbeat (`LORR_STEP_LNS_LOG=1`, `:3491`) on
fulfill-C to confirm ≈0 (expected). If dead_ticks is large, revisit.

**#5: Dijkstra/HM under-coverage — ruled-down.** Same map as fulfill-A (scores 1.000), HM
is map-derived not action_cost-derived; lazy-HM coverage identical between A and C.

### Recommended first move
Run the `LORR_STEP_PERIOD` sweep {2, 5, 10(=baseline)} on fulfill-C (remote, via
run_remote.sh) WITH `LORR_PREDICT_QUALITY=1`. This both isolates cause #1 and quantifies
the prediction error vs fulfill-A in one shot. Expectation if #1 is correct: STEP_PERIOD<10
recovers a large fraction of the gap, and PRED div% is multiples higher on C than A.

### Files cited
- `example_problems/warehouse.domain/fulfill-{A,C}.json`
- `scripts/benchmark.py:496-514` (params), `:1700-1722` (CLI), `:537-543` (rand-B proxy)
- `src/driver.cpp:44,236,241-242` ; `src/CompetitionSystem.cpp:297-299` ; `inc/CompetitionSystem.h:57-60,111-112`
- `inc/Counter.h:9-22` ; `inc/States.h:31-53` ; `src/ActionModel.cpp:454-518,520-553` ; `src/Simulator.cpp:160-186,212-241`
- `solution/src/utils/config.hpp:1129` (STEP default) ; `solution/src/utils/config.cpp:293` (LORR_PLANNER_MODE)
- `solution/src/bridge/shared_env_bridge.cpp:288-294` ; `solution/src/planner/planner_dispatch.cpp:1155-1200`
- `solution/src/planner/epibt/operations.cpp:206-235` (op-depth horizon)
- `solution/src/executor/executor_priority_tpg_policy.cpp:739-743` (window_size)
- `solution/src/executor/executor_dispatch.cpp:1843-1881` (singletick/resync defaults), `:2100-2119` (budget/dead-tick),
  `:2634-2696` (multitick rollout), `:2878-3035` (launch+predict), `:3105-3438` (STEP boundary loop)
- `loop_ideas/scheduler_strack/03_warehouse_gap.md` (S-track window_size table, independent confirm)
