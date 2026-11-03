# Phase 3 (Task 59) — MEASUREMENT + PREDICTOR / LEAD_STEP-INTERACTION lens

Lens C. Question answered: **can we PROVE, out of noise, that feeding the STEP-family
planner a FRESH crossed-waypoint target (instead of the 30-tick-stale
`locations[idx_next_loc]`) stops in-flight warehouse agents idling on already-visited
waypoints — and does a fresher goal help or destabilize the `predict_advance_one_tick`
roll / the LEAD_STEP launch?** Every claim below is traced to code (`file:line`) or
Phase-1/2 + Task-57 data. Read-only proposal; nothing edited, nothing built.

Flag referenced as **`LORR_PLANNER_FRESH_GOALS`** (assumed config `planner.fresh_goals`,
default-off) — impl agent confirms the final name. **Impl requirement:** the flag MUST
auto-force `world.observe = true` (mirror `continuous_hard_commit` at
`config.cpp:726-728`), because the correction reads `world_commit_view()`
(`world.hpp:108`). Consequence for measurement: **ON cells emit `metrics.world`; OFF
cells are byte-identical flagship with no `metrics.world`** — same verification structure
as Phase 2.

---

## 0. Mechanism recap — verified end-to-end (so the metrics make sense)

The STEP async worker is launched by `launch_async_step_solve_after_guard`
(`executor_dispatch.cpp:3276`), which is the **single launch path for BOTH STEP
(`lead_override=0`, boundary launch, `:5015`) and LEAD_STEP (`lead_override=X`, launched
X ticks before boundary, `:5022`)**. Inside it:

1. `:3347-3371` — predict `roll` forward (`predict_states_after_action_cost_multitick`,
   `:3102`). **Reads only `sim_staged_ptr` (staged actions) + delay + the collision
   oracle — NEVER `goal_locations` / `task_pool` / `idx_next_loc`** (verified: the
   per-tick stepper `predict_advance_one_tick`, `:2945-3097`, consumes `staged[ui].front()`,
   `delay_left`, `chose` — no goal read anywhere).
2. `:3406-3418` — swap in **30-tick-stale** `cache.{goal_locations, curr_task_schedule,
   task_pool}` from `TaskDataCache` (executor-side `env` carries no task data, `:3394-3400`).
3. `:3443` — `fill_robots_from_roll` (`bridge_state_convert.cpp:159`) sets
   `robot.target = locations[idx_next_loc]` (`:203`) and the full remaining
   `robot.targets = locations[idx_next_loc ..]` (`:209-223`).

**The bug Phase 3 fixes:** between plan-window refreshes (up to
`min_planner_communication_time` ticks) the cache's `idx_next_loc` is frozen. An agent
that physically crossed its pickup mid-window (harness increments the *real*
`idx_next_loc` in `TaskManager.cpp:137`) still reads cache `idx=0` at the next STEP
boundary → `robot.target = locations[0]` = the **pickup it is already standing on** →
distance≈0 → the worker plans **W / minimal move** → the agent **idles until the cache
refreshes** (target only then jumps to dropoff). STEP boundaries (~every `action_cost`
ticks) are more frequent than plan windows, so 2 of every ~3 boundaries in a window plan
against a stale target.

**Phase 3 correction** (sits between `:3418` and `:3443`): for each agent, read
`world_commit_view().crossed_idx[a]` (`world.hpp:58-61`, `crossed_idx≥1` ⟺ first waypoint
physically crossed) and, when the World-bound task matches the cache task, bump
`task_pool[tid].idx_next_loc = max(idx_next_loc, crossed)`. Then `fill_robots_from_roll`
derives `robot.target = locations[crossed]` = **fresh dropoff**. This is the **identical
`idx`-bump used by Phase 2** (`:3745-3773`), applied to the **planner-launch** snapshot
instead of the **scheduler-continuous** snapshot.

**World is fresh at launch:** `world_observe_tick` (`:4688`) runs earlier in the same
`next_command` dispatch than the launch (`:5014` / `:5021`), so `crossed_idx` already
reflects the current tick's crossing.

---

## 1. Test plan — exact `run_remote.sh` A/B commands (mirror Phase 2)

Threading-by-map-size respected: warehouse `fulfill` → `--parallel 2 --threads 16`;
regression `dense` → `--parallel 16 --threads 1`. 10k ticks, **real delay** (never
`--delay disable`), single self-contained `--env-sweep FLAG=0,1` sweep per command (both
cells run in ONE process → cancels between-run drift, `baselines.md:56`). `fulfill-C` NOT
run (expensive; A/B are the warehouse proxy).

```bash
# COMMAND 1 (PRIMARY — warehouse, STEP flagship). Beneficiary = multi-waypoint
# pickup→dropoff tasks. Both flag cells in one sweep.
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --env-sweep LORR_PLANNER_FRESH_GOALS=0,1 \
    --parallel 2 --threads 16 --steps 10000 --build-jobs 32

# COMMAND 2 (REGRESSION — small maps), run ONLY AFTER command 1 fully finishes
# (shared remote build dir — never overlap competing runs).
./scripts/run_remote.sh --scenario dense \
    --env-sweep LORR_PLANNER_FRESH_GOALS=0,1 \
    --parallel 16 --threads 1 --steps 10000 --build-jobs 32
```

No planner/scheduler overrides → kDefaults flagship (PEPIBTX_LNS / **STEP**,
TOPK_HUNGARIAN_GREEDY / BACKGROUND, PRIORITY_TPG, guidance ENABLE + PriorityField
PROGRAM). Cells tag as `_00_..._fresh_goals=0` (OFF) / `_01_..._fresh_goals=1` (ON).

**Out-of-noise threshold (declare before the run):** fulfill 1-run noise ~1–3%
(`baselines.md:52`). KEEP = a **CONSISTENT ≥2% `numTaskFinished` gain (ON over OFF) on
BOTH fulfill-A AND fulfill-B, same sign**. `--env-sweep` kills between-run drift but a
per-cell async residual remains, so **if either cell lands in 1.5–2.5% (borderline),
average a 2nd run** (2 runs, report the spread — never 3-run median,
`feedback_two_run_not_median`). dense = regression guard: within ±1% on the large-count
groups (rand 79k / room 18k / maze 12.5k) = no regression; ignore tunnel/maze bimodal
outlier cells (`project_sim_nondeterministic`).

**Anchor baselines (flagship STEP, p2×t16, 10k, real delay, Phase-2 OFF cell):**
fulfill-A ≈ **22412**, fulfill-B ≈ **36612** (`phase2_test_results.md §2`). (Older
`baselines_maps.md:31-43` rows are different budget/threading — not directly comparable.)

---

## 2. Metrics that PROVE it works (beyond `numTaskFinished`)

### 2a. PRIMARY proof — throughput (out.json / CSV)
`numTaskFinished` from `logs/benchmark_results.csv` — the shipping metric. A real
stale-target fix converts recovered travel-time into completions on fulfill.

### 2b. MECHANISTIC idle proof — EXEC_DIAG (run.log **stderr**, NOT out.json)
`exec_diag_checkpoint` (`:2568`) emits via `LOG(EXEC, DEBUG, buf)` (`:2629`). benchmark.py
builds `-DLORR_LOG_LEVEL=4` (`benchmark.py:1573`) → **these lines ARE in the pulled
run.log** at cumulative checkpoints `t=4000, 8000` (`:2575`). Grep `EXEC_DIAG` per cell;
compare the **t=8000** cumulative line OFF vs ON:
- **`W=..%` (`w_intended_pct`, `:2580`/`:2468` — `staged.front()==W`)** → should **DROP**.
  This is the cleanest idle signal: an agent parked on a stale pickup plans W; fresh goal
  → it plans FW toward dropoff. **This is the key proving metric.**
- **`moved=..%` (`moved_pct`, `:2586`/`:2479`)** → should **RISE** (agents move instead
  of idling).
- `empty=..%` (`empty_staged_pct`) — sanity (should be ≈flat; not the mechanism).

### 2c. CAVEAT on `no_goal_agent_ticks` (`:2475` / counted `:2542-2543`)
The task names this as a proving metric, but **verified by code it reads the LIVE
`env->goal_locations[i].empty()`** — i.e. it counts **UNASSIGNED (task-less) agents**, NOT
agents holding a stale target (those have a non-empty stale goal). It is printed
`no_goal=..%(info)` (`:2617`) and is **an ambiguous/indirect signal for Phase 3**: faster
task completion can *raise* `no_goal` (agents finish sooner → wait for reassignment). **Report
it, but do not treat a `no_goal` move (either direction) as proof.** The direct idle
proof is `w_intended` (2b).

### 2d. CROSS-CHECK — World commit sanity (out.json `metrics.world`, ON cells only)
Mirror Phase-2's sanity (`phase2_test_results.md §3`): on ON cells expect
`hard_commit_total > 0`, `done_total ≈ numTaskFinished`, `hard_commit_total > done_total`
(committed-but-in-flight at sim end). OFF cells: `metrics.world` **absent** (confirms
byte-identical flagship / no accidental observe). `metrics.executor.*` /
`metrics.scheduler.*` aggregates are present on both (`-DLORR_STATS`, `benchmark.py:426/374`).

---

## 3. PREDICTOR / LEAD_STEP interaction (the umbrella's payoff path)

### 3a. Does a fresher goal destabilize `predict_advance_one_tick`? — **NO (proven orthogonal)**
The predictor roll (`:3102`, per-tick `:2945-3097`) is computed at `:3371`, **before** the
cache/goal swap-in (`:3414`) and Phase-3 correction. It reads **only staged actions +
delay + oracle — never goals** (verified §0.1). Therefore:
- Fresh goals **cannot** change the predicted physical `roll`, **cannot** perturb the X=7=0
  gridlock or the mid-primitive-overlap oracle hole (Task 57 §3 — those live *in the roll*,
  untouched by Phase 3), and **cannot** destabilize LEAD_STEP's prediction.
- Fresh goals change **only `robot.target` / `robot.targets`** → strictly a **solve-target
  quality** improvement for the EPIBTX/LNS worker on an unchanged predicted state. This is
  the safe, clean separation: Phase 3 ⟂ Task-57 predictor bugs (neither fixes nor breaks
  the other).

### 3b. Could fresh goals shift the D2H LEAD_STEP curve (X=1 14910 / X=3 11798 / SYNC 16351)?
**Hypothesis (plausible, NOT yet data-backed):** LEAD_STEP benefits MORE than STEP.
LEAD launches at tick `boundary − X` (`:5021`) — an **off-boundary, mid-window** tick,
exactly where the 30-tick cache is most likely behind a just-crossed waypoint. So the
stale-target penalty LEAD pays is larger, and Phase 3 removes more of it for LEAD. BUT the
LEAD curve is currently **sub-SYNC** with **unresolved bugs** (X=7=0), so this must be
*measured*, not assumed.

### 3c. Recommended test matrix — **STEP flagship FIRST, LEAD_STEP SEPARATELY**
| Order | Config | Command | Purpose |
|---|---|---|---|
| **1 (primary)** | STEP (`lead=0`, flagship) | §1 COMMAND 1+2, sweep `LORR_PLANNER_FRESH_GOALS=0,1` | Isolate the fresh-goal effect on the **shipping** config. One experimental axis. |
| 2 (only if #1 ≥ neutral) | LEAD_STEP, **X held fixed at 1** | `LORR_STEP_LEAD_TICKS=1 --env-sweep LORR_PLANNER_FRESH_GOALS=0,1` on **fulfill-A/B p2×t16** | Test the 3b hypothesis with ONE experimental axis (fresh-goals), X fixed. Uses A/B as delay proxy — **NOT fulfill-C** (expensive). |

**Do NOT co-vary LEAD (`LORR_STEP_LEAD_TICKS`) and fresh-goals in the primary** —
LEAD is not flagship (`step_lead_ticks` default 0, `:460-483`), is sub-SYNC on D2H, and
carries open predictor bugs; folding it into COMMAND 1 would confound two axes and
contaminate the shipping-config verdict. Land the STEP verdict, then probe LEAD.

---

## 4. Overlap with Phase 2 (default-off) and `continuous_releases` — verdict

### 4a. vs Phase 2 (`continuous_hard_commit`) — same correction, different snapshot, INDEPENDENT
Both bump `idx_next_loc` from `world_commit_view().crossed_idx`. **Phase 2** mutates the
**scheduler-continuous** snapshot (`:3710-3712` block, correction `:3745-3773`) → affects
`is_taken` / reassign decisions — and was a **WALL** because the harness already pins
`idx>0` agents (`validate_task_assignment`), making the scheduler correction redundant
(`phase2_test_results.md §5`). **Phase 3** mutates the **planner-launch** snapshot
(`:3414-3416`) → affects `robot.target` — for which **there is NO harness protection**
(the worker's target comes straight from the cache `idx`, re-corrected by nothing). So
Phase 3 has a **real mechanism Phase 2 lacked**. **Keep Phase 2 OFF for the Phase 3 A/B**
(isolate). They share the `world.observe` hook, so a later *joint* ON test is cheap — but
it is a separate cell, not the primary.

### 4b. vs `continuous_releases` — complementary, no conflict, keep OFF for isolation
`continuous_releases` is **default-OFF** (`config.hpp:3938`; env
`LORR_SCHEDULER_CONTINUOUS_RELEASES`, `config.cpp:601`) — **NOT part of flagship**. It acts
on the **scheduler-continuous** snapshot (`:3717-3731`), on the **last-waypoint DONE** event
(`curr_states[a].location == locations.back()` → `curr_task_schedule[a] = -1`, frees the
finished task for reassignment). Phase 3 acts on the **planner-launch** snapshot, on
**mid-task waypoint crossing** (`crossed≥1`, pickup→dropoff). **Different snapshot,
different waypoint transition → orthogonal, no double-mutation.** Keep
`continuous_releases` **OFF** during the Phase 3 A/B to isolate. A `fresh_goals=1 +
continuous_releases=1` joint cell is a reasonable *follow-up* (done-release + in-flight
retarget could compound on warehouse), but not the primary A/B.

### 4c. Bottom line
Phase 3 is the **first Phase-59 lever with an unprotected mechanism** — unlike Phase 2's
harness-redundant WALL. If the stale-target idle is material on warehouse, COMMAND 1
should show it as a `w_intended` drop + throughput rise on BOTH fulfill cells.

---

## TL;DR (confidence 8/10)
- **Primary run:** COMMAND 1 (fulfill-A/B, p2×t16, 10k, real delay, `--env-sweep
  LORR_PLANNER_FRESH_GOALS=0,1`) + COMMAND 2 dense regression. KEEP = consistent ≥2% on
  both fulfill cells, out of ~1–3% noise; average a 2nd run if borderline.
- **Key proving metric:** `w_intended_pct` (EXEC_DIAG, run.log t=8000) DROPS +
  `numTaskFinished` (CSV) RISES on fulfill. `no_goal_agent_ticks` is only an indirect
  proxy (it counts *unassigned* agents, not stale-target agents — report, don't rely).
  Sanity: `metrics.world.done_total ≈ numTaskFinished` on ON cells, absent on OFF.
- **LEAD_STEP:** test **STEP flagship FIRST** (isolate; LEAD is non-flagship, sub-SYNC,
  buggy). Fresh goals are **orthogonal to the predictor roll** (roll is action-driven,
  never reads goals) so they cannot destabilize `predict_advance_one_tick`. Only after a
  STEP win, run a SEPARATE LEAD_STEP (X=1) × fresh-goals sweep on fulfill-A/B.
- **Overlap:** keep Phase 2 (`continuous_hard_commit`) and `continuous_releases` **OFF**
  for the Phase 3 A/B — same-family but independent flags/snapshots; joint-on is a
  follow-up, not primary.
