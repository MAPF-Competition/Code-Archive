# Phase 3 (task 59) — lens B: PREMISE-MAGNITUDE + CORRECTNESS

> Question: is the "fresh goals → planner" win **real and out-of-noise**, or **masked/walled**
> like Phase 2? Verified against code bodies (not comments/docs). Flagship on fulfill =
> `kDefaults` PEPIBTX_LNS / **STEP** (config.hpp:3137 `.type=PEPIBTX_LNS`, :3160 `.mode=STEP`);
> fulfill-A/B/C run **without** test override → flagship default STEP (config.hpp:2745-2748).

## 0. TL;DR verdict

**PARTIALLY MASKED — real mechanism, but small residual; NOT a pure no-op like Phase 2.**
The task premise ("agent idles at the already-crossed pickup for ~30 ticks") is **largely
refuted** by an unmodeled masking layer: the multi-step planner already carries the **full**
remaining waypoint sequence and **auto-advances the target within a single horizon**
(`msepibtx.cpp:944-966`). An agent *heading to* its pickup (the common case) is routed
pickup→dropoff correctly despite stale `idx`. The genuine residual Phase 3 fixes is the narrower
**"already crossed pickup, cache still stale → backward-pull / stall near the pickup"** state,
bounded by the plan-cadence window. Estimated fulfill effect ≈ **0.5–2%** — right at the 1-run
noise floor (1–3%). Better odds than Phase 2 (which was harness-protected to a true no-op), but
**at real WALL risk**.

## 1. The wasted-ticks mechanism — VERIFIED premise, REFUTED magnitude

### 1a. Premise chain (all confirmed by code)
- **Stale cache is the only executor-side task channel.** `sync_shared_env_executor`
  (`CompetitionSystem.cpp:67-70`) = `simulator.sync_shared_env(exec_env)` **only** — sim-state
  (positions), **never** task data. `sync_shared_env_planner` (`:60-65`,
  `task_manager.sync_shared_env` = fresh `idx_next_loc`) runs **only at plan-cadence**
  (`:245`), not per tick. So the executor / async-STEP worker have **no live fresh-idx channel**
  except the World substrate.
- **Cache freezes `idx_next_loc`** in `plan_paths_impl` (`planner_dispatch.cpp:1648-1655`),
  refreshed at plan-cadence. Cadence = `min_comm_time`(ms) / `action_time`(ms) ticks (harness
  loop `CompetitionSystem.cpp:211-269`; `remain_communication_time` drains by
  `elapsed_tick*simulator_time_limit`). Task 56 verified fulfill-C ≈ **30 ticks**; fulfill-A has
  a **larger** plan budget (5000 ms vs B's 900 ms) → likely ≥ that.
- **Async STEP worker consumes the stale cache.** `launch_async_step_solve_after_guard` swaps in
  `cache.{goal_locations,curr_task_schedule,task_pool}` (`executor_dispatch.cpp:3403-3417`) then
  calls `fill_robots_from_roll` (`:3443`); SYNC_STEP path does the same
  (`next_command_micro_planner` swap `:1310-1324`, fill `:1377`). `fill_robots_from_roll`
  (`bridge_state_convert.cpp:200-207`) sets `robot.target = locations[idx_next_loc]+1` from the
  **stale** idx. ✅ Premise holds: with stale `idx=0`, `robot.target` = the pickup.

### 1b. Why "idle 30 ticks at pickup" is REFUTED — the masking (KEY finding, missed by A & C)
`fill_robots_from_roll` does **not** hand the planner a single stale cell. It fills
`robot.targets` with the **entire remaining waypoint sequence**
`[locations[idx], locations[idx+1], …]` (`bridge_state_convert.cpp:209-222`). The MSEPIBTX
planner (PEPIBTX_LNS family) **auto-advances through that sequence inside one horizon**:
- ctor seeds `concept_target[r][0] = robots[r].targets[0]`, `concept_target_idx[r][0]=0`
  (`msepibtx.cpp:700-703`);
- per horizon step, when the agent's predicted node reaches the current waypoint
  (`cur_pos == concept_target[r][step]`), it bumps `concept_target_idx` and sets
  `concept_target[r][step+1] = targets_seq[new_idx]` (`msepibtx.cpp:944-966`; comment `:169-172`
  "цель автоматически сдвигается на следующий waypoint").

**Trace (agent heading to pickup, stale `idx=0`):** targets_seq = [pickup, dropoff]. Horizon
routes toward the pickup; at the step it lands on the pickup, `concept_target` advances to the
**dropoff** for the rest of that same horizon. The agent **continues to the dropoff within one
solve** — it does **not** idle at the pickup. This is the dominant fulfill case, and it is
**already correct** under the stale idx. ⇒ the premise's headline waste does not occur here.

### 1c. The residual that Phase 3 DOES fix (the real, smaller win)
An agent that **already crossed** its pickup at a *previous* boundary while the cache is still
stale: its `targets_seq` still **starts at the pickup (now behind it)**, and each new horizon
resets `concept_target[r][0]=pickup`, `idx=0`. The advancement (`:948-953`) only fires when a
step lands **exactly** on the pickup, so an agent several cells past it gets a **backward pull**
toward the stale pickup (min-dist gradient to `concept_target`=pickup), or **WAITs/stalls** if
the corridor is congested (PIBT resolution blocks the reverse move). Net: it **oscillates /
stalls near the pickup** making ~0 forward progress until the cache refreshes — up to
~(cadence − time-since-refresh) ≈ tens of ticks. **This** is what bumping `idx→crossed`
removes: targets_seq becomes `[dropoff]`, `concept_target[r][0]=dropoff`, clean forward run.

## 2. Redundancy check (a–d) — is the win masked?

- **(a) Live fresh-idx channel to the async planner?** **No.** `sync_shared_env_executor` carries
  no task data (§1a); the async worker reads only the `Robots` snapshot built from the swapped-in
  cache. Only the World substrate can supply fresh idx. → **not** redundant with a live env read.
- **(b) SYNC path different?** **No** in the way that matters: SYNC_STEP uses the **same** stale
  cache (`:1310`) and the **same** `fill_robots_from_roll` + MSEPIBTX planner, so the **same
  concept_target masking** applies. (dense small maps run SYNC_STEP per override; fulfill = STEP.)
- **(c) Executor movement carries the agent past regardless?** **PARTIALLY YES — this is the
  masking.** Not the executor policy but the **planner's own `concept_target` advancement**
  (`msepibtx.cpp:944-966`) advances the target across waypoints within a horizon, so the
  heading-to-pickup case never idles. The residual (already-crossed-but-stale) is *not* masked
  and is what Phase 3 recovers.
- **(d) Is the flagship even in STEP?** **YES** on fulfill (config.hpp:3160 STEP default; large
  maps no override, :2745-2748). So the premise's "async STEP planner" is the real fulfill path.

**Contrast with Phase 2 (the wall lesson):** Phase 2 corrected the **scheduler's** stale idx →
fully redundant with the harness `validate_task_assignment` idx>0 **assignment pin** (a true
no-op; `phase2_test_results.md`: +0.51%/−0.14%, within noise). Phase 3 corrects the **planner's
target/route** — the harness pins *which task*, never *where our planner aims inside the task*.
So Phase 3 has a **genuine, non-redundant mechanism**. But it is **self-masked** by
concept_target advancement, which caps the payoff to the crossed-but-stale residual.

## 3. Correctness of mid-window fresh goals — LOW risk

- **Monotonic + ground-truth-aligned.** `crossed_idx` (`world.cpp:97-102`) advances only when
  real `system_states[a].location == task.locations[k]` — the *same* predicate the harness's
  `task_manager.update_tasks` uses. Bumping `idx_next_loc = max(idx, crossed)` just applies early
  what the next official gate would apply anyway. It **reduces** thrash (agent commits to
  dropoff, no backtrack), not increases it.
- **No predictor thrash.** Feeding a monotonically-larger idx doesn't destabilize the horizon
  roll: `concept_target` already advances internally; starting it one waypoint further is a
  strict subset of what it would compute. LEAD_STEP launch (`step_lead_ticks`) is unaffected — it
  predicts *positions*, and the target is derived once at fill time.
- **Predictor forward-roll caveat (minor).** World's `last_idx_` reflects the **launch-tick**
  real position, not the predicted boundary. If an agent crosses the pickup *during* the X-tick
  predict window, the correction misses that crossing — but that's **no worse than today**, and
  concept_target handles the in-horizon crossing. LOW risk.
- **`task_opened` false→true side-effect.** Bumping idx>0 flips `robot.task_opened`
  (`bridge_state_convert.cpp:202`), which shifts priority/reservation weighting (same as Phase 2's
  concern). Semantically correct (agent HAS crossed pickup); watch it in the A/B, not a blocker.

## 4. Edge cases (all handled by the Phase-2 pattern; Phase 3 must replicate on the planner snapshot)

- **Single-waypoint task** (`waypoint_count==1`): crossing ⇒ `crossed==1==count` ⇒
  `crossed>=count` → **skip** (that's DONE, not hard-commit). Mirrors `:3769-3770`. Also avoids
  `fill_robots_from_roll:193-199` idle path.
- **Reassigned task**: World rebinds and reseeds `last_idx_` from the (stale) cache
  (`world.cpp:82-96`). Guard `commit.bound_task_id[a] != tid → skip` (Phase-2 `:3757`) prevents
  applying a stale `crossed` to a freshly-bound task. **Must replicate.**
- **DONE agent**: `continuous_releases` sets `schedule=-1` → `tid<0` → skip; on the planner path
  there is no releases, but `crossed>=count` skip covers it (target stays stale one gate, pre-
  existing, not worsened).
- **Agent exactly at a waypoint**: `last_idx_` already advanced on arrival → `crossed` reflects
  it; consistent.
- **World uninitialized / observe OFF**: `commit_view()` returns empty vectors
  (`world.cpp:143-144`) → caller no-ops → byte-identical flagship. Gate `fresh_goals` default-off,
  auto-enable `world.observe` in config post-parse (mirror Phase 2).

## 5. Magnitude + WALL-risk verdict

- **Effect size (order-of-magnitude).** Loss ≈ (fraction of agents in crossed-but-stale state) ×
  (ticks stalled). Crossed-but-stale window ≈ ½·cadence ≈ ~15 ticks avg (fulfill). Fraction ≈
  stale-window / task-duration; warehouse long-corridor tasks are long (~100–300 ticks
  pickup→dropoff) → ~5–10% of agents stalling ~15 ticks → **rough ≈ 0.5–2%** throughput.
- **Verdict: REAL mechanism, MASKED to a small residual, WALL-RISK HIGH-MEDIUM.** Sits at/just
  above the fulfill 1-run noise floor (1–3%). Cannot be confirmed out-of-noise statically —
  **needs the A/B** (2-run, report spread). Better prior than Phase 2 (non-redundant), but do not
  assume a clean win; the concept_target masking is the reason it may land within noise.
- **Single biggest risk (make-or-break):** the **`concept_target` intra-horizon auto-advancement
  (`msepibtx.cpp:944-966`)** already routes the heading-to-pickup case correctly, so Phase 3's
  payoff shrinks to the crossed-but-stale backtrack/stall — plausibly within fulfill noise. To
  *measure the true ceiling*, instrument how many agent-ticks are spent with
  `world.crossed_idx[a] > cache.idx_next_loc` on fulfill (a cheap counter) **before** trusting an
  A/B delta; if that count is small, this is a wall regardless of the target fix.

## 6. Test recommendation (matches project rules)
Flagship + `LORR_PLANNER_FRESH_GOALS=1` (auto-enable `world.observe`). fulfill-A/B `--parallel 2
--threads 16 --steps 10000` (warehouse, long routes, widest stale gap) + dense guard `--parallel
16 --threads 1` for no-regress. Report `finished` + `scheduler.reassign.*` + a **crossed-vs-cache
mismatch counter** (the ceiling proxy above), max 2 runs + spread. Real delay. Optionally A/B the
pair `{fresh_goals, fresh_goals+continuous_hard_commit}` for the coherent planner+scheduler story.
