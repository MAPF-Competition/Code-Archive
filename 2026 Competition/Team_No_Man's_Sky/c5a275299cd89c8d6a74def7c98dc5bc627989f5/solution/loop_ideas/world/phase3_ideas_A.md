# Phase 3 — fresh crossed-waypoint → planner: pre-positioning

> Task 59, Phase 3 (planner half of "fresh task-channel + pre-positioning", todo/59:109).
> Builds on Phase 1 (`World` observe-only tracker) + Phase 2 (`world_commit_view()` →
> `WorldCommitView{bound_task_id, crossed_idx}`, already committed on branch
> `combined-1/world-per-tick-substrate`).
>
> **Design (the "fresh-idx snapshot injection" path):** at the two PLANNER cache-swap
> sites — `next_command_micro_planner` (`executor_dispatch.cpp:1310-1346`, SYNC_STEP/TICK/
> STEP cold-start) and `launch_async_step_solve_after_guard` (`:3403-3439`, async STEP +
> LEAD_STEP) — after the stale `TaskDataCache` is swapped into `env->task_pool/
> curr_task_schedule/goal_locations` and BEFORE `fill_robots_from_roll` runs, bump the
> stale `env->task_pool[tid].idx_next_loc` UPWARD to World's fresh `crossed_idx` for every
> in-flight agent whose binding matches. `fill_robots_from_roll` then derives
> `robot.target`, `robot.targets`, `robot.priority`, `robot.task_opened` from the CORRECTED
> idx → the planner targets the fresh (not-yet-visited) waypoint. RAII `EnvTaskRestorer`
> restores originals after the solve, so only the planner's transient view is mutated
> (mirrors Phase 2's snapshot mutation exactly). One shared helper covers both sites.

---

## 0. Verified premise (read end-to-end, bodies not comments)

| Claim | Verified? | Where |
|---|---|---|
| Both planner sites swap stale cache into env: `env->goal_locations = cache.goal_locations; env->curr_task_schedule = cache.curr_task_schedule; env->task_pool = cache.task_pool;` (COPY — `cache` is `const&`) then set up `EnvTaskRestorer` (RAII restore) | ✅ | `executor_dispatch.cpp:1321-1323,1345-1346` and `:3414-3416,3437-3439` |
| Site 1 = `next_command_micro_planner` (SYNC_STEP/TICK/STEP cold-start); site 2 = `launch_async_step_solve_after_guard` (async STEP + LEAD_STEP). Both call `fill_robots_from_roll(env, robots, roll)` | ✅ | fn starts `:1281`, `:3276`; calls `:1377`, `:3443` |
| **Cache populated only at the official `plan_paths_impl` gate** (`min_planner_communication_time`, ~30 ticks) → between gates the swapped-in idx is stale | ✅ | `planner_dispatch.cpp:1648-1654` |
| **`fill_robots_from_roll` is THE targeting read.** `tid = curr_task_schedule[i]`; if `tid>=0` → `t = task_pool[tid]`; `robot.target = locations[t.idx_next_loc]+1`; `robot.targets = locations[idx_next_loc..]`; `robot.task_opened = idx_next_loc>0`; `robot.priority` = HM sum over `locations[idx_next_loc..]` | ✅ | `bridge_state_convert.cpp:180-237` |
| **`fill_robots_from_roll` NEVER reads `env->goal_locations`** (grep of the file: zero hits) → planner targeting ignores `goal_locations` | ✅ | `bridge_state_convert.cpp:159-241` (no `goal_locations` token in file) |
| The `:1774/:1883` "target = locations[idx_next_loc]" reads in the brief are DEBUG trace blocks (`LORR_MICRO_TRACE`/`LORR_MICRO_AGENT_TRACE`), not the solve path | ✅ | `:1758-1801`, `:1861-1900` |
| The `:2542` `goal_locations[ui].empty()` read is diagnostics only (`exec_diag_update`, `no_goal_agent_ticks` counter) | ✅ | `:2494-2544` |
| `goal_locations` IS read by `fill_causal_env_from_shared` — but only for CausalPIBT/TFOG_PIBT planners (`g_causal_env`/`g_tfog_env`), NOT the EPIBTX/PEPIBTX_LNS flagship | ✅ | `planner_dispatch.cpp:171-193` |
| **Async worker is fully autonomous on the `Robots` snapshot** — `AsyncStepPlanner::launch/worker_loop` reads ZERO `env->task_pool/curr_task_schedule/goal_locations` (grep empty) → correcting idx before `fill_robots_from_roll` fully propagates to STEP/LEAD_STEP | ✅ | `async_step_planner.cpp` (no `env->` task token) |
| Phase 2's `continuous_hard_commit` block (`:3745-3773`) is the exact template: `world_commit_view()` → per-agent `it->second.idx_next_loc = max(idx, crossed)` with the same skip-ladder | ✅ | `executor_dispatch.cpp:3745-3773` |
| `world.hpp` already included in `executor_dispatch.cpp`; `world_commit_view()` already linked/called there | ✅ | `:21`, `:3746-3747` |
| Flagship: PEPIBTX_LNS + STEP; `world.observe=false`, `planner.fresh_goals` (new) default-off | ✅ | `config.hpp:3222,3245`; `config.hpp:2650`/`config.cpp:720` |

### The GAP being fixed (precise)

An agent that physically crossed its first waypoint (pickup) mid-window has `World.crossed_idx>=1`,
but the frozen cache still carries `idx_next_loc==0`. On the planner path `fill_robots_from_roll`
therefore sets `robot.target = locations[0]` (the pickup it **already visited**) and
`robot.targets = locations[0..]` (full, already-served set). The solver routes the agent toward /
holds it at the already-visited pickup — idling or back-pulling — for up to ~30 ticks, instead of
targeting the dropoff `locations[crossed]`. `continuous_releases` only handles the LAST waypoint
(done) at the SCHEDULER site (`:3717-3731`); it does NOT exist on either planner site and does NOT
cover this intermediate case. Phase 3 closes it.

---

## 1. What the planner reads for targeting — TRACED: `idx_next_loc`, NOT `goal_locations`

Answer to the brief's central question. The solver never sees `env->goal_locations` on the
flagship path. `fill_robots_from_roll` builds each `Robot` purely from
`curr_task_schedule[i]` (→ task id) + `task_pool[tid].{idx_next_loc, locations}`:

```
robot.target       = locations[idx_next_loc] + 1          // primary goal cell        (:203-207)
robot.targets      = locations[idx_next_loc ..]           // remaining waypoint seq   (:209-223)
robot.task_opened  = (idx_next_loc > 0)                   // "pickup crossed"          (:202)
robot.priority     = Σ HM over locations[idx_next_loc..]  // cost-to-serve             (:225-237)
```

The EPIBTX/PEPIBTX_LNS solver consumes `robot.target`/`robot.targets`/`robot.priority` from this
`Robots` snapshot (built at `:1377` / baked into `predicted_robots` at `:3443` before
`async...launch`). **`goal_locations` is swapped in but read by nobody on the flagship solve
path** (only diagnostics `:2542` and the non-flagship CausalPIBT/TFOG path). The swap-in of
`cache.goal_locations` is effectively vestigial for EPIBTX (the `:3394` comment that
"fill_robots_from_roll reads … goal_locations" is stale — the code doesn't; worth a one-line
comment fix, per "code is truth").

**Conclusion:** correcting `env->task_pool[tid].idx_next_loc` is **necessary AND sufficient**. We do
NOT need to rebuild `env->goal_locations[a]` — that would be dead work for the flagship. (If a future
run uses CausalPIBT/TFOG in STEP, `goal_locations` would matter, but that is out of scope and not the
flagship; note it as an open item, don't gold-plate.)

---

## 2. Injection point(s) + shared-helper design

Both sites are byte-identical in their swap → one **shared free helper** in the anonymous namespace
of `executor_dispatch.cpp` (defined before `:1281` so both call sites see it), called from both.
The gate lives INSIDE the helper (call sites stay clean).

```cpp
// executor_dispatch.cpp, anonymous namespace (before next_command_micro_planner)
//
// Phase 3 (task 59): before fill_robots_from_roll, correct the stale swapped-in
// idx_next_loc up to World's fresh crossed waypoint index so the planner targets the
// not-yet-visited waypoint (dropoff), not the already-visited pickup. Mutation is on
// the by-value cache-copy swapped into env->task_pool (EnvTaskRestorer restores after).
void inject_fresh_task_idx_from_world(SharedEnvironment *env) {
    if (!straple::get_config().planner.fresh_goals) {
        return;                                 // default-off → byte-identical no-op
    }
    const straple::bridge::detail::WorldCommitView commit =
            straple::bridge::detail::world_commit_view();
    const int agent_count = env->num_of_agents;
    for (int agent = 0; agent < agent_count
            && agent < static_cast<int>(env->curr_task_schedule.size())
            && agent < static_cast<int>(commit.bound_task_id.size())
            && agent < static_cast<int>(commit.crossed_idx.size()); agent++) {
        const int task_id = env->curr_task_schedule[agent];
        if (task_id < 0) {
            continue;                           // unassigned
        }
        if (commit.bound_task_id[agent] != task_id) {
            continue;                           // World bound to another task (gen skew) → don't touch
        }
        const int crossed = commit.crossed_idx[agent];
        if (crossed < 1) {
            continue;                           // not hard-committed (pickup not crossed)
        }
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end()) {
            continue;                           // task not in snapshot pool
        }
        const int waypoint_count = static_cast<int>(task_it->second.locations.size());
        if (crossed >= waypoint_count) {
            continue;                           // DONE → leave to next official gate (Phase 3 scheduler half)
        }
        task_it->second.idx_next_loc = std::max(task_it->second.idx_next_loc, crossed);
    }
}
```

Call sites (cache mutex is already RELEASED at both — no lock nesting with `World::mutex_`):

- **Site 1** `next_command_micro_planner`: insert `inject_fresh_task_idx_from_world(env);` after the
  `EnvTaskRestorer restorer{...}` construction (`:1346`) and before `fill_robots_from_roll` (`:1377`).
  The cache-lock scope closed at `:1325`.
- **Site 2** `launch_async_step_solve_after_guard`: insert the same call after
  `EnvTaskRestorer restorer{...}` (`:3439`) and before `fill_robots_from_roll` (`:3443`). Cache-lock
  scope closed at `:3418`.

Both sites already early-return when `!cache_was_valid`, so the helper always runs on a valid
swapped-in pool.

### Note: the helper body == Phase 2's inline loop (`:3745-3773`) minus the flag

They differ only in the gate (`scheduler.continuous_hard_commit` vs `planner.fresh_goals`). Two
options:
- **(A) minimal diff (recommended for the Phase-3 PR):** standalone `inject_fresh_task_idx_from_world`
  as above; leave Phase 2's committed block untouched. One small body duplication, zero risk to Phase 2.
- **(B) DRY cleanup:** extract an ungated core `correct_task_pool_idx_from_world(env)` (the loop) and
  have Phase 2 (`if (continuous_hard_commit)`) and Phase 3 (`if (fresh_goals)`) both call it. Cleaner,
  but edits Phase 2's committed code path — do it as a separate follow-up so the A/B stays isolated.

Recommend shipping (A), noting (B) as a follow-up refactor.

---

## 3. The correction + edge cases

Effect chain (verified): corrected `idx_next_loc = crossed >= 1` on the swapped-in pool →
`fill_robots_from_roll` sets `robot.target = locations[crossed]+1` (dropoff, `:203-207`),
`robot.targets = locations[crossed..]` (remaining only, `:209-223`), `robot.task_opened = true`
(`:202`), `robot.priority` recomputed over the remaining suffix (`:225-237`). The EPIBTX solver plans
toward the fresh waypoint. After solve, `EnvTaskRestorer` restores the real `env->task_pool` (`:1340`/
`:3432`) — harness/executor state untouched.

| Case | Handling |
|---|---|
| `idx_next_loc` already `>= crossed` | `max()` keeps it → no-op (idempotent) |
| Agent unassigned (`curr_task_schedule[a] < 0`) | skipped |
| `tid` not in snapshot pool | skipped |
| World binding ≠ snapshot binding (cache-gen skew) | `bound_task_id[a] != tid` → skip (never mis-targets; at worst misses one correction, caught next tick) |
| `crossed < 1` (pickup not crossed) | skipped — planner keeps the stale idx (which is correct: agent hasn't reached pickup) |
| Single-waypoint task (`waypoint_count==1`) | crossing it → `crossed==1==waypoint_count` → `crossed>=waypoint_count` → skip (hard-commit≡DONE here). Also avoids `fill_robots_from_roll:193-199` treating `idx>=size` as idle-with-no-target |
| DONE (`crossed==waypoint_count`, multi-wp) | skipped — planner path has no `continuous_releases`; leaving stale idx keeps a valid (if stale) target until the next official gate re-plans. Bumping to `size` would blank the target (`:193-199`); safer to skip (matches Phase 2's "leave to Phase 3") |
| Target case (`1 <= crossed < waypoint_count`) | `idx_next_loc = crossed` → target = dropoff `locations[crossed]`; the fix |

**Value = the true fresh `crossed`, not a blunt `max(idx,1)`** — it also trims `robot.targets` to the
remaining suffix and recomputes `priority`. For a matched binding `crossed >= stale idx` always
(World seeds `last_idx_` from the same cache idx at bind — `world.cpp:83-91` — and advances
monotonically `:102`), so `max()` is defensive; the correction never lowers idx.

---

## 4. Flag + config dependency

New runtime field (default-off, reversible, no `-D` macro), mirroring how Phase 2's
`continuous_hard_commit` was added:

- **`config.hpp`** — add `bool fresh_goals;` to `struct PlannerConfig` (`:1643-1653`; place last,
  after `epibtx`). Set `.fresh_goals = false` in the `kDefaults` planner designated-init (`:3222+`,
  as the last member). (Any other `PlannerConfig` aggregate-init site must add it, or omitted trailing
  designated members value-init to `false` — safe either way.)
- **`config.cpp`** — parse next to the planner block (`:275-276`, or near `:432`):
  `cfg.planner.fresh_goals = parse_bool_env("LORR_PLANNER_FRESH_GOALS", cfg.planner.fresh_goals);`

**Dependency on `world.observe` (auto-enable, recommended).** The helper reads World; World is only
populated when `world.observe` is on (`Executor::next_command:4646`). If off, `world_commit_view()`
returns empty vectors → the `agent < commit.crossed_idx.size()` loop bound is 0 → helper does nothing.
Add, right after Phase 2's identical block (`config.cpp:726-728`):

```cpp
if (cfg.planner.fresh_goals) {
    cfg.world.observe = true;
}
```

One flag turns on both the substrate writer (cheap O(N)/tick) and the consumer. Off → `world.observe`
untouched (stays its own default false). (Conservative alternative: leave independent, document
"set `LORR_WORLD_OBSERVE=1` too" — usability only, not byte-identity.)

---

## 5. Byte-identity + reversibility proof

**Flag OFF (default) ⇒ byte-identical to current flagship:**
1. `fresh_goals=false` in `kDefaults`; `LORR_PLANNER_FRESH_GOALS` unset ⇒ stays false.
2. Auto-enable line guarded by `fresh_goals` ⇒ when false, `world.observe` untouched (default false).
3. `inject_fresh_task_idx_from_world` first statement is `if (!...fresh_goals) return;` ⇒ no read of
   World, no mutation ⇒ `env->task_pool` at `fill_robots_from_roll` identical to today ⇒ `Robots`
   identical ⇒ horizon/staged identical ⇒ full run byte-identical (both sites, all modes).
4. `world_commit_view()` is never called when off; the helper is reached via the flag ⇒ not a dead
   symbol (`refactoring_patterns §6`).
5. Adding a `bool` field + one designated initializer changes no existing field's value.

**Reversibility:** `LORR_PLANNER_FRESH_GOALS=0` (or unset) → off instantly. `LORR_WORLD_OBSERVE`
stays an independent substrate kill-switch. No persistent state, no `-D`, no unmodifiable-file edits
(all in `executor_dispatch.cpp`, `config.{hpp,cpp}`; `world.{hpp,cpp}` already provide
`world_commit_view()` from Phase 2 — no change needed there). `SharedEnvironment`/`Task` untouched;
mutation confined to the by-value swapped-in snapshot restored by `EnvTaskRestorer`.

---

## 6. Coherence: feeds BOTH STEP and LEAD_STEP; worker-view only

- STEP and LEAD_STEP share the SAME launch path (`launch_async_step_solve_after_guard`, site 2) — one
  injection covers both. SYNC_STEP/TICK/STEP-cold-start share site 1. So all planner modes are covered
  by the two call sites.
- The correction mutates only `env->task_pool` AFTER the cache-copy swap and BEFORE
  `fill_robots_from_roll`; `EnvTaskRestorer` (RAII) restores the real pool on scope exit (`:1339-1343`,
  `:3431-3435`). The cache itself is a `const&` copied into env (`:1323`/`:3416`), so it is never
  mutated. The async worker only ever sees the resulting `Robots` snapshot (fully autonomous, zero
  `env->` task reads) → the corrected idx is baked into `robot.target/targets/priority` and travels
  with the snapshot; the persistent env is pristine.

---

## 7. Risks

1. **[TOP] Pre-positioning pays off only if the agent's assignment is stable through the window.**
   todo/59:36-37 warns "pre-positioning WITHOUT hard-commit = amplified thrash": if the scheduler
   (30-tick-stale, reassign on) re-targets a mid-window agent, the planner's pre-positioning toward
   `locations[crossed]` is wasted / induces oscillation. Mitigant already in place: a hard-committed
   agent (crossed>=1) is force-pinned by the harness `validate_task_assignment` (this is exactly why
   Phase 2's scheduler-side pin was a "WALL" — the harness already protects it), so the eventual
   official assignment matches what we pre-positioned toward. Net: benefit is real ONLY where the gap
   occurs often enough to beat noise (fulfill 1-run ~1-3%). **Action:** A/B on fulfill-A/B with
   `LORR_PLANNER_FRESH_GOALS=1`, and check it does not regress by fighting reassign; report `finished`
   + `scheduler.reassign.*` (task 47 metrics), not just totals. Consider enabling with Phase 2
   (`continuous_hard_commit`) for a coherent scheduler+planner story.
2. **`robot.task_opened` flip false→true** is an intended behavior change (task now "opened"): it may
   shift solver priority/reservation for that agent beyond just the target cell. Semantically correct
   (the agent HAS crossed pickup), but it is a second-order effect to watch in the A/B, not only the
   target move.
3. **DONE agents keep a stale target** on the planner path (we skip `crossed>=waypoint_count`, and no
   `continuous_releases` exists here) until the next official gate. Pre-existing, not worsened; the
   Phase-3 scheduler half (todo/59:109) is where releases-to-planner belongs.
4. **Cache-generation skew** between World's binding (cache read at `:4647`) and the site's swapped-in
   cache: handled by the `bound_task_id[a]==tid` skip — never mis-targets, at worst misses one tick.
5. **Perf:** one `world_commit_view()` = O(N) copy of two int-vectors + an O(N) loop per solve —
   negligible beside the existing per-solve `env->task_pool = cache.task_pool` unordered_map deep-copy.
6. **Thread-safety:** single-writer (executor main thread writes World at `:4646`, earlier in the same
   `next_command`); `world_commit_view()` locks `mutex_` (uncontended); no nesting with
   `task_data_cache_mutex()` at either call site (released before). No race, no deadlock.

## 8. Change surface (all modifiable files)

- `solution/src/executor/executor_dispatch.cpp` — add `inject_fresh_task_idx_from_world` helper (anon
  ns, before `:1281`); one call at site 1 (`:1346→:1377`) and one at site 2 (`:3439→:3443`); optional
  comment fix at `:3394` ("reads goal_locations" is stale — it doesn't).
- `solution/src/utils/config.hpp` — `PlannerConfig::fresh_goals=false` (+ `kDefaults` initializer).
- `solution/src/utils/config.cpp` — env parse (`LORR_PLANNER_FRESH_GOALS`) + `world.observe`
  auto-enable.

No edits to `world.{hpp,cpp}` (Phase 2 already exposes `world_commit_view()`), `default_planner/*`,
`src/Executor.cpp`, `inc/SharedEnv.h`, `inc/Tasks.h`, `inc/States.h`, or any unmodifiable eval file.

## 9. Test plan

Flagship (PEPIBTX_LNS STEP + TOPK_HUNGARIAN_GREEDY BACKGROUND) with `LORR_PLANNER_FRESH_GOALS=1`
(auto-enables `world.observe`). fulfill-A/B `--parallel 2 --threads 16` (warehouse, long routes, the
30-tick-stale gap is largest) + a dense guard `--parallel 16 --threads 1` for no-regress; orz
`--parallel 1 --threads 30` if promising. Report `finished` + `scheduler.reassign.*` vs baseline;
max 2 runs + spread (fulfill 1-run ~1-3% noise). Optionally A/B the pair
`{fresh_goals, fresh_goals+continuous_hard_commit}` to see the coherent scheduler+planner effect.
