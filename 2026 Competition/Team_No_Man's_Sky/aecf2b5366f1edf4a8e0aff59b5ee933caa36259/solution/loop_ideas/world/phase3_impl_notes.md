# Phase 3 — fresh goals → planner: IMPLEMENTATION NOTES (2026-07-16)

> Status: **UNBUILT** — code written + self-reviewed only. Pending orchestrator's
> `run_remote.sh` compile-smoke + A/B. No local build/run (project rule).
> Contract: [`phase3_decision.md`](phase3_decision.md); design [`phase3_ideas_A.md`](phase3_ideas_A.md),
> masking caveat + ceiling metric [`phase3_ideas_B.md`](phase3_ideas_B.md).

## Files touched (all modifiable)

| File | What | Lines (post-edit) |
|---|---|---|
| `solution/src/bridge/world.hpp` | `WorldObserveMetrics::fresh_goal_idx_bumps` field; `World::add_fresh_goal_idx_bumps` method decl; `apply_world_fresh_idx` free-fn decl | 44; 83-86; 118-128 |
| `solution/src/bridge/world.cpp` | `#include <algorithm>`; `World::add_fresh_goal_idx_bumps` def; `apply_world_fresh_idx` def | 9; 152-155; 174-210 |
| `solution/src/executor/executor_dispatch.cpp` | Phase-2 DRY refactor (inline loop → helper); Phase-3 site 1; Phase-3 site 2 | 3757-3767; 1348-1355; 3450-3457 |
| `solution/src/utils/config.hpp` | `PlannerConfig::fresh_goals` field; `.fresh_goals = false` in `kDefaults.planner` | 1662; 3741 |
| `solution/src/utils/config.cpp` | parse `LORR_PLANNER_FRESH_GOALS`; extend `world.observe` post-parse dependency | 603; 728 |
| `src/motion_metrics.cpp` (repo-root) | drain `fresh_goal_idx_bumps` in `metrics.world` block | 1780 |

## 1. Shared helper (signature + body)

```cpp
// world.hpp (namespace straple::bridge::detail)
void apply_world_fresh_idx(SharedEnvironment &env);
```

Definition (`world.cpp:174-210`): reads `world_commit_view()` once; loops agents with the
**exact Phase-2 guard ladder** — bound `agent < num_of_agents && < curr_task_schedule.size()
&& < commit.bound_task_id.size() && < commit.crossed_idx.size()`; skip `task_id<0`, `bound_task_id
!= task_id`, `crossed<1`, `tid` not in `task_pool`, `crossed >= waypoint_count`; then
`idx_next_loc = std::max(previous_idx, crossed)`. A local `bumped` counter increments only on a
**real** raise (`idx_next_loc > previous_idx` = `crossed > stale idx`), and after the loop
`get_world().add_fresh_goal_idx_bumps(bumped)` accumulates it (under `mutex_`, mirroring the
existing `metrics_` counters). Index-cast style = `static_cast<size_t>(agent)` to follow
`world.cpp`'s file style (behavior identical to Phase-2's raw-`a` indexing — `agent` is always
`>=0` and `< size`).

Ceiling metric: `WorldObserveMetrics::fresh_goal_idx_bumps` (`long long`, world.hpp:44) →
`add_fresh_goal_idx_bumps` (world.cpp:152) → drained to `out.json["metrics"]["world"]
["fresh_goal_idx_bumps"]` (motion_metrics.cpp:1780, guarded by `observed_ticks>0` like the rest).

## 2. DRY refactor (Phase-2 byte-identity preserved)

`executor_dispatch.cpp` Phase-2 `continuous_hard_commit` block: the ~27-line inline loop is
replaced by `apply_world_fresh_idx(*env)`, **keeping the `if (get_config().scheduler.
continuous_hard_commit)` gate** and the explanatory comment (appended one line noting the
extraction). Behavior-identical when ON:
- Same loop, same guards, same mutation (`std::max(idx, crossed)`; `previous_idx` is captured
  from the same field with nothing mutating it in between → identical resulting value).
- The **only** added effect is the `fresh_goal_idx_bumps` metrics counter (observability, does
  NOT affect `task_pool` / simulation). Simulation is byte-identical; the new metric now also
  appears for Phase-2 runs (its own useful diagnostic).
- Same thread (executor main), same lock discipline: `world_commit_view()` and
  `add_fresh_goal_idx_bumps` are **two separate** (non-nested) `mutex_` lock cycles; no
  `task_data_cache_mutex` held at the site (released before). No deadlock (std::mutex is
  non-recursive → nesting would have been a bug; we don't nest).

## 3. Two planner injection sites (Phase-3)

Both AFTER the cache-swap + `EnvTaskRestorer restorer{...}` and BEFORE `fill_robots_from_roll`,
gated on the new flag:
```cpp
if (straple::get_config().planner.fresh_goals) {
    straple::bridge::detail::apply_world_fresh_idx(*env);
}
```
- **Site 1** `next_command_micro_planner` (SYNC_STEP / TICK / STEP cold-start), `executor_dispatch.cpp:1353-1355` (restorer @1345-1346, fill @ ~1386).
- **Site 2** `launch_async_step_solve_after_guard` (async STEP + LEAD_STEP), `executor_dispatch.cpp:3454-3456` (restorer @3437-3439, fill @ ~3462).

The corrected `idx_next_loc` is baked into `robot.target/targets/priority/task_opened` by
`fill_robots_from_roll` (bridge_state_convert.cpp:180-237, **not edited**); the async worker is
autonomous on the resulting `Robots` snapshot; `EnvTaskRestorer` restores the real `env->task_pool`
on scope exit → persistent env pristine, planner-view-only mutation.

## 4. Flag + dependency

- `config.hpp`: `bool fresh_goals;` last member of `PlannerConfig` (1662); `.fresh_goals = false`
  last designated-init member of `kDefaults.planner` (3741) — correct C++20 declaration order
  (type, mode, epibt, pepibtx_lns2, epibtx, **fresh_goals**). No other `PlannerConfig`
  positional/aggregate init exists (grep) → safe.
- `config.cpp`: parse `cfg.planner.fresh_goals = parse_bool_env("LORR_PLANNER_FRESH_GOALS", ...)`
  (603, right after `continuous_hard_commit`); dependency extended to
  `if (cfg.scheduler.continuous_hard_commit || cfg.planner.fresh_goals) { cfg.world.observe = true; }`
  (728).

## 5. Byte-identity argument (both flags OFF ⇒ byte-identical flagship)

1. `planner.fresh_goals=false` (kDefaults) + `LORR_PLANNER_FRESH_GOALS` unset ⇒ stays false;
   `scheduler.continuous_hard_commit=false` (unchanged).
2. Dependency `if (false || false)` ⇒ `world.observe` untouched (own default `false`).
3. `world.observe=false` ⇒ the writer `world_observe_tick` is gated OFF
   (executor_dispatch.cpp:4688) ⇒ `World` never initialized ⇒ `commit_view()` returns empty.
4. All three call sites gated (`if (fresh_goals)` × 2, `if (continuous_hard_commit)` × 1) ⇒
   `apply_world_fresh_idx` **never called** ⇒ zero `task_pool` mutation, zero `World` writes.
5. `metrics.world` block is guarded by `observed_ticks>0` (stays 0) ⇒ **no** new JSON key emitted
   ⇒ out.json identical.
6. New `bool`/`long long` fields only add default-initialized storage; change no existing value.
⇒ Full run byte-identical (all maps, all planner modes).

**Reversibility:** `LORR_PLANNER_FRESH_GOALS=0` (or unset) → off; `LORR_WORLD_OBSERVE` independent
substrate kill-switch. No `-D`, no persistent state, no unmodifiable-file edits.

## Top-3 self-flagged risks

1. **Payoff likely within fulfill 1-run noise (WALL-risk HIGH-MEDIUM).** `msepibtx.cpp:944-966`
   `concept_target` intra-horizon advance already routes the common "heading-to-pickup" case
   correctly, so the residual = only "already-crossed-pickup + stale snapshot" (~0.5-2%).
   **Mitigation baked in:** read `fresh_goal_idx_bumps` FIRST; if tiny → within-noise by
   construction (no 2nd run needed).
2. **`robot.task_opened` flips false→true** when idx bumped `>0` (bridge_state_convert.cpp:202) —
   an intended but second-order solver priority/reservation shift beyond the target cell.
   Semantically correct (agent HAS crossed pickup); watch in A/B, not just totals
   (`scheduler.reassign.*` for thrash).
3. **Phase-2 now emits an extra metric when `continuous_hard_commit` is ON** (the shared counter).
   Simulation is byte-identical, but any tooling that diffs `out.json["metrics"]["world"]` keys for
   Phase-2 runs will see the new `fresh_goal_idx_bumps` field. Observability-only; not a behavior
   regression.

## Proactive note (not edited — flagging per "code is truth")

`executor_dispatch.cpp:~3393-3401` comment claims `fill_robots_from_roll` "reads … goal_locations".
Per `phase3_ideas_A.md` §1 (grep-verified), `fill_robots_from_roll` (bridge_state_convert.cpp:159-241)
**never** reads `goal_locations` on the flagship path — the comment is stale. Left untouched to keep
the diff strictly on-contract; recommend a one-line comment fix in a follow-up.
