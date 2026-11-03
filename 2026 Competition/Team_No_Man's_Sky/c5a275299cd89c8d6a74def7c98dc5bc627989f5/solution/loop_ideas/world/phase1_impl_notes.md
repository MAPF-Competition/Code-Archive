# Phase 1 — World observe-only tracker: IMPLEMENTATION notes

Status: **UNBUILT** — written per `phase1_decision.md` + reviews 1/2/3, verified against
the actual code bodies, but NOT compiled (local builds forbidden; pending the
orchestrator's `run_remote.sh` compile-smoke). No claim that it compiles.

## Files changed (exact)

| # | File | What | Anchor / lines |
|---|---|---|---|
| 1 | `solution/src/bridge/world.hpp` **(new, 90 ln)** | `WorldObserveMetrics`, `struct World`, `get_world()`, `world_observe_tick()`, `active_world_metrics()`, kind consts. Namespace `straple::bridge::detail`. | — |
| 2 | `solution/src/bridge/world.cpp` **(new, 153 ln)** | `World::observe_tick/snapshot/reset_baseline/push_event`, `get_world()` magic-static, `world_observe_tick`, `active_world_metrics`. | — |
| 3 | `CMakeLists.txt` | `list(APPEND SOURCES ".../bridge/world.cpp")` — bridge dir is explicit-listed, not globbed. | :261 (after `bridge_logging.cpp`) |
| 4 | `solution/src/utils/config.hpp` | `struct WorldConfig { bool observe = false; };`; `WorldConfig world;` in `Config` (after `tests`); `.world = { .observe = false }` in `kDefaults` (after `.tests`, before `.track`). | :2638, :3077, :4183 |
| 5 | `solution/src/utils/config.cpp` | `cfg.world.observe = parse_bool_env("LORR_WORLD_OBSERVE", cfg.world.observe);` | :719 |
| 6 | `solution/src/executor/executor_dispatch.cpp` | `#include <bridge/world.hpp>`; guarded observe call after the delay-age loop, before heatmap/`runBackend`. | :21, :4646-4648 |
| 7 | `src/motion_metrics.cpp` | `#include <bridge/world.hpp>`; `metrics["world"]` drain mirroring the reassign block. | :11, :1770-1801 |

No unmodifiable file touched (`inc/*`, `src/Executor.cpp`, `src/Simulator.cpp`,
`src/CompetitionSystem.cpp`, `src/TaskManager.cpp`, `src/Entry.cpp`, `default_planner/*`
untouched; `src/motion_metrics.cpp` and the `Executor::next_command` **body** are modifiable).

## World struct (as shipped)

```cpp
namespace straple::bridge::detail {
inline constexpr int kWorldEventHardCommit = 1;   // 0->1 first waypoint
inline constexpr int kWorldEventDone       = 2;   // idx==size last waypoint

struct WorldObserveMetrics {
    long long observed_ticks = 0, hard_commit_total = 0, done_total = 0,
              agents_in_delay_ticks = 0;
    int max_delay_bracket = 0, max_delay_age = 0;
    std::vector<int> event_tick, event_agent, event_task_id, event_seq, event_kind; // SoA, LORR_STATS-only
};

struct World {
    void observe_tick(const SharedEnvironment &env, const std::vector<int> &delay_age);
    [[nodiscard]] WorldObserveMetrics snapshot();
private:
    void reset_baseline(int agent_count, int now);
    void push_event(int tick, int agent, int task_id, int seq, int kind);
    std::mutex mutex_;
    WorldObserveMetrics metrics_;
    std::vector<int>  bound_task_id_;        // per-agent bound task (rebind on id change)
    std::vector<int>  last_idx_;             // per-agent monotone next-waypoint idx (per binding)
    std::vector<char> hard_commit_emitted_;  // per-agent, once per binding
    std::vector<char> done_emitted_;         // per-agent, once per binding
    int  last_system_tick_ = -1;
    bool initialized_ = false;
};
World &get_world();                                                   // magic-static
void world_observe_tick(const SharedEnvironment &, const std::vector<int> &);
WorldObserveMetrics active_world_metrics();                           // -> get_world().snapshot()
}
```

**Per-agent, not per-task** (per the reconciled decision): exactly the 4 fixed-N vectors
`{ bound_task_id, last_idx, hard_commit_emitted, done_emitted }`, `.assign()`-sized once in
`reset_baseline` (agent count is fixed per run) → zero per-tick heap alloc for state. Task
`locations` are read **transiently** from `TaskDataCache` under lock (no persistent per-task
map → no RAM growth, review 3's concern about idea A avoided).

## Detection (replays `TaskManager.cpp:137-155`, verified verbatim)

Per real tick (gated), per agent `a`, under `task_data_cache_mutex()`:
- `tid = cache.curr_task_schedule[a]`; `tid<0` → clear binding, skip.
- `find(tid)==end` (erased task in the stale window) → skip (keep binding, no re-emit).
- On `tid != bound_task_id_[a]` **rebind**: seed `last_idx = clamp(cache.task_pool[tid].idx_next_loc, 0, size)`; `hard_commit_emitted = (seed>=1)`, `done_emitted = (seed>=size)`.
- **Single `if`** (never `while`): `k=last_idx; if (k<size && system_states[a].location == locations[k]) { last_idx=k+1; ... }` — one waypoint/agent/tick, exactly matching the harness's single `if` + one `idx_next_loc += 1` (so duplicate consecutive locs `[A,A,B]` are consumed one-per-tick, not double-counted).
- Hard-commit on `k==0` (0->1), done on `k+1==size`; **independent `if`s** (single-waypoint task fires both). Post-increment `seq = k+1` matches harness `events` seq.
- Delay side-data (excluded from the event path): `agents_in_delay_ticks`, `max_delay_bracket` (from `State.delay.{inDelay,maxDelay}`), `max_delay_age` (from the passed `delay_age`).

The duplicate-DONE breaking input (review 1) is structurally killed: monotone `last_idx` +
per-binding `done_emitted` + no rebind while `tid` unchanged; task_ids are never reused
(`TaskManager::reveal_tasks` `task_id++`), so a finished id can't return.

## Hook + delay-age symbol

`executor_dispatch.cpp` `Executor::next_command` body, **right after** the delay-age `for`
loop (:4634-4638), **before** `collect_movement_heatmap_from_execution` / `runBackend`:

```cpp
if (env != nullptr && straple::get_config().world.observe) {
    straple::bridge::detail::world_observe_tick(*env, step_delay_age());
}
```

- Delay-age symbol passed: **`step_delay_age()`** — the file-local free function
  (`executor_dispatch.cpp:2893`, `std::vector<int>&`), the SAME static the sibling loop just
  refreshed at :4628-4638. Passed by-param (binds to `const std::vector<int>&`), NOT
  re-declared cross-TU from `world.cpp` (review 2's linkage fix).
- Mode-agnostic seam (SYNC_STEP/STEP/LEAD_STEP/BACKGROUND) — above the `runBackend` dispatch.
- `system_timestep` idempotency gate lives inside `observe_tick` (`if (now <= last_system_tick_) return;`, mirrors `ReassignThrashTracker:353`) — safe against the `:557` heatmap re-entry.

## Byte-identity when OFF

`world.observe` default **false** (kDefaults + WorldConfig member init). Gate
`env != nullptr && get_config().world.observe` short-circuits: no call, `get_world()`
function-local-static never constructed, no alloc, no `system_states`/cache read, no
ordering change, `metrics["world"]` absent (drain guard `observed_ticks>0`). The only added
work is reading one already-hot `const bool` — no effect on any agent action → identical
simulation output. Observe-only even when ON: writes only its private singleton, never
`env`/`staged_actions`/`agent_command`/schedule.

## metrics["world"] JSON shape (out.json → CSV/offline diff)

Emitted by `append_motion_metrics` (`driver.cpp:330`, before `_exit(0)`), only under
`-DLORR_STATS` (whole drain is), and only if `observed_ticks>0`:

```
metrics.world = {
  observed_ticks, hard_commit_total, done_total,
  agents_in_delay_ticks, max_delay_bracket, max_delay_age,
  events: {                    // present only if LORR_STATS pushed events (SoA)
    tick:[], agent:[], task_id:[], seq:[], kind:[]   // kind 1=hard_commit, 2=done
  }
}
```

Offline validation (Phase-1 acceptance, done outside this change): join
`metrics.world.events` vs harness `js["events"]` (`CompetitionSystem.cpp:409-423`,
`[timestep,agent,task_id,seq]`) on `(agent, task_id, seq)`. Expect: FP==0,
`done_total ≈ numTaskFinished`, `hard_commit_total ≈ #(seq==1)`, timestamp offset 0, bounded
FN = terminal-tick + 30-tick assignment-staleness residual (acknowledged, not a bug).

## Assumptions / compile-risks to double-check on the smoke (ranked)

1. **Namespace `straple::bridge::detail` (NOT `straple::bridge`).** The orchestrator summary
   wrote `straple::bridge::world_observe_tick`; I put the whole subsystem in
   `...::detail` to match its siblings — `TaskDataCache`/`get_task_data_cache()`/
   `task_data_cache_mutex()` and `active_reassign_thrash_metrics()` all live in
   `straple::bridge::detail`, and `motion_metrics.cpp` already calls the latter fully-qualified
   as `straple::bridge::detail::…`. Review 2's file-touch (line 161) also uses `…::detail`.
   Call sites updated to `straple::bridge::detail::world_observe_tick` /
   `…::active_world_metrics`. **Confirm this is the intended namespace.**
2. **`kDefaults` designated-init order.** Added `WorldConfig world;` between `tests` and
   `track` in `Config` (`:3077`) and `.world = {…}` between `.tests` and `.track` in
   `kDefaults` (`:4183`). C++20 requires designated initializers in declaration order — verify
   nothing reorders. `WorldConfig{ bool observe = false; }` is a constexpr aggregate (C++20
   allows default member initializers in aggregates), so `constexpr kDefaults` stays constexpr.
3. **Includes resolve.** `#include <bridge/world.hpp>` added to
   `executor_dispatch.cpp` (:21, next to `<bridge/shared_env_bridge_internal.hpp>`) and
   `src/motion_metrics.cpp` (:11, next to `<scheduler/scheduler_metrics.hpp>`) — both already
   use the `solution/src`-rooted angle-include convention. `world.cpp` includes
   `"SharedEnv.h"`/`"States.h"`/`"Tasks.h"` + `<bridge/shared_env_bridge_internal.hpp>`
   (mirrors `shared_env_bridge.cpp`).
4. **Lock nesting `World::mutex_ ⊃ task_data_cache_mutex()`.** The only lock order in the
   project (no code takes `World::mutex_` under the cache mutex) → no cycle → no new deadlock.
   Verified holders: writer `planner_dispatch.cpp:1648`, readers `executor_dispatch.cpp:1313/3406/3700` — none call World. `reset_baseline` and the main `mutex_` lock are mutually-exclusive code paths (no recursive lock).
5. **`char` vectors assigned `0/1`** (`hard_commit_emitted_[a] = seed>=1 ? 1 : 0`) — same
   pattern as `ReassignThrashTracker`'s `std::vector<char> ever_thrashed_`.

## Deliberate simplicity choices (flag for reviewer, non-blocking)

- The O(N) agent loop (incl. the delay side-data reads that don't need the cache) runs entirely
  under `task_data_cache_mutex()`. Kept single-loop for cache locality; the continuous block
  already holds this mutex per tick for a full `task_pool` deep-copy (far heavier), so a
  read-only O(N) pass is comparable. A future tightening could hoist the delay reads out of the
  cache lock or snapshot-then-loop-outside (review 3's suggestion) if contention shows up.
- `hard_commit_emitted_`/`done_emitted_` are belt-and-suspenders alongside the structural
  guards (`k==0`, `k<size`); kept because the decision doc lists them as 2 of the 4 per-agent
  vectors and they make the once-per-binding semantics explicit.
```
