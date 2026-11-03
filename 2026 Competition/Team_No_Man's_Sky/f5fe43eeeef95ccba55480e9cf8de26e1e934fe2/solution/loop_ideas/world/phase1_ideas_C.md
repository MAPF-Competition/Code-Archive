# World — Phase 1 proposal (lens C: minimal reversible port, max reuse, future-fit)

> Task 59 Phase 1: bridge-singleton `World` + per-tick observer that OBSERVES agent+task
> state every tick and detects events (1st waypoint = hard-commit; last waypoint = done;
> delay bracket). OBSERVE-ONLY: zero behavior change, byte-identical when flag OFF,
> validation via out.json metrics. NO consumer wiring yet.

All file:line anchors below were opened and verified against the actual code (function
bodies, not comments) on 2026-07-16.

---

## Approach

**One sentence:** clone the *exact* shape of the already-shipped `ReassignThrashTracker`
(a per-tick, main-thread, `system_timestep`-gated counter tracker with a singleton
accessor and a `snapshot()` → out.json sink), promote its singleton into the bridge
namespace so scheduler/planner TUs can later read it, and drive it once per real tick from
`Executor::next_command` right next to the existing `step_delay_age` per-tick tracker.

### Why these two anchor sites are the right skeleton

1. **`Executor::next_command`** (`executor_dispatch.cpp:4598`) is the single per-tick entry
   point for *every* planner mode (it dispatches to STEP/SYNC_STEP/LEAD_STEP/TICK/DEFAULT
   below, at 4720-4757). It already hosts an **unconditional O(N) per-tick tracker** that is
   the precise template for World's observe step: the delay-age loop at
   `executor_dispatch.cpp:4627-4638` walks `env->system_states[i].delay.inDelay` and
   maintains `step_delay_age()` state. It runs after the `is_test_disabled` early-return
   (4603-4613) and the head-on-F guard (4618). This is where the World observer call goes —
   same file, same shape, same truth-source (`system_states`).

2. **`ReassignThrashTracker`** (`scheduler_dispatch.cpp:341-521`) is a battle-tested
   per-tick event tracker we copy structurally, not textually:
   - `observe(env)` gated once per real tick by `env->system_timestep`
     (`:348-356`: `if (now <= last_system_tick_) return;`) — no double count, single thread,
     no mutex on the hot path except the light aggregate lock.
   - baseline lazy-init on first call / agent-count change (`reset_baseline`, `:493-507`).
   - `snapshot()` returns a value copy under `mutex_` (`:460-463`) for post-run read.
   - singleton accessor `reassign_thrash_tracker()` (magic static, `:523-526`).
   - metrics struct lives in `scheduler_metrics.hpp` (`ReassignThrashMetrics`), read post-run
     by `active_reassign_thrash_metrics()` (`scheduler_dispatch.cpp:683`) and dumped to
     `out.json["metrics"]["scheduler"]["reassign"]` in `motion_metrics.cpp:1719-1760`.

   World Phase 1 is this exact machine with different fields and a bridge-scoped singleton.

### What the observer does each tick (when `world.observe` is ON)

Per agent `a` in `[0, num_of_agents)`:

- **position (truth):** `env->system_states[a].location` (constraint 2 — `system_states` is
  REAL, `curr_states` is PREDICTED). Never read `curr_states` here.
- **assignment + waypoints:** read from **`TaskDataCache`** under `task_data_cache_mutex()`
  — this is the *only* source of task data on the executor side (see Byte-identity /
  correctness note below: `sync_shared_env_executor()` syncs sim-state only). Mirror exactly
  what `next_command_step_planner` does at `executor_dispatch.cpp:3700-3712`:
  `cache.curr_task_schedule[a] → task_id`, `cache.task_pool.find(task_id) → ::Task` →
  `task.locations` (waypoint cells) + `task.idx_next_loc`.
- **event: hard-commit (1st waypoint).** Track per-agent max-reached-waypoint index. When the
  agent's real cell first equals `locations[0]` (the pickup / first waypoint) and it was not
  previously committed → emit `hard_commit`, set `hard_committed[a]=true`. This event is
  currently detected *nowhere* (ground truth `idx_next_loc`-increment happens inside
  unmodifiable `TaskManager.cpp`); the observer reconstructs it from position crossing.
- **event: done (last waypoint).** When real cell equals `locations.back()` → emit `done`.
  This reuses `continuous_releases`' predicate (`executor_dispatch.cpp:3726-3727`:
  `curr_states[a].location == locations.back()`), except (i) truth `system_states`,
  (ii) every tick not only boundary+worker_idle, (iii) counts an event instead of writing
  `curr_task_schedule[a]=-1` (observe-only — no mutation).
- **event: delay bracket.** From `env->system_states[a].delay.{minDelay,maxDelay}` +
  `in_delay` + `step_delay_age()[a]` (already computed 10 lines above at 4627-4638 — reuse
  it directly, do not recompute).

Counters accumulated into a `WorldObserveMetrics` struct: `observed_ticks`,
`hard_commit_total`, `done_total`, `delay_enter_total`, `agents_hard_committed`,
`max_delay_bracket`, etc. Optional per-tick series under `#ifdef LORR_STATS` (mirror
`ReassignThrashSeries`, `:414-427` — no memory growth in submission builds).

**Validation (Phase 1 acceptance):** `done_total` cross-checked against out.json
`numTaskFinished` (harness ground truth); `hard_commit_total` should track the number of
started tasks; the flagship metrics (`finished`, throughput) must be **byte-identical**
between flag-OFF and flag-ON runs (observe-only). Run threading per map size (memory
`feedback_threading_by_map_size`): dense p16×t1 → fulfill-A p2×t16 → orz p1×t30.

---

## Reuse map (existing piece → how reused)

| Existing piece (verified) | How Phase 1 reuses it |
|---|---|
| `ReassignThrashTracker` class shape — per-tick `observe()` gated by `system_timestep`, `reset_baseline`, `snapshot()`, magic-static accessor (`scheduler_dispatch.cpp:341-526`) | **Structural template** for `World`. Copy the skeleton (gate, baseline, snapshot, accessor); swap in World fields. Do not reinvent the gate/threading discipline. |
| `step_delay_age()` per-tick O(N) tracker in `Executor::next_command` (`executor_dispatch.cpp:4627-4638`) | **Sibling call site + delay data source.** Insert `World::observe_tick` immediately after this block; reuse `step_delay_age()[a]` for `delay_age` instead of recomputing. Same "unconditional-looking but observe-only" idiom. |
| `continuous_releases` last-waypoint predicate (`executor_dispatch.cpp:3716-3731`) | **Done-detection logic.** Reuse `curr_task_schedule[a] → task_pool.find → locations.back()` comparison, generalized to per-tick + `system_states` + event-count (no mutation). Phase 1 builds *on* it, Phase 2/3 will subsume the boundary-only version. |
| `TaskDataCache` + `get_task_data_cache()` / `task_data_cache_mutex()` (`shared_env_bridge_internal.hpp:49-58`, def `shared_env_bridge.cpp:85-93`) | **Assignment + waypoint source** (exec-side env has no task data). Also the **singleton precedent** World mirrors. Read under the same mutex, exactly as `next_command_step_planner:3700-3712`. |
| `is_taken ⇔ idx_next_loc>0` reassign-guard (`scheduler_dispatch.cpp:130-160` in `build_straple_task_pool`) | **Semantic reference for hard-commit.** `idx_next_loc>0` already means "past 1st waypoint → not reassignable". Phase 1's `hard_committed[a]` is the position-derived, per-tick-fresh mirror of this; Phase 2 consumer plugs `world.is_hard_committed(a)` right here. |
| `::Task` fields (`inc/Tasks.h`): `locations` (vector<int>), `idx_next_loc` (default 0), `is_finished() ⇔ idx_next_loc==locations.size()` | Field semantics for waypoint indexing / done. Read-only (unmodifiable file). |
| Waypoint traversal `curr_task_schedule[a] → task_pool → next waypoint + agent pos` (`shared_env_bridge.cpp:999-1044`, `sync_hm_targets`) | **Reference traversal** for the agent→task→waypoint walk (bounds checks, `idx_next_loc` range guards, LoRR→1-based only where needed). World uses raw 0-based cells. |
| `ReassignThrashMetrics` → `active_reassign_thrash_metrics()` → `out.json["metrics"]["scheduler"]["reassign"]` sink (`scheduler_metrics.hpp`, dump `motion_metrics.cpp:1719-1760`) | **Metrics-to-out.json sink template.** Add `WorldObserveMetrics` + `active_world_metrics()` + a sibling `metrics["world"]` block, copy-shaped from the reassign block. |
| `scheduler.continuous_releases` flag (field `config.hpp:2044`, default `false` at kDefaults `:3916`, env wiring `config.cpp:601` via `parse_bool_env`) | **Concrete default-off flag to mirror** for `world.observe` (see Flag name). |

**Reuse-vs-new split:** ~80% reuse. *New* = only (a) the `World` struct + its per-agent
progress state and event predicates (position-crossing for hard-commit is genuinely new —
detected nowhere today), (b) one config sub-struct + env line, (c) one guarded call site,
(d) one out.json dump block. Everything else is an established pattern copied structurally.

---

## Byte-identity proof (flagship stays byte-identical when `world.observe == false`)

1. **No code path entered.** The only executor-side insertion is a single guarded call:
   ```
   if (straple::get_config().world.observe) {
       straple::bridge::detail::get_world().observe_tick(env);
   }
   ```
   With the flag `false`, the branch is not taken → `observe_tick` is never called → no
   read of `system_states`/`TaskDataCache`, no allocation, no `World` singleton
   construction (magic static constructs on first *call*, not at load).
2. **No allocation, no ordering change.** The guard adds one predicted-false branch on a
   `const bool` config read (already hot — `get_config()` is called all over
   `next_command`). No container is sized, no mutex is locked, no `env` field is read or
   written when off. The delay-age tracker above it and `runBackend` below it are untouched.
3. **No shared-state mutation ever (even when ON).** `observe_tick` is *observe-only*: it
   reads `system_states` (truth) and `TaskDataCache` (under its existing mutex) and writes
   only into the `World` singleton's own counters. It never writes `env->curr_task_schedule`,
   `env->task_pool`, `staged_actions`, or any field the Simulator/planner/scheduler consume.
   Contrast `continuous_releases`, which *does* mutate `curr_task_schedule[a]=-1` — World
   deliberately does not.
4. **Config struct growth is inert.** Adding `WorldConfig world;` to `Config`
   (`config.hpp:3060-3077`) and `.world = {.observe = false}` to `kDefaults` adds a
   default-`false` field read only under the guard. No existing field's value, order, or
   read changes. (C++ designated-initializer order: declare `world` and initialize it in the
   matching position — declaration-order must equal init-order.)
5. **Sink is post-run + gated.** The `motion_metrics.cpp` dump reads `active_world_metrics()`
   and only emits `metrics["world"]` when `observed_ticks > 0` (mirror `:1721`). With flag
   off, `observed_ticks == 0` → no JSON key added → out.json structurally identical for the
   simulation-driving fields. (Adding a key to the metrics object does not affect the
   simulation; `finished`/throughput are computed by the unmodifiable harness.)

**Correctness note grounding the design (code, not comment):** `sync_shared_env_executor()`
(`src/CompetitionSystem.cpp:67-69`) calls **only** `simulator.sync_shared_env(exec_env)` —
NOT `task_manager.sync_shared_env`. So the exec-side `env` carries fresh `system_states` but
no fresh task assignment/pool. That is exactly why `TaskDataCache` exists and why the World
observer must source assignment+waypoints from it (30-tick-stale assignment is acceptable for
observe-only; Phase 3 is where the fresh channel replaces that read).

---

## Future-fit read-side API (Phases 2-5 plug in without rework)

The World singleton lives in the **bridge namespace** (`straple::bridge::detail`), declared so
the executor writer TU *and* the scheduler/planner reader TUs all link one instance — same
cross-TU pattern as `get_task_data_cache()`. Read side is a small, stable set of `const`
accessors that never change signature across phases; later phases only *add* accessors and
flip a `world.*` sub-flag.

```cpp
// src/bridge/world.hpp  (new)
namespace straple::bridge::detail {

struct World {
    // ---- writer (executor, per real tick) ----
    void observe_tick(const SharedEnvironment *env);   // Phase 1 (observe-only)

    // ---- read side: STABLE across phases; add-only ----
    [[nodiscard]] bool     valid() const;
    [[nodiscard]] int      num_agents() const;
    [[nodiscard]] int      observed_tick() const;                 // last system_timestep seen

    // Phase 2 consumer (scheduler skip reassign/steal of committed):
    [[nodiscard]] bool     is_hard_committed(int agent) const;

    // Phase 3 consumer (fresh task channel; superset of TaskDataCache per-agent view):
    [[nodiscard]] int      task_of(int agent) const;              // -1 if none
    [[nodiscard]] int      next_waypoint_index(int agent) const;  // progress-derived
    [[nodiscard]] bool     is_done(int agent) const;

    // Phase 4/5 consumer (predictor / LEAD_STEP):
    [[nodiscard]] bool     in_delay(int agent) const;
    [[nodiscard]] int      delay_age(int agent) const;
    [[nodiscard]] std::pair<int,int> delay_bracket(int agent) const; // {minDelay,maxDelay}

    // ---- validation sink ----
    [[nodiscard]] WorldObserveMetrics snapshot() const;
};

[[nodiscard]] World &get_world();   // magic static, mirrors get_task_data_cache()
}
```

**Why this seam survives Phase 3's teardown of the 30-tick cache.** Consumers read *World
accessors*, never `TaskDataCache` directly. In Phase 1 `World` internally *reads* the cache
to fill its per-agent view; in Phase 3 the internal fill switches to a fresh per-tick source
(our continuous scheduler's computed assignment + position-tracked `next_waypoint_index`)
**without changing a single consumer call site** — the read-side API is the abstraction
boundary. This is the design that avoids Phase-3 rework: put the cache dependency *inside*
`World::observe_tick`, expose only `World` getters outward.

**Where future consumers read World (concrete anchors, no wiring in Phase 1):**
- Phase 2: `build_straple_task_pool` / `prepare_robots_and_task_pool` where `is_taken` is
  decided (`scheduler_dispatch.cpp:130-160`) — gate `is_taken |= world.is_hard_committed(a)`.
- Phase 3: `next_command_micro_planner` swap-in of goals (`executor_dispatch.cpp:~3399`,
  `TaskDataCache` restore path) and `async_scheduler_submit_fresh` (`:3732`) — read
  `world.task_of / next_waypoint_index / is_done` instead of the cache.
- Phase 4/5: `predict_advance_one_tick` (`executor_dispatch.cpp:2945-3097`) — read
  `world.in_delay / delay_age / delay_bracket`.

Keeping the read side minimal (getters only, no exposed containers) means these consumers
compile against a frozen API from day one.

---

## Minimal file touch list (MODIFIABLE files only)

| File | Change | Modifiable? |
|---|---|---|
| `solution/src/bridge/world.hpp` **(new)** | `World` struct + per-agent state + `observe_tick` + read-side getters; `WorldObserveMetrics` struct; `World &get_world();` decl. | new, ours |
| `solution/src/bridge/world.cpp` **(new)** | `get_world()` magic-static def + `observe_tick` body (reads `system_states` + `TaskDataCache` under `task_data_cache_mutex()`) + `active_world_metrics()`. | new, ours |
| `solution/src/utils/config.hpp` | Add `struct WorldConfig { bool observe; /* Phase 2-5 add here */ };` + `WorldConfig world;` field in `Config` (`:3060`) + `.world = {.observe = false}` in `kDefaults` (near `:3916`). | yes |
| `solution/src/utils/config.cpp` | One env line: `cfg.world.observe = parse_bool_env("LORR_WORLD_OBSERVE", cfg.world.observe);` (next to `:600-601`). | yes |
| `solution/src/executor/executor_dispatch.cpp` | One guarded call in `Executor::next_command` after the delay-age block (`~:4638`): `if (get_config().world.observe) get_world().observe_tick(env);` + include `bridge/world.hpp`. | yes (our TU; **not** unmodifiable `src/Executor.cpp`) |
| `src/motion_metrics.cpp` | Add `metrics["world"]` dump block mirroring the reassign block (`:1719-1760`); include `bridge/world.hpp` / `scheduler_metrics.hpp`-style header. | yes (repo-root, **not** in Evaluation_Environment.md unmodifiable list) |
| `CMakeLists.txt` (repo root) | One line: `list(APPEND SOURCES ".../solution/src/bridge/world.cpp")` next to the bridge sources (`:257-260`). Explicit source list, no glob. | yes (ours) |
| `solution/readme/todo/59_world_unified_state_prediction.md` | Tick Phase 1 done + link this proposal (doc-in-step, refactoring_patterns §8). | yes |

No unmodifiable file is touched: `inc/*`, `src/Executor.cpp`, `src/Simulator.cpp`,
`src/CompetitionSystem.cpp`, `src/TaskManager.cpp`, `default_planner/*` all untouched
(verified against `Evaluation_Environment.md:13-27`).

---

## Flag name

**`world.observe`** (bool, default `false`), env override **`LORR_WORLD_OBSERVE`**.

- Mirrors the concrete existing default-off flag `scheduler.continuous_releases`
  (`config.hpp:2044` field, `config.hpp:3916` `= false` default, `config.cpp:601`
  `parse_bool_env("LORR_SCHEDULER_CONTINUOUS_RELEASES", ...)`).
- Housed in a new **`WorldConfig`** sub-struct (not a loose bool) so Phases 2-5 add
  `hard_commit_gate`, `fresh_channel`, `predict_unify`, `lead_step` toggles there without
  touching `SchedulerConfig`/`ExecutorConfig`. This matches the per-subsystem sub-struct
  layout of `Config` (`config.hpp:3061-3068`).
- Refactoring-patterns compliance: runtime config, **not** a new `-DLORR_*` macro (§3); no
  raw `cerr` (validation via `WorldObserveMetrics` → out.json, or `DEBUG_LOG` for ad-hoc,
  §1); no `#define` constants (§2).

---

## Risks

1. **Per-tick `task_data_cache_mutex()` lock (flag ON).** `observe_tick` locks the cache
   mutex every tick to read assignment/waypoints. The continuous block already does this
   (`:3700`), so the contention pattern is precedented, but on 10k-agent maps it's a hot
   lock. Mitigation: hold it only for the read (copy the small per-agent slice needed), or —
   if profiling shows cost — snapshot the cache once per tick outside the agent loop. Off →
   zero cost. Not a byte-identity risk (observe-only).
2. **Stale assignment in Phase 1.** `TaskDataCache` assignment is up to 30 ticks stale
   (constraint 3 ceiling). Hard-commit/done events keyed off a stale `curr_task_schedule[a]`
   can mis-attribute during the staleness window (agent finished a task the cache still shows
   assigned). For observe-only validation this shows up as event-count drift vs
   `numTaskFinished`; it is *expected* and is precisely what Phase 3 fixes. Document the
   expected drift so Phase 1 isn't mis-graded as a bug.
3. **Waypoint-crossing false positives.** Detecting "reached waypoint" by cell equality can
   fire if a different task shares a cell, or if an agent transits a waypoint cell for an
   unrelated task. Mitigation: only test the *assigned* task's `locations[k]` and advance a
   per-agent monotone index (never regress) — mirror `idx_next_loc` monotonicity. Edge cases
   to cover in review: empty `locations`, `idx_next_loc` already `== size()` (finished),
   single-waypoint tasks (`locations.size()==1` → pickup==dropoff → hard-commit and done same
   tick), agent count change mid-run (`reset_baseline` on size mismatch, as
   ReassignThrashTracker does at `:349`).
4. **exec_env task-field assumption.** Design relies on exec-side env lacking fresh task data
   (verified: `sync_shared_env_executor` syncs sim-state only). If a future harness change
   populated exec_env task fields, the observer would still be correct (cache is a superset
   source), but the "why we read the cache" rationale would shift — keep the read behind
   `World::observe_tick` so it's swappable.
5. **Threading confound in validation.** Byte-identity must be checked at a *fixed* `p×t`
   (memory `project_threading_plan_budget_throughput`: throughput moves ~5% via plan-budget
   with threading). Compare OFF vs ON at identical threading, real delay, 10k ticks.
