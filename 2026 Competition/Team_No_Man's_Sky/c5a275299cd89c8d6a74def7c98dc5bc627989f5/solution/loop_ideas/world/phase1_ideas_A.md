# World Phase 1 — data model, singleton placement & per-tick hook (proposal A)

Lens: data model / singleton placement / per-tick observe seam. Scope = master
plan [59](../../readme/todo/59_world_unified_state_prediction.md) **Phase 1 only**:
observe-only World tracker + validation metrics. **No consumer wiring** (scheduler /
planner hookups are Phases 2–3). Every claim below verified against code (file:line).

---

## Approach

Introduce a **bridge-singleton `World`** (per-agent + per-task tracking arrays)
updated **every tick** from real positions, plus a lightweight **validation
aggregate** that compares World's detected events to ground truth and is
serialized to `out.json["metrics"]["world"]`.

Two independent, existing precedents are mirrored exactly (verified):

1. **Singleton = `TaskDataCache`** (`shared_env_bridge_internal.hpp:49-58` struct +
   decl; `shared_env_bridge.cpp:85-93` function-local-`static` definition + mutex).
   World gets the same shape: struct in the internal header (readable by
   executor/scheduler/planner bridge TUs), accessor defined in the already-compiled
   `shared_env_bridge.cpp`. **No new .cpp, no CMakeLists edit** (bridge sources are
   *explicitly* listed at `CMakeLists.txt:257-260`, so a *new* bridge file would need
   registration — reusing `shared_env_bridge.cpp` avoids that).

2. **Validation metrics = `executor_series.hpp`** (header-only, function-local-static
   sink, `LORR_STATS`-gated, drained in `src/motion_metrics.cpp:1614-1642` into
   `metrics["executor"]`). World gets a twin header `world_series.hpp`; `motion_metrics.cpp`
   already includes such headers and reads their singletons (executor 1615, scheduler
   1521, environment 1651). Header-only ⇒ **no CMakeLists edit**.

**Byte-identity when OFF is structural, not incidental:** the per-tick update only
*reads* `env` and *writes a private singleton*; it never touches `agent_command`,
`staged_actions`, `env`, or any planner/scheduler input. So the simulation cannot
diverge even if the flag were on. The flag exists to (a) keep per-tick CPU at zero in
the flagship submission and (b) make Phase 1 trivially reversible. Metrics are
additionally behind `-DLORR_STATS` (already OFF in `submission/compile.sh` per
`executor_series.hpp:8-9`), so the flagship binary compiles them out entirely.

### Data-source reality (verified — drives the whole design)

- **Positions are fresh every tick, task-data is not.** On the executor side, `env`
  is `exec_env`; `simulator.sync_shared_env` fills **only sim-state** into it, while
  `task_manager.sync_shared_env` writes task-data (`task_pool` / `curr_task_schedule`
  / `goal_locations`) **only into the planner-side env**
  (`shared_env_bridge_internal.hpp:40-48`). This is *why* `TaskDataCache` exists and
  why the continuous block swaps it in (`executor_dispatch.cpp:3703-3711` saves+overwrites
  `env->curr_task_schedule`/`task_pool` from the cache). ⇒ **World's position truth =
  `env->system_states` (fresh); World's task truth (assignment + waypoint locations) =
  `TaskDataCache` (refreshed once per plan cycle in `plan_paths_impl`, ~30 ticks on
  fulfill-C).**
- **Ground-truth waypoint events** are produced by unmodifiable
  `TaskManager::check_finished_tasks` (`src/TaskManager.cpp:131-160`): for each agent
  `k`, when `states[k].location == ongoing_tasks[assign[k]]->get_next_loc()` it does
  `task->idx_next_loc += 1` (waypoint reached), and `if (is_finished()) t_completed=...`
  (done). **World applies the identical position-vs-waypoint rule** on the same
  `system_states`, so its detection matches TaskManager *by construction* — modulo
  assignment/location staleness from the cache. Phase-1 validation measures exactly
  that residual.
- `idx_next_loc > 0` already means "passed first waypoint ⇒ task not reassignable"
  (`TaskManager.cpp:46,54`; `scheduler_dispatch.cpp:68,130` `is_taken ⇔ idx_next_loc>0`).
  World's `hard_committed` reuses this exact semantics (Phase 2 consumer).

---

## Exact code changes (MODIFIABLE files only)

| # | File | Where | Change |
|---|------|-------|--------|
| 1 | `solution/src/bridge/shared_env_bridge_internal.hpp` | after `TaskDataCache` decls (after line 58) | add `struct World{...}`, `World &get_world_state()`, `std::mutex &world_state_mutex()`, and `void world_observe_tick(SharedEnvironment*)` declarations (namespace `straple::bridge::detail`) |
| 2 | `solution/src/bridge/shared_env_bridge.cpp` | after `task_data_cache_mutex()` (after line 93) | define `get_world_state()` + `world_state_mutex()` as function-local `static` (exact `TaskDataCache` mirror) |
| 3 | `solution/src/executor/world_series.hpp` | **new header-only file** (no CMake edit) | `struct WorldValidationAggregate`, `world_validation()` accessor, `world_validation_observe(...)` — mirror `executor_series.hpp:23-108`, all under `#ifdef LORR_STATS` |
| 4 | `solution/src/executor/executor_dispatch.cpp` | define `world_observe_tick` near `step_delay_age()` (~line 2893); **call it** inside `Executor::next_command` right after the delay-age block (~line 4638) | the per-tick observe seam (details below) |
| 5 | `solution/src/utils/config.hpp` | add `struct WorldConfig{ bool observe; };` near other sub-configs; add `WorldConfig world;` to `struct Config` (line 3060-3077); add `.world = { .observe = false }` to `kDefaults` (~line 3900) | flag field |
| 6 | `solution/src/utils/config.cpp` | after the scheduler continuous wiring (line 600-602) | `cfg.world.observe = parse_bool_env("LORR_WORLD_OBSERVE", cfg.world.observe);` (globbed via `SOLUTION_EPIBT_UTILS`, `CMakeLists.txt:212` — no CMake edit) |
| 7 | `src/motion_metrics.cpp` | add `#include <executor/world_series.hpp>` (near line 8); add a `metrics["world"]` block mirroring the executor block at 1614-1642 | drains World aggregate → `out.json["metrics"]["world"]` (repo-root `src/motion_metrics.cpp` is **not** in the unmodifiable list `Evaluation_Environment.md:13-37`; globbed via `src/*.cpp` `CMakeLists.txt:164`) |

No unmodifiable file is touched. `Executor::next_command`'s *body* lives in the
modifiable `executor_dispatch.cpp:4598` (only its declaration is in unmodifiable
`inc/Executor.h`) — we add statements inside the body, never change the signature or
add member fields.

---

## World struct definition (concrete C++ sketch)

Placed in `shared_env_bridge_internal.hpp`, namespace `straple::bridge::detail`,
right after `TaskDataCache`. Pure POD/vectors — no straple types, no heavy includes
(`::State`/`::Task`/`SharedEnvironment` already included there).

```cpp
struct World {
    // ---- per-agent (index = agent id), sized to num_of_agents ----
    struct Agent {
        int  pos            = -1;   // env->system_states[a].location (REAL)
        int  orientation    = -1;   // env->system_states[a].orientation
        int  task_id        = -1;   // TaskDataCache.curr_task_schedule[a] (cache-fresh)
        int  waypoint_idx   = 0;    // last waypoint World believes agent has passed
        bool hard_committed = false;// passed 1st waypoint (waypoint_idx > 0)
        bool in_delay       = false;// env->system_states[a].delay.inDelay
        int  delay_age      = 0;    // consecutive delay ticks (reuse step_delay_age())
        int  delay_min      = 0;    // env->system_states[a].delay.minDelay
        int  delay_max      = 0;    // env->system_states[a].delay.maxDelay
        int  counter        = 0;    // env->system_states[a].counter.count
    };
    std::vector<Agent> agents;

    // ---- per-task (task_pool mirror); state machine over ground-truth idx_next_loc ----
    enum class TaskState : uint8_t { Unassigned, Assigned, PickedUp /*hard*/, Done };
    struct TaskEntry {
        int                    task_id       = -1;
        std::vector<int>       locations;          // copied from cache task_pool (stable per assignment)
        int                    world_idx_next = 0; // World-tracked progress (advanced from positions)
        int                    agent_assigned = -1;
        TaskState              state = TaskState::Unassigned;
    };
    std::unordered_map<int, TaskEntry> tasks; // task_id -> entry

    int  num_of_agents  = 0;
    int  last_tick      = -1;
    bool valid          = false;
};

[[nodiscard]] World &get_world_state();     // shared_env_bridge.cpp, function-local static
[[nodiscard]] std::mutex &world_state_mutex();
void world_observe_tick(SharedEnvironment *env); // defined in executor_dispatch.cpp
```

`shared_env_bridge.cpp` (exact `TaskDataCache` mirror, after line 93):

```cpp
World &get_world_state() { static World w; return w; }
std::mutex &world_state_mutex() { static std::mutex m; return m; }
```

Validation aggregate — `world_series.hpp` (mirror of `ExecutorAggregateInfo` +
`executor_observe`, all `#ifdef LORR_STATS`):

```cpp
struct WorldValidationAggregate {
    long long ticks = 0;
    long long hard_commits_detected = 0;   // 0->1 transitions of waypoint_idx
    long long releases_detected     = 0;   // reached last waypoint (Done)
    long long delay_bracket_ticks   = 0;   // agent-ticks in_delay
    // ground-truth cross-check (evaluated at each cache refresh):
    long long idx_checks            = 0;   // (task, refresh) comparisons made
    long long idx_matches           = 0;   // World world_idx_next == cache idx_next_loc
    long long idx_ahead             = 0;   // World over-counted (false positive)
    long long idx_behind            = 0;   // World under-counted (false negative / lag)
    long long done_matches          = 0;   // World Done && cache is_finished
    long long done_mismatches       = 0;
};
```

---

## Per-tick hook (exact seam)

**Seam = `Executor::next_command` body, `executor_dispatch.cpp:4598`.** This is the
single per-tick entry for *all* modes (its own comment at :4616 — "next_command —
единая точка входа"; verified it dispatches STEP/SYNC_STEP/LEAD_STEP/TICK/DEFAULT via
the `runBackend` lambda at :4712-4818). It already runs an O(N) observe-only per-tick
loop over `env->system_states` — the **delay-age tracker at :4627-4638** — which is
the ideal sibling: same preconditions (`env != nullptr`, `system_states` populated,
reused static buffer via `step_delay_age()` `:2893`), zero behavior effect.

Insert the World update **immediately after the delay-age block (~line 4638)**:

```cpp
// (existing delay-age block ends ~4638)
if (env != nullptr && straple::get_config().world.observe) {
    straple::bridge::detail::world_observe_tick(env);   // O(N), observe-only
}
```

**Why NOT the continuous block** (`executor_dispatch.cpp:3691`): it lives inside
`next_command_step_planner`, reached only in STEP-family modes *and* gated on
`scheduler.continuous && mode==BACKGROUND && async_scheduler_worker_idle()` — so it
does **not** run every tick and is mode-specific. The seam must be the mode-agnostic
`Executor::next_command` body.

`world_observe_tick` (defined in `executor_dispatch.cpp`, which already has
`get_task_data_cache()` in scope — used at :3701):

```cpp
void world_observe_tick(SharedEnvironment *env) {
    const int n = env->num_of_agents;
    World &w = get_world_state();                       // single-writer: executor thread
    if (static_cast<int>(w.agents.size()) != n) {
        w.agents.assign(n, World::Agent{});            // one-time / resize only (no per-tick heap churn)
    }
    // Refresh cache-backed task view only when TaskDataCache advanced (avoid per-tick lock+copy):
    {
        std::lock_guard<std::mutex> g(task_data_cache_mutex());
        const TaskDataCache &c = get_task_data_cache();
        if (c.valid) {
            // (a) sync assignment agent->task from c.curr_task_schedule
            // (b) for newly-seen task_id: copy c.task_pool[tid].locations into w.tasks[tid]
            // (c) GROUND-TRUTH cross-check: compare w.tasks[tid].world_idx_next vs
            //     c.task_pool[tid].idx_next_loc  -> world_validation_observe(...)
        }
    }
    const auto &age = step_delay_age();                // reuse existing per-tick buffer
    for (int a = 0; a < n; ++a) {
        const State &s = env->system_states[a];
        World::Agent &wa = w.agents[a];
        wa.pos = s.location; wa.orientation = s.orientation;
        wa.in_delay = s.delay.inDelay; wa.delay_min = s.delay.minDelay;
        wa.delay_max = s.delay.maxDelay; wa.counter = s.counter.count;
        wa.delay_age = (a < (int)age.size()) ? age[a] : 0;
        const int tid = wa.task_id;
        auto it = (tid >= 0) ? w.tasks.find(tid) : w.tasks.end();
        if (it != w.tasks.end() && !it->second.locations.empty()) {
            TaskEntry &t = it->second;
            const int k = t.world_idx_next;            // next waypoint to reach
            if (k < (int)t.locations.size() && s.location == t.locations[k]) {
                t.world_idx_next = k + 1;              // SAME rule as TaskManager.cpp:137-140
                wa.waypoint_idx = t.world_idx_next;
                if (t.world_idx_next == 1 && !wa.hard_committed) {
                    wa.hard_committed = true; t.state = TaskState::PickedUp;
                    /* world_validation_observe: hard_commit++ */
                }
                if (t.world_idx_next == (int)t.locations.size()) {
                    t.state = TaskState::Done;
                    /* world_validation_observe: release++ */
                }
            }
        }
    }
    w.num_of_agents = n; w.last_tick = env->system_timestep; w.valid = true;
}
```

**Complexity: O(N) time per tick** (single pass over agents + O(1) map lookups),
**O(N + Σtask.locations) memory**, allocated once (buffers reused across ticks; only
`w.tasks` grows as new task_ids appear — bounded, and stable per assignment). The
cache lock is held for a short copy only when a task_id is first seen / at refresh.

---

## Flag name

- **Runtime flag (gates the per-tick work):** config field `world.observe` (bool,
  default `false`) — `WorldConfig` added to `Config` (`config.hpp:3060`), default in
  `kDefaults`, env override `LORR_WORLD_OBSERVE` wired in `config.cpp` next to the
  `LORR_SCHEDULER_CONTINUOUS` block (`config.cpp:600-602`). OFF ⇒ the seam is a single
  bool check, byte-identical to flagship.
- **Metrics gate:** `-DLORR_STATS` (already default-ON dev / OFF submission). World
  validation counters + `metrics["world"]` compile out with `LORR_STATS` off.
- (Low-friction alternative if a dedicated section is unwanted: add a single
  `bool world_observe` to `SchedulerConfig` next to `continuous` at `config.hpp:2036`
  — one struct field + one `kDefaults` line + one `config.cpp` line. A dedicated
  `WorldConfig` is recommended for forward-compat with Phases 2–5 knobs.)

---

## Risks

- **Races.** Single writer (executor main thread in `next_command`); Phase 1 has **no
  reader**, so `world_state_mutex()` is unused yet (added for Phase 2-3 scheduler-worker
  reads). The only shared read is `TaskDataCache` under its existing
  `task_data_cache_mutex()` — briefly held, low contention (also taken by the continuous
  block :3700 and `plan_paths_impl` writer). No new lock ordering.
- **Per-tick cost.** O(N) extra pass; on fulfill-A (~10k agents) this is comparable to
  the existing delay-age pass. Mitigated: reuse `step_delay_age()`, resize buffers
  once, lock cache only on refresh, and gate on `world.observe` (OFF in flagship ⇒ zero
  cost). Confirm no throughput dent on a dev run with the flag ON.
- **Byte-identity when OFF.** Guaranteed by construction (observe-only: reads `env`,
  writes private singleton, never mutates `agent_command`/`staged_actions`/`env`). The
  designated-initializer `kDefaults` must include `.world` or the build breaks — verify
  the initializer compiles.
- **Ground-truth honesty.** World's task view is cache-stale up to ~1 plan cycle
  (assignment + which task) — see Open questions. The idx-cross-check quantifies this;
  do **not** report World as "matching ground truth" without the residual.

---

## Open questions

1. **Fresh-enough ground truth on the executor side?** The only per-tick truth is
   `system_states` (positions); assignment/locations come from ~30-tick-stale
   `TaskDataCache`. Is per-refresh idx cross-check + event counts a strong enough Phase-1
   validation, or do we also want to snapshot `TaskDataCache.idx_next_loc` deltas each
   refresh to bound the false-negative window? (Proposed: report both matches and the
   `idx_behind` lag distribution.)
2. **Assignment source for `wa.task_id`.** Use `TaskDataCache.curr_task_schedule`
   (cache-fresh) vs. attempting a fresher inference. For observe-only Phase 1, cache is
   the honest choice; flag the staleness rather than paper over it.
3. **`world.observe` vs `LORR_STATS` coupling.** Phase 1 only *needs* World when
   validating (dev). Should the per-tick update itself also compile out under
   `!LORR_STATS` (stronger zero-overhead guarantee), or stay runtime-gated so Phases 2–3
   can consume it in a `LORR_STATS`-off submission? Recommendation: keep the *update*
   runtime-gated (`world.observe`), keep only the *metrics* under `LORR_STATS`.
4. **Delay bracket semantics.** Report `[minDelay, maxDelay]` + `delay_age` raw; the
   true remaining-delay distribution lives Simulator-side (`DelayGenerator`) and is not
   observable — validation should not claim exact remaining, only the bracket (aligns
   with master-plan note 59:82-84).
</content>
</invoke>
