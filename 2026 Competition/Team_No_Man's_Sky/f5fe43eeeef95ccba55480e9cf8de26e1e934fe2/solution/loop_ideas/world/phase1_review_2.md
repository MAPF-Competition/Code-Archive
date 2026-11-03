# World Phase 1 — Review #2 (lens: CLEANLINESS / REUSE / FUTURE-FIT)

Read-only design review of proposals A/B/C for Task 59 Phase 1 (observe-only `World`
bridge-singleton + per-tick tracker + validation metrics, byte-identical when
`world.observe` OFF). Every anchor below was opened and checked against the real code
(bodies, not comments) on 2026-07-16. Tensions owned: **T2 (singleton placement & file
layout)**, **reuse map**, **future-fit read-side API**.

---

## 0. Verification log (what I confirmed / refuted against code)

| Claim (from proposals) | Verdict | Evidence (file:line) |
|---|---|---|
| `TaskDataCache` = struct in internal header + magic-static def in bridge .cpp | **CONFIRMED** | struct `shared_env_bridge_internal.hpp:49-55`, accessors decl `:57-58`; def `shared_env_bridge.cpp:85-93` (`static TaskDataCache cache;` + `static std::mutex m;`) |
| Bridge sources are **explicitly listed, NOT globbed** (new bridge .cpp ⇒ CMake edit) | **CONFIRMED** | `CMakeLists.txt:257-260` explicit `list(APPEND SOURCES ".../bridge/*.cpp")`; the dir is not in any `file(GLOB ...)` |
| `src/motion_metrics.cpp` is globbed (no CMake edit to touch it) | **CONFIRMED** | `CMakeLists.txt:164` `file(GLOB SOURCES "src/*.cpp" ...)` |
| `config.cpp` is globbed via `SOLUTION_EPIBT_UTILS` (no CMake edit) | **CONFIRMED** | `CMakeLists.txt:212` glob of `solution/src/utils/*.cpp` |
| Executor `*.cpp` are explicitly listed (not globbed), gated on `_executor_h_marker` | **CONFIRMED** | `CMakeLists.txt:186-204` |
| `ReassignThrashTracker` = per-tick `system_timestep`-gated tracker w/ baseline, snapshot, magic-static accessor, LORR_STATS series | **CONFIRMED** | `scheduler_dispatch.cpp:341-526`: gate `:353` `if (now <= last_system_tick_) return;`, `reset_baseline` `:493-507`, `snapshot()` under `mutex_` `:460-463`, accessor `:523-526`, series `#ifdef LORR_STATS :414-427` |
| ReassignThrashTracker reads `env->curr_task_schedule`/`env->task_pool` **directly** (scheduler-side env HAS task data) | **CONFIRMED** | `:471-491` `committed_task`/`live_task` read `env->...`; header comment `:332` "живёт в schedule_impl … planner-track task_td" |
| Metrics struct in a **separate header** + thin **bridge-namespace accessor** + drained in motion_metrics | **CONFIRMED** | `ReassignThrashMetrics` accessor decl `scheduler_metrics.hpp:58,73`, def `scheduler_dispatch.cpp:683,687`, drain `motion_metrics.cpp:1719-1760` (`if rt.observed_ticks>0` → `metrics["scheduler"]["reassign"]`, series under LORR_STATS) |
| `executor_series.hpp` = header-only, function-local-static, LORR_STATS-gated sink, drained in motion_metrics | **CONFIRMED** | `executor_series.hpp:1-110`; drain `motion_metrics.cpp:1614-1642` (`if agg.calls>0` → `metrics["executor"][ns]` + `["active"]`) |
| A **second** header-only per-tick observe precedent exists (`environment_series.hpp`) | **CONFIRMED (new fact)** | `environment_series.hpp:98` `environment_observe_tick(const SharedEnvironment*)`; drain `motion_metrics.cpp:1650-1659` |
| `next_command` body @4598 is the mode-agnostic per-tick entry; sibling delay-age tracker @4627-4638 | **CONFIRMED** | `executor_dispatch.cpp:4598` body, delay-age loop `:4627-4638`, dispatch to `next_command_step_planner` `:4725/4745`, policy `:4817`, DEFAULT `:4906` |
| `step_delay_age()` reusable | **CONFIRMED, with linkage caveat** | `executor_dispatch.cpp:2893` — free function (external linkage) but **declared in no shared header** → a separate `world.cpp` cannot call it without forward-declaring an executor-internal symbol. In-file (`:3120,:4628`) it is used directly. |
| `continuous_releases` done-predicate = `location == locations.back()`, **mutates** `curr_task_schedule[a]=-1` | **CONFIRMED** | `executor_dispatch.cpp:3716-3731` (predicate `:3727`, mutation `:3728`); uses `curr_states` because it was overwritten with `system_states` at `:3705` |
| `is_taken ⇔ idx_next_loc>0` reassign guard (Phase-2 wiring point) | **CONFIRMED** | `scheduler_dispatch.cpp:68-69` (comment), `:130-132` (`if (lorr.idx_next_loc>0) st.is_taken=true;`) inside `build_straple_task_pool` `:74` |
| Flag idiom: field in `SchedulerConfig` + default in `kDefaults` + `parse_bool_env` in config.cpp | **CONFIRMED** | `config.hpp:2036/2044` fields, `:3915/3916` defaults, `config.cpp:600-601` env parse; `Config` sub-config aggregation `:3060-3077` |
| B: `next_command_step_planner` runs every tick | **PARTLY** | Function entry runs every call (`total_calls_in_run++` `:3673`), **but only in STEP-family modes** (dispatched `:4725/4745`); DEFAULT/TICK/policy dispatch elsewhere. So B's hook is flagship-only, not mode-agnostic. B flags this itself (Risk #3). |

Net: the load-bearing facts in all three proposals are accurate. Two consequential
findings the proposals under-weight: **(i)** the bridge dir is not globbed → C's new
`world.cpp` *requires* a CMake edit (non-optional; forgetting it = silently-not-compiled);
**(ii)** `step_delay_age()` has no shared declaration → C's `observe_tick`-in-`world.cpp`
cannot reuse it as-is (must be passed in). Both are resolvable; see synthesis.

---

## 1. Verdict per idea

### A — reuse-existing-TU, mode-agnostic hook. Cleanliness: GOOD, but smeared.
- **Strengths (verified):** mirrors the `TaskDataCache` precedent *exactly*; **zero CMake
  edits** (struct in `internal.hpp`, accessor in already-listed `shared_env_bridge.cpp`,
  metrics in header-only `world_series.hpp`, body in already-listed
  `executor_dispatch.cpp`). Hook site correct (mode-agnostic `next_command:4638`, next to
  the delay-age sibling). Byte-identity argument is structurally sound (observe-only:
  reads `env`+cache, writes private singleton). Correctly splits **runtime** gate
  (`world.observe`, for the update) from **compile** gate (`LORR_STATS`, for metrics) —
  its Open-Q #3 lands on the right answer.
- **Weakness (cleanliness):** World ends up **smeared across four locations** —
  struct in `internal.hpp`, accessor in `shared_env_bridge.cpp`, the *meat* (`observe_tick`)
  in `executor_dispatch.cpp`, metrics in `world_series.hpp`. `internal.hpp`'s stated charter
  (`:3-10`) is *"micro_planner v2 helpers"*; grafting a 5-phase subsystem struct there
  blurs that TU's purpose, and `shared_env_bridge.cpp` is already a core, large TU. For a
  one-shot helper this is fine; for a subsystem that grows across Phases 2-5 it fragments
  discovery.

### B — event-detection correctness. Cleanliness: WEAKEST sink, but BEST validation content.
- **Strengths (harvest these):** by far the strongest *correctness* analysis — the D1-D8
  divergence table, the **single-`if` (not `while`) one-waypoint-per-tick** rule mirroring
  `TaskManager.cpp:137-140`, the +1 systematic-lag prediction, and above all the
  **offline diff against the harness's own ground truth `js["events"]`** (verified present,
  `CompetitionSystem.cpp:405-423`). This is the right way to *prove* the tracker matches
  ground truth and should be adopted regardless of which file layout wins.
- **Weaknesses (cleanliness):** (1) **bespoke sidecar sink** `<LORR_OUT_JSON>.world.ndjson`
  with per-event `fflush` + a `benchmark.py` python join — this is a *second* output
  channel that diverges from the established out.json `metrics[...]` drain that
  executor/environment/reassign all use. More code, `_exit`-flush reasoning, and a new
  post-processing step. (2) **hook is STEP-family-only** (`next_command_step_planner:3659`)
  — narrower than A/C's mode-agnostic seam, so validation only covers the flagship path
  (B admits this). Recommendation: keep B's event-diff *idea*, but realize it on the
  existing metrics/series channel (aggregate counts always; per-event stream, if truly
  needed, under `LORR_STATS` like every other series), not a sidecar file.

### C — dedicated files, stable read-side API. Cleanliness/future-fit: BEST, two gaps.
- **Strengths (verified):** dedicated `bridge/world.{hpp,cpp}` is the most **cohesive** and
  self-documenting home for a named 5-phase subsystem; the **cache-dependency-inside-
  `observe_tick`, getters-only-outward** seam is exactly the abstraction boundary that lets
  Phase 3 swap the fill-source with zero consumer rework; the reuse map is the best
  articulated; correctly identifies ReassignThrashTracker as the structural skeleton and
  the `active_*_metrics()` accessor as the sink template.
- **Gaps to fix:** (1) **`step_delay_age()` linkage** — C puts `observe_tick` in `world.cpp`
  but that TU cannot see the executor-file-local `step_delay_age()` (`:2893`, no shared
  decl); C doesn't resolve this. Fix: pass it as a parameter at the call site (below).
  (2) **dead-symbol risk** — C's read-side API lists ~10 getters, but **Phase 1 has no
  consumer** for any of them → shipping them now violates refactoring_patterns §6 (unused
  symbols). Fix: capture the full per-agent *state* in Phase 1, but only *expose* the
  writer + metrics; freeze the getter signatures on paper and add each getter (a 1-line
  inline over pre-existing state) in the phase that first calls it. (3) the CMake edit is
  mandatory (C acknowledges) — not a blocker, but must mirror `:257-261` exactly.

---

## 2. T2 resolution — chosen file layout

**Decision: C's layout — a dedicated `solution/src/bridge/world.hpp` + `world.cpp`
pair — with A's verified constraints folded in.** Reasoning, ranked:

1. **Cohesion for a named, growing subsystem (decisive).** Task 59 frames `World` as *the*
   substrate for Phases 2-5 (scheduler fresh-channel, predictor unify, LEAD_STEP), with a
   read-side API that *widens* over phases. A subsystem like that wants one obvious home,
   not four fragments. A's plan spreads the struct/accessor/body/metrics across
   `internal.hpp` + `shared_env_bridge.cpp` + `executor_dispatch.cpp` + `world_series.hpp`;
   C keeps struct + API + body + metrics in `world.{hpp,cpp}`.
2. **Don't bloat a charter-scoped TU.** `shared_env_bridge_internal.hpp:3-10` explicitly
   scopes itself to micro_planner v2 helpers; `shared_env_bridge.cpp` is the bridge core.
   The `World` observe body is non-trivial (per-agent task binding + waypoint replay +
   event detection + cache read under mutex) — it does not belong grafted into either.
3. **The CMake cost is a known, low-risk one-liner.** The bridge dir being non-globbed
   (`:257-260`) makes A's "zero CMake" genuinely safer, but the mitigation is a single
   `list(APPEND SOURCES ".../world.cpp")` at `:261`, identical in shape to the four lines
   above it. Every bridge/scheduler/planner dispatch TU is registered exactly this way.
4. **Header-only (A's `world_series.hpp` style) is the wrong tool for `World`.** The
   header-only precedents (`executor_series.hpp`, `environment_series.hpp`) are *light
   metric sinks* (a few adds per tick). `World` is **stateful** (prev-tick per-agent
   progress, hard-commit flags, binding) — it matches the `ReassignThrashTracker` *class*
   shape (P2), whose implementation lives in a .cpp, not a header. Putting a non-trivial
   `observe_tick` in a header recompiles it into every includer for no benefit.

**Is `ReassignThrashTracker` the right skeleton to clone?** For the **skeleton — yes**
(per-tick `system_timestep` gate, `reset_baseline` on agent-count change, `snapshot()`
under mutex, magic-static accessor, metrics-struct-in-header + bridge-accessor + motion
drain, `LORR_STATS` series). For the **body — no**: it reads `env->curr_task_schedule`/
`task_pool` *directly* because it runs scheduler-side; `World` runs **executor-side** where
`env` carries no task data, so it must read `TaskDataCache` under `task_data_cache_mutex()`,
and its **waypoint-crossing hard-commit detection is genuinely new** (detected nowhere
today). So C's "~80% structural clone" is fair for the shape; budget the `observe_tick`
body and event logic as new (harden it with B's D1-D8 table).

---

## 3. Reuse map (piece → verdict + anchor)

| Existing piece | Verdict | How / why | Anchor |
|---|---|---|---|
| `ReassignThrashTracker` class shape | **ADAPT** | Clone gate/`reset_baseline`/`snapshot()`/accessor/metrics-drain discipline into `World`. Body differs (data source + new event detection). | `scheduler_dispatch.cpp:341-526` |
| `TaskDataCache` accessor + mutex | **REUSE AS-IS** | The *only* exec-side source of assignment+waypoints; read under its mutex. Also the singleton **precedent** `get_world()` mirrors. | `shared_env_bridge_internal.hpp:49-58`; `shared_env_bridge.cpp:85-93` |
| `continuous_releases` done-predicate | **ADAPT** | Reuse the `curr_task_schedule[a] → task_pool.find → locations.back()` walk; change truth to `system_states`, make per-tick, **count don't mutate**. | `executor_dispatch.cpp:3716-3731` |
| `is_taken ⇔ idx_next_loc>0` guard | **REUSE AS-IS (semantic)** | The definition of hard-commit; the Phase-2 plug-in point (`is_taken |= world.is_hard_committed(a)`). | `scheduler_dispatch.cpp:130-132` (cmt `68-69`) |
| `active_reassign_thrash_metrics()` accessor + out.json drain | **ADAPT** | Mirror as `active_world_metrics()` + a `metrics["world"]` block, `if observed_ticks>0`, series under `LORR_STATS`. | `scheduler_metrics.hpp:58`; `motion_metrics.cpp:1719-1760` |
| `executor_series.hpp` / `environment_series.hpp` LORR_STATS idiom | **ADAPT (gate only)** | Borrow the `#ifdef LORR_STATS` series gating + drain shape. **Skip** the header-only-ness (World is stateful → `.cpp`). | `executor_series.hpp:75-108`; `environment_series.hpp:98`; drain `motion_metrics.cpp:1614-1642` |
| `step_delay_age()` per-agent age tracker | **REUSE AS-IS (pass by param)** | Already fresh at the call site (updated `:4627-4638` before the World call). Pass `const std::vector<int>&` into `observe_tick`; do **not** recompute, do **not** forward-declare it from `world.cpp`. | `executor_dispatch.cpp:2893`, used `:4628` |
| `next_command` delay-age seam (call site) | **REUSE AS-IS (sibling)** | Insert the guarded `World` call immediately after the delay-age block (~`:4638`); mode-agnostic, same truth-source. | `executor_dispatch.cpp:4627-4638` |
| `scheduler.continuous_releases` flag wiring | **ADAPT** | Mirror field+default+env for `world.observe` via new `WorldConfig`. | `config.hpp:2044/3916`; `config.cpp:601` |
| harness ground-truth `js["events"]` (B's idea) | **REUSE AS-IS (validation)** | Offline diff of detected events vs GT to *prove* correctness; realize on the metrics/series channel, not a sidecar. | `CompetitionSystem.cpp:405-423` |
| bespoke NDJSON sidecar sink (B) | **SKIP** | Diverges from the repo out.json-metrics idiom; adds file IO + `_exit`-flush + python join. Use `metrics["world"]` instead. | — |
| header-only placement for `World` (A) | **SKIP** | Stateful tracker → `.cpp`, not header. | — |

---

## 4. Minimal file-touch list (modifiable files only)

| # | File | Change | Modifiable? |
|---|---|---|---|
| 1 | `solution/src/bridge/world.hpp` **(new)** | `struct World` (per-agent + per-task state), `observe_tick` decl, read-side getter decls (frozen signatures; see §5), `struct WorldObserveMetrics`, `World &get_world();`, `WorldObserveMetrics active_world_metrics();` — namespace `straple::bridge::detail`. | new, ours |
| 2 | `solution/src/bridge/world.cpp` **(new)** | `get_world()` magic-static def; `observe_tick` body (reads `system_states` truth + `TaskDataCache` under `task_data_cache_mutex()`; single-`if` waypoint replay; accumulate metrics); `active_world_metrics()`. Includes `shared_env_bridge_internal.hpp` for the cache. | new, ours |
| 3 | `CMakeLists.txt` | **One line** `list(APPEND SOURCES ".../solution/src/bridge/world.cpp")` at `:261` (bridge dir is NOT globbed — mandatory). | ours |
| 4 | `solution/src/utils/config.hpp` | `struct WorldConfig { bool observe; };` + `WorldConfig world;` in `Config` (after `tests`, `:3068`) + `.world = { .observe = false }` in `kDefaults` at the matching position (declaration-order == init-order). | ours |
| 5 | `solution/src/utils/config.cpp` | One env line after `:601`: `cfg.world.observe = parse_bool_env("LORR_WORLD_OBSERVE", cfg.world.observe);` (globbed, no CMake). | ours |
| 6 | `solution/src/executor/executor_dispatch.cpp` | `#include "bridge/world.hpp"` + one guarded call after the delay-age block (~`:4638`): `if (get_config().world.observe) { straple::bridge::detail::get_world().observe_tick(env, step_delay_age()); }`. | ours (body is modifiable; only `inc/Executor.h` decl is unmodifiable) |
| 7 | `src/motion_metrics.cpp` | `metrics["world"]` drain block mirroring `:1719-1760` (`if observed_ticks>0`); series under `LORR_STATS`. Globbed via `:164`. | yes (not in Evaluation_Environment.md unmodifiable list) |
| 8 | `solution/readme/todo/59_world_unified_state_prediction.md` | Tick Phase 1 done + link this review (refactoring_patterns §8). | ours |

Two new files (one .cpp ⇒ one CMake line). vs A's 1 new header / 0 CMake but 4-way smear.
No unmodifiable file touched (verified against `Evaluation_Environment.md` list:
`inc/*`, `src/Executor.cpp`, `src/Simulator.cpp`, `src/CompetitionSystem.cpp`,
`src/TaskManager.cpp`, `default_planner/*` all untouched; `src/motion_metrics.cpp` and the
`Executor::next_command` *body* in `executor_dispatch.cpp` are modifiable).

---

## 5. Stable future-fit read-side API (exact signatures)

Design principle that survives Phases 2-5: **the cache dependency lives *inside*
`observe_tick`; consumers only ever touch `World` getters.** Phase 1 captures the **full
per-agent state** so every future getter is a 1-line inline over data that already exists
— guaranteeing *no rewrite*, while (per §6) **Phase 1 implements only the writer + metrics
drain**; each getter is added, add-only, in the phase that first consumes it.

```cpp
// solution/src/bridge/world.hpp
namespace straple::bridge::detail {

struct WorldObserveMetrics {          // drained to out.json["metrics"]["world"]
    long long observed_ticks        = 0;
    long long hard_commit_total     = 0;   // detected 0->1 first-waypoint crossings
    long long done_total            = 0;   // detected last-waypoint reaches
    long long delay_enter_total     = 0;
    long long agents_hard_committed = 0;
    // ground-truth cross-check vs cache TRUE idx_next_loc at each refresh (B's Tier-2):
    long long idx_checks            = 0;
    long long idx_matches           = 0;
    long long idx_ahead             = 0;   // false positive (must trend 0)
    long long idx_behind            = 0;   // lag (expected +1, D3)
};

struct World {
    // ---- write side (executor main thread, once per real tick) — PHASE 1 ----
    void observe_tick(const SharedEnvironment *env, const std::vector<int> &delay_age);

    // ---- read side: FROZEN signatures, ADD-ONLY, main-thread reads ----
    [[nodiscard]] bool valid() const;
    [[nodiscard]] int  num_agents() const;
    [[nodiscard]] int  observed_tick() const;                    // last system_timestep

    [[nodiscard]] bool is_hard_committed(int agent) const;       // Phase 2
    [[nodiscard]] int  task_of(int agent) const;                 // Phase 3, -1 if none
    [[nodiscard]] int  next_waypoint_index(int agent) const;     // Phase 3
    [[nodiscard]] bool is_done(int agent) const;                 // Phase 3
    [[nodiscard]] bool in_delay(int agent) const;                // Phase 4/5
    [[nodiscard]] int  delay_age(int agent) const;               // Phase 4/5
    [[nodiscard]] std::pair<int,int> delay_bracket(int agent) const; // Phase 4/5

    // ---- validation drain — PHASE 1 ----
    [[nodiscard]] WorldObserveMetrics snapshot() const;          // under mutex_
};

[[nodiscard]] World &get_world();                    // magic static, mirrors get_task_data_cache()
[[nodiscard]] WorldObserveMetrics active_world_metrics();   // thin accessor for motion_metrics.cpp
}
```

**Does any phase force a rewrite of these signatures?** Checked each:
- **Phase 2** (hard-commit → scheduler): calls `is_hard_committed(a)` at
  `scheduler_dispatch.cpp:130-160` (`is_taken |= ...`). No signature change.
- **Phase 3** (fresh channel replacing the 30-tick cache): swaps the **internal** fill of
  `observe_tick` (cache → fresh continuous assignment) and **adds** a goal-cell getter
  (e.g. `int next_goal_cell(int)`), add-only. `task_of`/`next_waypoint_index`/`is_done`
  keep their signatures — same shape, fresher data. **No rewrite.** This is the whole point
  of the seam.
- **Phase 4** (predictor unify at `predict_advance_one_tick` `:2945-3097`): reads
  `in_delay`/`delay_age`/`delay_bracket`. Predictor unification is internal to the executor,
  not to `World`'s API. No rewrite.
- **Phase 5** (LEAD_STEP tuning): consumes the predictor, adds no `World` API. No rewrite.

**Threading:** Phase 1 is single-writer (executor main thread), no reader → the per-agent
getters are lock-free (main-thread contract). Only `snapshot()` takes `mutex_` (post-run
drain thread), exactly like `ReassignThrashTracker::snapshot()` `:460-463`. Future phases
read `World` during snapshot-publish on the **main thread** (like the continuous block reads
`TaskDataCache` on main thread at `:3700`), so still no cross-thread races on the getters;
revisit only if a phase reads `World` from the scheduler-worker thread directly.

---

## 6. refactoring_patterns.md compliance

- **§1 (DEBUG_LOG, no raw cerr):** validation goes to `out.json["metrics"]["world"]` (the
  executor/environment/reassign idiom), not `cerr`/`printf`. Comply. **B's NDJSON sidecar
  is not a §1 violation per se but diverges from the established sink — prefer the
  metrics drain.**
- **§2 (constexpr not #define):** no new `#define`. Comply.
- **§3 (runtime config, not new `-DLORR_*`):** `world.observe` is a runtime `WorldConfig`
  field + `LORR_WORLD_OBSERVE` env, **not** a compile macro. `LORR_STATS` gating of the
  *metrics/series only* uses the **already-sanctioned** compile flag (§3 allow-list), not a
  new one. **Key correctness point:** gate the observe *update* on the runtime flag, NOT on
  `LORR_STATS` — Phases 2-5 must consume `World` in a `LORR_STATS`-OFF submission binary.
- **§4 (compile-guard ≠ feature flag):** N/A — `World` is our own struct; no `#ifdef`
  around eval-divergent `SharedEnvironment`/`Task` members.
- **§5 (don't touch unmodifiable):** all eight touches are modifiable (verified). The
  `Executor::next_command` **body** is in modifiable `executor_dispatch.cpp:4598` (only its
  declaration is in unmodifiable `inc/Executor.h`); we add statements, never change the
  signature or add a member.
- **§6 (no dead symbols):** **the main cleanliness refinement over C** — do **not** ship the
  full getter set in Phase 1 (zero callers = dead). Ship writer + metrics; capture full
  per-agent state; add each getter in its consuming phase (all read pre-existing state).
- **§7/§8 (docs in step):** update Task 59 (tick Phase 1) in the same change.

---

## 7. Single synthesized cleanest design

> **Files (C's layout):** new `solution/src/bridge/world.{hpp,cpp}` in
> `straple::bridge::detail`; one CMake line at `:261`; the rest is config + a guarded call
> + a motion_metrics drain + a doc tick (§4 list). No unmodifiable file touched.

> **Singleton:** `get_world()` magic-static in `world.cpp`, mirroring `get_task_data_cache()`
> (`shared_env_bridge.cpp:85-93`). Bridge namespace so Phase 2-5 scheduler/planner TUs link
> one instance.

> **Skeleton:** clone `ReassignThrashTracker`'s shape (per-tick `system_timestep` gate,
> `reset_baseline` on agent-count change, `snapshot()` under `mutex_`, `LORR_STATS` series,
> `active_world_metrics()` accessor + `metrics["world"]` drain mirroring `:1719-1760`). The
> `observe_tick` **body is new** and hardened with B's D1-D8 rules (single-`if`, one waypoint
> per agent per tick, `find()==end` guard, rebind on `curr_task_schedule` change, drop on
> DONE).

> **Data flow (observe-only, byte-identical when OFF):** truth positions from
> `env->system_states`; assignment + `locations` + seed `idx_next_loc` from `TaskDataCache`
> under `task_data_cache_mutex()`; `delay_age` **passed in** from `step_delay_age()` at the
> call site (reuse, no dup, no reach-into-executor-internals). Never mutates
> `curr_task_schedule`/`task_pool`/`staged_actions`/`env` (contrast `continuous_releases`).

> **Hook:** mode-agnostic `Executor::next_command` body, one guarded call immediately after
> the delay-age block (~`:4638`): `if (get_config().world.observe)
> get_world().observe_tick(env, step_delay_age());` (A/C site — beats B's STEP-only site).

> **Gating:** observe update → runtime `world.observe` (default false); metrics/series →
> `LORR_STATS`. OFF flagship is byte-identical (one predicted-false branch on a hot
> `get_config()` read; no allocation, no lock, no `env` touch).

> **Validation:** `metrics["world"]` aggregate (done_total vs `numTaskFinished`,
> hard_commit_total) **plus** B's offline diff of detected events against harness
> `js["events"]` (`CompetitionSystem.cpp:405-423`) — realized on the metrics/series channel,
> not a sidecar. Expect a clean +1 lag (D3) and ≤last-tick FN (D4); false positives must be 0.

> **API:** freeze the §5 read-side getter signatures (they all read Phase-1 per-agent state)
> but implement only writer + metrics now (§6). Phase 3 swaps `observe_tick`'s internal fill
> without touching a single consumer — the seam that avoids Phase-3 rework.
