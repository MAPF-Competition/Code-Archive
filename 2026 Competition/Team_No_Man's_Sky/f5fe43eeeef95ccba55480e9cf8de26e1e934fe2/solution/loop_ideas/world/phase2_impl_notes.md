# Phase 2 — hard-commit → scheduler: IMPLEMENTATION notes (implementer, 2026-07-16)

Status: **UNBUILT** — code written + self-reviewed only. No local build/run (server-only
via `run_remote.sh`, run by the orchestrator). Design A (idx-correction), default-OFF,
reversible, byte-identical when off.

## Files + functions + line ranges changed (5 files, all modifiable)

### 1. `solution/src/bridge/world.hpp`
- **:18-20** header comment refreshed — Phase 1 shipped writer+metrics; Phase 2 adds the
  read getter `commit_view()`; other read getters deferred to phases 3-5.
- **:57-61** new `struct WorldCommitView { std::vector<int> bound_task_id; std::vector<int>
  crossed_idx; };` (placed right before `struct World`). Dense RU comment: empty vectors when
  tracker uninitialized → caller no-op; `crossed_idx[a] >= 1 ⟺ hard-commit` (no 3rd vector).
- **:75-78** method decl inside `struct World` (public, after `snapshot()`):
  `[[nodiscard]] WorldCommitView commit_view();`
- **:106-108** free accessor decl (mirrors `active_world_metrics()`):
  `[[nodiscard]] WorldCommitView world_commit_view();`

### 2. `solution/src/bridge/world.cpp`
- **:140-149** `World::commit_view()` impl — locks `mutex_`, returns empty view if
  `!initialized_`, else copies `bound_task_id_` → `.bound_task_id` and `last_idx_` →
  `.crossed_idx`. Return by value.
- **:164-166** free `world_commit_view()` — `return get_world().commit_view();` (mirrors
  `active_world_metrics()` exactly).

### 3. `solution/src/executor/executor_dispatch.cpp`
- **:3733-3774** new gated correction block, inside `if (ready)`, **AFTER** the
  `continuous_releases` loop (closes :3732) and **BEFORE**
  `async_scheduler_submit_fresh(*env)` (:3775). Gated `if
  (straple::get_config().scheduler.continuous_hard_commit)`. See "Correction block" below.
  `curr_states/task_pool/curr_task_schedule` here are the swapped-in STALE cache snapshot
  (real positions were written to `curr_states` at :3706; task_pool from cache at :3712).

### 4. `solution/src/utils/config.hpp`
- **:2046-2057** `bool continuous_hard_commit;` field in `SchedulerConfig`, placed right
  after `continuous_releases` (see placement decision in Risks). Dense RU comment mirroring
  neighbors: corrects stale snapshot idx so the existing `idx>0` guard pins committed
  agents; harness-redundant effect; auto-enables `world.observe`; default off → byte-identical.
- **:3939-3941** `.continuous_hard_commit = false,` in `kDefaults` designated-init, placed
  after `.continuous_releases = false,` and before `.scheduler_wait_ms = 0,` — **C++20
  designated-init order matches the struct field order** (continuous → continuous_releases →
  continuous_hard_commit → scheduler_wait_ms).

### 5. `solution/src/utils/config.cpp`
- **:602** env parse: `cfg.scheduler.continuous_hard_commit = parse_bool_env(
  "LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT", cfg.scheduler.continuous_hard_commit);` (mirrors the
  `LORR_SCHEDULER_CONTINUOUS_RELEASES` line above it, aligned columns).
- **:722-728** post-parse dependency (after the `LORR_WORLD_OBSERVE` parse at :720): `if
  (cfg.scheduler.continuous_hard_commit) { cfg.world.observe = true; }`. Keeps the Phase-1
  hook byte-identical/unchanged; turns observe on only when the consumer is enabled.

## Getter signature
```cpp
// world.hpp (namespace straple::bridge::detail)
struct WorldCommitView { std::vector<int> bound_task_id; std::vector<int> crossed_idx; };
[[nodiscard]] WorldCommitView World::commit_view();      // method, locks mutex_
[[nodiscard]] WorldCommitView world_commit_view();       // free accessor, = get_world().commit_view()
```

## Correction block (with edge-case guards)
```cpp
if (straple::get_config().scheduler.continuous_hard_commit) {
    const straple::bridge::detail::WorldCommitView commit =
            straple::bridge::detail::world_commit_view();
    const int na = env->num_of_agents;
    for (int a = 0; a < na
            && a < static_cast<int>(env->curr_task_schedule.size())
            && a < static_cast<int>(commit.bound_task_id.size())
            && a < static_cast<int>(commit.crossed_idx.size()); a++) {
        const int task_id = env->curr_task_schedule[a];
        if (task_id < 0) { continue; }                       // unassigned / released by continuous_releases
        if (commit.bound_task_id[a] != task_id) { continue; }// World bound to a different task → stale/rebind
        const int crossed = commit.crossed_idx[a];
        if (crossed < 1) { continue; }                       // not hard-committed
        const auto it = env->task_pool.find(task_id);
        if (it == env->task_pool.end()) { continue; }        // not in snapshot pool
        const int waypoint_count = static_cast<int>(it->second.locations.size());
        if (crossed >= waypoint_count) { continue; }         // done → leave to releases / Phase 3
        it->second.idx_next_loc = std::max(it->second.idx_next_loc, crossed);
    }
}
```
(Actual source uses full multi-line brace bodies per file style; the one-line `{ continue; }`
above is a notes shorthand — the committed code has the body on its own line.)

Effect chain: corrected `idx_next_loc >= 1` on the swapped-in pool →
`build_straple_task_pool:130` sets `is_taken=true` via the `idx_next_loc>0` branch AND
`prepare_robots_and_task_pool:259` skips its reassignable flip (only `idx<=0` flips it) → task
stays `taken`, never enters `reassignable`/`reassign_cap`. Both worker build sites protect the
agent, **zero scheduler edits**. env is restored at :3776-3779 after submit → the real
harness/executor pool is untouched.

Edge cases: DONE agent already `schedule[a]=-1` from continuous_releases (runs first) →
`tid<0` skip (done beats hard-commit); single-waypoint task → `crossed==1==waypoint_count` →
`crossed>=waypoint_count` skip; empty `locations` → `waypoint_count==0`, `crossed>=1` ≥ 0 →
skip (no OOB); binding skew → `bound_task_id[a]!=tid` skip (never mis-pins, at worst misses one
tick); idempotent — `std::max` no-ops when idx already ≥ crossed.

## Config dependency
`continuous_hard_commit` reads World, which only writes when `world.observe` is on. The
post-parse line `if (cfg.scheduler.continuous_hard_commit) cfg.world.observe = true;` (config.cpp
:726) auto-enables the substrate writer so the feature works when the flag is set. Parse order is
safe: `continuous_hard_commit` parsed at :602 (scheduler block), `world.observe` at :720, the
dependency at :726 — both fields are populated before the check.

## Byte-identity argument (flag OFF = default)
1. `continuous_hard_commit = false` in kDefaults; `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT` unset
   → stays false.
2. config.cpp dependency guarded by the flag → when false, `cfg.world.observe` untouched (stays
   its own default `false`, config.hpp WorldConfig :2639).
3. `world.observe==false` → the `world_observe_tick` call-site (executor_dispatch.cpp **:4688**,
   gated `if (env != nullptr && straple::get_config().world.observe)`) is not entered → World
   never initialized, no writer cost.
4. Correction block gated by the flag → not entered → `env->task_pool` identical at the :3775
   submit → identical worker input → identical schedule → full run byte-identical.
5. `WorldCommitView`/`commit_view()`/`world_commit_view()` are pure additions, reachable only via
   the flag (not dead symbols — refactoring_patterns §6). Adding a bool field + one designated
   initializer changes no existing field's value.

Reversibility: `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0` (or unset) → off instantly;
`LORR_WORLD_OBSERVE` remains an independent substrate kill-switch. No persistent state, no `-D`
macro, no unmodifiable-file edits.

## Top-3 self-flagged risks (compile / correctness)
1. **[compile, low] Mutation through `const auto it`.** `const auto it = env->task_pool.find(tid)`
   deduces a *top-level-const `iterator`* (NOT `const_iterator`, since `env->task_pool` is a
   non-const lvalue). `it->second` therefore yields a mutable `::Task&`, so
   `it->second.idx_next_loc = ...` compiles. This is standard C++ (const on the iterator object
   ≠ const on the pointee) and mirrors the `const auto it` pattern in the continuous_releases loop
   just above. Confidence 9/10; the orchestrator's build smoke is the final check.
2. **[correctness, low] Freshness/ordering premise.** World is read same-tick-fresh because
   `world_observe_tick` (:4688) executes before the continuous block (reached via runBackend at
   :4829 → next_command_step_planner) within one `Executor::next_command`. Even if it ever lagged
   1 tick, the correction stays monotone-safe (corrects to an older-but-valid crossed index; the
   `bound_task_id[a]!=tid` and `crossed>=waypoint_count` guards prevent mis-pin). Not a crash/OOB
   path.
3. **[style/placement, cosmetic] Field placed near `continuous_releases`, not `enable_reassign`.**
   The IMPLEMENT brief said "near enable_reassign"; I placed it next to `continuous_releases`
   (struct :2057, kDefaults :3941) because the flag is a continuous-block *sibling* — gated on
   `continuous=true`, runs in the same block right after the releases loop — and design A §4
   explicitly recommends "near continuous/continuous_releases". Grouping the three `continuous_*`
   flags is the most readable. C++20 designated-init order is satisfied either way (kDefaults
   matches struct). **Trivially relocatable in one move if the orchestrator prefers the
   enable_reassign cluster.**

Additional (below top-3): the auto-enable overrides an explicit `LORR_WORLD_OBSERVE=0` when the
consumer flag is on — intentional (the feature requires observe), matches design A's recommended
resolution and the existing `pepibtx_lns2.threads` post-parse dependency pattern at config.cpp
:722-724.
