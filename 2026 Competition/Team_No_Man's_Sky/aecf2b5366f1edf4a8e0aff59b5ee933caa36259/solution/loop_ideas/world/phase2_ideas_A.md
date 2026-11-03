# Phase 2 — hard-commit set → scheduler skips reassign/steal of committed agents

> Task 59, Phase 2. Builds on Phase 1 (commit `7c319d9f`, branch
> `combined-1/world-per-tick-substrate`): the observe-only `World` singleton already
> tracks, per real tick and from FRESH `system_states`, the monotonic waypoint index
> each agent has physically crossed (`last_idx_`) plus a latched hard-commit flag
> (`hard_commit_emitted_`). Phase 1 shipped writer + metrics only, no read getters.
>
> **Design (the "snapshot idx-correction" path):** in the continuous-scheduler block
> (`executor_dispatch.cpp:3716-3733`, executor main thread, on the swapped-in
> 30-tick-STALE snapshot, BEFORE `async_scheduler_submit_fresh`), for every
> hard-committed agent correct the stale `env->task_pool[tid].idx_next_loc` UPWARD to
> the fresh crossed index. The scheduler's EXISTING `idx_next_loc>0 → is_taken` guard
> (`scheduler_dispatch.cpp:130`) then protects the agent automatically. **No scheduler
> code change, no cross-thread read, no new race** — this mirrors `continuous_releases`,
> which already corrects `curr_task_schedule[a] = -1` for DONE agents in the very same
> spot.

---

## 0. Verified premise + one correction to the brief

All anchors below were read end-to-end (bodies, not comments).

| Claim | Verified? | Where |
|---|---|---|
| Continuous block swaps STALE `TaskDataCache` into `env->task_pool/curr_task_schedule/goal_locations`, sets FRESH `curr_states=system_states`, then submits, then restores | ✅ | `executor_dispatch.cpp:3704-3712, 3733, 3734-3737` |
| `continuous_releases` mirror for LAST waypoint runs here (fresh pos == `locations.back()` → `curr_task_schedule[a]=-1`) | ✅ | `executor_dispatch.cpp:3717-3731` |
| Worker reads `idx_next_loc` from `env->task_pool` (`start`, and the `idx>0→taken` guard) — on the STALE snapshot | ✅ | `build_straple_task_pool` `scheduler_dispatch.cpp:83, 130-132` |
| `prepare_robots_and_task_pool` ALSO re-derives `is_taken` from `idx_next_loc` (`idx<=0` is the only branch that can flip `taken=false`) | ✅ | `scheduler_dispatch.cpp:255-278` (gate `:259`) |
| Submit copies env by value (worker sees the corrected pool; env is restored after) | ✅ | `async_scheduler_submit_fresh` → `AsyncScheduler::instance().submit(env,…)` `scheduler_dispatch.cpp:916-924`; restore at `:3734-3737` proves the copy |
| `World::last_idx_` is the monotonic FRESH crossed index; `hard_commit_emitted_` latches at first-waypoint crossing; both persist for the binding | ✅ | `world.cpp:97-113` (advance `:102`), seed `:83-95` |
| Flagship has `continuous=true`, `enable_reassign` on (`bg_reassign_guard=6`), `continuous_releases=false`, `world.observe=false` | ✅ | `config.hpp:3924-3925, 3901`; `world.observe=false` `config.hpp:2639` |
| `TaskPool = std::unordered_map<int,Task>`; `Task.idx_next_loc` (int, default 0), `locations` (`vector<int>`), `is_finished()==(idx==size)` | ✅ | `inc/SharedEnv.h:12`, `inc/Tasks.h:12,30-33` |

### ⚠ Correction to the brief: World does NOT lag 1 tick — it is same-tick FRESH

The brief asks to confirm "World::observe_tick runs at :4646 AFTER this block, so World
lags exactly 1 tick." **Traced by call flow, that is not what happens.** The continuous
block lives in `next_command_step_planner` (`:3660`), which is invoked **through**
`runBackend()` at `executor_dispatch.cpp:4829` (STEP → `:4735`). The World hook at
`:4647` is textually and in execution order **before** `:4829` inside the same
`Executor::next_command` body, with no early return between them on the STEP path
(the only earlier returns are `is_test_disabled` `:4604-4613`). So within one
`Executor::next_command(T)`:

```
:4647  world_observe_tick(env, …)     → World advances last_idx_ from tick-T system_states
:4829  runBackend()  → :4735 next_command_step_planner
          :3692        continuous block (worker_idle) → READS World (already reflects T)
          :3733        submit
```

⇒ **Zero-tick lag.** When the correction reads World, World has already observed tick T
(same real positions the block copies into `curr_states` at `:3706`). Re-entry is safe:
`observe_tick` gates on `system_timestep` (`world.cpp:50-52`, skips repeat), and the
block only submits when `worker_idle` (once per tick). *Even if it did lag 1 tick, that
would still be acceptable — it would be ~29 ticks fresher than the stale idx it corrects.*
But it does not lag.

---

## 1. Source of "is this agent hard-committed": **(a) World-read — required, not just preferred**

**Recommendation: option (a), read World. This is a correctness requirement, not merely
"reuse the substrate."**

Why the inline mirror of `continuous_releases` (option b) is **fundamentally
insufficient** for hard-commit:

- `continuous_releases` can be instantaneous because reaching the LAST waypoint *is*
  DONE and is terminal — the check `curr_states[a].location == locations.back()`
  coincides with the state we want, and once true it stays handled (schedule set −1).
- Hard-commit is the FIRST waypoint. The agent does **not** stop there — it crosses it
  and continues toward the last waypoint. An inline check
  `curr_states[a].location == locations[0]` is TRUE for only ~1 tick (while physically
  on waypoint 0). The danger window is the *following* ~29 ticks: stale idx still 0
  (looks reassignable), agent has moved **past** waypoint 0 and beyond
  `bg_reassign_guard`'s Manhattan radius. During that window the inline check is FALSE
  → no correction → the agent looks reassignable exactly when we need to protect it.
  And because the block deep-copies a fresh stale pool every tick (`:3712`) and restores
  it (`:3737`), any single-tick inline correction does not persist.
- World's `hard_commit_emitted_` **latches** at the crossing (`world.cpp:103-104`) and
  `last_idx_` advances **monotonically** (`:102`) and persists for the binding. So World
  *remembers* the crossing across the entire danger window. This is exactly the signal
  the gap needs.

So option (b) would only cover the ~1 tick we least need; option (a) covers all ~30.
Option (a) also fulfils the umbrella intent (World as the substrate).

Freshness/race: the getter is called from the executor main thread (continuous block),
and World's only writer is the same main thread (`observe_tick` at `:4647`, earlier in
the same call). `World::snapshot()` (the only other locker) reads `metrics_` **only** —
never the per-agent vectors — and is drained post-run. So the read is single-writer,
already-ordered; locking `mutex_` in the getter is defensive and uncontended. No lock
nesting with `task_data_cache_mutex()` at the correction point: that cache lock is
released at `:3715`, before `if (ready)` at `:3716`.

---

## 2. Read getter to add to World (`world.hpp` / `world.cpp`)

A **batch** view is preferred over a per-agent getter, to take the lock once instead of
N times (on fulfill-A N≈10 000; N uncontended `std::mutex` ops/tick is avoidable and the
copy is trivial next to the block's existing per-tick `task_pool` deep-copy).

```cpp
// world.hpp — read side (Phase 2 consumer). Снимок под ОДНИМ mutex_: привязка
// агент→задача (bound_task_id_) + СВЕЖИЙ пройденный индекс waypoint'а (last_idx_).
// Пустые векторы, если трекер не инициализирован (world.observe off) → caller no-op.
struct WorldCommitView {
    std::vector<int> bound_task_id;   // задача per-agent (или -1), как World её видит
    std::vector<int> crossed_idx;     // last_idx_: сколько waypoint'ов агент физически прошёл
};

// Метод World (main-thread; локает mutex_, uncontended). const-логика, но не const,
// т.к. lock_guard над mutex_ (зеркалит snapshot()).
[[nodiscard]] WorldCommitView commit_view();
```

```cpp
// world.cpp
WorldCommitView World::commit_view() {
    std::lock_guard<std::mutex> lock(mutex_);
    WorldCommitView view;
    if (!initialized_) {
        return view;   // world.observe off / первый тик → пусто
    }
    view.bound_task_id = bound_task_id_;
    view.crossed_idx   = last_idx_;
    return view;
}
```

Notes:
- `crossed_idx[a] >= 1` **is** the hard-commit predicate: `last_idx_>=1 ⟺
  hard_commit_emitted_[a]==1` (both cross the same threshold — seed at `:92-93`,
  advance at `:102-104`), so we don't need a third vector.
- Two vectors (not the SoA event stream) — the event stream is `-DLORR_STATS`-only and
  empty in submission.
- *Alternative* (if a profile ever shows the per-tick copy matters, it won't): a
  per-agent `int hard_committed_idx(int agent, int expected_task_id)` returning
  `last_idx_[a]` when `bound_task_id_[a]==expected_task_id && last_idx_[a]>=1`, else 0.
  Zero-alloc but N locks/tick. Batch view is cleaner; recommend it.

Update the Phase-1 header comment in `world.hpp:18-20` ("read-side getters … added by
consumer phases 2-5") to note `commit_view()` is Phase 2's addition.

---

## 3. The correction (exact code — `executor_dispatch.cpp`, inside `if (ready)`)

Insert a new gated block **after** `continuous_releases` (ends `:3731`) and **before**
`async_scheduler_submit_fresh(*env)` (`:3733`):

```cpp
if (straple::get_config().scheduler.continuous_hard_commit) {
    const straple::bridge::detail::WorldCommitView view =
            straple::bridge::detail::get_world().commit_view();
    const int na = env->num_of_agents;
    const int view_n = static_cast<int>(view.crossed_idx.size());
    for (int a = 0; a < na
            && a < view_n
            && a < static_cast<int>(env->curr_task_schedule.size()); a++) {
        const int task_id = env->curr_task_schedule[a];
        if (task_id < 0) {
            continue;                      // unassigned OR just released above → skip
        }
        if (view.bound_task_id[a] != task_id) {
            continue;                      // World bound to another task → crossed_idx N/A
        }
        const int crossed = view.crossed_idx[a];
        if (crossed < 1) {
            continue;                      // not hard-committed
        }
        const auto it = env->task_pool.find(task_id);
        if (it == env->task_pool.end()) {
            continue;                      // task not in snapshot pool
        }
        ::Task &task = it->second;
        const int waypoint_count = static_cast<int>(task.locations.size());
        if (crossed >= waypoint_count) {
            continue;                      // DONE → leave to releases / Phase 3
        }
        if (task.idx_next_loc < crossed) {
            task.idx_next_loc = crossed;   // stale (0/low) → fresh crossed idx
        }
    }
}
```

Effect chain (all verified): corrected `idx_next_loc>=1` on the swapped-in pool →
`build_straple_task_pool` sets `start=idx_next_loc` (`:83`, trims already-served
waypoints from `st.targets` at `:96-97`) and marks `is_taken=true` via the
`idx_next_loc>0` branch (`:130-132`); `prepare_robots_and_task_pool`'s reassignable
branch is skipped because its only flip gate is `idx_next_loc<=0` (`:259`), so the task
stays `taken` (`:253`) and is never added to `reassignable` (`:275`). The agent is
protected in BOTH passes. After submit, env is restored (`:3737`) — the real
harness/executor pool is untouched.

### Edge cases (each reconciled)

| Case | Handling |
|---|---|
| `idx_next_loc` already `>= crossed` | `task.idx_next_loc < crossed` false → no-op (idempotent) |
| Agent unassigned (`curr_task_schedule[a] < 0`) | skipped |
| `tid` not in snapshot pool | skipped |
| World binding ≠ snapshot binding (cache generation skew) | `bound_task_id[a] != tid` → skip (safe; at worst misses one correction, never mis-pins) |
| Single-waypoint task (`waypoint_count==1`): first==last | `crossed==1==waypoint_count` → `crossed>=waypoint_count` → skip. hard-commit≡DONE here; leave to `continuous_releases`. Also avoids the `start>=size → continue` drop in `build_straple_task_pool:87-89` that would silently remove the task and make the agent look free. |
| DONE (`crossed==waypoint_count`, multi-wp) | skipped — Phase 3 territory; skipping keeps the task in the pool (no accidental free-agent churn) |
| Order vs `continuous_releases` (DONE wins) | releases runs FIRST (`:3717-3731`) and sets `curr_task_schedule[a]=-1`; our loop then sees `tid<0` → skip. DONE beats hard-commit for the same agent, by construction. |
| Multi-waypoint, `1 <= crossed < waypoint_count` (the target case) | correct `idx_next_loc = crossed`; targets become `locations[crossed:]` (remaining only) — more correct than the stale full set |

**Value:** correct to the true fresh index `crossed` (= `last_idx_`), not a blunt
`max(idx,1)`. It also fixes the remaining-target set (`build:96-97`), and when the
binding matches, `crossed >= stale idx` always (agents only advance), so `<`-guard is
the only test needed; `crossed` is never below the stale value in the matched-binding
case.

---

## 4. Flag

New runtime field (default-off, reversible, no new `-D` macro):

- `config.hpp` — in `SchedulerConfig` (near `continuous`/`continuous_releases`,
  `:2036-2044`): `bool continuous_hard_commit = false;` (or add to the struct and set
  `.continuous_hard_commit = false` in `kDefaults` `:3924-3925` designated-init list).
- `config.cpp` — parse next to `:600-601`:
  `cfg.scheduler.continuous_hard_commit = parse_bool_env("LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT", cfg.scheduler.continuous_hard_commit);`

**Dependency on `world.observe`.** The correction reads World, which is only populated
when `world.observe` is on (`Executor::next_command:4646`). If off, `commit_view()`
returns empty → `view_n==0` → the loop never executes → safe no-op (feature does
nothing). Two ways to make the feature actually work when enabled:

- **(recommended) auto-enable** in `config.cpp` after both are parsed (~`:719`):
  `if (cfg.scheduler.continuous_hard_commit) { cfg.world.observe = true; }`.
  Self-contained: one flag turns on both the substrate writer (cheap O(N)/tick) and the
  consumer. Cost: activates the `metrics.world` drain (harmless).
- (conservative) leave independent, document "set `LORR_WORLD_OBSERVE=1` too."

**Dependency on `continuous` + `enable_reassign`.** The block is physically inside the
`continuous` region, so `continuous=true` is required (flagship: yes). With
`enable_reassign=false`, every owned task is pinned `taken` anyway
(`prepare_robots_and_task_pool:253` never flips), so the correction has no effect —
pure wasted work. It is therefore only *meaningful* with `enable_reassign=true`
(flagship: yes). Gating the block additionally on `enable_reassign` is a valid micro-opt
(skip wasted work when reassign off); optional, does not affect correctness or
byte-identity.

---

## 5. Byte-identity + reversibility proof

**Flag OFF (default) ⇒ byte-identical to current flagship:**
1. `continuous_hard_commit=false` in `kDefaults`; `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT`
   unset ⇒ stays false.
2. Auto-enable line: guarded by `continuous_hard_commit` ⇒ when false, `world.observe`
   untouched (stays default false).
3. New block: `if (get_config().scheduler.continuous_hard_commit)` false ⇒ not entered
   ⇒ `env->task_pool` identical to today at the `:3733` submit ⇒ worker input identical
   ⇒ schedule identical ⇒ full run byte-identical.
4. `World::commit_view()` is a pure addition, never called when the flag is off — its
   presence changes no existing control flow. It is reachable via the flag, so not a
   dead symbol (satisfies `refactoring_patterns §6`).
5. Adding a bool field to `SchedulerConfig` + one designated initializer changes no
   existing field's value.

**Reversibility:** `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0` (or unset) → off, instantly.
`LORR_WORLD_OBSERVE` remains an independent kill-switch for the substrate. No persistent
state, no `-D` macro, no unmodifiable-file edits (all edits in
`executor_dispatch.cpp`, `world.{hpp,cpp}`, `config.{hpp,cpp}` — all modifiable; env
`SharedEnvironment/Task` untouched, mutation confined to the by-value submit snapshot).

---

## 6. Risks

1. **[TOP — must verify] Apply-side may already partly neutralize the stale-idx worker
   proposal.** `schedule_impl` pass-1 (`scheduler_dispatch.cpp:1035-1057`) pins tasks
   with `idx_next_loc>0` to their current owner "always", reading `env->task_pool` at
   APPLY time. If the apply-time pool carries LIVE (harness-synced) idx (plausibly it
   does — the stale swap is submit-side and restored at `:3737`), then a hard-committed
   agent may already be pinned at apply regardless of the worker's stale-idx proposal. I
   did **not** fully trace apply-time idx freshness (confidence <8), so Phase 2's
   *incremental* value may be smaller than "prevents reassign": it may instead reduce
   the worker's **Hungarian instability** (the worker treating committed tasks as free
   → global re-optimization churn, `:1046-1049`) and the resulting `reassign_cap`
   pressure. **Action:** before/with the A/B, confirm apply-time
   `env->task_pool[tid].idx_next_loc` freshness and measure `scheduler.reassign.*`
   (task 47 metrics: `switch_before_open_per_tick`), not just `finished`.
2. **Cache-generation skew** between World's binding (cache read at `:4647`) and the
   block's swapped-in cache (`:3702`): mitigated by the `bound_task_id[a]==tid` skip —
   never mis-pins, at worst misses a correction that tick (caught next tick).
3. **`reassign_cap`/`bg_reassign_guard` interaction:** Phase 2 shrinks the reassignable
   set, so fewer agents reach the cap and the apply-side guard. Likely benign (less
   churn), but the cap/guard were tuned on the un-corrected set → re-check fulfill-A
   doesn't regress from *under*-reassigning (task 47 warns over-damping reassign
   monotonically loses `finished`).
4. **Perf:** `commit_view()` = one O(N) copy of two int-vectors/tick + O(N) correction
   loop; negligible beside the block's existing `env->task_pool = cache.task_pool`
   unordered_map deep-copy.
5. **Thread-safety:** single-writer (main thread), getter locks `mutex_`, no nesting
   with the cache mutex at the correction point (released `:3715`). `snapshot()` touches
   only `metrics_`. No race, no deadlock.

## 7. Open questions

1. **(gating)** Confirm apply-side idx freshness (Risk 1) — decides whether Phase 2 is
   "prevents reassign" or "reduces worker instability." Either way the correction is
   strictly more correct, but it frames the expected metric delta.
2. `world.observe` coupling: auto-enable (recommended, self-contained) vs explicit
   (conservative). Decision affects usability only, not byte-identity.
3. Should Phase 3 also feed World-fresh idx to the **apply** side (`schedule_impl`) for
   symmetry, or is submit-side correction sufficient? Out of scope here; note for
   Phase 3 (the "fresh task-channel" phase).
4. Gate the block on `enable_reassign` (skip wasted work when reassign off)? Micro-opt,
   optional.
5. Test frame: flagship (PEPIBTX_LNS STEP + TOPK_HUNGARIAN_GREEDY BACKGROUND) with
   `LORR_WORLD_OBSERVE=1 LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=1`; A/B on **fulfill-A/B**
   (`--parallel 2 --threads 16`) — the warehouse case where reassign is the lever
   (task 47: fulfill-A +3.5% from switch-margin) — plus a **dense** guard
   (`--parallel 16 --threads 1`) for no-regress. fulfill-C only if a delay-targeted
   follow-up. Report `finished` **and** `scheduler.reassign.switch_before_open_per_tick`
   vs baseline; note noise (fulfill 1-run ~1-3%, max 2 runs + spread).

## 8. Change surface (all modifiable files)

- `solution/src/bridge/world.hpp` — add `struct WorldCommitView` + `commit_view()` decl;
  refresh the `:18-20` header note.
- `solution/src/bridge/world.cpp` — implement `World::commit_view()`.
- `solution/src/executor/executor_dispatch.cpp` — new gated correction block inside
  `if (ready)` (after `:3731`, before `:3733`).
- `solution/src/utils/config.hpp` — `SchedulerConfig::continuous_hard_commit=false`
  (+ `kDefaults` initializer).
- `solution/src/utils/config.cpp` — env parse (+ optional `world.observe` auto-enable).

No edits to `default_planner/*`, `src/Executor.cpp`, `inc/SharedEnv.h`, `inc/Tasks.h`,
`inc/States.h`, or any unmodifiable eval file.
