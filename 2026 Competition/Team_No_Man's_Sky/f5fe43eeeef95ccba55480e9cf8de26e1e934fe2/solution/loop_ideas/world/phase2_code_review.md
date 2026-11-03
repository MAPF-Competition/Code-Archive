# Phase 2 — hard-commit → scheduler (idx-correction): CODE REVIEW (reviewer, 2026-07-16)

Adversarial review of the uncommitted diff on top of Phase-1 commit `7c319d9f`. Verified
against the **actual code bodies** (not impl-notes / comments). No source edits, no build/run.

**VERDICT: GO.** No BLOCKER. Compiles, mutates the intended snapshot only, byte-identical when
off. Ship default-off for the A/B; findings below are NITs.

---

## Per-item verdicts (A–G)

### A. Call order / freshness — **SAME-TICK-FRESH** ✅
`Executor::next_command` (`executor_dispatch.cpp:4641`) runs the World observe hook at **:4688-4689**
(`if (env != nullptr && get_config().world.observe) world_observe_tick(...)`), which is **before**
the `runBackend` lambda is *invoked* at **:4871**. `runBackend` (defined :4764) dispatches by
`planner.mode`; flagship STEP → `next_command_step_planner` (:4777), whose continuous block
(:3692) + correction (:3745) read `world_commit_view()` at :3746. So within one `next_command`,
`observe_tick` advances `last_idx_` from this tick's `system_states` **before** the correction
reads it → **same-tick-fresh, not 1-tick-lagged**. `observe_tick`'s `now <= last_system_tick_`
re-entry guard (:50) means re-entrant same-tick calls are no-ops but World already holds this
tick's data → still fresh. First real tick: `reset_baseline` sets `last_idx_=0` → correction
sees `crossed<1` → skips (no action). Monotone-safe regardless (`last_idx_` only grows).

### B. Mutation compiles + mutates — ✅
`env->task_pool` is `std::unordered_map<int, ::Task>` (`shared_env_bridge_internal.hpp:52`; and
env->task_pool is assigned at :3712/:3779 → non-const mutable member; `env` is non-const
`SharedEnvironment*`). `find()` on a non-const lvalue → **mutable `iterator`**. `const auto it`
makes only the *iterator object* const (top-level const ≠ `const_iterator`), so `it->second` is
`::Task&` and `idx_next_loc` is `int` (see `world.cpp:83 int seed_idx = task.idx_next_loc`). Thus
`it->second.idx_next_loc = std::max(...)` **compiles and mutates the swapped-in snapshot Task**.
Mirrors the existing `const auto it = env->task_pool.find(...)` in the continuous_releases loop
(:3726). Self-flagged risk #1 (compile) → **REFUTED (it's fine)**.

### C. C++20 designated-init order — ✅
Struct `SchedulerConfig`: `step_stretch (2028) → continuous (2036) → continuous_releases (2044)
→ continuous_hard_commit (2057) → scheduler_wait_ms (2064)`. `kDefaults`: `.step_stretch (3936)
→ .continuous (3937) → .continuous_releases (3938) → .continuous_hard_commit (3941) →
.scheduler_wait_ms (3942)`. **Identical relative order → compiles under C++20 designated-init
ordering.** Self-flagged risk #3 → **REFUTED (cosmetic, order valid)**.

### D. Lock safety — **NO DEADLOCK** ✅
`commit_view()` (`world.cpp:141`) locks **only** `mutex_`. Single caller: `world_commit_view()` →
one site `executor_dispatch.cpp:3747`, on the **executor main thread**. (a) `task_data_cache_mutex()`
is acquired at :3701 and **released at :3715** — the correction block (:3745) runs *outside* that
lock → no cross-lock. (b) `observe_tick`'s `mutex_` scope (:55-133) has fully unwound by the time
the correction runs later in the same `next_command` → no re-entrancy on the non-recursive
`std::mutex`. (c) `observe_tick` takes `mutex_` ⊃ `task_data_cache_mutex()` (:65); the correction
path takes neither jointly → no lock-order cycle. commit_view is never invoked from the worker
thread.

### E. Byte-identity when off — **BYTE-IDENTICAL** ✅
`continuous_hard_commit=false` (kDefaults :3941; env unset → stays false). Chain: (1) config.cpp
dependency `if (cfg.scheduler.continuous_hard_commit) cfg.world.observe = true;` (:726-728) is
**skipped** → `world.observe` keeps its own default `false` (config.hpp :2652, kDefaults :4200);
(2) observe hook gate :4688 not entered → World never initialized; (3) correction block gated by
the same flag (:3745) not entered → `env->task_pool` at the :3775 submit is identical to baseline;
(4) `WorldCommitView`/`commit_view`/`world_commit_view` are pure additions reachable only via the
flag. Holds even if `LORR_WORLD_OBSERVE=1` is set independently (correction still gated off →
identical schedule; only the pre-existing Phase-1 observe cost, not this diff). Dependency
ordering is safe: flag parsed :602, `world.observe` parsed :720, dependency :726.

### F. Guard / edge correctness — ✅
`crossed = last_idx_` = waypoints physically reached, **seeded from harness `idx_next_loc`**
(`world.cpp:83`) then incremented on position match (:97-102) → same numbering as `idx_next_loc`.
Written range after guards: `crossed ∈ [1, waypoint_count-1]` (`crossed<1` skip :3761;
`crossed>=waypoint_count` skip :3769). This **exactly matches** the pin guard
`idx_next_loc > 0 → is_taken` (`scheduler_dispatch.cpp:130`) **and** the HM guard
`idx_next_loc>0 && idx_next_loc < locations.size()` (`shared_env_bridge.cpp:1064`) — the `>=count`
skip is precisely what keeps the written idx `< count` so both guards fire. Single-waypoint
(count==1): crossing wp0 → `last_idx_=1==count` → done skip (and releases already freed it →
`tid<0` skip first). Empty `locations` (count==0): `last_idx_` never advances → `crossed=0` →
`crossed<1` skip (no OOB). Binding skew (`commit.bound_task_id[a] != task_id`, :3757): skip →
**never mis-pins**, at worst misses one tick. `std::max` prevents lowering an existing idx; the
range bound prevents exceeding `count`. Effect chain confirms the impl comment's cited functions
(`build_straple_task_pool` :130 / `prepare_robots_and_task_pool` :274) are **accurate**; "no-op
when `enable_reassign=off`" verified (owned task is `taken` via the `agent_assigned` branch :140
regardless).

### G. Adversarial (crash / wrong-pin / leak) — ✅
- **OOB:** loop bounded by min of `num_of_agents`, `curr_task_schedule.size()`,
  `commit.bound_task_id.size()`, `commit.crossed_idx.size()` (:3749-3752); `bound_task_id_`/
  `last_idx_` are co-sized in `reset_baseline`. `find()` end() checked. No OOB.
- **Wrong task:** pins only `env->curr_task_schedule[a]` when World's binding equals it and
  `crossed∈[1,count)`. Task-property mutation on the agent's own assigned task. No mis-pin.
- **Leak into persistent env:** `env->task_pool = cache.task_pool` (:3712) is a **deep copy** of
  the cache; the persistent pool was moved to `saved_pool` (:3709) and is restored via
  `std::move(saved_pool)` (:3779). `async_scheduler_submit_fresh` → `AsyncScheduler::submit`
  does `pending_snapshot_ = env` (**full value copy**, `scheduler_dispatch.cpp:723`) → the
  correction reaches the worker **and** there is no dangling reference to the about-to-be-restored
  env. The `get_task_data_cache()` cache is never mutated. **No leak, no crash.** Worker runs on a
  separate thread but only reads its own `pending_snapshot_` → no race on `env`.

---

## Ranked findings

**BLOCKER:** none.

**MINOR:** none.

**NIT-1 (documented/intentional).** config.cpp :726-728 silently overrides an explicit
`LORR_WORLD_OBSERVE=0` when `continuous_hard_commit=1`. Intentional (feature requires the
substrate) and matches the existing `pepibtx_lns2.threads` post-parse pattern — but a user who
explicitly disabled observe gets it silently re-enabled. Acceptable; optionally log once. Self-
flagged "additional risk" → **CONFIRMED intentional**.

**NIT-2 (style).** `const int na = env->num_of_agents;` is duplicated in the releases loop
(:3718) and the hard-commit loop (:3748). Matches the file's existing per-block style; leave as-is.

**NIT-3 (design, ROLE-acknowledged).** The committed-schedule effect is harness-redundant
(`TaskManager.cpp:46-50` + apply-pass force-pin live idx). This diff is an A/B instrument for the
worker-solve residual (Hungarian churn / `reassign_cap` pressure), not a committed win — not a
code defect. Correctness bar ("no corruption/crash/behavior-change when off") is **met**.

## Self-flagged risks — dispositions
1. Mutation through `const auto it` → **REFUTED** (compiles; iterator-const ≠ pointee-const).
2. Freshness/ordering → **REFUTED** (same-tick-fresh; monotone-safe even if it ever lagged).
3. Field placement → **REFUTED** (designated-init order valid; cosmetic).
+ Auto-enable overriding explicit observe=0 → **CONFIRMED** intentional (NIT-1).

## Final: **GO** (ship default-off, run the fulfill-A/B A/B). Byte-identity holds; no compile,
crash, or corruption path found.
