# Phase 1 — World observe-only tracker: adversarial CODE REVIEW

**Reviewer verdict: GO.** No BLOCKER. Compiles (all 6 flags cleared against real code),
byte-identical when `world.observe` is off, strictly observe-only, and the `seq = k+1`
emit joins the harness event stream correctly. Findings below are VALIDATION residuals
(all acknowledged in `phase1_decision.md`) and NITs — none gate the merge.

Files read end-to-end: `world.hpp`, `world.cpp`, and the real harness bodies
`src/TaskManager.cpp:131-160`, `src/CompetitionSystem.cpp:405-428`, `inc/Tasks.h`,
`inc/States.h`, `inc/SharedEnv.h`, plus every edited file's `git diff`, the
`ReassignThrashTracker` skeleton (`scheduler_dispatch.cpp:341-430`), and
`shared_env_bridge_internal.hpp` (TaskDataCache).

---

## Per-flag verdicts (A–F)

### A. seq-join semantics — **CONFIRMED (seq = k+1 is correct; no emit-key change)**
Harness truth: `src/TaskManager.cpp:137-155`. On a waypoint arrival it does
`task->idx_next_loc += 1;` (line 140) **then** unconditionally
`events.push_back(make_tuple(timestep, k, task->task_id, task->idx_next_loc));` (line 155).
So the harness `seq_id` = `idx_next_loc` **after** the increment = (reached waypoint index)+1.
`js["events"]` is a 4-tuple `[timestep, agent, task_id, seq]` (`CompetitionSystem.cpp:411-421`).

`world.cpp:97-102`: `k = last_idx_[agent]`; on `system_states[a].location == locations[k]` it
emits `seq = k + 1`. `last_idx_` is seeded from the same `task.idx_next_loc` (`world.cpp:83`),
so World's `k` tracks the harness `idx_next_loc` and `k+1` == harness `seq_id` **exactly**.

- **Exact correct join key: `(task_id, seq)`** — unique per waypoint event (task_id never
  reused: `TaskManager::reveal_tasks` `task_id++`).
- `agent` should be **carried and checked**, not made a third join key: during the 30-tick
  assignment-staleness window World's bound agent can differ from the harness's live agent,
  so a 3-way `(agent, task_id, seq)` join would silently drop those to FN+FP; join on
  `(task_id, seq)` and report agent mismatches as a distinct residual. World emits
  `(agent, task_id, seq, kind)` (`world.cpp:106,111`) which supports either — **the code is
  fine**, this is an offline-tooling recommendation only.
- The harness emits an event for **every** waypoint (seq 1..size); World emits only seq=1
  (hard-commit) and seq=size (done) → World ⊆ harness → no FP from this. Join is robust to
  tick offset because it keys on `(task_id, seq)`, not tick.

### B. TaskManager predicate fidelity — **CONFIRMED (faithful replay)**
Harness predicate `src/TaskManager.cpp:137-155` vs World `world.cpp:97-113`:
- Condition `states[k].location == get_next_loc()` where `get_next_loc()` returns
  `locations.at(idx_next_loc)` (`Tasks.h:17-28`) ≡ World `location == task.locations[k]`. ✓
- **Single `if`, one `+= 1` per tick** (NOT `while`) — World also advances once per tick
  (`last_idx_ = k+1`, one `if`). Duplicate consecutive locations `[A,A,B]` are consumed
  one-per-tick in **both** → lockstep, no double count. ✓
- `is_finished()` is `idx_next_loc == locations.size()` (`Tasks.h:30-33`). World fires `done`
  on `seq == waypoint_count` i.e. `k+1 == size` — **exact** match, no off-by-one. ✓
- `idx_next_loc` default = 0 (`Tasks.h:12`); World seeds `last_idx_` from it (clamped) so both
  start aligned. ✓
- Hard-commit (`k==0`) is a World-only synthetic label over harness seq=1; done is a subset of
  harness seq=size. No predicate divergence.

### C. C++20 designated-init order — **CONFIRMED (compiles)**
`struct Config` (`config.hpp:3068-3086`): `... tests; world; Track track; uint32_t threads;` —
field **immediately after `world` is `Track track` (line 3083)**, then `threads` (3085).
`kDefaults` (`config.hpp:4178-4190`): `.tests={...}, .world={.observe=false}, .track=Track::COMBINED,
.threads=30` — `.world` sits after `.tests` and before `.track`, **matching declaration order
exactly**. C++20 requires designated initializers in declaration order; the sequence
`.tests → .world → .track → .threads` is respected. `WorldConfig{ bool observe=false; }` is a
literal aggregate (default member init allowed since C++14) → `constexpr kDefaults` stays
constexpr. No compile block.

### D. Lock discipline — **CONFIRMED (no recursive lock, no reverse order, no deadlock)**
- `reset_baseline` locks `mutex_` (`world.cpp:15`) but is only reachable at `world.cpp:47`,
  **before** the `lock_guard mutex_` at line 55, and is immediately followed by `return` — so
  the non-recursive `std::mutex` is never re-locked on one call path. ✓
- Lock order is only ever `mutex_ ⊃ task_data_cache_mutex()` (`world.cpp:55` then `:65`).
  Grep confirms `get_world()` / `World::mutex_` are **confined to world.cpp/.hpp**; the only
  external entry points are `world_observe_tick` (one call site: `executor_dispatch.cpp:4647`)
  and `active_world_metrics` (motion drain). **No code path takes `task_data_cache_mutex()`
  then `World::mutex_`** → no cycle → no deadlock. `push_event` (`world.cpp:24`) takes no lock
  and is called at `:106/:111` while `mutex_` is held — correct (relies on caller's lock). ✓
- **Threading:** `Executor::next_command` is the harness's per-tick main-thread entry
  (`inc/Executor.h:22`); the single `world_observe_tick` call site sits in its body, and the
  `system_timestep` gate dedups the `:557` heatmap re-entry (same thread, sequential).
  `snapshot()` runs post-sim at drain. So there is **one writer, no concurrency**.
  **Note (do not remove):** `mutex_` is therefore not strictly necessary, but it faithfully
  mirrors `ReassignThrashTracker` and is harmless — keep it.

### E. Byte-identity nuance — **CONFIRMED (no content change when off)**
`motion_metrics.cpp:1786` calls `active_world_metrics()` **unconditionally** →
`get_world().snapshot()` constructs the `static World` singleton. But: (1) the whole
`append_motion_metrics` is `#ifndef LORR_STATS → return;` (`motion_metrics.cpp:763-768`), so in
**submission builds the drain never runs and the singleton is never constructed via this path**;
(2) in LORR_STATS builds the singleton is constructed but `snapshot()` returns
`observed_ticks == 0` → the `if (wm.observed_ticks > 0)` guard (`:1787`) skips → **no `world`
key in out.json**. This is **exactly** the sibling `active_reassign_thrash_metrics()` idiom
(`:1721-1722`), which also unconditionally constructs its singleton. Zero behavioral effect
(drain is post-sim), zero out.json delta. Byte-identity holds.
- **Recommendation (NIT, optional):** wrap the drain block in
  `if (straple::get_config().world.observe) { ... }` for a clean "never constructed when off".
  But since the reassign block does **not** do this, leaving it as-is is the more consistent
  choice; either is acceptable.

### F. step_delay_age() cost — **CONFIRMED (zero-copy)**
`std::vector<int> &step_delay_age()` returns a **reference** to a function-local static
(`executor_dispatch.cpp:2894-2897`). At the hook (`:4647`) `world_observe_tick(*env,
step_delay_age())` binds that reference to the `const std::vector<int> &delay_age` param —
**no copy** when observe is ON. It is the same static the sibling loop just refreshed at
`:4628-4638` (`.assign(num_of_agents, 0)` on size change, then per-agent update), so it is the
fresh per-agent age vector sized `num_of_agents`. ✓

---

## Ranked findings

### BLOCKER — none.

### VALIDATION (affect Phase-1 match-rate; all bounded, mostly acknowledged — NOT sim bugs)
- **V1 — first-observed-tick detection skip.** `world.cpp:46-48`: the first real tick (and any
  agent-count change) hits `reset_baseline` + early `return`, so no detection runs on the
  seed tick. Breaking input: an agent whose start cell already equals `locations[0]` on the
  first observed tick → its harness seq=1 event is a startup FN. Bounded (≤1 tick), mirrors the
  `ReassignThrashTracker` idiom. *Fix:* none required; note the startup residual in the
  validation report. (Optionally seed-then-detect on the same tick, but that diverges from the
  cloned skeleton — not worth it.)
- **V2 — 30-tick assignment staleness (acknowledged, decision doc §"surviving risk").** Binding
  comes from `cache.curr_task_schedule` (up to 30 ticks stale). Breaking inputs: (a) agent
  reassigned during the window → World's bound agent ≠ harness's live agent for that
  `(task_id, seq)` → wrong-agent join miss if `agent` is a join key (see A); (b) World's stale
  `last_idx_` lags the live `idx_next_loc`, so World stalls (position no longer matches the
  stale waypoint) → missed done (FN); (c) with **repeated** waypoint locations (`[A,B,A,C]`),
  a stale `k` can match the current position at a wrong ordinal and emit an event with a large
  tick lead/lag (still joins on `(task_id, seq)`, so not a hard FP). *Fix:* none in Phase 1 —
  Phase 3 removes staleness via the fresh task-channel; validation reports FN/lag as residual.
- **V3 — join methodology (offline tooling, not code).** Join on `(task_id, seq)`; treat `agent`
  as a checked payload so V2(a) mismatches surface distinctly rather than as silent FN+FP. The
  emitted record already carries all fields.

### NIT (style / cleanliness — non-blocking)
- **N1 — mutex likely unnecessary** (flag D): single writer + post-sim snapshot. Keep for
  parity with `ReassignThrashTracker`; document, don't remove.
- **N2 — over-locking:** the full O(N) agent loop, including the delay side-data reads
  (`world.cpp:117-131`) that need no cache, runs under `task_data_cache_mutex()`. Harmless
  (the continuous block already holds this mutex per tick for a full `task_pool` deep-copy — a
  read-only O(N) pass is cheaper), and the impl notes already flag it. Could hoist delay reads
  out of the cache lock if contention ever shows.
- **N3 — drain construct-when-off** (flag E): optional `world.observe` guard around the drain
  block for "never constructed when off". Consistent-with-reassign to leave as-is.
- **N4 — summary counts are dev-only in out.json.** Because `append_motion_metrics` is
  `#ifndef LORR_STATS → no-op`, `metrics.world` (incl. summary counts) appears **only** in
  LORR_STATS builds. This is correct and consistent with every other metric block in the file,
  and Phase-1 offline validation runs are LORR_STATS + `screen<=2` (js["events"] is under
  `screen<=2`, independent of LORR_STATS). The decision-doc phrase "gate the drain on runtime
  `world.observe` NOT LORR_STATS" is slightly off vs how this project's metrics actually work;
  the impl did the sensible thing — the **observe call** is runtime-gated (runs in submission
  for future in-memory consumers), the **drain** lives with the other diagnostics. Clarify the
  doc; no code change.

---

## Adversarial edge-case table (crash / wrong-agent / dup / miss)

| Input | Path | Outcome |
|---|---|---|
| `task.locations` empty | `waypoint_count=0`; `k<waypoint_count` → `0<0` false (`world.cpp:98`) | **No crash, no OOB** (locations[k] never touched), no event. Safer than harness (`get_next_loc()` `assert(false)` on empty, `Tasks.h:25`). |
| task erased from `cache.task_pool` mid-binding | `find(tid)==end` (`world.cpp:79`) → detection skipped, binding kept | **No crash, no wrong event.** task_ids never reused → keeping binding is safe. |
| agent unassigned (`-1`) then reassigned | `tid<0` → `bound_task_id_[a]=-1` (`:76`); later `tid≠-1≠bound` → rebind/re-seed (`:82`) | Correct; fresh flags, no stale carryover. |
| `cache.valid == false` | `cache_ready=false` → whole detection block skipped; delay side-data still runs (`:117`) | **No crash.** Bindings retained, re-seed when valid again. |
| `system_states.size() < num_of_agents` | `agent<state_count` guards both position check (`:98`) and delay block (`:117`) | **No crash, no OOB**, those agents just produce no event this tick. |
| seed `idx_next_loc == size` | clamp → `k=size`; `k<waypoint_count` false | No event, `done_emitted=1`. Correct (harness already emitted earlier) — FN by staleness, no FP. |
| duplicate consecutive waypoints `[A,A,B]` | single `if`, one advance/tick (`:97-102`) | Matches harness one-per-tick; hard-commit once (`k==0`), done once (`seq==size`). |

**Every adversarial input is handled without a crash.** All index accesses are guarded by
short-circuit `&&` (`k<waypoint_count`, `agent<state_count`, `agent<sched_count`) and
`task_pool.find` is checked. Wrong/missed events only arise from the acknowledged staleness
residual (V2), never from an unguarded access.

---

## Cleanup / compile-correctness spot-checks (all pass)
- Forward decl `class SharedEnvironment;` (`world.hpp:25`) **matches** the real
  `class SharedEnvironment` (`inc/SharedEnv.h:14`) — no `-Wmismatched-tags`.
- `State.delay.{inDelay,maxDelay}` used at `world.cpp:119-121` exist (`inc/States.h:13,64-66`).
- `get_task_data_cache`/`task_data_cache_mutex`/`TaskDataCache` live in
  `namespace straple::bridge::detail` — same as World → unqualified calls resolve; call sites
  use fully-qualified `straple::bridge::detail::…`, consistent with the sibling
  `active_reassign_thrash_metrics` (`motion_metrics.cpp:1721`). The impl-notes namespace worry
  (`::bridge` vs `::bridge::detail`) is resolved: `::detail` is correct.
- CMake: `world.cpp` appended to the explicit-listed bridge sources (`CMakeLists.txt:261`). ✓
- Style: braces on all `if/else/for` in world.cpp ✓; `const`-correct (`const&` params, `const`
  locals) ✓; descriptive names (`waypoint_count`, `seed_idx`, `bound_task_id_`) ✓; dense Russian
  comments match the bridge/executor file convention ✓. No dead symbols (read-side getters
  deliberately deferred to Phase 2 per no-dead-symbols rule). ✓

---

## FINAL VERDICT: **GO**

The diff is observe-only, byte-identical when off, compiles under C++20, has no deadlock and
no crashing edge, and the `seq = k+1` emit joins the harness `js["events"]` on `(task_id, seq)`
exactly. All remaining items are acknowledged validation residuals (staleness FN/lag, startup
skip) and cosmetic NITs. Ship Phase 1; carry V1–V3 into the offline-validation report and
Phase 3's staleness fix.
