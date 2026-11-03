# Phase 1 World — Review 3 (PERF + VALIDATION lens; T3 owner)

Read-only review. Every claim below was checked against the actual code bodies (not
comments, not idea text). File:line anchors are load-bearing. Scope = Task
[59](../../readme/todo/59_world_unified_state_prediction.md) **Phase 1 only**: observe-only
`World` bridge-singleton + per-tick tracker + validation metrics; byte-identical flag-off.

---

## TL;DR verdict

- **T3 sink: use the out.json `metrics` drain (A/C mechanism), carrying B's harness-diff
  content.** The drain **DOES survive `_exit(0)`** — proven by a real 10k-agent out.json on
  disk that already contains `metrics.executor.active` + `metrics.scheduler.reassign`
  *and* `events` + `numTaskFinished`. B's "must use a per-event NDJSON sidecar because
  `_exit` skips the flush" premise is **false for the metrics drain** (B conflated it with
  the incrementally-buffered `predict_quality` NDJSON sink). No sidecar needed.
- **Validation target: diff against the harness `js["events"]` (TRUE ground truth), not
  A's internal idx-vs-cache cross-check.** The cache cross-check is partly self-referential
  (World seeds its idx *from* that cache) and stale-by-fill-age → demote to an optional
  tripwire, never the verdict.
- **Perf: negligible and allocation-free** if built on the ReassignThrashTracker /
  `step_delay_age` discipline (per-agent fixed vectors sized once). One extra O(N)/tick pass
  on top of an O(N) pass the executor **already pays unconditionally**. Prefer C's per-agent
  fixed-vector state over **A's growing `unordered_map<int,TaskEntry>`** (RAM risk on
  orz/iron/fulfill-C: 10k agents × 25k ticks).
- **Mutex: no new deadlock, low contention.** `task_data_cache_mutex()` is **already locked
  every tick on the flagship** (continuous block) + deep-copies `task_pool`; World adds one
  more short read under the same single lock, no nested locking → no lock-order cycle.
- **Port: A is zero-CMake / zero-new-TU (leanest). C needs 1 CMake line + 1 TU.** Best synthesis
  = A's zero-CMake singleton placement in the bridge header (which scheduler/planner already
  include) + C's per-agent lean state + B's detection algorithm & harness-diff.

---

## T3 — VALIDATION SINK (core of this review)

### (1) Does the out.json metrics drain flush before process exit? — YES (verified on disk)

Traced the real write path end-to-end (all in `src/driver.cpp:main`, which is *unmodifiable*
but ours-locally and reset on eval):

1. `driver.cpp:323` `system_ptr->saveResults(out.json,...)` → `CompetitionSystem.cpp:368`
   builds `js` (incl. `js["events"]` at **:405-423**, `numTaskFinished` at :377, `tasks` at
   :426) and writes it with a **local** `std::ofstream f(fileName, trunc|out)` at
   **:558-565**. That ofstream flushes+closes at `saveResults` scope-exit — **before** any
   `_exit`.
2. `driver.cpp:330` `straple::append_motion_metrics(out.json)` — an **explicit call in
   `main()`**, not an `atexit` handler. It read-modify-writes out.json, appending the
   `metrics{}` object (executor/scheduler/reassign drains from the in-memory singletons,
   `motion_metrics.cpp:1614-1760`) via a **local** `std::ofstream out(out_json_path)` at
   `motion_metrics.cpp:782-787`. Flushes on lambda/function return — **before** `_exit`.
3. `driver.cpp:365` `_exit(0)` — reached **after** both files already flushed.

`_exit(0)` bypasses `atexit` + static/global destructors + un-flushed C++ stream buffers.
It does **not** bypass a `std::ofstream` destructor that already ran during normal
function-scope exit earlier in `main()`. The metrics drain relies on neither `atexit` nor a
static-object destructor → it survives.

**Hard proof (not inference):** a real completed run
`logs/out/out_fulfill-C-D2H_00_..._LEAD_STEP_...json` (teamSize=**10000**) on disk contains
top-level `metrics` with sub-keys `['bee','environment','executor','loiter','motion',
'planner','predict','resources','scheduler','throughput']`; `metrics.executor.active` is
present; `metrics.scheduler.reassign` is present; and alongside them `events` (**49970**
entries, first `[30,6,5703,1]`) and `numTaskFinished=16351`. So the exact sink A/C want to
mirror already produces real out.json output at flagship scale, **and the diff target lives
in the same file.**

**Where B is right, and where B is wrong:** B correctly reads `driver.cpp` `_exit(0)` at
:34/:311/:365 and correctly notes `predict_quality::flush_sink()` is called from a
bench-only edit inside unmodifiable `CompetitionSystem.cpp:478`. But that flush exists
because `predict_quality` is an **incrementally-buffered** NDJSON sink (a big FILE*/string
buffer filled *during* the run) that would lose its tail at `_exit`. The `metrics` drain is
categorically different: it accumulates in memory and dumps **once, explicitly, before
`_exit`.** B's generalization "therefore World needs a per-event sidecar + per-event
`fflush`" does not follow. (Also note: metrics + `append_motion_metrics` are entirely under
`#ifdef LORR_STATS`, `motion_metrics.cpp:763` — the whole path is dev/bench-only and vanishes
on eval, which is fine: Phase-1 validation is a dev exercise; eval byte-identity is
guaranteed by the runtime flag.)

### (2) js["events"] (harness GT) vs A's TaskDataCache-idx cross-check — GT is materially stronger

- `js["events"]` = `task_manager.events` verbatim (`CompetitionSystem.cpp:409` iterates
  `task_manager.events`), pushed at `TaskManager.cpp:155`
  `events.push_back(make_tuple(timestep,k,task->task_id,task->idx_next_loc))` — the **same
  stream** that drives `num_of_task_finish`. Fields `[timestep, agent_id, task_id, seq_id]`
  with `seq_id` = **post-increment** `idx_next_loc` (`:140` then `:155`). This is reality.
- A's Tier (idx vs `cache.task_pool[t].idx_next_loc`) compares World's replayed idx against a
  value that (a) is populated *from the same TaskManager* at a ~30-tick cadence via
  `plan_paths_impl` (`planner_dispatch.cpp:1648`), and (b) World itself **seeds from** on
  rebind. So it largely validates internal consistency, not correctness-vs-reality, and it
  is stale-by-fill-age. A itself flags this ("do not report World as matching ground truth
  without the residual", Open-question 1).
- For an **observe-only** tracker whose entire purpose is "our detected events == reality",
  only the `js["events"]` diff proves the claim. **Verdict: harness-diff is the verdict;
  idx-vs-cache is an optional cheap tripwire.**

### T3 resolution — the single synthesized sink

Combine **A/C's proven out.json drain mechanism** with **B's correct harness-diff content**,
dropping B's sidecar and A's cross-check-as-verdict:

1. **Accumulate in memory** (under `LORR_STATS`, like every other series): summary counters
   + the **sparse** detected-event list (hundreds–thousands/run; verified sparse — events
   only fire on a waypoint reach). No per-tick IO, no `fflush`, no sidecar file.
2. **Drain once** as `metrics["world"]` inside `append_motion_metrics`, mirroring the
   reassign block (`motion_metrics.cpp:1719-1760`): summary counts **+** the event list as
   SoA arrays `{tick[], agent[], task_id[], seq_id[], kind[]}`. Guard `observed_ticks>0`
   (mirror :1721) so flag-off adds no key.
3. **Offline verdict** (a small step in `scripts/benchmark.py`, which already parses
   out.json): join `out.json["metrics"]["world"]["events"]` (ours) with `out.json["events"]`
   (GT) on key `(agent, task_id, seq_id)`. Both already live in the same file.

This gets B's airtight validation **without** a second file, per-event `fflush`, a
benchmark.py merge step, or the `_exit` concern; and it avoids elevating A's stale
self-referential cross-check to the verdict.

**Optional fallback:** if crash/timeout robustness ever matters, keep B's incremental
`<LORR_OUT_JSON>.world.ndjson` (sparse, per-event `fflush`) as a *secondary* sink. Reason it
is not primary: the **SIGINT path** (`driver.cpp:27-35`) calls `saveResults` but **not**
`append_motion_metrics` — so a timeout-killed run has GT `events` but no `metrics.world`.
For a validation run taken to completion this is a non-issue; noted for honesty.

### Recommended validation metrics (what actually proves correctness)

Emit (summary) `observed_ticks`, `hard_commit_total`, `done_total`, `event_total`,
`agents_in_delay_ticks`, `max_delay_bracket`; (events SoA) `tick/agent/task_id/seq_id/kind`.
Offline verdict from the join:
- `event_match_rate` = matched/|GT| → **≈1.0** minus final-tick FN.
- `false_positives` (ours with no GT match) → **must be 0** (any FP = real detection bug:
  binding drift or a `while`-instead-of-`if` multi-increment).
- `lead_lag_hist` of `t_ours − t_gt` → expect a **clean +1 mode** (systematic, structural —
  see below; report raw, never hand-correct).
- `false_negatives` → expect only **≤ last-tick** (no `T+1` observe after final
  `update_tasks`).
- `done_count == numTaskFinished`; `hard_commit_count == #(seq_id==1)`.

The clean **+1** lag is real and expected: the executor sees tick-T post-move positions no
earlier than its tick-`T+1` call. Verified source: `CompetitionSystem` syncs exec_env to
pre-move state, `TaskManager::check_finished_tasks` increments on post-move `states`
(`TaskManager.cpp:137-140`), and `env->system_states` == that same real vector
(`Simulator.cpp:378-379`, per spec 59:17). A wide/multimodal lag ⇒ bookkeeping bug.

---

## Per-idea verdict (validation + perf)

| | Sink mechanism | Validation target | Per-tick perf | State model | Port cost |
|---|---|---|---|---|---|
| **A** | out.json drain (header-only `world_series.hpp`) — **correct & proven** | idx-vs-cache cross-check — **weak/self-referential**; harness-diff only in Open-Q | O(N), reuses `step_delay_age` — good | **`unordered_map<int,TaskEntry>` grows per run — RAM risk** | **zero CMake, zero new TU — leanest** |
| **B** | per-event NDJSON sidecar + `fflush` — **unnecessary** (drain survives `_exit`) | **harness `js["events"]` diff — correct & the strongest** | O(N), single-`if` replay — good | per-agent binding, transient cache reads — lean | STEP-only hook (`next_command_step_planner`) — narrower; sidecar needs benchmark.py merge |
| **C** | out.json drain (mirror reassign block) — **correct & proven** | `done_total` vs `numTaskFinished` — right but **thin** (no per-event diff) | O(N), reuses `step_delay_age`, `system_timestep`-gated — **best discipline** | **per-agent fixed vectors (ReassignThrashTracker) — leanest** | +1 CMake line, +1 TU (`world.cpp`); future-fit read API |

- **A** — sink mechanism right; validation target wrong (fix by adopting B's harness-diff);
  **state model is the memory risk** (per-task map). Port is the cheapest.
- **B** — validation target right (the whole reason to do this); **sink mechanism is a
  solution to a non-problem** (drain survives `_exit`); hook is STEP-only (flagship is STEP,
  so it works, but A/C's mode-agnostic seam is strictly better). Detection algorithm is the
  most carefully verified (single-`if`, rebind, re-seed, `find()==end` guard, edge-case
  table) — **adopt it.**
- **C** — sink right, **perf discipline the best** (per-agent fixed vectors, tick-gated,
  snapshot() under mutex), future-fit; validation content too thin (needs B's event diff).
  Costs one CMake line.

---

## Perf analysis (verified)

**One extra O(N)/tick pass, on top of one already paid unconditionally.** The delay-age loop
`executor_dispatch.cpp:4627-4638` walks all `env->system_states` **every tick, for every
mode, gated only on `env!=nullptr`** (not flag-gated). So the executor already pays exactly
this O(N) shape each tick. `ReassignThrashTracker::observe` pays another, `environment_observe`
another. World adds one more, **behind `world.observe` (default-off → literally not entered,
byte-identical flagship,** `next_command` guard = one predicted-false bool on an
already-hot `get_config()`). At N=10000 (max; verified 21 scenarios at teamSize=10000, incl.
warehouse/orz/iron), a pass of ~10 field reads + one map lookup/agent is negligible vs the
per-tick EPIBTX solve. Reuse `step_delay_age()` for `delay_age` (it is a function-local
static `std::vector<int>`, `:2893`, resized only on agent-count change) — do not recompute.

**Allocation churn — must be zero per tick; the template is ReassignThrashTracker
(`scheduler_dispatch.cpp:341-521`).** Its per-agent buffers are **member `std::vector`s**
(`:512-518`) `.assign()`ed **only** in `reset_baseline` (init / agent-count change,
`:493-507`), never per tick. `observe()` does zero heap alloc — reads + counter bumps; the
`series_.push_back` is under `LORR_STATS` and amortized. **World must copy this discipline
verbatim.** ⚠ **A's `std::unordered_map<int,TaskEntry> tasks` + per-task `locations` copies
violate it**: on fulfill-C the map would grow to tens of thousands of entries over
25k ticks, each cloning a `locations` vector — a real memory-growth cost on maps already at
the RAM ceiling (orz/iron ~69GiB HM, memory `project_orz_ram_serial` /
`project_eval_oom_rootcause` target ≤128GB). **Prefer C's per-agent fixed-vector state**;
read task `locations` transiently from the cache under lock rather than mirroring all tasks
into a persistent map. Add the `system_timestep` double-call guard (`ReassignThrashTracker.cpp:353`
`if (now <= last_system_tick_) return;`) so a repeat call in one tick can't double-count.

**Mutex — no new deadlock, low contention (verified holders).** `task_data_cache_mutex()`
lockers (grep): writer `planner_dispatch.cpp:1648` (`plan_paths_impl` populates the cache,
~30-tick cadence, planner/worker thread); readers `executor_dispatch.cpp:1313`, `:3406`
(micro-planner swap-in), `:3700` (continuous block). **The flagship already locks this mutex
every tick**: kDefaults has `scheduler.continuous=true` (`config.hpp:3915`) +
`mode=BACKGROUND` (`:3742`), so the continuous block (`:3691-3738`) runs each tick when the
worker is idle and, under the lock, **deep-copies `cache.task_pool` into `env->task_pool`**
(`:3708-3711`) — a per-tick cost far larger than World's read. World adds one more short
critical section on the **same single mutex** with **no nested locking** (same as every
existing reader) → **no lock-ordering cycle, no new deadlock.** Cross-thread contention is
only executor-main vs the infrequent planner-worker writer — the existing pattern.
**Mitigation:** snapshot the needed cache slice once per tick under the lock, run the O(N)
agent loop **outside** the lock (C Risk#1); ideally re-copy only when the cache advanced
(needs a tiny `generation` counter on `TaskDataCache`) to skip the redundant per-tick copy.

---

## Port-cost / CMake verdict (verified)

- `src/*.cpp` is **globbed** (`CMakeLists.txt:164`) → `src/motion_metrics.cpp` auto-compiled;
  it is **modifiable** (not in `Evaluation_Environment.md:12-14`). The `metrics["world"]`
  drain block needs **no CMake edit**.
- `solution/src/utils/*.cpp` is **globbed** (`:212` `SOLUTION_EPIBT_UTILS`) → `config.cpp`
  auto-compiled; flag field + `parse_bool_env` need **no CMake edit**.
- Bridge sources are **explicitly listed, not globbed** (`:257-262`:
  `shared_env_bridge.cpp`, `bridge_state_convert.cpp`, …). So **C's new
  `solution/src/bridge/world.cpp` requires a `list(APPEND SOURCES ...)` line** (C's own table
  admits this). **A's reuse of `shared_env_bridge.cpp` for the singleton + header-only
  `world_series.hpp` needs no CMake edit** and no new TU.
- **Verdict:** A's port is the leanest (zero CMake, zero new TU). C's is one CMake line + one
  TU for cleaner encapsulation + a frozen read-API. Given Phase 1 is observe-only and the
  project favors minimal churn, **prefer A's zero-CMake singleton placement** — but put the
  accessor in `shared_env_bridge_internal.hpp` (namespace `straple::bridge::detail`, which
  `scheduler_dispatch.cpp` + `planner_dispatch.cpp` already include; it's where
  `get_task_data_cache()`/`build_straple_task_pool` live) so Phase 2-3 readers link the one
  instance — this delivers **C's cross-TU future-fit at A's zero-CMake cost.**

---

## The single synthesized validation + perf design

**Singleton (A's mechanism, C's placement).** `struct World` + `[[nodiscard]] World&
get_world_state()` + `std::mutex& world_state_mutex()` declared in
`shared_env_bridge_internal.hpp` (`straple::bridge::detail`, after `TaskDataCache` :55),
defined function-local-static in `shared_env_bridge.cpp` (mirror `get_task_data_cache()`,
`:85-93`). Zero CMake edit; readable by executor(writer)/scheduler/planner(Phase 2-3).

**State shape (C's lean discipline, NOT A's per-task map).** Per-agent **fixed** vectors
sized once in a `reset_baseline`-style path on agent-count change (ReassignThrashTracker
`:493-507`): `task_id[]`, `world_idx_next[]`, `hard_committed[]`, `in_delay[]`,
`delay_bracket[]`. No persistent per-task container; read `locations` transiently from the
cache. Zero per-tick heap alloc. Expose C's `const` getters (`is_hard_committed`, `task_of`,
`next_waypoint_index`, `in_delay`, `delay_bracket`) as the frozen Phase-2..5 read API.

**Seam (A/C, mode-agnostic).** In `Executor::next_command` immediately after the delay-age
block (~`:4638`), **before** the `runBackend`/mode dispatch (`:4712-4819`):
`if (env && get_config().world.observe) { world_observe_tick(env); }`. Runs every tick for
every mode (superset of B's STEP-only `next_command_step_planner` seam). Gate the body by
`system_timestep` (ReassignThrashTracker `:353`) against double-count. Reuse
`step_delay_age()` for `delay_age`.

**Detection (B's algorithm — the most carefully verified).** Under `task_data_cache_mutex()`
snapshot the cache slice; then per agent: bind on `cache.curr_task_schedule[a]`; re-seed idx
from `cache.task_pool[tid].idx_next_loc` on (re)bind; **single `if`** `pos ==
locations[idx] → idx++` (mirror `TaskManager.cpp:137-140`, never `while` — harness consumes
≤1 wp/agent/tick, else duplicate-consecutive `[A,A,B]` double-counts); emit event with
post-increment `seq_id` + `kind` (`idx==1`→hard-commit, `idx==size`→done); drop binding on
done; guard `find()==end` for erased tasks.

**Sink / validation (T3 resolution).** Header-only `world_series.hpp` (twin of
`executor_series.hpp`) accumulates summary counts + the sparse event list in memory under
`LORR_STATS`. `motion_metrics.cpp` `append_motion_metrics` drains `metrics["world"]`
(summary + SoA event arrays), guarded `observed_ticks>0`. Offline `benchmark.py` join of
`metrics.world.events` vs harness `events` → match-rate / FP==0 / clean +1 lag / FN≤last /
done==`numTaskFinished` / hard_commit==#(seq_id==1). Optional in-process idx-vs-cache
tripwire only. Optional NDJSON sidecar only if crash-robustness is later required.

**Flag.** `world.observe` (bool, default `false`) in a new `WorldConfig` sub-struct
(`config.hpp`, mirror `scheduler.continuous_releases` `:3916`), env `LORR_WORLD_OBSERVE` via
`parse_bool_env` (`config.cpp`, next to `:600-601`). Metrics additionally under `LORR_STATS`.
Byte-identity flag-off is structural (observe-only: reads `env`+cache, writes a private
singleton; never touches `agent_command`/`staged_actions`/`env`).
