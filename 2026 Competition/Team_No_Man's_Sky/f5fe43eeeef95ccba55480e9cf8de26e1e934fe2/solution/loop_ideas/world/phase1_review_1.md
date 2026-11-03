# World Phase 1 — CORRECTNESS/BUGS review (reviewer 1)

Lens: **correctness of the observe-only tracker** — hook placement (T1), assignment-
binding drift (T4), and event-detection divergence vs the harness ground truth. Every
claim below was verified by reading the actual function bodies (not comments), file:line
cited. Verdicts resolve the tensions the idea agents left open.

Acceptance bar for Phase 1: the tracker's detected events must equal `js["events"]`
(harness ground truth) modulo two *provable* residuals — the terminal-tick miss and the
30-tick assignment-staleness window. Any **false positive**, **wrong-agent**, or
**duplicate** event is a real bug, not "acceptable variance".

---

## Verdicts per idea

| Idea | Hook (T1) | Rebind (T4) | Detection core | Verdict |
|---|---|---|---|---|
| **A** | ✅ mode-agnostic seam `next_command:4638` (correct) | ⚠️ per-**task** monotone idx → duplicate-**safe**, BUT per-**agent** `hard_committed` flag leaks across reassignment → **MISSES** every post-first hard-commit; no `system_timestep` gate → tick-counters double-count | single `if`, correct rule | **Best hook, best duplicate-safety, but two real bugs (flag leak + no idempotency gate).** |
| **B** | ❌ `next_command_step_planner:3659` — **STEP-only**; skips SYNC_STEP maps (simple/tunnel/maze/room by default) → observes nothing on 4 of 5 smoke maps | ✅ most explicit (rebind on `curr_task_schedule` change, re-seed idx, drop-on-DONE, `find()==end` guard) — BUT drop-on-DONE is **undone by next-tick stale rebind** → duplicate DONE | single `if`, correct rule; best validation harness (offline `(agent,task,seq)` join) | **Best T4 analysis + validation design, fatal hook choice, residual duplicate bug.** |
| **C** | ✅ mode-agnostic seam `next_command:4638` (correct) + `system_timestep` gate cloned from `ReassignThrashTracker:353` | ⚠️ clones `ReassignThrashTracker`, which **detects switches but does NOT replay idx**; its `committed_task()`/`live_task()` read `env->curr_task_schedule`/`env->task_pool` **directly → empty on exec_env**. Must redirect to cache + ADD idx-replay/seed/done-guard (not in skeleton) | position-crossing (new); risk of stale mis-attribution noted | **Best skeleton discipline (gate), but the clone hides two traps that must be made explicit.** |

No idea is correct as-written. The synthesized design (bottom) takes C's hook+gate, A's
per-task duplicate-safety, B's explicit rebind + validation, and fixes all three.

---

## T1 — per-tick hook: RESOLVED → `Executor::next_command` body, right after the
delay-age block (`executor_dispatch.cpp:4638`), gated on `system_timestep`.

**Chosen: A/C's seam (4638), NOT B's (3659).** Proof by code:

1. **`Executor::next_command` (`executor_dispatch.cpp:4598`) is the single per-tick entry
   for every mode.** It is called once from `Simulator::move` (`src/Simulator.cpp:139`),
   which is called once per loop iteration (`src/CompetitionSystem.cpp:260`). The mode
   dispatch happens *below* the seam, inside the `runBackend` lambda (:4712-4818): STEP →
   `next_command_step_planner` (:4725); SYNC_STEP → `next_command_sync_step_planner`
   (:4732); LEAD_STEP → sync/step by X (:4740-4746); TICK → micro/adaptive (:4749-4761);
   DEFAULT/others → executor policy (:4816). The delay-age block (:4627-4638) sits *above*
   `runBackend`, so a sibling World call there runs **before** and **regardless of** the
   mode branch → covers all modes. Verified the delay-age loop runs every tick: unconditional
   `for` over `env->system_states`, `age[i] = inDelay ? age[i]+1 : 0` (:4633-4637).

2. **B's hook is STEP-only and misses the default SYNC_STEP maps.** `next_command_step_planner`
   is invoked *only* from the STEP and LEAD_STEP(X≥1) branches of `runBackend`
   (:4725, :4745). Under the default per-scenario overrides (`LORR_TEST_OVERRIDES` on),
   **simple/tunnel/maze/room + maze_A/B/room_A/B run SYNC_STEP** (`config.hpp:2738`,
   `:2746`, `:2756`, `:2760`, `:2771`, `:2780`) → they dispatch to
   `next_command_sync_step_planner` and **never enter B's hook**. Only rand/fulfill/iron/orz/bos
   stay STEP (`config.hpp:3222` comment; RAND override at :2801 has no `planner_mode`). The
   `/test` smoke group is simple+tunnel+maze+room+rand → **4 of 5 would observe nothing under
   B**. B itself concedes this (risk #3) but under-weights it: it is disqualifying for a
   validation harness. The flagship default is STEP (`config.hpp:3223`) + BACKGROUND
   (`:3742`), so B *would* cover the flagship on large maps — but not the dev maps used to
   prove correctness.

3. **The seam must gate on `system_timestep`.** `Executor::next_command` can be called more
   than once per real tick — proven by the heatmap collector's own defense: `begin_commit(env->system_timestep, …)` with the comment `return; // этот тик уже закоммичен (повторный
   вызов next_command)` (`executor_dispatch.cpp:551,557`). The delay-age loop (:4627-4638)
   is **not** gated and would double-increment on a repeated call — a pre-existing latent
   drift A inherits by reusing it. For World, event detection via a **monotone idx** is
   naturally idempotent to a same-tick repeat (positions unchanged ⇒ `pos==locations[idx]`
   already consumed ⇒ no re-advance), but any **tick counter** (`observed_ticks`,
   `delay_bracket_ticks`) double-counts. C's clone gets this right (`ReassignThrashTracker::observe`
   gate `if (now <= last_system_tick_) return;` at `scheduler_dispatch.cpp:353`); A omits it.
   **Adopt the gate.**

Seam (final):
```cpp
// executor_dispatch.cpp, immediately after the delay-age block (~:4638)
if (env != nullptr && straple::get_config().world.observe) {
    straple::bridge::detail::get_world().observe_tick(env);   // gates internally on system_timestep
}
```

---

## T4 — assignment-binding drift: RESOLVED

### Does `ReassignThrashTracker` already handle rebind? Partially — and not the part World needs.
Read `scheduler_dispatch.cpp:341-521`:
- It **detects** an assignment change (`cur != prev` at :370 → `prev_committed_task_[agent]=cur`
  at :404). So "which task is this agent on" is tracked.
- It **does NOT replay waypoint progress.** It never advances an idx from positions; it reads
  `idx_next_loc` only to *classify* a switch as before/after-open (`live_task` :480-491,
  `:375,409`), trusting the task_pool's TRUE `idx_next_loc`.
- Its helpers read `env->curr_task_schedule` (`committed_task` :471-475) and `env->task_pool`
  (`live_task` :481) **directly from the passed env** — valid there because it runs on the
  scheduler's snapshot env (which has task data), **empty on exec_env** (see checklist).

⇒ **Phase 1 must ADD**, on top of the clone: (a) redirect all task reads to `TaskDataCache`;
(b) a per-task monotone idx replayed from positions; (c) seed a task's idx from
`cache.task_pool[tid].idx_next_loc` when first seen; (d) a per-task `done` guard.

### The rebind design (correct)
- **Binding source** = `TaskDataCache.curr_task_schedule[a]` under `task_data_cache_mutex()`
  (same 30-tick commit cadence as the harness `set_task_assignment`,
  `CompetitionSystem.cpp:237`). Never `exec_env` task fields.
- **Progress keyed per TASK, not per agent.** `world.tasks[task_id] = {locations,
  world_idx_next, done}`. A task's replayed idx belongs to the task; reassigning an agent
  does not reset it. This makes DONE **inherently non-repeatable**: once
  `world_idx_next == size`, the guard `k < size` blocks any further advance, no matter how
  many stale ticks/agents re-reference the id.
- **Hard-commit / done derived from the per-task transition** (`world_idx_next` 0→1 =
  hard_commit; `== size` = done), **not** a per-agent flag. This avoids A's leak (below).
- **Seed on first sight** of a task_id from `cache.task_pool[tid].idx_next_loc` (fresh
  assignment ⇒ 0). Guard `cache.task_pool.find(tid) == end` (finished/erased) → skip.
- **Attribution**: the event's agent = the agent physically at `locations[k]` this tick
  (only the assigned agent can be, mirroring the harness's `current_assignment[k]` loop).

### The breaking input (concrete) and why naive trackers fail

**Sequence (duplicate DONE — the top T4 bug):** task `T1 = [P1, D1]`, agent `A0`.
- Cache refresh at tick 30 captures `A0→T1`, `T1.idx_next_loc = 1` (A0 already reached P1),
  `T1` still in `cache.task_pool`. A0 is en route to D1.
- Tick ~35: A0 reaches `D1`. Harness (`TaskManager.cpp:137-145`) increments `T1.idx 1→2 == size`
  → DONE: `current_assignment[A0] = -1`, `ongoing_tasks.erase(T1)`. **These take effect
  immediately in the harness**, but the `TaskDataCache` snapshot from tick 30 still shows
  `A0→T1` with `T1` in pool at `idx=1` until the next refresh (~tick 60).
- Tick ~36: World sees A0 at `D1 = locations[1]`, idx 1→2 == size → emit DONE, (naively) drop
  binding.
- **Ticks 37-59 (stale window):** a freed agent commonly **lingers at the dropoff** until its
  next 30-tick assignment. Each tick, `cache.curr_task_schedule[A0] = T1 ≥ 0` and (B's rule)
  `!bound → REBIND` to `T1`, re-seed `idx = cache.task_pool[T1].idx_next_loc = 1`; A0 still at
  `D1 = locations[1]` → advance 1→2 → **emit DONE again, every tick**. **DUPLICATE DONE ×~20.**

Naive-tracker failure modes this input (and its hard-commit analogue) produces:
- **DUPLICATE** — B's per-agent idx with drop-then-stale-rebind (above).
- **MISSED** — A's per-agent `hard_committed` flag (`w.agents[a].hard_committed`, set at
  ideas_A `world_observe_tick` and never reset on rebind): after A0 finishes T1
  (`hard_committed=true`) and is reassigned to T2, the guard
  `if (t.world_idx_next==1 && !wa.hard_committed)` is false → **T2's hard-commit is never
  counted**. Systematic undercount of every agent's 2nd..Nth hard-commit.
- **WRONG-AGENT** — keying detection on "is any agent at any waypoint of this task" instead of
  "the *assigned* agent at `locations[idx]`" would fire for an unrelated agent transiting the
  cell (C risk #3). All three avoid this by indexing `locations[idx]` of the *assigned* task
  only — keep it that way.

### The fix
Per-**task** monotone idx + a `done` flag (kills DUPLICATE structurally) **and**
transition-based hard-commit/done (kills A's per-agent-flag MISS) **and** attribution to the
physically-present assigned agent (kills WRONG-AGENT). Seed-on-first-sight from cache;
`find()==end` guard for erased tasks. The stale window then produces at most a bounded,
*expected* count drift vs `numTaskFinished`, never a duplicate/FP.

---

## Verification checklist (each confirmed/refuted, file:line)

- **`next_command:4598` per-tick, every-mode, body modifiable** — ✅ CONFIRMED. Called once
  per tick from `Simulator.cpp:139` ← `CompetitionSystem.cpp:260`. Mode dispatch is *below*
  the seam (`runBackend` :4712-4818). Body lives in modifiable `executor_dispatch.cpp`
  (only the decl is in unmodifiable `inc/Executor.h`; `src/Executor.cpp` untouched).
- **Delay-age loop `~:4627-4638` runs every tick** — ✅ CONFIRMED, but **NOT** gated on
  `system_timestep` → would double-count on the documented repeated call (:557). Reuse the
  data (`step_delay_age()` at :2893-2896) but add a gate for World's own counters.
- **exec-side `task_pool` empty; task data only in `TaskDataCache`** — ✅ CONFIRMED.
  `sync_shared_env_executor` = only `simulator.sync_shared_env(exec_env)`
  (`CompetitionSystem.cpp:67-69`); `Simulator::sync_shared_env` sets `system_states`,
  `curr_states`, `start_states`, `system_timestep`, `staged_actions` — **never**
  `task_pool`/`curr_task_schedule`/`goal_locations` (`Simulator.cpp:375-395`). The continuous
  block only *temporarily* swaps the cache into `env` and restores it
  (`executor_dispatch.cpp:3700-3736`). Cache struct + accessors:
  `shared_env_bridge_internal.hpp:49-58`; def `shared_env_bridge.cpp` (function-local static,
  as A/C mirror). **Consequence:** a literal `ReassignThrashTracker` clone (reads `env->…`)
  detects **zero** events on exec_env — must redirect to the cache.
- **Ground-truth rule `TaskManager.cpp:137-155`** — ✅ CONFIRMED verbatim: per agent `k`,
  `if (current_assignment[k]!=-1 && states[k].location == ongoing_tasks[curr]->get_next_loc())`
  → `task->idx_next_loc += 1` (**one** increment/tick, :140); `is_finished()` ⇔
  `idx_next_loc==locations.size()` (`Tasks.h:30-33`) → erase + `current_assignment[k]=-1`
  (:144-145); `events.push_back({timestep, k, task_id, idx_next_loc})` **post-increment**
  (:155). `get_next_loc()` = `locations.at(idx_next_loc)` (`Tasks.h:17-28`). hard-commit ⇔
  seq 0→1; done ⇔ seq==size. `js["events"]=[timestep,agent,task_id,seq]`
  (`CompetitionSystem.cpp:409-423`).
- **Delay bracket `{minDelay,maxDelay}` exist; `delay_age` readable exec-side** — ✅ CONFIRMED.
  `struct Delay { int minDelay; int maxDelay; bool inDelay; }` (`inc/Delay.h:6-8`), exposed via
  `State.delay` (`inc/States.h:13`); readable from `env->system_states[a].delay.*`.
  `delay_age` = `step_delay_age()[a]` (`executor_dispatch.cpp:2893`). Note: **exact remaining
  delay is NOT observable** (lives in Simulator-side `DelayGenerator`) — report the bracket
  only, as the master plan says (59:80-84). Report bracket as observe-only side data, keep it
  **out of** the correctness/event path.
- **Byte-identity when flag OFF** — ✅ CONFIRMED by construction: the only new executor code is
  one guarded call reading a hot `const bool` (`get_config().world.observe`); off ⇒ branch not
  taken, no alloc, no `system_states`/cache read, no ordering change, singleton (function-local
  static) not even constructed. Observe-only even when ON: writes only its private singleton,
  never `agent_command`/`staged_actions`/`env`. Metrics gated additionally by `-DLORR_STATS`
  (`motion_metrics.cpp:762-766`). **Caveat:** the `kDefaults` designated-initializer must add
  `.world` in *declaration order* or it won't compile — verify on the compile-smoke.
- **Metrics sink reachable (refutes B's `_exit` objection for A/C)** — ✅ CONFIRMED.
  `append_motion_metrics(output)` is called **explicitly** in `driver.cpp:330` **before**
  `_exit(0)` (:365) — not via `atexit`. It read-modify-writes out.json
  (`motion_metrics.cpp:762-783`) and drains singletons under `if (observed_ticks>0)`
  (pattern at :1720-1759, `metrics["scheduler"]["reassign"]`). `src/motion_metrics.cpp` is
  **modifiable** (not in `Evaluation_Environment.md:13-37`). So A/C's `metrics["world"]` works
  on the main path. **Caveat:** the SIGINT early-exit (`driver.cpp:30-34`) calls `saveResults`
  then `_exit(0)` **without** `append_motion_metrics` → no `metrics["world"]` on interrupt
  (diagnostic-only path; acceptable). B's sidecar is a valid *alternative* (needs `LORR_OUT_JSON`
  + per-event `fflush`) but is not required for aggregate validation.

---

## Edge-case table (ground truth verified vs required tracker behaviour)

| Case | Ground truth (file:line) | Required tracker behaviour |
|---|---|---|
| Agent unassigned (`schedule[a]==-1`) | no increment (`current_assignment==-1` guard, `TaskManager.cpp:137`) | binding cleared; emit nothing |
| Empty task list | reveal keeps ≥`num_tasks_reveal` (`:190`); no assigned task ⇒ no increment | no-op |
| Single-waypoint task `[A]` | reach A → idx 0→1 == size ⇒ hard-commit **and** done in one increment; one event seq=1 (`:140-155`) | one event; count it in **both** hard_commit (seq==1) and done. **Do NOT `else` the two checks.** |
| Duplicate consecutive locs `[A,A,B]` | 2 ticks parked on A consume both A's; leave early ⇒ stalls (`:137-140`, one incr/tick) | **single `if`, never `while`** — replicate the 2-tick consume exactly |
| Agent already at wp0 on assignment | next tick `location==locations[0]` ⇒ idx 0→1 | seed idx=0 from cache; first observed tick emits hard-commit |
| Agent in delay **at** a waypoint | **no delay gate** — pure `location==` (`:137`) increments even while delayed | matches (position read only); record delay bracket separately |
| Agent revisiting a cell `[A,B,A]` | indexes `locations[idx]` in order (`get_next_loc`) | index in order; a revisit of A while idx points at B does not match ⇒ no misfire |
| Reassignment mid-progress | **forbidden** once `idx>0` (`validate_task_assignment` `:46,54`); allowed while `idx==0` | rebind on `curr_task_schedule` change; new task truly has idx==0 ⇒ seed 0 |
| Task finishes & erased | `ongoing_tasks.erase` (`:145`), `schedule[a]=-1`; cache lags ~30 ticks | per-task `done` flag blocks re-fire; `find()==end` guard; **do not re-emit in the stale window** |
| Terminal tick | harness increments at final `update_tasks` (`CompetitionSystem.cpp:267`) | **unobservable in-process** (no next iteration to sync it) ⇒ bounded FN; annotate, don't "fix" |
| Repeated `next_command` same tick | positions unchanged | monotone idx ⇒ idempotent for events; **gate counters on `system_timestep`** |

---

## Top-3 divergence bugs + fixes

1. **DUPLICATE DONE/hard-commit via stale-cache rebind after finish.** Root: harness clears
   `current_assignment[a]=-1` and erases the task *immediately* on finish
   (`TaskManager.cpp:144-145`), but `TaskDataCache` still shows the agent on the finished task
   (with a stale idx) for up to one ~30-tick plan cycle; a freed agent typically lingers on the
   dropoff cell. A per-agent re-bind (B) re-detects DONE every stale tick. **Fix:** key progress
   per **task_id** with a monotone `world_idx_next` + `done` flag; the `k<size` guard makes a
   finished task un-re-fireable regardless of stale rebinds. (A's per-task keying already has
   this property — port it.)

2. **Empty-exec-env clone (silent zero detection) + per-agent flag leak (silent undercount).**
   Root (a): `ReassignThrashTracker::committed_task/live_task` read `env->curr_task_schedule`/
   `env->task_pool` (`scheduler_dispatch.cpp:471-491`), **empty on exec_env** — a literal clone
   detects nothing. Root (b): A's per-agent `hard_committed` never resets on rebind → misses
   every post-first hard-commit. **Fix:** redirect all task reads to `TaskDataCache` under its
   mutex; derive hard-commit from the per-**task** 0→1 transition, drop the per-agent flag.

3. **Uncounted/double-counted ticks + terminal-tick FN + lag mislabel.** Root: `next_command`
   can run >1×/tick (`:557`) → ungated counters drift; the terminal tick's arrivals are never
   synced into exec_env (`CompetitionSystem.cpp:260-267` has no post-final iteration); and B's
   predicted "+1 lag mode" is **mis-stated** — the harness stamps arrivals in post-move
   positions `P` at `get_curr_timestep()` (post-increment, `Simulator.h:92`, `Simulator.cpp:197`),
   and the executor first *sees* `P` at the next iteration with `exec_env->system_timestep`
   equal to that **same** value (sync at `CompetitionSystem.cpp:258` before the next move
   increments) ⇒ **timestamp offset is 0, not +1**. **Fix:** gate `observe_tick` on
   `system_timestep` (mirror `:353`); expect bounded terminal-tick FN and 0-offset timestamps;
   join validation on `(agent, task_id, seq_id)` so it is robust to whatever the empirical lag
   is.

---

## Synthesized correct design (correctness-critical parts only)

- **Hook:** mode-agnostic seam in `Executor::next_command` right after the delay-age block
  (`executor_dispatch.cpp:~4638`), `if (env && get_config().world.observe) get_world().observe_tick(env);`.
- **Idempotency gate:** first line of `observe_tick` — `const int now = env->system_timestep;
  if (now <= last_observed_tick_) return; last_observed_tick_ = now;` (mirror
  `scheduler_dispatch.cpp:353`). Also reset per-agent-count change (mirror `:349`).
- **Truth sources:** positions = `env->system_states[a].location`; assignment + waypoints =
  `TaskDataCache` under `task_data_cache_mutex()` (exec_env task fields are empty). Never read
  `env->task_pool`/`curr_task_schedule` directly.
- **State:** per-agent `bound_task_id[a]`; per-**task** `tasks[tid] = { locations (immutable per
  life, `TaskManager.cpp:194`), world_idx_next, done }`.
- **Per tick, per agent a:** `tid = cache.curr_task_schedule[a]`; if `tid<0` clear binding,
  continue. On first sight of `tid` (or `find`): create `tasks[tid]` seeded
  `world_idx_next = cache.task_pool[tid].idx_next_loc`; if erased (`find()==end`) skip.
  Then the **single** step: `k = tasks[tid].world_idx_next; if (k < locations.size() &&
  system_states[a].location == locations[k]) { world_idx_next = k+1; if (k==0) hard_commit(a,tid,1);
  if (world_idx_next==size) { done(a,tid,size); tasks[tid].done=true; } }`. Note `k==0` and
  `==size` are **independent** (single-waypoint fires both). A `done` task can never re-fire
  (`k<size` false).
- **Delay bracket** = `{delay.minDelay, delay.maxDelay, inDelay, step_delay_age()[a]}` — recorded
  as observe-only side data, **excluded** from the correctness/event path.
- **Validation:** aggregate counts to `metrics["world"]` via `append_motion_metrics`
  (`motion_metrics.cpp`, `if (observed_ticks>0)`): `hard_commit_total == #(seq==1 in js["events"])`,
  `done_total == numTaskFinished`, `false_positive == 0`. Optional dev-only per-event stream
  (B's sidecar) for the `(agent,task_id,seq_id)` offline join if per-event proof is wanted.
  Expected residuals to annotate (not bugs): terminal-tick FN; bounded count drift in the
  30-tick assignment-staleness window.

Biggest surviving correctness risk after the fix: the **30-tick assignment-staleness window**
itself — during it, World's *attribution* (which agent owns a task) can differ from the harness
for tasks that finish-and-reassign inside the window. The per-task `done` guard prevents
duplicates/FPs, but a small, *expected* count drift vs `numTaskFinished` remains; it must be
reported as the residual, never papered over, and it is exactly what Phase 3's fresh channel
removes.
