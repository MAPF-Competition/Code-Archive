# World — Phase 1 (observe-only tracker + validation) — proposal B

Lens: **event-detection correctness + observe-only validation.** Every claim below is
cross-checked against the actual code (bodies read, not comments). Anchors are file:line.

Scope of Phase 1 (per `readme/todo/59_...md:104-111`): build the bridge-singleton `World`
+ a per-tick tracker that OBSERVES agent/task state from real positions and detects events
(hard-commit / done / delay-bracket). **ZERO behaviour change; flagship byte-identical when
the flag is OFF. No consumer wiring** (that is Phases 2-4). Deliverable = a validation harness
that proves detected events == ground truth and emits metrics.

---

## Approach (one paragraph)

Add a `World` bridge-singleton (magic-static accessor, mirrors `TaskDataCache` in
`solution/src/bridge/shared_env_bridge_internal.hpp:49-57`) plus a per-tick `world_observe_tick()`
called at the very top of `next_command_step_planner`
(`solution/src/executor/executor_dispatch.cpp:3659`, runs EVERY tick — `total_calls_in_run++`
at :3673, non-boundary early-return at :3740). The tick fn is gated by a single new
default-off flag; when off, not a byte of it runs. It READS only `exec_env->system_states`
(real positions) and the `TaskDataCache` (locations + committed assignment + seed idx), WRITES
only to the `World` singleton and a bench-only sidecar file. It re-derives each task's
`idx_next_loc` per-tick by faithfully replaying the harness increment rule, emits an event on
each waypoint reach, and (for validation) dumps those events to a sidecar keyed off
`LORR_OUT_JSON`. Correctness is proven **offline** by diffing our event stream against the
harness's own ground-truth `js["events"]` (`src/CompetitionSystem.cpp:405-423`), which vanishes
on eval (env unset) → provably observe-only.

---

## Event-detection algorithm (concrete, with ground-truth cross-check)

### The ground truth (read, not assumed)

`TaskManager::check_finished_tasks` — `src/TaskManager.cpp:131-160`:

```cpp
for (k in agents)
  if (current_assignment[k] != -1 && states[k].location == ongoing_tasks[curr]->get_next_loc()) {
      task->idx_next_loc += 1;                 // :140  ← ONE increment, once per tick per agent
      if (task->is_finished()) { ... erase; t_completed=t; num_of_task_finish++; }  // :142-154
      events.push_back(make_tuple(timestep,k,task->task_id,task->idx_next_loc)); // :155  post-incr idx
  }
```

- `get_next_loc()` = `locations.at(idx_next_loc)` (`inc/Tasks.h:17-28`) — the *next* waypoint.
- `is_finished()` = `idx_next_loc == locations.size()` (`inc/Tasks.h:30-33`).
- **hard-commit ⇔ `idx_next_loc` transitions 0→1** (first waypoint reached; this is exactly the
  `idx_next_loc>0` "opened/locked" predicate used by `validate_task_assignment`
  `src/TaskManager.cpp:46,54`).
- **done ⇔ `idx_next_loc` reaches `locations.size()`** (last waypoint reached).
- The `states` fed to it are the CompetitionSystem `curr_states` = return of `simulator.move()`
  (`src/CompetitionSystem.cpp:260,267`) = **real post-move positions**. `env->system_states` is
  the same real vector (`src/Simulator.cpp:378-379`: `system_states = curr_states`;
  `curr_states = predict_states`). So constraint #2 (World truth = `system_states`) is the same
  source the harness increments on. Confidence 9/10.

### Where our tracker gets its inputs (verified, non-obvious)

`sync_shared_env_executor` (unmodifiable) fills `exec_env` with sim-state ONLY, NOT
task_pool/curr_task_schedule/goal_locations (`shared_env_bridge_internal.hpp:38-48`). Those are
put in the *planner-side* env by `task_manager.sync_shared_env`, then mirrored into the
`TaskDataCache` at the top of `plan_paths_impl` (`planner_dispatch.cpp:1648-1654`:
`cache.task_pool = env->task_pool; cache.curr_task_schedule = env->curr_task_schedule`).
So on the executor side the tracker MUST read the cache under `task_data_cache_mutex()`, NOT
`exec_env->task_pool` (empty outside the continuous-block swap at
`executor_dispatch.cpp:3700-3736`). Key properties of the cache:
- `task_pool[t].locations` — **immutable** for a task's life (set at reveal, `TaskManager::reveal_tasks`
  `:187-201`; never mutated) → safe even when cache is 30-tick stale.
- `task_pool[t].idx_next_loc` — TRUE value **as of the last plan-cycle sync** (≈30-tick cadence).
- `curr_task_schedule[a]` — committed assignment, **same 30-tick commit cadence as the harness**
  (`set_task_assignment` is the only commit, `CompetitionSystem.cpp:237`).

### The per-tick replay (pseudocode; `if` not `while`)

```
world_observe_tick(exec_env):                       # gated by config.world.observe
  lock(task_data_cache_mutex); cache = get_task_data_cache()
  if not cache.valid: return
  t = exec_env->system_timestep
  for a in [0, n):
    task_id = cache.curr_task_schedule[a]
    if task_id < 0: W.agent[a].bound = false; continue
    if !W.agent[a].bound or W.agent[a].task_id != task_id:      # (re)bind
        W.agent[a] = { bound:true, task_id, idx: cache.task_pool[task_id].idx_next_loc }
    it = cache.task_pool.find(task_id)
    if it == end: continue                                       # finished/erased from pool
    locs = it->locations; idx = W.agent[a].idx
    pos = exec_env->system_states[a].location
    if idx < locs.size() and pos == locs[idx]:                   # SINGLE if == harness :137-140
        idx += 1; W.agent[a].idx = idx
        emit_event(t, a, task_id, new_idx=idx,
                   kind = (idx==1 ? HARD_COMMIT : idx==locs.size() ? DONE : WAYPOINT))
        if idx == locs.size(): W.agent[a].bound = false          # released
    # observe-only side data (not part of correctness): in_delay = system_states[a].delay.inDelay,
    # bracket = [delay.minDelay, delay.maxDelay]  (inc/Delay.h:4-9)
```

Complexity O(N) per tick, O(N) memory. Matches the harness rule primitive-for-primitive:
single `if`, post-increment idx in the emitted event (mirrors `:155`).

---

## Divergence points & mitigations

Because detection is pure **cell-equality on the same discrete `system_states[a].location`**
(location changes only at primitive completion; mid-primitive it stays the source cell), the
position semantics are IDENTICAL to the harness. That collapses the risk surface to bookkeeping
+ timing, not geometry.

| # | Divergence source | Real risk? | Mitigation |
|---|---|---|---|
| D1 | **Assignment binding** — reassignment while `idx==0`, finish→-1, task erased from pool | **YES, highest** | Adopt `cache.curr_task_schedule` as the binding (same commit cadence as harness); re-seed idx from `cache.task_pool[t].idx_next_loc` on rebind; drop binding on detected DONE; guard `find()==end` for erased tasks |
| D2 | **Multi-increment in one tick** (duplicate consecutive `locations`, e.g. `[A,A,B]`) | **YES if coded with `while`** | Use a single `if` — harness consumes ≤1 waypoint/agent/tick (`:137-140`). Duplicate wp then needs 2 ticks parked on the cell; if the agent leaves, the task stalls forever — this is a harness property, replicated exactly |
| D3 | **Systematic +1-tick lag** — our earliest sight of tick-T post-move positions is tick T+1's executor call (executor runs *inside* `move()` on pre-move `system_states` synced at `CompetitionSystem.cpp:258`; harness increments post-move at `:267`) | Expected, not a bug | Report raw lag; expect a clean +1 mode. Do NOT hand-correct in the tracker |
| D4 | **Final-tick events missed** — no tick T+1 exists after the last `update_tasks`, so the last tick's GT arrivals are never observed in-process | Minor, bounded | Expect ≤(last-tick) FN in the offline diff; annotate rather than "fix" |
| D5 | **Stale seed on rebind** to an already-in-progress task | Effectively no | Harness forbids reassigning `idx>0` tasks to another agent (`:46,54`) → a rebind target always truly has `idx==0`. Only a mid-run cold start would seed non-zero → accept a one-time transient, annotate |
| D6 | Agent **in delay at a waypoint** | No | `check_finished_tasks` has NO delay gate — pure `location==` (`:137`). Delayed-at-cell still increments; our position read matches. Delay bracket is separate observe-only data |
| D7 | Agent **revisiting a cell** (`[A,B,A]`) | No, if strictly sequential | We index `locations[idx]` in order, never "is agent ever at any waypoint". A revisit of A while `idx` points at B does not match → no misfire |
| D8 | mid-primitive / counter / orientation | No | Same discrete `location` feeds both sides; sub-cell/counter/ori are identical inputs, cannot diverge |

**Root reconciliation invariant:** every 30-tick cache refresh brings a fresh TRUE
`idx_next_loc`. Our replayed idx (for a still-bound, still-same task) should already equal it. A
mismatch = a caught divergence (this is an optional in-process cross-check, see below).

---

## Validation harness (exact out.json seam + metrics)

### The seam (verified)

There is **no modifiable hook inside the harness `saveResults`** (`CompetitionSystem.cpp:368-565`
is unmodifiable and dumps `js` whole at `:558-565`). The established, eval-safe pattern for OUR
metrics is a **sidecar file keyed off `LORR_OUT_JSON`**, merged post-run by `scripts/benchmark.py`
— exactly what `predict_quality_sink` and `plan_stats` do
(`solution/src/executor/predict_quality_sink.cpp:45-76`;
`solution/src/planner/epibt/plan_stats.cpp:235-239` → `"<LORR_OUT_JSON>.plan_stats.json"`).

**Critical caveat (verified):** `src/driver.cpp` exits via `_exit(0)` (`:34,311,365`) → `std::atexit`
does NOT run. predict_quality works around this with a big buffer + an explicit `flush_sink()`
that requires a bench-only edit to the unmodifiable `CompetitionSystem.cpp`. **We avoid that
entirely:** World events are SPARSE (only on waypoint reach — a few hundred–few thousand per run,
not per-tick-per-agent), so we write one NDJSON line per event with a per-event `fflush`. Sparse
+ flush = no IO-storm dead-tick risk (that risk was per-planning-round volume) and no
unmodifiable-file edit. Sidecar path: `"<LORR_OUT_JSON>.world.ndjson"` (env unset → sink inert →
observe-only vanishes on eval).

### What we compare against (verified ground truth already in out.json)

The harness ALREADY dumps the complete ground-truth event stream:
`js["events"] = [[timestep, agent_id, task_id, seq_id], ...]` where `seq_id` = post-increment
`idx_next_loc` (`CompetitionSystem.cpp:405-423`, sourced from `TaskManager::events` pushed at
`TaskManager.cpp:155`). Plus `js["numTaskFinished"]` (`:377`) and `js["tasks"]` (locations per
task, `:426`). So the offline diff needs no in-process ground-truth access at all.

### Two-tier validation

**Tier 1 (primary, offline, airtight).** A tiny python step in `benchmark.py` (or standalone)
joins `out.json["events"]` (GT) with `<...>.world.ndjson` (ours) on key `(agent, task_id, seq_id)`:
- `event_match_rate` = matched / |GT| (target 1.0 minus final-tick FN, D4).
- `lead_lag_hist` = distribution of `t_ours − t_gt` (expect a sharp mode at **+1**, D3). Report
  mean/median/p95 and modality — a wide or multi-modal lag signals a bookkeeping bug.
- `false_negatives` = GT events with no match (expect only ≤ last-tick, D4).
- `false_positives` = our events with no GT match (**must be 0**; any FP = a real detection bug).
- `done_count_check`: our `kind==DONE` count == `numTaskFinished` (cross-total).
- `hard_commit_count`: our `kind==HARD_COMMIT` == GT count of `seq_id==1`.

**Tier 2 (optional, in-process sanity).** On each cache-version bump (add a `generation` counter
to `TaskDataCache`), before re-seeding, compare our replayed `idx` vs the freshly-synced TRUE
`cache.task_pool[t].idx_next_loc` for still-bound same-task agents; tally `checkpoint_match /
ahead / behind` into the World singleton and emit as sparse NDJSON checkpoint lines. Caveat: the
cache TRUE value is itself stale-by-fill-age, so this is a weaker signal than Tier 1 unless you
also stamp the cache fill-timestep and compare our historical idx — recommend Tier 1 as the
verdict, Tier 2 as a cheap tripwire.

### Metrics that PROVE correctness (summary)

`event_match_rate≈1`, `false_positives==0`, `lead_lag` a clean +1 mode, `done_count==numTaskFinished`,
`hard_commit_count==#(seq_id==1)`. Anything else localizes the bug (FP→binding/one-per-tick;
wide lag→timing; FN beyond last tick→missed detection).

---

## Edge cases table

| Case | Ground-truth behaviour (verified) | Tracker expected behaviour |
|---|---|---|
| Empty task list / agent unassigned (`schedule[a]==-1`) | no increment (`current_assignment==-1` guard `:137`) | `bound=false`, emit nothing |
| Single-waypoint task (`locations=[A]`) | reach A → idx 0→1 == size → hard-commit AND done same tick | emit one event, `kind=DONE` (also counts as first-waypoint); `idx==1==size` |
| Duplicate consecutive locs `[A,A,B]` | 2 ticks parked on A to consume both A's; leave early → stalls | single-`if` replay → same 2-tick consume; never double-count in one tick |
| Agent already at wp0 on assignment | next `check_finished_tasks` tick increments immediately | seed idx=0; first tick `pos==locs[0]` → hard-commit (with the +1 lag) |
| Agent in delay AT a waypoint | increments (no delay gate) | matches (position read only); record `inDelay/bracket` as side data |
| Reassignment mid-task | impossible after `idx>0` (`:46,54`); allowed while `idx==0` | rebind on `curr_task_schedule` change; re-seed idx (truly 0) → no orphan event |
| Task finishes & is erased from pool | `ongoing_tasks.erase` (`:145`) → gone next sync; `schedule[a]=-1` | `find()==end` guard; binding already dropped on our DONE |
| Multi-waypoint (`[P,Q,R]`) | one wp/tick as reached in order | sequential idx: commit at →1, done at →3 |
| Last tick of run | GT increments at final `update_tasks` | in-process misses (no T+1) → shows as bounded FN in Tier 1 |
| Cold start mid-run (tasks already in progress) | idx already >0 in truth | seed from cache (best available); one-time transient, annotate |

---

## Flag name

New default-off flag, registered the standard way — a config field
(`solution/src/utils/config.hpp`, e.g. a small `WorldConfig world;` sub-struct with
`bool observe = false;`) + `parse_bool_env` in `solution/src/utils/config.cpp` (mirror
`config.cpp:600-601` for `LORR_SCHEDULER_CONTINUOUS`).

- **Env / flag: `LORR_WORLD_OBSERVE`** (→ `get_config().world.observe`, default `false`).
- The sidecar sink additionally requires `LORR_OUT_JSON` (set only by `benchmark.py`) to write
  anything → on eval both are absent → tracker body never runs (byte-identical) and the sink is
  inert. Later phases add separately-gated flags (e.g. `LORR_WORLD_TO_SCHEDULER`) so Phase 1 stays
  pure observe.

Byte-identical guarantee: the ONLY new executor code is `if (get_config().world.observe) {
world_observe_tick(env); }` at the top of `next_command_step_planner`; it reads env + cache and
writes to a private singleton + sidecar, touching no plan/schedule/staged state. Flag off ⇒ the
branch is skipped ⇒ identical binary behaviour. (Single-threaded: `next_command` runs on the main
thread inside `move()`, so no mutex needed on `World` in Phase 1; add one when consumers wire in.)

---

## Risks (ranked by likelihood × impact)

1. **Assignment-binding drift (D1)** — likeliest, high impact. Reassign-while-`idx==0`,
   finish→-1, and pool-erase must all be handled by keying the binding on
   `cache.curr_task_schedule` + re-seed on rebind + drop-on-DONE + `find` guard. A wrong binding
   emits wrong-agent or missed events. *This is the single biggest correctness risk.*
2. **One-per-tick violation (D2)** — a `while` loop over duplicate consecutive waypoints double-
   counts vs the harness's single `if`. High impact, trivially avoided; must be code-reviewed.
3. **Hook is STEP-family-only** — `next_command_step_planner` is the flagship (PEPIBTX_LNS in
   STEP) per-tick entry, but DEFAULT/TICK/SYNC_STEP dispatch elsewhere; Phase 1 validation only
   covers the flagship path. Medium impact — acceptable for Phase 1, but state it explicitly so a
   later phase adds the other entries.
4. **Lag/FN misread (D3/D4)** — the expected +1 systematic lag and ≤last-tick FN could be
   mistaken for bugs; the harness must document them as expected so a real regression isn't masked.
5. **Sink IO / `_exit` (verified)** — atexit won't flush; mitigated by sparse per-event
   `fflush` and no CompetitionSystem edit. Low risk given event sparsity; would resurface only if
   someone downgrades to per-tick-per-agent writes.
6. **Tier-2 in-process compare timing** — the cache TRUE idx is stale-by-fill-age; a naive
   checkpoint compare yields false mismatches. Low impact if Tier 1 (offline `js["events"]`) is
   the verdict and Tier 2 is only a tripwire.
