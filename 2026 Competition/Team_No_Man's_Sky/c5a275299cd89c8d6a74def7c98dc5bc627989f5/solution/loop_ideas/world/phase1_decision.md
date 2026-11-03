# Phase 1 — World observe-only tracker: FINAL synthesized decision

**Orchestrator synthesis of ideas A/B/C + reviews 1/2/3 (2026-07-16).** This is the
implementation contract for Phase 1 of Task 59. Observe-only, zero behavior change,
byte-identical when the flag is off.

## What Phase 1 delivers
A bridge-singleton `World` + a per-tick tracker that OBSERVES agent+task state every tick
from real positions, detects events (hard-commit / done / delay bracket), and emits
validation metrics to `out.json["metrics"]["world"]`. **No consumer wiring** (scheduler /
planner / predictor / LEAD_STEP hookups are Phases 2–5). Ships writer + metrics only.

## Decisions (each traces to a review verdict)

### Files (T2 → review 2)
- **New:** `solution/src/bridge/world.hpp`, `solution/src/bridge/world.cpp`.
- **CMake:** one `list(APPEND SOURCES solution/src/bridge/world.cpp)` line — bridge dir is
  **explicit-listed, not globbed** (`CMakeLists.txt:257-260`); add at ~:261.
- **Edits (all modifiable):** `config.hpp` (flag field), `config.cpp` (env parse ~:600),
  `executor_dispatch.cpp` (the observe call at the hook), `src/motion_metrics.cpp` (drain).
- Rationale: `World` is a named 5-phase subsystem → cohesion beats A's 4-location smear
  into `shared_env_bridge_internal.hpp`.

### Singleton skeleton (T2 → review 2/3)
- `struct World` + `get_world()` function-local-static accessor, mirroring
  `TaskDataCache` / `get_task_data_cache()`.
- Clone `ReassignThrashTracker`'s **discipline** (`scheduler_dispatch.cpp:341-526`):
  per-tick `system_timestep` gate, **fixed-member vectors** (no per-tick heap churn),
  snapshot/accessor, `metrics` series. But the **body differs** — World reads
  `TaskDataCache`, not `env` directly (scheduler-side tracker reads env; exec-side
  `task_pool` is empty).

### Per-tick hook (T1 → review 1) — the load-bearing decision
- Call `world_observe_tick(...)` in **`Executor::next_command` body, `executor_dispatch.cpp:~4638`**,
  AFTER the existing delay-age O(N) loop, BEFORE `runBackend`/mode-dispatch.
- **MANDATORY gate on `system_timestep`** (run once per NEW tick) — `next_command` can fire
  >1×/tick via the heatmap guard (`:557`).
- Mode-agnostic: runs in SYNC_STEP / STEP / LEAD_STEP / BACKGROUND. **Reject B's
  `next_command_step_planner:3659`** — STEP-only, observes nothing on the 4/5 smoke maps
  that run SYNC_STEP (`config.hpp:2738-2780`).
- Body modifiable (only the decl is in unmodifiable `inc/Executor.h`).

### Data sources (all + review 3)
- Positions: `env->system_states` (real ground truth).
- Assignment + waypoint locations: `TaskDataCache` under its mutex (`task_pool` empty
  exec-side). The cache mutex is **already** locked+deep-copied every tick by the flagship
  continuous block (`:3700-3711`) → World adds one short read, single lock, no nesting → no
  new deadlock (review 3).
- `step_delay_age()` **passed by param** into the observe fn (fixes cross-TU linkage;
  review 2).
- Delay bracket: `State.delay.{minDelay,maxDelay}` (fields verified to exist) + delay age.

### Storage & detection — RECONCILED (review 1 "per-task monotone idx" × review 3 "no growing map")
- **Per-AGENT fixed-N vectors** (bounded, `reserve` once): for each agent hold
  `{ bound_task_id, last_idx, hard_commit_emitted, done_emitted }`.
- **Re-seed on binding change:** when `cache.curr_task_schedule[agent]` differs from
  `bound_task_id`, reset last_idx/flags and rebind. This yields review 1's per-binding
  monotone semantics WITHOUT review 3's unbounded per-task `unordered_map`.
- **Detection (transition-based, replays `TaskManager.cpp:137-155` — implementer must read
  the exact predicate):** advance `idx` while `system_states[agent].location ==
  locations[idx]` (handle duplicate consecutive locations). **Hard-commit** event fires once
  on the 0→1 transition per binding (`hard_commit_emitted`). **Done** event fires once when
  `idx == locations.size()` per binding (`done_emitted`) — this dedups the review-1 breaking
  input (agent lingers on dropoff while the 30-tick-stale cache still shows the finished
  task; reset happens on next rebind).

### Validation sink (T3 → review 3) — out.json drain, harness-diff content
- Emit into `out.json["metrics"]["world"]` via the `motion_metrics.cpp` drain (mirror
  `active_reassign_thrash_metrics` → metrics block `~:1719-1760`). **Survives `_exit(0)`** —
  `driver.cpp:330` calls `append_motion_metrics` explicitly before the `:365` `_exit(0)` via
  a local `ofstream` (proven: a real `out_fulfill-C-D2H` already carries `metrics.executor`
  + `events` + `numTaskFinished`). **No sidecar** (B's atexit concern was a conflation with
  the `predict_quality` NDJSON sink).
- Content: sparse per-event `{agent, task_id, event, tick}` for hard-commit + done, plus
  summary counts (`hard_commits`, `dones`).
- Offline validation diffs World events vs the harness's own **true** ground-truth
  `js["events"]` (`CompetitionSystem.cpp:405-423`) on `(agent, task_id, seq)`: match-rate,
  lead/lag (event timestamp offset is **0**, not +1), FP must be 0, FN ≤ staleness window,
  `dones == numTaskFinished` (modulo residual below). A's idx-vs-cache internal check is a
  **tripwire only** (stale / self-referential).

### Flag (all + review 2)
- `world.observe` bool in `config.hpp` (default **false**); env `LORR_WORLD_OBSERVE` parsed
  in `config.cpp:~600` (mirror `LORR_SCHEDULER_CONTINUOUS`).
- Gate the observe call AND the metrics drain on **runtime `world.observe`** — NOT
  `LORR_STATS` (so later phases can consume World in submission builds).
- Byte-identity when off: single `if (get_config().world.observe)` guard → no branch
  entered, no alloc, no ordering change.

### Ship writer + metrics ONLY (review 2)
- Capture full per-agent state internally, but **do not add public getters**
  (`is_hard_committed` / `task_of` / `delay_bracket` / …) in Phase 1 — they'd be dead
  symbols until Phase 2 consumes them (no-dead-symbols rule). Phase 2 adds getters over the
  already-complete internal state.

## Acknowledged surviving risk (report, don't "fix" in Phase 1)
- **30-tick assignment-staleness window:** exec-side binding comes from the 30-tick cache, so
  `dones` count may drift slightly vs `numTaskFinished`. This is EXPECTED and bounded;
  validation reports it as a residual. **Phase 3** removes it via the fresh task-channel.

## Implementer must read (code is truth, not this doc):
`TaskManager.cpp:137-155` (exact reached-waypoint predicate + `:144` finish-clear),
`scheduler_dispatch.cpp:341-526` (`ReassignThrashTracker` skeleton) + its
`active_reassign_thrash_metrics` + `motion_metrics.cpp:~1719-1760` drain + `driver.cpp:330`,
`executor_dispatch.cpp:4598-4638` (hook + delay-age sibling) + `:557` (heatmap re-entry) +
`:3691-3732` (continuous block cache-read-under-mutex idiom),
`shared_env_bridge_internal.hpp` (TaskDataCache accessor + mutex),
`config.cpp:~600` (flag wiring), `CompetitionSystem.cpp:405-423` (js["events"] shape).
