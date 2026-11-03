# iter1 — EXECUTOR + ENVIRONMENT diagnostic-metrics refactor

Lens: EXECUTOR + ENVIRONMENT additions. Observability only — `numTaskFinished` must not move.
Everything under `-DLORR_STATS` (no flag → `executor_observe`/`environment_observe` are no-ops).

Snapshot used: `logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json`
(rand-A flagship, 3000 ticks / 1000 planning rounds, EPIBTX STEP + TOPK_HUNGARIAN_GREEDY +
PRIORITY_TPG). The named `logs/analysis/snapshot_rand-A_flagship.json` does not exist; this is the
real CONFIG snapshot with `metrics.executor` / `metrics.environment` populated.

Key code refs (verified by reading bodies):
- Executor observe loop: `solution/src/executor/executor_dispatch.cpp:4677-4715`.
- Environment observe: `solution/src/environment/environment_series.hpp:98-127`.
- Sinks: `executor_series.hpp`, `environment_series.hpp`.
- Serialization: `src/motion_metrics.cpp:658-718` (aggregates) and `:855-919` (series).
- CSV whitelist: `scripts/benchmark.py:348-377`.
- Predict source: `executor_dispatch.cpp:138-236` (`log_predict_mismatch`) +
  `predict_quality_sink.cpp` → top-level `predict*` arrays (NOT in `metrics.*.series`).
- Stop-cause predicate: `executor_priority_tpg_policy.cpp:1417-1419` (no-plan / not-chosen STOP)
  and `:1445-1450` (`intended[i]!=W && !chose_requested[i]` → conflict STOP).
- ExecDiag cumulative counters (already computed every tick, only dumped to a stderr ASSERT):
  `executor_dispatch.cpp:2376-2401` (struct), `:2409-2480` (update), `:2484+` (checkpoint).

---

## REMOVALS (with code + snapshot evidence)

| json_path | reason | evidence | conf |
|---|---|---|---|
| `metrics.environment.occupied_cells_avg` | always_constant | snapshot: `occupied_cells_avg=1500.0`, `occupied_cells_max=1500`, `n_agents_max=1500`. Code `environment_series.hpp:118-122` counts distinct `location>=0` into an `unordered_set`; on rand-A every agent always occupies a distinct cell → equals N. Non-diagnostic (vertex collisions are impossible by the model invariant). | 9 |
| `metrics.environment.occupied_cells_max` | always_constant | same: `=1500=n_agents`. Series `environment.series.occupied_cells` is flat `[1500,1500,...]`. | 9 |
| `metrics.environment.series.occupied_cells` | always_constant | flat `==n_agents` every tick (snapshot sample `[1500,1500,1500,1500]`). Carries zero per-tick signal; drop from the series too. | 9 |
| `metrics.environment.agents_waiting_avg` / `_max` | derived_redundant | `agents_moving + agents_waiting == n_agents` on EVERY tick by construction (`environment_series.hpp:110-117`: else-branch is exactly the complement). `waiting = N - moving`. Snapshot: `moving_avg 1023.73 + waiting_avg 476.27 = 1500`. Keep `agents_moving`, derive waiting. (Note: viewer default-ON references `agents_waiting`; if removed, repoint default to `agents_moving`.) | 8 |
| `metrics.executor.active.*` (whole mirror) | duplicate | `executor.active.*` is a byte-for-byte copy of `executor.priority_tpg.*` (`motion_metrics.cpp:695-696` writes the same `ex` object to both). Pure JSON duplication; kept only so CSV column names are algorithm-stable. NOT removable without redesigning the CSV-column-stability contract → flag as *known dup, do not remove blindly*. | 7 |

Note on `headguard_rewrites` vs `agents_stop` (the identity question):
- They are NOT structurally the same. `agents_stop` (`executor_dispatch.cpp:4696-4700`) = count of
  every non-GO command after the guard. `headguard_rewrites` (`:4616` capturing
  `apply_head_conflict_guard` return) = only GO→STOP conversions made BY the guard.
- The priority_tpg policy emits its OWN STOPs at `:1419` (no-plan/not-chosen) and `:1448`
  (predict_resolve conflict). So `agents_stop = policy_STOPs + guard_STOPs ≥ headguard_rewrites`.
- On rand-A they coincide byte-for-byte (`stop_avg=hg_avg=0.887`, `max=6=6`) ONLY because the policy
  emitted ≈0 STOPs on this near-free flow. They CAN diverge on congested maps. ⇒ **Neither is
  removable**; the real win is the stop-cause SPLIT below (additions A1/A2), which makes
  `headguard_rewrites` interpretable as one component of `agents_stop`.

---

## ADDITIONS (each binds to an already-computed counter / cheap fold in an existing loop)

| name | json_path | source file:line | getter | overhead | series? | why-diagnostic | conf |
|---|---|---|---|---|---|---|---|
| **A1 stop-cause split: noplan_stop** | `executor.<type>.agents_stop_noplan_{avg,max}` + `executor.series.agents_stop_noplan` | predicate at `executor_priority_tpg_policy.cpp:1417-1419` (no-plan/not-chosen). Needs a cross-TU counter export (predicate lives in policy TU). | NEW StatCounter exported from policy TU, read at observe site; OR observe-site re-derivation from `staged_actions[i].empty()`. | OFF=no-op (StatCounter). ON: O(N) — fold into the EXISTING `command_count` loop at `executor_dispatch.cpp:4691-4710` (one extra `if`). | yes | Splits the single `agents_stop` number into *why* an agent stopped: empty/unchosen plan vs head-conflict guard. Tells whether sag is "planner gave nothing" vs "physical congestion". On rand-A guard==all stops; on congested maps the split is the whole story. | 7 |
| **A2 stop-cause split: conflict_stop** | `executor.<type>.agents_stop_conflict_{avg,max}` + `executor.series.agents_stop_conflict` | predict_resolve predicate `executor_priority_tpg_policy.cpp:1445-1450` (`intended[i]!=W && !chose_requested[i]`). | NEW cross-TU counter: increment a `StatCounter` inside the `:1448` loop in the policy TU, read its per-tick value at the observe site. The predicate is NOT visible at the observe site (lives in policy), so a counter export is required — cannot re-derive. | OFF=no-op. ON: O(1) read of an already-running loop counter (the `:1447` loop already iterates N). | yes | Isolates predictive-collision downgrades (cross-traffic/swap) from no-plan and from guard. Three components sum to `agents_stop`: noplan + conflict + guard. This is the per-tick congestion-pressure decomposition the viewer currently lacks. | 7 |
| **A3 predict-miss SERIES synced to ticks** | `metrics.predict.series.{tick,pos_miss,node_miss,ori_miss,manhattan_avg,manhattan_max}` (NEW `predict` series group) | data already computed: `log_predict_mismatch` `executor_dispatch.cpp:174-219`; per-round records via `predict_quality::record_round` (`predict_quality_sink.cpp:72-102`) → top-level `predictSystemTimestep`/`predictPosMiss`/… (snapshot len 1000, X=`predictSystemTimestep`). | Data exists but is NOT in `metrics.*.series`. ADD a sink mirror (function-local-static vector, same pattern as `executor_series.hpp`) OR have `motion_metrics.cpp` lift the existing top-level `predict*` arrays into `metrics.predict.series` (they already live in `js[...]`). The mirror approach avoids depending on benchmark.py merge order. | OFF=no-op. ON: arrays only built at flush (no hot-path cost beyond existing `record_round`). | yes | `viewer.html` (movement viewer) `collectMetricSeries` auto-detects any `metrics.<comp>.series.<key>` whose length matches that group's tick array. Today predict-miss is invisible there (only `metrics_viewer.html` reads top-level arrays). Mirroring into `metrics.predict.series` lets you overlay predict-staleness against `planner.series.solve_ms` and the throughput sag. NEEDS its own tick array (`predictSystemTimestep`, len 1000) — does NOT align with planner.series boundary length. | 8 |
| **A4 stuck onset + longest run** | `executor.<type>.stuck_onset_tick` (first tick `agents_stuck>0`, else -1) + `executor.<type>.longest_stuck_run` (= `max(ExecDiag.max_stuck)`) | `ExecDiag.max_stuck` already maintained `executor_dispatch.cpp:2473-2476`; `consecutive_stuck` read at observe `:4690`. | partial: `max_stuck` exists but no getter — add a one-line accessor over `exec_diag_state().max_stuck`. Onset tick: track a single `long first_stuck_tick` in `executorAggregate` (set when `agents_stuck>0` first seen at `:4707`). | OFF=no-op. ON: O(1) per tick (onset) + O(N) once at flush (max over `max_stuck`, reuses existing vector). | no (aggregate) | Pinpoints WHEN soft-deadlock began and the worst persistent stall length. On rand-A `agents_stuck_avg=0` → both report "never / 0", which is itself a clean health signal. On a sagging run these two numbers localize the deadlock onset without scanning the whole series. | 8 |
| **A5 empty-staged share (planner-starvation, per-tick)** | `executor.<type>.empty_staged_share` (aggregate) + optional `executor.series.empty_staged` | `ExecDiag.empty_staged_agent_ticks` already accumulated `executor_dispatch.cpp:2430-2433`; per-tick count derivable in the `:4691` observe loop (`staged[i].empty()`). | aggregate getter: expose `exec_diag_state().empty_staged_agent_ticks / total_agent_ticks`. Per-tick: fold a counter into the observe loop (staged ptr `g_simulator_staged_ptr` is in scope at `:4691`). | OFF=no-op. ON: aggregate=O(1) read; per-tick series=O(N) fold into existing loop. | optional | Distinguishes "executor stopped agents because the planner produced no staged action for them" from physical conflict. Directly explains throughput drops caused by STEP-async stale/empty staged (the documented warehouse failure mode at `executor_dispatch.cpp:4651-4665`). Complements A1. | 7 |

### Lower-confidence / speculative (flagged <6)

| name | json_path | source | why | conf |
|---|---|---|---|---|
| **A6 coarse congestion index over time** | `executor.series.congestion_idx` (or `environment.series.max_cell_occupancy_window`) | would need a NEW per-cell histogram pass over `env->system_states` each tick. | A compact spatial-jam signal: e.g. a coarse R×C block grid (say 16 blocks), report `max_block_density` per tick, or top-K hottest cells. NOT full per-cell-per-tick. BUT: occupied-cells is constant==N here (no vertex collisions), so "where the jam is" must come from *next-cell contention* (taken_cell map in policy), not occupancy. That contention map lives in the policy TU and is non-trivial to export. Overhead O(N) per tick + O(blocks) reduce. | 4 |
| **A7 agents_in_delay onset/duration** | `executor.<type>.delay_onset_tick` | `agents_in_delay` already in series (`executor_series.hpp:34`); snapshot `agents_in_delay_avg=37.2, max=57`. | Same shape as A4 but for simulator delay rather than stuck. Lower value because delay is a sim-injected nuisance, not an algorithm health signal; the existing avg/max + series already cover it. | 4 |

---

## STRUCTURE NOTES

1. **New `metrics.predict.series` group (A3).** `collectMetricSeries` (`viewer.html:758`) keys each
   series group off its own tick array (length-matched). Predict has 1000 rounds vs executor's 3000
   ticks, so it MUST be its own group with `tick=predictSystemTimestep`, not folded into
   `executor.series` (length mismatch → silently dropped). Add a `predict` series emitter in
   `motion_metrics.cpp` mirroring the existing top-level `predict*` arrays, plus add
   `predict.series.*` to `METRIC_DEFAULT_ON` only for `node_miss` (the headline staleness curve).

2. **Stop-cause split is a refinement, not a replacement.** Keep `agents_stop` as the total; add
   `agents_stop_noplan` + `agents_stop_conflict` so that `noplan + conflict + headguard_rewrites ≈
   agents_stop` (invariant the viewer can sanity-check). This finally makes `headguard_rewrites`
   interpretable rather than a mysterious near-duplicate of `agents_stop`.

3. **Cross-TU export needed for A1/A2.** The conflict/no-plan predicates live in
   `executor_priority_tpg_policy.cpp`, NOT at the observe site. Add two `StatCounter<long>` (or a
   small per-tick struct) in the policy TU, reset per `next_command`, incremented at `:1419` and
   `:1448`, and read at the observe site `executor_dispatch.cpp:4711`. Use `LORR_STAT(...)` so they
   no-op without `-DLORR_STATS`. These are diagnostic-only counters (never gate behavior) → safe to
   wrap in `StatCounter`.

4. **ExecDiag is an untapped source.** `empty_staged`, `w_intended`, `f_intended`,
   `rotate_intended`, `delay`, `no_goal`, `moved`, `max_stuck` are all already accumulated every
   tick (`executor_dispatch.cpp:2426-2480`) but ONLY surface in a stderr ASSERT every 4000 ticks.
   A4/A5 lift the two most diagnostic (max_stuck, empty_staged) into `metrics.executor.*`. The
   rest (`w_intended/f_intended/rotate` shares) are candidate future aggregate adds (a one-call
   getter over the existing struct, zero new hot-path work) but out of scope for this iter.

5. **CSV (`benchmark.py:348-377`).** New aggregate fields (A1/A2/A4/A5) must be added to
   `MOTION_METRIC_FIELDS` as `executor.active.*` (the stable mirror), since CSV columns come only
   from `executor.active.*`. Series and the new `predict.series.*` never go to CSV (arrays).
