# Diagnostics metrics refactor — DECIDED SPEC (iter1 synthesis)

Authority: this is the single plan to implement. Goal = observability only;
`finished`/`numTaskFinished` MUST NOT change; submission/`--no-stats` (no `-DLORR_STATS`)
stays a strict no-op (`append_motion_metrics` returns early; new counters use
`StatCounter<T>`/`LORR_STAT`).

Snapshot of truth: `logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json` (3000-tick rand-A
flagship). The prompt's `logs/analysis/snapshot_rand-A_flagship.json` does NOT exist — every
"200-tick / q4_q1=18 / headguard 0.81" figure is from that absent file and is treated as
unverified; the 3000-tick numbers below are re-verified in code+data.

All `<comp>.<exact_type>` blocks use the lowercase active-algorithm names on the flagship:
planner=`epibtx_lns`, scheduler=`topk_hungarian_greedy`, executor=`priority_tpg`.

---

## DEBATE-LOCKED DECISIONS (do NOT relitigate)

- **KEEP `metrics.<comp>.active` JSON mirror as-is.** It is the SOLE CSV feed
  (`benchmark.py` MOTION_METRIC_FIELDS whitelists `planner.active.*` / `scheduler.active.*` /
  `executor.active.*`; `_walk` reads the `.active` block). It is byte-for-byte == `.<type>`
  but only ~1.7 KB (0.01% of file). Replacing it with an `active_type` string + Python
  path-resolution is a coordinated C++/Python change that risks silently-empty CSV columns
  across ~30 configs for a cosmetic JSON win — OUT OF SCOPE. Do NOT touch
  `motion_metrics.cpp:599/654/696` and do NOT touch the `*.active.*` whitelist.
  **Per-field removals below apply to BOTH `.active` and `.<type>` copies together, never to
  `.active` alone.**
- **KEEP `scripts/metrics_viewer.html`.** It is the only window into `--no-stats` predict data
  (the predict sidecar pipeline is ungated). Do not delete or merge viewers this iteration.
- **NO spatial congestion index / per-cell grid this iteration.** The only varying spatial
  signal needs next-cell contention from the policy TU (non-trivial export, overhead-uncertain);
  `occupied_cells` is constant==N and per-cell occupancy is always 1 in collision-free MAPF.
  Rejected. `agents_moving` range already gives a coarse jam proxy.

---

## FALSE CLAIMS REJECTED (verified in code — do NOT implement)

1. **`scheduler.active.solve_ms` "different layers (get() wrapper vs get_impl)" — FALSE.**
   Verified `scheduler_dispatch.cpp:331-363`: ONE timing (`solve_ms` at :333 around `get_impl`).
   `dispatch` sums the full double (:348); `active` sums `static_cast<long>(solve_ms)` (:363).
   Snapshot proof: `active.solve_ms_max=70` (int) vs `dispatch.solve_ms_max=70.391` (double);
   `active.avg=1.268` (lossy) vs `dispatch.avg=1.958`. `active.solve_ms` is the int-TRUNCATED
   copy of the SAME measurement → drop it, keep dispatch's double. There is NO separate
   `get_impl` timer.
2. **predict-miss "re-key in motion_metrics.cpp, arrays already in C++" — FALSE.** The predict
   arrays are written by `predict_quality_sink.cpp` to a sidecar NDJSON and assembled into
   `data["predictSystemTimestep"]`/`predictPosMiss`/… in **`benchmark.py:2039-2044`** (Python).
   They are NOT in the C++ process at `append_motion_metrics` time. → the predict.series mirror
   is a PYTHON add in benchmark.py.
3. **predict folded into `planner.series` / `executor.series` — FALSE.** Verified lengths:
   `predictSystemTimestep` len=1000 (cadence 3) vs `planner.series.tick` len=601 (cadence 5) vs
   `executor.series.tick` len=3000. viewer's `collectMetricSeries` length-matches each group to
   its own tick array → folding into either drops the curves. → MUST be its own
   `metrics.predict.series` group with its own `tick`.
4. **`agents_stop` "derived_redundant near-dup of headguard_rewrites" — OVERSTATED.** `go_share`
   IS derivable (drop it). But `agents_stop` counts ALL non-GO incl policy-direct STOPs
   (`executor_priority_tpg_policy.cpp:1417-1419,1445-1450`); equals headguard only because the
   policy emitted ~0 STOPs on rand-A. They CAN diverge → keep `agents_stop` (it is the carrier
   for the new stop-cause split).
5. **`build_timeout` "always_constant, delete" — WRONG.** It is feature-default-off, not
   structurally constant → RE-GATE the series by `sum>0`, do not hard-delete (it lights up on
   hard maps).
6. **`solve_budget_remaining_us_min` "always_constant 0, remove" — WRONG.** It is a tick0
   DEFAULT-scheduler artifact (real min over TOPK runs = 76944us) → FIX the fold, do not remove.

REJECTED ADDS (busywork / speculative): `op_multi_conflict_*` (always 0, multi_conflict
default false), `tasks_per_agent_gini` + over-time gini (redundant with tasks_per_agent_std,
needs new pass), `executor.series.congestion_idx` (new per-tick O(N) pass into policy TU),
`planner lns_score_gain` (no interpretable unit, lns_sweeps already exists),
`visited_num_max` (overlaps already-emitted chain_depth_max).

---

## REMOVALS (apply to both `.active` and `.<type>`; gate-not-delete where noted)

### R1 — environment.occupied_cells (HARD REMOVE, also kills a per-tick allocation)
- json: `metrics.environment.occupied_cells_avg` / `_max` / `series.occupied_cells`.
- Verified: `environment_series.hpp:118-122` inserts distinct `location>=0` into a set; no vertex
  collisions → ==n_agents. Snapshot avg==max==1500, series distinct={1500} over 3000 ticks.
  Removing it also deletes the per-tick `unordered_set<int>` build in `environment_observe`.
- Touch points:
  - `environment_series.hpp`: remove field `occupied_cells` (:36), agg `occupied_cells_sum`/`_max`
    (:58-59), the set-build in the observe loop, and the agg fold.
  - `src/motion_metrics.cpp`: remove `env["occupied_cells_avg"]` (:714), `env["occupied_cells_max"]`
    (:715), the series `oc.push_back` (:905) and `series["occupied_cells"]` (:911).
  - `scripts/benchmark.py`: remove whitelist `environment.occupied_cells_avg` (:376),
    `environment.occupied_cells_max` (:377).
  - Doc: `solution/readme/tooling/metrics_viewer.md` — drop occupied_cells mentions.
  - Viewer: not in METRIC_DEFAULT_ON → no regex change.

### R2 — environment.agents_waiting (REMOVE; COORDINATED viewer regex repoint)
- json: `metrics.environment.agents_waiting_avg` / `_max` / `series.agents_waiting`.
- Verified: `agents_moving + agents_waiting == n_agents` every tick (XOR partition,
  `environment_series.hpp:110-117`); snapshot sum distinct={1500}. Derivable as N-moving.
  KEEP `agents_moving` (range 0..1370 carries signal).
- Touch points:
  - `environment_series.hpp`: remove `agents_waiting` field (:35), agg `agents_waiting_sum`/`_max`
    (:56-57) + fold.
  - `src/motion_metrics.cpp`: remove `agents_waiting_avg` (:712), `_max` (:713),
    `wt.push_back` (:904), `series["agents_waiting"]` (:910).
  - `scripts/benchmark.py`: remove `environment.agents_waiting_avg` (:374), `_max` (:375).
  - **`scripts/viewer.html:751` METRIC_DEFAULT_ON: repoint `environment\.series\.agents_waiting`
    → `environment\.series\.agents_moving`** (else the default-on movement curve goes blank). Add
    `agents_moving` to the environment series emit if not already present (it IS — `mv.push_back`).
  - Doc: update metrics_viewer.md.

### R3 — per-channel n_agents constants (HARD REMOVE)
- json: `metrics.{planner,scheduler,executor}.series.n_agents` and the corresponding
  `<type>.n_agents_max` / `active.n_agents_max`.
- Verified: all three n_agents series distinct={1500}; every n_agents_max=1500==teamSize, already
  a top-level field + CSV `agents num` column.
- Touch points:
  - Sinks (`*_series.hpp`): remove `n_agents_max` agg slot + `series.n_agents` push for the three
    channels (KEEP `n_agents` callstat field if `n_agents_avg` is desired elsewhere — verify; the
    `_max` and series are the dead parts).
  - `src/motion_metrics.cpp`: remove the three `series["n_agents"]` emits and the three
    `<type>.n_agents_max` / `active.n_agents_max` emits.
  - `scripts/benchmark.py`: remove `scheduler.active.n_agents_max` (:322),
    `executor.active.n_agents_max` (:360) from whitelist. (No `planner.active.n_agents_max` in
    whitelist — verify.)
  - Doc: metrics_viewer.md.

### R4 — scheduler.active.solve_ms (REMOVE the int-truncated copy; keep dispatch double)
- json: `metrics.scheduler.<type>.solve_ms_avg` / `_max` AND `metrics.scheduler.active.solve_ms_*`.
- Verified false-claim #1 above: int-truncated copy of dispatch's double.
  KEEP `scheduler.dispatch.solve_ms_avg`/`_max` (the full-precision single source).
- Touch points:
  - `scheduler_series.hpp`: remove `solve_ms` callstat field + agg `solve_ms_sum`/`_max` + fold
    (verify nothing else reads it).
  - `scheduler_dispatch.cpp:363`: stop writing `stat.solve_ms` (and drop the field).
  - `src/motion_metrics.cpp`: remove `<type>.solve_ms_avg`/`_max` emit.
  - `scripts/benchmark.py`: remove `scheduler.active.solve_ms_avg` (:318), `_max` (:319) from
    whitelist. (KEEP `scheduler.dispatch.solve_ms_avg`/`_max` at :307-308.)
  - **Off-by-one note:** dispatch calls=1001 vs active calls=1002 on snapshot — confirm the count
    discrepancy source before/while editing; it does not block removal.
  - Doc: metrics_viewer.md — state dispatch is the single solve_ms (drop the wrong wrapper-vs-impl
    line and fix the stale `benchmark.py` comment "время get_impl" → it's the get() wrapper).

### R5 — scheduler.dispatch.assigned_agents_avg (REMOVE; keep active's)
- json: `metrics.scheduler.dispatch.assigned_agents_avg`.
- Verified: dispatch=1500.0 (incl tick0 all-assigned DEFAULT run) vs meaningful
  `scheduler.active.assigned_agents_avg=1498.5`. Same quantity, dispatch is the saturated copy.
- Touch points: `motion_metrics.cpp:752` emit; `benchmark.py:309` whitelist;
  `scheduler_dispatch.cpp` dispatch-metrics `assigned_agents_sum` (drop if unused elsewhere).
  KEEP `scheduler.active.assigned_agents_avg`.

### R6 — scheduler.active.assigned_agents_max (REMOVE; keep avg)
- json: `metrics.scheduler.<type>.assigned_agents_max` + `.active` mirror.
- Verified: 1500==n (saturated fleet) — constant on this map. KEEP `assigned_agents_avg` (1498.5,
  carries signal).
- Touch points: sink agg `assigned_agents_max` + fold; `motion_metrics.cpp` emit;
  `benchmark.py:321` whitelist.

### R7 — re-gate (NOT delete) the feature-off zeros by their own `sum>0`
Mirror the existing per-field gate (`free_tasks_max>0` at motion_metrics.cpp:628,
`lns_iters_sum>0` at :646). Keeps JSON clean on flagship; auto-lights-up when the feature runs.
- `metrics.planner.series.build_timeout` → gate the SERIES push by `agg.build_timeout_sum>0`
  (the scalar `build_timeout_share` already gates; mirror to series).
- `metrics.scheduler.<type>.refine_churn_avg` → re-gate by `refine_churn_sum>0` (currently gated
  by coarse `mode_known_runs>0` at motion_metrics.cpp:640).
- Keep `agents_stuck` / other "things went wrong" zeros, gated by their own sum>0.

---

## ADDITIONS (each binds to an already-computed source; OFF = no-op)

### A1 — scheduler solve_budget_remaining_us_min FIX (skip mode_used<0) [BUG-FIX, no new field]
- Source: `scheduler_series.hpp:122-124` folds min over ALL stats incl tick0 mode_used=-1 DEFAULT
  run (base diag returns budget=0). Snapshot: emitted 0 but real min over TOPK runs = 76944us.
- Edit: gate the min-update at :123-124 by `if (s.mode_used >= 0)`. (Optionally guard the
  `free_*`/budget avg folds against mode_used<0 too — same root cause; lower priority.)
- Overhead: O(1). CSV: existing field, no whitelist change. Priority 5.

### A2 — scheduler rdp_exit_deadline + rdp_robots_processed [rebuild-starvation]
- Source: `dp_scheduler.cpp:173-174` already stores `stats_.rdp_robots_processed` /
  `stats_.rdp_exit_deadline` every run; declared `dp_scheduler.hpp:38-39`. NOT lifted today.
  `rdp_exit_deadline>0` = a rebuild_dp worker bailed on `now>=deadline` before finishing all
  robots → assignments on stale `dp[r]` distances = silent quality degradation. **Interpret as
  per-THREAD exit count (up to #threads), not a boolean event.** Pair as coverage ratio
  `rdp_robots_processed / free_robots`.
- Plumbing (lifts ALL dp-family schedulers for free via base_diag_stats):
  1. Add `long rdp_exit_deadline = 0; long rdp_robots_processed = 0;` to `SchedulerDiagStats`
     (`scheduler.hpp:31`).
  2. In `base_diag_stats()` (`dp_scheduler.hpp:113`): `diag.rdp_exit_deadline =
     static_cast<long>(stats_.rdp_exit_deadline); diag.rdp_robots_processed = ...`.
  3. `scheduler_dispatch.cpp` get(): copy into `schedulerCallStat` (add 2 fields).
  4. `scheduler_series.hpp`: add 2 callstat fields + agg sums + folds (+ exit_deadline_max for
     series; emit series `rdp_exit_deadline`).
  5. `motion_metrics.cpp`: emit `scheduler.<type>.rdp_exit_deadline_avg`/`_sum`,
     `rdp_robots_processed_avg`, push `series.rdp_exit_deadline`. Gate by `rdp_*_sum>0` (0 on
     clean flagship).
- Overhead: O(1)/run, OFF no-op (whole block under LORR_STATS). CSV: optionally whitelist
  `scheduler.active.rdp_exit_deadline_avg` (gated → "" when 0). Priority 4.

### A3 — scheduler TOPK hungarian_assigned_real/dummy + topk_build_ms/hungarian_ms
- Source: `topk_hungarian_greedy_scheduler` stats (members exist `*.hpp:67-73` per cost-lens;
  computed every run, only DEBUG-logged at `*.cpp:75-82`). `dummy` = robots the Hungarian matcher
  could not pair to a real top-K task → fell to greedy step-4; rising dummy-share = silent
  fall-to-greedy while `mode_used` stays 1 (the hidden-degradation signal mode_used can't tell).
  build_ms vs hungarian_ms decomposes the opaque `solve_phase_ms` on the 70ms solve_ms spikes.
- **Implementer MUST first confirm the cited members exist** (`topk_.hungarian_assigned_real`/
  `_dummy`, the 2 timers) before plumbing.
- Plumbing: add fields to `SchedulerDiagStats`; lift in TOPK `last_diag_stats()` override
  (`topk_hungarian_greedy_scheduler.hpp:47`) from `topk_.*`; fold sums→avg in scheduler_series.hpp;
  emit in motion_metrics.cpp under `scheduler.topk_hungarian_greedy.*`, gate each by `sum>0`.
- Overhead: O(1)/run. Priority 4.

### A4 — motion service_ticks p50/p90/p99/max [fold into existing loop]
- Source: `motion_metrics.cpp:378-393` already computes `std::max(0, last_t[tid]-reveal_tick[tid])`
  per completed task and sums into `service_sum` (avg emitted at :421). Mean=720.8 hides heavy
  right-skew.
- Edit: push each duration into a `std::vector<int>`, `std::sort`, index p50/p90/p99 + max.
  Emit `scheduler.service_ticks_p50`/`_p90`/`_p99`/`_max`, gated by `service_cnt>0` (same gate as
  avg_service_ticks). No new pass.
- Overhead: O(K log K), K≈completed tasks, one-time, under LORR_STATS. CSV: whitelist
  `scheduler.service_ticks_p50`/`_p90`/`_p99` (near `scheduler.avg_service_ticks` :345). Priority 5.

### A5 — motion first_dead_tick + max_dead_run [fold into existing dead loop]
- Source: `any_forward[t]` bool array built at `motion_metrics.cpp:168/215`; dead-count loop at
  :271-276. Today only emits scalar `dead_tick_fraction` (0.0 on flagship).
- Edit: in the SAME O(makespan) loop, track first index with `!any_forward[t]` (first_dead_tick)
  and longest consecutive-dead run (max_dead_run). Emit `motion.first_dead_tick` /
  `motion.max_dead_run`, gated by `dead>0` (healthy runs emit nothing).
- Overhead: trivial. CSV: whitelist both scalars. Priority 4.

### A6 — predict.series group [PYTHON add in benchmark.py — own tick]
- Source: predict arrays assembled in `benchmark.py:2039-2044` (`pred_t`, `pred_pos`, `pred_node`,
  …) from the sidecar NDJSON. Snapshot: nodeMiss 998/1000 nonzero, max 1324.
- Edit (Python, in benchmark.py where `pred_*` lists exist): build
  `data["metrics"]["predict"]["series"] = {"tick": pred_t, "pos_miss": pred_pos,
  "node_miss": pred_node, "ori_miss": pred_ori, "manhattan_avg": pred_mh, "worst_agent": pred_w}`.
  Only when the top-level predict arrays are present and non-empty.
- viewer.html `collectMetricSeries` auto-detects it (predictSystemTimestep matches isTickArray);
  add `predict\.series\.node_miss` to METRIC_DEFAULT_ON (`viewer.html:751`).
- CSV: none (.series never enters CSV). Overhead: pure-Python O(N), N=1000, no C++/hot-path cost.
  Closes the biggest gap (overlay planner staleness on solve_ms/throughput). Priority 4.

### A7 — executor stop-cause split: agents_stop_noplan + agents_stop_conflict [cross-TU]
- Source predicates (policy TU): `executor_priority_tpg_policy.cpp:1417-1419` (no-plan/unchosen
  STOP) and :1445-1450 (predictive-collision downgrade: `intended[i]!=W && !chose_requested[i]`).
  Not visible at the observe site → requires cross-TU export.
- Plumbing: 2 diagnostic-only `StatCounter<long>` in the policy TU (NEVER gate behavior), reset
  per `next_command`, incremented inside the loops the policy already runs (N-iteration), read at
  the existing observe loop (`executor_dispatch.cpp:~4691`). Emit `executor.<type>.agents_stop_noplan_*`
  / `agents_stop_conflict_*` + `executor.series.agents_stop_noplan` / `_conflict`. Keep
  `agents_stop` as total. Invariant (viewer-checkable): noplan + conflict + headguard_rewrites ≈
  agents_stop — finally makes headguard_rewrites interpretable.
- Overhead: OFF no-op (StatCounter); ON O(1) read in loops already iterating N.
  CSV: whitelist `executor.active.agents_stop_noplan_avg` / `agents_stop_conflict_avg`.
  Priority 3 (only worth it if executor channel is in focus).

### A8 — executor stuck_onset_tick + longest_stuck_run + empty_staged_share
- Source: `ExecDiag.max_stuck` + `empty_staged_agent_ticks` accumulate every tick
  (`executor_dispatch.cpp:2426-2480`) but only surface in a stderr ASSERT.
- Plumbing: one-line getters over `exec_diag_state()`; `first_stuck_tick` = new long in
  `executorAggregate` set at the observe site (:4707); `empty_staged_share` =
  `empty_staged_agent_ticks/total_agent_ticks`. Emit as `executor.<type>.stuck_onset_tick` /
  `longest_stuck_run` / `empty_staged_share`. On rand-A stuck=0 → onset reports never/0 (clean).
- Overhead: O(1)/tick onset + O(N) once at flush. CSV: whitelist the 3 scalars (gated). Priority 3.

### A9 — planner agents_skipped_init [diag_* pipeline]
- Source: `epibtx.hpp:222` declares `StatCounter agents_skipped_init_final_`; written under
  LORR_STATS at `epibtx_solve.cpp:220`. forced-F agents the solver abandoned (local gridlock),
  distinct from `agents_wait_final`. (DROP `visited_num_max` — overlaps emitted chain_depth_max.)
- Plumbing: new getter `get_agents_skipped_init_final()` (pattern: `get_agents_wait_final()`
  epibtx.hpp:422) + `Planner::Result::diag_*` field + `fill_family_diag` SFINAE branch
  (planner_dispatch.cpp ~519-535 `LORR_HAS_GETTER`) + observe at 2 sites
  (async_step_planner.cpp ~653, executor_dispatch.cpp sync copy ~1080) + motion_metrics series.
  Emit `planner.<type>.agents_skipped_init_*` + `series.agents_skipped_init`.
- Overhead: O(1)/run, OFF no-op. CSV: optional whitelist scalar. Priority 2.

### A10 — throughput backlog series + ramp_up_ticks + q4_q1 warm-up guard [fold into window loop]
- Source: `motion_metrics.cpp:472-510` window loop; reveal map already parsed.
- Edits (all in the existing window loop):
  - `throughput.series.backlog` = per-window `cum_revealed - cum_finished` (bin reveal_ticks per
    window; reuse existing bins). Rising backlog with flat finished-rate = congestion onset.
  - `throughput.ramp_up_ticks` = tick of first window reaching ≥50% of peak window rate.
  - Guard `throughput.q4_q1_ratio` → emit nan when `q1 < finished*0.05` (warm-up artifact on short
    runs; flagship q1 large, ratio 0.933 valid → unaffected). Annotate, don't delete.
- Overhead: O(tasks) one extra binning pass over in-memory data. CSV: whitelist
  `throughput.ramp_up_ticks` (scalar); backlog is .series → JSON-only. Priority 3.

---

## STRUCTURE DECISIONS

- New `metrics.predict.series` is a SEPARATE group (its own `tick`=predictSystemTimestep, len 1000)
  built in benchmark.py — never folded into planner/executor series (length mismatch).
- All per-field gating preserved: a field emits only if its `_sum>0` / `_cnt>0` (mirror existing
  `free_tasks_max>0`, `lns_iters_sum>0` gates). New TOPK/rdp/refine/stuck/dead/skipped_init fields
  are 0 on the clean flagship → stay silent until the feature/degradation occurs.
- `.active` mirror untouched; per-field removals hit both `.active` and `.<type>`.
- Doc `solution/readme/tooling/metrics_viewer.md` updated in the same change: removed fields,
  corrected solve_ms (dispatch = single source, fix stale "get_impl" comment), new predict.series
  group, two-viewer split rationale (viewer.html = map+series incl predict.series for LORR_STATS;
  metrics_viewer.html = schema-agnostic incl `--no-stats` predict data).

---

## IMPLEMENTATION ORDER (smallest-risk first)

1. **Doc + viewer regex** prep: update metrics_viewer.md; repoint viewer.html:751 default-on
   `agents_waiting`→`agents_moving` (R2 precondition), add `predict.series.node_miss` for A6.
2. **Removals** (mechanical, both copies + whitelist + sink + doc): R1, R2, R3, R4, R5, R6.
3. **Re-gates** (R7): build_timeout series, refine_churn by own sum>0.
4. **Cheap bug-fix/folds** (no new plumbing): A1 (solve_budget fix), A4 (service_ticks p*),
   A5 (first_dead_tick/max_dead_run), A10 (throughput backlog/ramp/q4q1 guard).
5. **Python series add**: A6 (predict.series in benchmark.py).
6. **Light C++ plumbing into existing pipelines**: A2 (rdp_*), A3 (TOPK hungarian/timers — confirm
   members first), A8 (ExecDiag getters), A9 (agents_skipped_init diag_*).
7. **Cross-TU**: A7 (stop-cause split) — only if executor channel is in focus.
8. Rebuild/run rand-A flagship via `scripts/run_remote.sh` and validate (acceptance below).

---

## ACCEPTANCE CHECKS (verify on rand-A flagship)

- `finished`/`numTaskFinished` byte-identical to baseline (observability-only).
- Removed fields gone from out.json + CSV header (R1-R6); viewer default chart not blank
  (agents_moving curve shows after R2 repoint).
- A1: `scheduler.<type>.solve_budget_remaining_us_min` now ≈76944us (not 0).
- A2: `scheduler.<type>.rdp_*` present only if `sum>0`; on clean flagship absent (gate works) —
  confirm they appear on a map where rebuild times out.
- A4: `service_ticks_p50 << avg(720.8) << p99`, p* monotone, only when service_cnt>0.
- A5: absent when dead==0 (flagship); on a frozen run shows first_dead_tick + max_dead_run.
- A6: viewer.html overlays `predict.series.node_miss` on solve_ms; metrics_viewer.html still reads
  top-level predict* (no regression for --no-stats).
- A7/A8/A9: new fields 0/silent on flagship (gates), `noplan+conflict+headguard ≈ agents_stop`
  invariant holds; OFF build (`--no-stats`) emits nothing new (overhead in noise).
- Build OFF (no `-DLORR_STATS`): zero new work, out.json metrics block absent as before.
