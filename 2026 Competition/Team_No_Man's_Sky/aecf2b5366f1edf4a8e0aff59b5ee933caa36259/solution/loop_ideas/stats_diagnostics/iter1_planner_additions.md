# iter1 — Planner-channel additions (PLANNER lens)

Lens: PLANNER-channel. Goal = observability only (finished must NOT change). All new
counters are `StatCounter<T>` / live under `-DLORR_STATS` → zero work in submission
(`--no-stats`). Verified against code + real snapshot
`logs/out/out_rand-A_00_CONFIG_CONFIG_CONFIG_CONFIG.json` (rand-A flagship,
EPIBTX_LNS / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG, calls=601, n_agents=1500).

NB: the prompt's snapshot path `logs/analysis/snapshot_rand-A_flagship.json` does not
exist in the tree; I used the only real out.json under `logs/out/`. All snapshot values
below come from that file.

## Counters that ALREADY accumulate in epibtx.hpp but NEVER reach EpibtxCallStat / out.json

Traced `epibtx.hpp` + `epibtx_solve.cpp` + `epibtx_build.cpp`. These StatCounters are
incremented every solve but only land in the **log-only** `DiagDumpInput`
(`log_diag_stats_if_enabled`, epibtx_solve.cpp:236-259) — no getter, no `diag_*` Result
field, no EpibtxCallStat field:

| counter | decl (epibtx.hpp) | accumulated at | getter? | populated on flagship? |
|---|---|---|---|---|
| `agents_skipped_init_final_` | :222 | epibtx_solve.cpp:220 | NO | YES (skipped F-agents; small) |
| `visited_num_max_run_` | :224 | epibtx_solve.cpp:229-230 | NO | YES (revisit depth peak) |
| `visited_num_total_run_` | :225 | epibtx_solve.cpp:228 | NO | YES (Σ revisits; avg = /n) |
| `op_multi_conflict_skip_run_` | :185 | epibtx_build.cpp:252 | NO | NO — `multi_conflict=false` default (config.hpp:1597) |
| `op_multi_conflict_attempt_run_` | :188 | epibtx_build.cpp:227 | NO | NO — same gate |
| `op_multi_conflict_resolved_run_` | :189 | epibtx_build.cpp:131 | NO | NO — same gate |
| `op_multi_conflict_overflow_skip_run_` | :190 | epibtx_build.cpp:216 | NO | NO — same gate |
| `op_multi_conflict_attempt_limit_skip_run_` | :191 | epibtx_build.cpp:224 | NO | NO — same gate |
| `cur_build_max_chain_depth_` | :200 | epibtx_build.cpp:392 | NO (only per-build, feeds push_chain_depths_sum) | YES (internal) |
| `op_accept_histogram_per_op_run_` | :195 | (per-op vector) | NO (vector, log-only) | YES but per-op array |

Verified `multi_conflict` default = `false` at `config.hpp:1597` (`.multi_conflict =
false`) → all five `op_multi_conflict_*` are **always 0 on the flagship**. They mirror
the already-all-zero `build_timeout` series (snapshot `build_timeout` nonzero=0). So they
are NON-diagnostic on default config and only meaningful when the multi_conflict
experiment is enabled. Low confidence as flagship additions.

## REMOVALS (planner channel)

| json path | reason | evidence | conf |
|---|---|---|---|
| `metrics.planner.series.build_timeout` | always_constant | snapshot: `build_timeout` series len=601 **nonzero=0, min=0 max=0**; `build_timeout_share=0.0`. epibtx_build never hits deadline at this budget. Aggregate `build_timeout_share` already 0 in `.epibtx_lns`. Series is a flat-zero curve. | 8 |
| `metrics.planner.series.n_agents` | always_constant | snapshot: `n_agents` series **min=1500 max=1500** (== teamSize). A flat line == top-level `teamSize`. Carries no per-tick info. (Same flat-constant issue flagged for environment.occupied_cells.) | 8 |

Both are still emitted unconditionally in motion_metrics.cpp:783/788+801/804. `n_agents`
is also kept in the aggregate but never surfaced as a scalar, only as a flat series.
Recommendation: drop both from the series block (they don't gate on `agg.<sum>>0` today).

## ADDITIONS (planner channel) — each binds to an already-computed counter

### A1. agents_skipped_init series + aggregate share  [conf 8]
- Source: `agents_skipped_init_final_` accumulated at epibtx_solve.cpp:220 (`if
  skipped_init_[r] → agents_skipped_init_final_++`). Already summed each solve.
- Getter: **need new** `get_agents_skipped_init_final()` in epibtx.hpp (one-liner like
  the existing `get_agents_wait_final`).
- Path: new diag field `Planner::Result::diag_agents_skipped_init` → fill in
  epibtx_persistent_round (planner_dispatch.cpp ~944, next to diag_agents_wait_final) +
  fill_family_diag `LORR_HAS_GETTER(get_agents_skipped_init_final)` → EpibtxCallStat field
  → copy at async_step_planner.cpp:653 and executor_dispatch.cpp:1097 → series
  `metrics.planner.series.agents_skipped_init` + aggregate
  `metrics.planner.active.agents_skipped_init_share`.
- Why diagnostic: skipped-init agents are forced-F agents the solver could NOT reserve
  (edges6 collided) — a per-tick spike = local gridlock the planner gave up on. Distinct
  from `agents_wait_final` (those are W-chosen, not skipped). Tells a "planner abandoned N
  agents this tick" degradation story not visible anywhere now.
- Overhead: OFF = no-op (StatCounter→0). ON = one extra long long copy per boundary, O(1).
- Series.

### A2. visited_num revisit-depth series  [conf 7]
- Source: `visited_num_max_run_` (epibtx_solve.cpp:229-230) and `visited_num_total_run_`
  (epibtx_solve.cpp:228). Both accumulated every solve. `visited_num[r]` = how many times
  build re-entered agent r (push-chain revisits, capped by `epibt.revisit`).
- Getter: **need new** `get_visited_num_max()` / `get_visited_num_total()`.
- Path: same pipeline as A1 (diag fields + fill_family_diag getters + EpibtxCallStat +
  series). Emit `series.visited_num_max` and aggregate `visited_num_avg` (= total / Σn).
- Why diagnostic: revisit depth is the "how hard did the push-chain thrash" signal —
  complementary to `chain_depth` (max chain length) and `recursion` (total pushes). A tick
  where `visited_num_max` jumps to the `revisit` cap means agents are being repeatedly
  bounced → congestion the chain mechanism is fighting. Currently invisible.
- Overhead: OFF no-op. ON O(1) per boundary (the per-agent fold at epibtx_solve.cpp:227-231
  already runs unconditionally regardless of this addition).
- Series.

### A3. LNS score-gain (optimization quality)  [conf 7]
- Source: epibtx_lns.cpp. After baseline `EPIBTX::solve()` at line 297 (+ optional
  double-base line 299 / recompute line 312), `cur_score` is the FIRST-PASS / baseline
  score. The LNS sweep loop (345-365) improves it; final accepted is `best_score`
  (captured 340/357-359, restored 392). **Both values are available in the same function**
  — baseline = `cur_score` right after line 313, final = `best_score` at line 392/368.
- Getter: **need new StatCounter pair** `lns_baseline_score_` and `lns_final_score_`
  written in `EPIBTX_LNS::solve` (capture `lns_baseline_score_ = cur_score;` after line
  313; `lns_final_score_ = best_score;` after line 368) + `get_lns_score_gain()` returning
  `final - baseline`. These are `double` StatCounter → 0 in submission.
- Path: new diag field `diag_lns_score_gain` (double) → epibtx_persistent_round (gated on
  EPIBTX_LNS/PEPIBTX_LNS like diag_lns_sweeps at :929-932) → fill_family_diag getter →
  EpibtxCallStat `lns_score_gain` (double, like existing `mt_committed_delta`) → series +
  aggregate `lns_score_gain_avg`.
- Why diagnostic: directly answers "is LNS actually improving over the greedy first pass,
  and by how much per tick" — the optimization-quality curve. `lns_sweeps` only counts
  iterations, not whether they paid off. A tick with many sweeps but ~0 gain = wasted
  budget (a real degradation story). Snapshot has `lns_sweeps_avg=561` but NO gain metric
  to tell if those sweeps mattered.
- Overhead: OFF no-op (StatCounter doubles → 0). ON = two double assignments per solve,
  O(1). No new loop.
- Series.

### A4. STEP replan-churn series (stale / cold-sync / dead-ticks / got_async)  [conf 8]
- Source: `StepLnsBudgetController` (executor_dispatch.cpp:2333) fields `stale_count`,
  `cold_sync_count`, `dead_ticks_est`, `got_async_count` and `StepBoundaryStat`
  (:2357) `got_async` / `used_cold_sync`. Accumulated at executor_dispatch.cpp:3979-3987
  **but only inside `if (step_planner_log_enabled())`** → emitted via DEBUG `LOG` at
  :4001-4009 + the NDJSON step_planner_event sink. Never reaches metrics.
- Getter: exists as struct fields; no metrics path. Surface by pushing per-boundary
  `got_async` (bool→0/1), `used_cold_sync` (bool→0/1), `dead_est` into EpibtxCallStat new
  fields at the worker fill site, OR via a small dedicated planner-step series. The values
  are already computed at :3979/3984/3987 regardless of the log gate (dead_est is computed
  before the gate — verify exact line, it's passed in).
- Path: cleanest = add `step_stale` / `step_cold_sync` / `step_dead_ticks` to
  EpibtxCallStat, set them in the STEP boundary right where `stat` (StepBoundaryStat) is
  filled (executor_dispatch.cpp:4029-4032), and have the worker observe site mirror them.
  Because STEP boundary and the EPIBTX worker are different threads, simplest is a separate
  `metrics.planner.step_series` keyed by boundary tick. Series-only (per-boundary), gated
  under LORR_STATS.
- Why diagnostic: this is THE STEP-pipeline health story. `stale` (no fresh async plan →
  reused old horizon), `cold_sync` (had to fall back to a blocking sync solve), `dead_ticks`
  (ticks where the agent had no fresh plan) — these explain throughput sags that solve_ms
  alone can't. Currently you must grep DEBUG logs. High value, but needs care: it lives in
  a modifiable file (executor_dispatch.cpp) and crosses the worker/main thread boundary.
- Overhead: OFF no-op. ON O(1) per boundary. No behavior change (read-only of existing
  controller state).
- Series.

### A5. predict-miss synced into planner series  [conf 7]
- Source: top-level out.json arrays `predictPosMiss` / `predictNodeMiss` /
  `predictManhattanAvg` / `predictWorstAgent` (snapshot: each len=1000, sampled every 3
  ticks via `predictSystemTimestep`). They EXIST and `metrics_viewer.html` reads them, but
  they are NOT inside any `metrics.<comp>.series` so viewer.html (movement viewer) can't
  sync them with planner solve_ms. They are produced by the predict/mismatch path
  (`log_predict_mismatch`, executor_dispatch.cpp ~138-236, called ~4245).
- Getter: data already serialized at top level; the per-tick values already exist in the
  predict sink. ADD = mirror them into `metrics.planner.series.predict_node_miss` /
  `predict_pos_miss` / `predict_manhattan_avg` keyed by `predictSystemTimestep` (which is
  the tick axis already in the array).
- Path: in motion_metrics.cpp, when emitting `metrics.planner.series`, also copy the
  existing top-level `predict*` arrays under the planner series namespace (no new C++
  counter needed — pure JSON re-key in the serializer). Optionally interpolate to the
  planner-series tick axis; simplest is a parallel `predict_tick` axis.
- Why diagnostic: predict-miss = how wrong the predicted state was vs actual → directly
  measures STEP-pipeline staleness (high miss = the async plan diverged from reality). Pair
  with A4. The viewer can then overlay miss vs solve_ms vs stale on one tick axis.
- Overhead: OFF — these arrays already only exist under the predict path; the re-key is
  inside `#ifdef LORR_STATS` serializer. ON O(ticks) one-time at serialize, no hot-loop
  cost.
- Series.

### A6 (LOW conf <6). op_multi_conflict_* series  [conf 4]
- Source: the five `op_multi_conflict_*` counters (epibtx.hpp:185-191). Verified
  **always 0 on flagship** (`multi_conflict=false`, config.hpp:1597).
- Getter: would need new getters + diag fields. Per-field gate (`agg.<sum>>0`) would
  hide them entirely on the default config (correctly), so they'd only appear when the
  multi_conflict experiment runs.
- Why low: zero diagnostic value on the shipped flagship; only useful as instrumentation
  for the multi_conflict ablation. Include ONLY if that experiment is active. Flagged <6.

## STRUCTURE notes

1. The `op_multi_conflict_*` family is a self-contained ablation-only counter group — if
   surfaced at all, gate the whole group behind `agg.<sum>>0` so they vanish on flagship
   (mirrors how `mt_*` is absent on EPIBTX_LNS — verified `mt_iterations_avg` not present
   in snapshot `.epibtx_lns`). Don't add flat-zero series.
2. `build_timeout` and `n_agents` series should be dropped (always-constant) — they bloat
   every series block with no signal. If a future budget makes build_timeout nonzero,
   re-add gated on `agg.build_timeout_sum>0`.
3. A1+A2 (skipped-init, revisit-depth) reuse the EXACT existing diag pipeline
   (diag_* field → fill_family_diag getter-detect → EpibtxCallStat → both observe sites)
   — minimal, consistent, no new architecture.
4. A4 (STEP churn) is the highest-value but architecturally heaviest (cross-thread, lives
   in executor_dispatch.cpp). Recommend a dedicated `metrics.planner.step_series` rather
   than cramming into EpibtxCallStat (which the EPIBTX worker fills on a different thread
   than the STEP boundary).
5. A5 (predict-miss) is pure serializer re-key (no C++ counter) — cheapest high-value add;
   makes viewer.html able to overlay prediction error with solve_ms on one axis.
