# Diagnostic-stats expansion (LORR_STATS) — exploration findings & spec scaffold

Goal: rich per-tick + aggregate diagnostics for ALL planner families and subsystems
into out.json/CSV, gated by `-DLORR_STATS` (default ON; submission OFF → no-op). Zero
submission overhead. Validate locally on rand-A via `scripts/benchmark.py`.

## Existing infra (code = truth)

### Sink pattern (header-only, function-local-static singletons, `#ifdef LORR_STATS`)
- `solution/src/executor/epibtx_series.hpp` — `EpibtxCallStat`{tick, recursion, planned_forward,
  planned_wait, n_agents, solve_ms, max_chain_depth, lns_sweeps}, `EpibtxAggregate`,
  `epibtx_observe(stat)`. This is the **planner** per-boundary channel (mis-named "epibtx",
  really all-planner).
- `solution/src/scheduler/scheduler_series.hpp` — `schedulerCallStat`{tick, solve_ms,
  assigned_agents, n_agents}, `scheduler_observe`.
- `solution/src/executor/executor_series.hpp` — `executorCallStat`{tick, agents_go, agents_stop,
  n_agents}, `executor_observe`.
- `solution/src/environment/environment_series.hpp` — `environmentCallStat`{tick, agents_moving,
  agents_waiting, occupied_cells}, `environment_observe`, `environment_observe_tick(env)`.
- Compile gate: `solution/src/utils/stats.hpp` — `LORR_STAT(...)` macro + `StatCounter<T>`
  (alias T when ON; no-op mutate / 0-read when OFF). Behavior-affecting counters stay plain.

### Serialization: `src/motion_metrics.cpp::append_motion_metrics`
- aggregate blocks: planner.epibtx (515-535), scheduler.series_agg (542-556), executor.* (566-580),
  environment.* (589-600), planner.dispatch (606-623), scheduler.dispatch (627-646).
- per-tick series blocks (`#ifdef LORR_STATS`): planner.series (652-685), scheduler.series
  (690-714), executor.series (719-743), environment.series (748-772). **All four series ARE
  serialized today** (a stale out.json without them = non-STATS/old build).
- throughput (442-509): always emitted (no gate). **BUG: line 467 `kv.second == li->second - 1`
  undercounts finished tasks** (should be `== li->second`, matching scheduler block line 374 &
  `Task::is_finished()` = `idx_next_loc == locations.size()`; finish event seq = post-increment
  idx_next_loc == L). throughput.finished=1391 vs numTaskFinished=9980. FIX during integration.

### CSV: `scripts/benchmark.py`
- `MOTION_METRIC_FIELDS` (245-331): explicit dot-path list (motion.*, planner.*, scheduler.*,
  executor.*, environment.*, throughput.*). New scalar metrics → add here.
- `_walk()` (2111-2123): auto-expands metrics.* into columns by dot-path. Per-tick arrays NOT in
  CSV (only json, for viewer).
- defaults: all axes default to `CONFIG` sentinel (kDefaults) → `benchmark.py --scenarios rand-A`
  runs the compiled flagship. Build LORR_STATS=ON by default; `--no-stats` → OFF.
- `--steps` IGNORED for test-system scenarios (rand-A forced to sim_ticks=25000 via
  TEST_SYSTEM_PARAMS). For 10000-tick fast iteration use `--input <rand-A.json> --steps 10000`.
- build jobs: `--build-jobs N`. Machine has 12 cores.

### Flagship default (config.hpp)
planner `EPIBTX_LNS` / mode `STEP`; scheduler `TOPK_HUNGARIAN_GREEDY`; guidance `ENABLE`;
executor `PRIORITY_TPG`.

## Planner diag channel (THE key architecture)
`bridge::detail::Planner::Result` (`planner_dispatch.hpp:46-57`) has `diag_recursion_total`,
`diag_max_chain_depth`, `diag_lns_sweeps`. Filled ONLY in `epibtx_persistent_round`
(`planner_dispatch.cpp:835-840`) from solver getters. `state.solver` is ALWAYS a `PEPIBTX_LNS2`
(derives EPIBTX_LNS : EPIBTX). Copied to `EpibtxCallStat` in TWO sites:
- async STEP worker: `async_step_planner.cpp:637-651` (flagship path).
- sync SYNC_STEP/TICK: `executor_dispatch.cpp:1080-1094`.

### Rich EPIBTX counters that ALREADY accumulate (StatCounter) but never reach the series channel
(`solution/src/planner/epibtx/epibtx.hpp`, set in epibtx_build.cpp / epibtx_solve.cpp):
- build outcomes: `build_total_run_`, `build_accept_first_try_run_`, `build_accept_via_chain_run_`,
  `build_rejected_run_`, `build_timeout_run_` (209-210 etc).
- ops: `op_considered_run_`, `op_accepted_run_`, `op_multi_conflict_*` (183-191).
- push-chain: `push_chain_depths_sum_run_`/`push_chain_count_run_` (getters exist 407-408),
  `push_chain_depth_buckets_run_` (histogram).
- final state: `agents_with_wait_final_`, `agents_with_movement_final_`,
  `agents_skipped_init_final_` (220-222).
- phase timers: `phase_*_us_` (214-218).
Getters exist only for recursion_total/max_push_chain_depth/push_chain sum/count. Need new getters
for the rest. NEW: solve-level exit reason, score delta (final − baseline), full-horizon F-count.

### PEPIBTX_LNS2 MT path (planner_type PEPIBTX_LNS2): diag_lns_sweeps == 0
WorkerContext counters (`pepibtx_lns2.hpp:106-113`) accumulate `iterations`, `chains_accepted`,
`commits_ok/failed`, `committed_delta` — log-only (LORR_PEPIBTX_LNS2_STATS). Surface as diag.

### Other families
- EPIBTX_LNS (flagship): fills all 3 diag. sweep loop `epibtx_lns.cpp:345-365`, pure-deadline.
- MSEPIBTX*: separate `plan_stats` sink, diag_* all 0. (lower priority — not flagship.)
- EPIBT/EPIBT_LNS/PEPIBT_LNS: synchronous dispatch, bypass diag channel entirely. (low priority.)
- EPIBTX_TICK: NOT derived from EPIBTX, own un-exposed recursion_counter.

## Subsystems — un-surfaced internal quantities
### scheduler TOPK_HUNGARIAN_GREEDY (`topk_hungarian_greedy_scheduler.hpp` Stats `topk_`, `dp_scheduler.hpp` `stats_`)
- `topk_.mode_used` (greedy-heap vs Hungarian) — the key "silently degraded" bit.
- `topk_.topk_unique_tasks`, `hungarian_assigned_real/dummy`, `refine_swaps/repls/passes`
  (churn/steal), `topk_build_ms`/`hungarian_ms`.
- `stats_.free_robots`/`free_tasks`/`fixed_taken`/`assigned`, `solve_budget_remaining_us`,
  `rdp_exit_deadline`. observe call site: `scheduler_dispatch.cpp:364` (Scheduler::get()).
### executor PRIORITY_TPG (`executor_dispatch.cpp` ExecDiag 2358-2526; `executor_priority_tpg_policy.cpp`)
- ExecDiag per-agent `consecutive_stuck`/`max_stuck` (stuck curve), `delay_agent_ticks`,
  `empty_staged_agent_ticks` (no-plan stops). DEBUG-only every 4000 ticks → surface per-tick.
- priority_tpg conflict-stop count = `intended[i]!=W && !chose_requested[i]`
  (`executor_priority_tpg_policy.cpp:1447`) — splits agents_stop into conflict vs no-plan.
- predict mismatch `log_predict_mismatch` (`executor_dispatch.cpp:138-236`, call 4245): pos_miss /
  node_miss — already in predict_quality_sink, could mirror per-tick.
- observe call sites: `executor_observe` 4671, `environment_observe_tick` 4680.

## Viewers (Phase 2)
- `viewer.html` (969 lines): standalone, canvas, parses RLE actualPaths → per-tick fractional
  positions (`buildTickStream`), playback via `setInterval`, global `CUR_TICK` (line 79), redraw
  funnel `updateUI()` (691-696) → `render()` (444) → `renderTo()` (451). Per-cell overlay
  precedent: movement-heatmap pass (486-515). Has full `DATA` (out.json) in memory →
  `DATA.metrics.*.series` available. Toggle-checkbox→render wiring (856-858). **Best Phase-2 host.**
- `viewer_lazy.html`: served (Range), binary streamed positions, no metrics, perf viewer for huge maps.
- `metrics_viewer.html` (279 lines): standalone, auto-discovers numeric arrays (`collectArrays`
  87-117), hand-rolled canvas line charts, mouse-only cursor, legend toggles, group buckets.
  Reusable primitives: collectArrays, groupOf, nearestIdx, draw polyline.
- `serve_viewer.py`: Range-aware static server, port 8766, 127.0.0.1. `run_viewer.sh`: wires
  viewer_lazy only.

## Decisions to lock (debates)
- D1: single enriched EpibtxCallStat channel vs per-family sinks.
- D2: Phase-2 viewer — extend viewer.html (embed metric panels + overlay layers) vs merge with
  metrics_viewer.html.
