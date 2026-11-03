# Solution Readme Ingest

This page ingests the `solution/readme/` documentation tree into the maintained
wiki. The raw files remain in place. Treat them as rich historical docs whose
current-default claims must be checked against code.

## Inventory Coverage

The tree was checked during the `2026-06-07` refresh. Every file under
`solution/readme/` is covered by one of these maintained buckets:

| Bucket | Raw Files |
|---|---|
| Root control docs | `AGENTS.md`, `README.md`, `todo.md`, `results.md`, `improve_fulfill.md`, `improve_op_weight.md`, `improve_op_weight_next_prompt.md`, `fulfill_orchestration_prompt.md`, `fulfill_research_log.md` |
| Problem docs | `problem/api_overview.md`, `problem/io_format.md`, `problem/iron_diagnosis.md`, `problem/results.md`, `problem/shared_environment.md`, `problem/submission.md`, `problem/test_system.md`, `problem/ticks_and_collisions.md`, `problem/timing_and_tracks.md` |
| Planner root docs | `planners/epibtx_vs_msepibtx.md`, `planners/epibtxn_plan.md`, `planners/etm_findings.md`, `planners/improve.md`, `planners/next_pepibtx_parallel_clusters.md`, `planners/next_step_fulfill_a_debug.md`, `planners/next_sync_step_clustering.md`, `planners/planner_modes.md`, `planners/step_async_force_commit.md`, `planners/step_lns_in_worker_plan.md`, `planners/step_planner.md`, `planners/tick_dijkstra.md`, `planners/tick_dijkstra_next_steps.md` |
| EPIBT docs | `planners/epibt/epibt2.md`, `planners/epibt/improve_epibt.md`, and `epibt17..37` dialog/experiment files |
| EPIBTX docs | `planners/epibtx/epibtx_delay.md`, `planners/epibtx/epibtx_tick.md`, `planners/epibtx/improve_msepibtx.md`, `planners/epibtx/improvement_backlog.md`, `planners/epibtx/msepibtx_plan.md`, `planners/epibtx/msepibtx_tick_lns.md`, `planners/epibtx/multi_conflict_resolver.md`, `planners/epibtx/stuck_resolution.md`, `planners/epibtx/trafficflow_guide.md` |
| Scheduler docs | `scheduler/greedy_vs_default_scheduler.md`, `scheduler/improve.md` |
| Executor docs | `executor/improve.md`, `executor/motion_metrics.md`, `executor/motion_metrics_example.md`, `executor/motion_metrics_executor_tuning.md`, `executor/next_session_tick_micro.md` |
| Guidance docs | `guidance/fulfill_a_one_way.md`, `guidance/heuristic_matrix.md`, `guidance/heuristic_matrix_benchmark.md`, `guidance/improve.md`, `guidance/iteration_loop.md`, `guidance/optimize_guidance_map_prompt.md`, `guidance/optimize_set_function_prompt.md`, `guidance/visualize_gg.md` |
| Tooling docs | `tooling/assert_exit_codes.md`, `tooling/benchmark_scripts.md`, `tooling/code_layout.md`, `tooling/logging_levels.md`, `tooling/metrics_viewer.md`, `tooling/viewer.md`, `tooling/planviz.md`, `tooling/run_remote.md` |
| Experiment docs | `experiments/README.md`, `experiments/loop_improve.md`, `experiments/loop_improve2.md`, `experiments/overnight_summary.md`, `experiments/overnight_tasks.md`, `experiments/task1_dialog.md`, `experiments/task1_micro_planner_experiment.md`, `experiments/task2_dialog.md`, `experiments/task2_pepibtx_lns_decomp_experiment.md`, `experiments/task3_dialog.md`, `experiments/task3_epibtx2_experiment.md` |

## Entry Points

| Source | Wiki Use | Status |
|---|---|---|
| [solution/readme/AGENTS.md](../../solution/readme/AGENTS.md) | Older agent task map and remote-run rules. | Still useful, but repo-level [AGENTS.md](../../AGENTS.md) and [solution/CLAUDE.md](../../solution/CLAUDE.md) are higher priority. |
| [solution/readme/README.md](../../solution/readme/README.md) | Full index of historical solution docs. | Historical index, updated 2026-05-06; not current config truth. |
| [solution/readme/todo.md](../../solution/readme/todo.md) | May map-by-map priorities. | Needs current-code and current-benchmark refresh before use. |
| [solution/readme/results.md](../../solution/readme/results.md) | Older result summaries. | Evidence only; tie to raw logs before decision-making. |

## Planner Docs

`solution/readme/planners/` is the largest historical planner corpus. Important
current-use groups:

- [planners/planner_modes.md](../../solution/readme/planners/planner_modes.md)
  - source for DEFAULT/STEP/TICK architecture and the May 14 mode matrix.
- `planners/epibtx/epibtx_tick.md`
  - per-tick reservation design that later handoffs build on.
- `planners/epibtx/msepibtx_plan.md`
  and `planners/epibtx/msepibtx_tick_lns.md`
  - MSEPIBTX / TICK-LNS history.
- `planners/epibt/epibt17..37_*` - historical variant logs. Use as failed or
  partial transfer evidence, not as proof that an EPIBTX port will work.

Maintained wiki pages for this material:
[planner/epibtx.md](../planner/epibtx.md),
[planner/traffic_flow.md](../planner/traffic_flow.md),
[experiments/planner_mode_matrix.md](../experiments/planner_mode_matrix.md),
and [experiments/epibtx_tick.md](../experiments/epibtx_tick.md).

## Scheduler Docs

Relevant raw docs:

- [scheduler/improve.md](../../solution/readme/scheduler/improve.md)
- [scheduler/greedy_vs_default_scheduler.md](../../solution/readme/scheduler/greedy_vs_default_scheduler.md)

Maintained wiki page: [scheduler/assignment.md](../scheduler/assignment.md).
Use these docs for assignment-sweep ideas and map-family tradeoffs, but re-open
`kDefaults.scheduler` before describing current defaults.

## Executor Docs

Relevant raw docs:

- [executor/improve.md](../../solution/readme/executor/improve.md)
- [executor/motion_metrics.md](../../solution/readme/executor/motion_metrics.md)
- [executor/motion_metrics_executor_tuning.md](../../solution/readme/executor/motion_metrics_executor_tuning.md)
- `executor/next_session_tick_micro.md`

Maintained wiki page: [executor/dispatch.md](../executor/dispatch.md). The
TICK/MICRO docs are especially useful as failure memory for inheritance and
per-tick reservation experiments.

## Guidance / HM Docs

Relevant raw docs:

- [guidance/heuristic_matrix.md](../../solution/readme/guidance/heuristic_matrix.md)
- [guidance/heuristic_matrix_benchmark.md](../../solution/readme/guidance/heuristic_matrix_benchmark.md)
- [guidance/improve.md](../../solution/readme/guidance/improve.md)
- [guidance/iteration_loop.md](../../solution/readme/guidance/iteration_loop.md)

Maintained wiki pages:
[planner/guidance_graph.md](../planner/guidance_graph.md) and
[planner/heuristic_matrix.md](../planner/heuristic_matrix.md).

## Problem And Tooling Docs

Problem docs explain API and simulator invariants:

- [problem/api_overview.md](../../solution/readme/problem/api_overview.md)
- [problem/shared_environment.md](../../solution/readme/problem/shared_environment.md)
- [problem/ticks_and_collisions.md](../../solution/readme/problem/ticks_and_collisions.md)
- [problem/timing_and_tracks.md](../../solution/readme/problem/timing_and_tracks.md)
- [problem/submission.md](../../solution/readme/problem/submission.md)

Tooling docs explain remote runs and diagnostics:

- [tooling/benchmark_scripts.md](../../solution/readme/tooling/benchmark_scripts.md)
- [tooling/run_remote.md](../../solution/readme/tooling/run_remote.md)
- [tooling/assert_exit_codes.md](../../solution/readme/tooling/assert_exit_codes.md)
- [tooling/code_layout.md](../../solution/readme/tooling/code_layout.md)
- [tooling/viewer.md](../../solution/readme/tooling/viewer.md) — agent-replay viewer
  (`scripts/view.sh` + `viewer.html`): реплей ВСЕХ агентов по тикам + overlay'и +
  панель `metrics.*.series`. Открывать по http (не `file://`); большие out.json
  (>400 MB) авто-ужимаются в lean (иначе браузерный лимит длины JS-строки ~536 MB
  роняет загрузку). НЕ прорежать агентов для congestion-анализа.

Remote-run policy is superseded by [solution/CLAUDE.md](../../solution/CLAUDE.md)
when there is any conflict.
