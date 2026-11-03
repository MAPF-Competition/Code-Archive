# Wiki Coverage

This page tracks which existing research files have been ingested into the
maintained wiki. "Ingested" means the file has at least one maintained wiki page
that summarizes its current claims and stale points. It does not mean the raw
file was moved.

## Ingested Sources

| Source | Wiki Pages | Status |
|---|---|---|
| [solution/src/utils/config.hpp](../solution/src/utils/config.hpp) | [current_state.md](current_state.md), [planner/epibtx.md](planner/epibtx.md), [scheduler/assignment.md](scheduler/assignment.md), [executor/dispatch.md](executor/dispatch.md) | current code truth, refreshed at HEAD `f8a697f` |
| `prompt_next_session.md` | [experiments/epibtx_tick.md](experiments/epibtx_tick.md), [planner/epibtx.md](planner/epibtx.md), [contradictions.md](contradictions.md) | pruned handoff; partially stale because config claim conflicts with HEAD |
| `research_20260604_tflow_fulfill.md` | [planner/traffic_flow.md](planner/traffic_flow.md), [experiments/tflow_fulfill_20260604.md](experiments/tflow_fulfill_20260604.md), [maps/warehouse.md](maps/warehouse.md) | pruned current methodology note |
| `TESTING_REPORT.md` (pruned) → [planner_mode_matrix_report.md](../solution/readme/tooling/planner_mode_matrix_report.md) | [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md), [planner/epibtx.md](planner/epibtx.md), [maps/dense.md](maps/dense.md), [maps/simple_tunnel.md](maps/simple_tunnel.md) | ingested summary; raw root note moved to tooling 2026-06-22 |
| `ALL_ALGOS_RESULTS.md` (pruned, in git) → tables in [planner_mode_matrix_report.md](../solution/readme/tooling/planner_mode_matrix_report.md) | [experiments/planner_mode_matrix.md](experiments/planner_mode_matrix.md) | ingested summary |
| `loop_ideas/CAPSTONE_ablation.md` (pruned, in git) | [experiments/capstone_dense_ablation.md](experiments/capstone_dense_ablation.md), [maps/dense.md](maps/dense.md) | ingested summary |
| `loop_ideas/` (pruned, in git) | [experiments/loop_ideas_history.md](experiments/loop_ideas_history.md), [experiments/capstone_dense_ablation.md](experiments/capstone_dense_ablation.md), [maps/dense.md](maps/dense.md) | detailed iteration history ingested as maintained index |
| [bench_results/](../bench_results/) | [sources/bench/README.md](sources/bench/README.md), [experiments/epibtx_lns_adaptive_fix.md](experiments/epibtx_lns_adaptive_fix.md), [experiments/benchmark_evidence.md](experiments/benchmark_evidence.md) | raw CSV/summary index, source-backed |
| [solution/readme/](../solution/readme/) | [docs/solution_readme.md](docs/solution_readme.md), [planner/epibtx.md](planner/epibtx.md), [scheduler/assignment.md](scheduler/assignment.md), [executor/dispatch.md](executor/dispatch.md) | older solution documentation tree ingested as historical index |
| `solution/research/MASTER_RESEARCH.md` | [maps/iron.md](maps/iron.md), [maps/warehouse.md](maps/warehouse.md), [planner/heuristic_matrix.md](planner/heuristic_matrix.md), [planner/guidance_graph.md](planner/guidance_graph.md), [contradictions.md](contradictions.md) | historical, partially stale |
| `solution/research/ideas/README.md` | [maps/warehouse.md](maps/warehouse.md), [maps/iron.md](maps/iron.md), [scheduler/assignment.md](scheduler/assignment.md) | historical roadmap |
| `solution/research/_archive/` | [archive/README.md](archive/README.md), source-specific pages under [archive/](archive/), [planner/traffic_flow.md](planner/traffic_flow.md), [scheduler/assignment.md](scheduler/assignment.md), [executor/dispatch.md](executor/dispatch.md) | archived deep dives and reviews indexed with maintained synthesis pages |

## Remaining Work

- Fresh source-backed pages for any new benchmark logs created after this wiki
  refresh.
- Full per-claim code revalidation for every archive page. Current pages are
  synthesis/index pages, not a substitute for opening code before implementation.

The wiki now has enough structure for agents to start from `wiki/README.md`
instead of reading every raw research note first.
