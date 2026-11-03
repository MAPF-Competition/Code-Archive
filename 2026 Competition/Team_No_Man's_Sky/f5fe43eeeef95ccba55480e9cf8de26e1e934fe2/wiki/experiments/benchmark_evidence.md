# Benchmark Evidence Catalog

This catalog separates source-backed benchmark claims from claims that still
need a fresh paired remote run. It is not a benchmark result itself.

## Source-Backed Claims

| Claim | Artifact | Maintained Page | Status |
|---|---|---|---|
| EPIBTX_LNS adaptive STEP fix improved dense/simple/tunnel in the recorded setup. | [bench_results/epibtx_lns_fix_offvson.csv](../../bench_results/epibtx_lns_fix_offvson.csv); text summary `bench_results/epibtx_lns_fix_results.md` is missing from current tree | [epibtx_lns_adaptive_fix.md](epibtx_lns_adaptive_fix.md) | CSV-backed historical result |
| Dense capstone compression + exponent stack gave `+4.7%` 3-run median. | `loop_ideas/CAPSTONE_ablation.md` is pruned from the current tree and recoverable from git | [capstone_dense_ablation.md](capstone_dense_ablation.md) | maintained pruned-source historical result |
| TFLOW fulfill-B June 4 screen was inconclusive because baseline spread exceeded expected effect. | `research_20260604_tflow_fulfill.md` is pruned from the current tree | [tflow_fulfill_20260604.md](tflow_fulfill_20260604.md) | maintained pruned-source methodology result |
| Planner mode winners varied by map family. | [planner_mode_matrix_report.md](../../solution/readme/tooling/planner_mode_matrix_report.md) (consolidates pruned root `TESTING_REPORT.md` + `ALL_ALGOS_RESULTS.md`) | [planner_mode_matrix.md](planner_mode_matrix.md) | source-backed historical result |

## Handoff Claims Needing Fresh Artifacts

| Claim | Current Source | Missing / Next Evidence |
|---|---|---|
| EPIBTX_TICK standalone gave roughly `+12%..+16%`. | `prompt_next_session.md`, [epibtx_tick.md](epibtx_tick.md) | The named CSV files were not found in the current tree; rerun paired remote benchmark and link CSV/logs. |
| EPIBTX_TICK_MICRO regressed against EPIBTX_MICRO. | `prompt_next_session.md`, [epibtx_tick.md](epibtx_tick.md) | Same: rerun paired remote benchmark before default decisions. |
| Scheduler source-weight / TOPK/Hungarian claims. | [archive/schedulers_deep.md](../archive/schedulers_deep.md), [archive/review_sched_exec.md](../archive/review_sched_exec.md) | Need current `EPIBTX + STEP` paired scheduler sweep. |
| Executor `PRIORITY_TPG` tie/chain claims. | [archive/priority_tpg_deep.md](../archive/priority_tpg_deep.md), [executor/dispatch.md](../executor/dispatch.md) | Need current paired executor sweep with per-family thresholds. |
| Iron/HM fix impact. | [archive/review_iron_consensus.md](../archive/review_iron_consensus.md), [maps/iron.md](../maps/iron.md) | Need current code inspection plus remote iron run. |

## Rule For New Results

For every new benchmark result:

1. Keep the raw CSV/log artifact linked from [sources/bench/README.md](../sources/bench/README.md).
2. Add or update one maintained page in `wiki/experiments/`.
3. Add a short [log.md](../log.md) entry.
4. Run `python3 scripts/wiki_lint.py`.
