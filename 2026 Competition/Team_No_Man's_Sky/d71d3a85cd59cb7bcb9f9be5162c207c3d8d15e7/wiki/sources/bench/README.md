# Bench Sources

Place raw benchmark outputs here when they are not already tracked elsewhere.
For autoresearch runs, keep full operational ledgers under
`autoresearch/runs/<tag>/` and copy only durable raw evidence here.

Existing benchmark evidence currently also lives in:

- [bench_results/](../../../bench_results/)
- `loop_ideas/*_results.md` (pruned, in git history)
- pruned root-level research reports such as
  `research_20260604_tflow_fulfill.md`
- `solution/research/ideas/*_findings.md`

## Tracked Raw Benchmark Artifacts

Maintained benchmark claim catalog:
[experiments/benchmark_evidence.md](../../experiments/benchmark_evidence.md).

| Source | Maintained Wiki Page | Notes |
|---|---|---|
| [bench_results/epibtx_lns_fix_offvson.csv](../../../bench_results/epibtx_lns_fix_offvson.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Source CSV for off/on family and per-map results. |
| [bench_results/server_bench_epibtx_lns.csv](../../../bench_results/server_bench_epibtx_lns.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Server CSV for EPIBTX_LNS-related comparisons. |
| [bench_results/server_bench_pepibtx_lns.csv](../../../bench_results/server_bench_pepibtx_lns.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Server CSV for PEPIBTX_LNS comparisons. |
| [bench_results/server_bench_pepibtx_lns_r2.csv](../../../bench_results/server_bench_pepibtx_lns_r2.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Second PEPIBTX_LNS server run. |
| [bench_results/server_bench_r2.csv](../../../bench_results/server_bench_r2.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Additional server benchmark artifact. |
| [bench_results/server_bench_r3.csv](../../../bench_results/server_bench_r3.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Additional server benchmark artifact. |
| [bench_results/server_bench_r7.csv](../../../bench_results/server_bench_r7.csv) | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Additional server benchmark artifact. |
| `loop_ideas/CAPSTONE_ablation.md` (pruned, in git) | [experiments/capstone_dense_ablation.md](../../experiments/capstone_dense_ablation.md) | Dense 3-run median ablation. |
| `loop_ideas/iter*_results.md` (pruned, in git) | [experiments/loop_ideas_history.md](../../experiments/loop_ideas_history.md) | Iterative improvement result history. |
| `bench_results/epibtx_lns_fix_results.md` | [experiments/epibtx_lns_adaptive_fix.md](../../experiments/epibtx_lns_adaptive_fix.md) | Referenced during ingest but missing from the current tree; use the CSV above for durable numbers. |
| `prompt_next_session.md` | [experiments/epibtx_tick.md](../../experiments/epibtx_tick.md) | Pruned handoff; named CSV files were not found in the current tree. |
| `research_20260604_tflow_fulfill.md` | [experiments/tflow_fulfill_20260604.md](../../experiments/tflow_fulfill_20260604.md) | Pruned TFLOW fulfill-B methodology note. |

## Rule

When adding a new benchmark artifact, keep the raw file where the runner places
it if it is already tracked, then add or update a maintained page under
`wiki/experiments/` and append [log.md](../../log.md).
