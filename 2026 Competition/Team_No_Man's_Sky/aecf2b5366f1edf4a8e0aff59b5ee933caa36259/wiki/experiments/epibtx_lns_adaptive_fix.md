# Experiment: EPIBTX_LNS Adaptive STEP Fix

## Sources

- `bench_results/epibtx_lns_fix_results.md` was referenced during ingest but
  is not present in the current tree.
- [bench_results/epibtx_lns_fix_offvson.csv](../../bench_results/epibtx_lns_fix_offvson.csv)
- [bench_results/server_bench_epibtx_lns.csv](../../bench_results/server_bench_epibtx_lns.csv)
- [bench_results/server_bench_pepibtx_lns.csv](../../bench_results/server_bench_pepibtx_lns.csv)
- [bench_results/server_bench_pepibtx_lns_r2.csv](../../bench_results/server_bench_pepibtx_lns_r2.csv)
- [bench_results/server_bench_r2.csv](../../bench_results/server_bench_r2.csv)
- [bench_results/server_bench_r3.csv](../../bench_results/server_bench_r3.csv)
- [bench_results/server_bench_r7.csv](../../bench_results/server_bench_r7.csv)

## Setup

The ingested source report says this was run on `2026-06-01/02` with `EPIBTX(3)`,
`PlannerMode::STEP`, `GREEDY`, `GG ENABLE`, `PRIORITY_TPG`, combined mode,
delay enabled, and `10000` ticks. Simple/tunnel used `--plan-budget-ms 1000`;
dense used per-scenario budgets.

The A/B was:

- off: plain EPIBTX in STEP, `LORR_ASYNC_STEP_LNS=0`;
- on: EPIBTX_LNS plus adaptive worker-budget fix,
  `LORR_ASYNC_STEP_LNS=1`.

## CSV-Backed Summary

| Family | Off | On | Delta |
|---|---:|---:|---:|
| dense | `34553` | `38801` | `+12.3%` |
| simple | `814` | `961` | `+18.1%` |
| tunnel | `3903` | `4718` | `+20.9%` |

The CSV also records fulfill rows:

| Scenario | Off | On | Delta |
|---|---:|---:|---:|
| fulfill-A | `11544` | `11482` | `-0.5%` |
| fulfill-B | `19536` | `23786` | `+21.8%` |

## Finding

The adaptive worker-budget fix removed the historical STEP-LNS collapse on
sparse/short-boundary maps and made the LNS-on path positive across dense,
simple, and tunnel in this report. Room-A/B remained weak inside dense, so the
family total hides per-map regressions.

## Current Caution

This page records source evidence, not a default-switch decision. Before using
the result today, re-open `solution/src/utils/config.hpp` and verify whether
the relevant `LORR_ASYNC_STEP_LNS` path is active by default. Then rerun paired
remote benchmarks if defaults changed.
