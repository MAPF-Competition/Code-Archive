# Experiment: EPIBTX_TICK Handoff

## Source

- `prompt_next_session.md`, pruned from the current tree
- Source note mentions saved CSV files named
  `benchmark_results_tick_run1.csv`, `benchmark_results_tick_run2.csv`, and
  `benchmark_results_tick_micro_run1.csv`, but those files were not present in
  the current tree during the `2026-06-07` wiki refresh.

## Reported Setup

The handoff says `EPIBTX_TICK` and `EPIBTX_TICK_MICRO` were implemented around
HEAD `7ad2a95`.

## Reported Results

| Comparison | Result |
|---|---:|
| `EPIBTX_TICK` vs `EPIBTX`, standalone | `+12.67% / +15.90%` |
| `EPIBTX_TICK` vs `EPIBTX`, micro per-tick | `+2.62% / -1.44%` |
| `EPIBTX_TICK_MICRO` vs `EPIBTX_MICRO` | `-3.13%` |

## Finding

Per-tick reservation seems to help standalone train-following, especially on
rand maps, but inheritance/micro integration regressed. The handoff's "current
submission default = EPIBTX_MICRO" is stale relative to current `config.hpp`.

## Next Check

Run fresh paired remote benchmarks before enabling any TICK variant by default,
and keep the resulting CSV/log artifacts linked from
[sources/bench/README.md](../sources/bench/README.md).
