# World substrate Phase 1 — observe-only tracker A/B (dense) — 2026-07-16

Raw CSV archive for Task 59 Phase 1 (branch `combined-1/world-per-tick-substrate`).

## Command
```
./scripts/run_remote.sh --scenario dense --env-sweep LORR_WORLD_OBSERVE=0,1 --parallel 16 --threads 1 --steps 10000 --build-jobs 32
```

## Config
Flagship kDefaults: planner PEPIBTX_LNS (STEP), scheduler TOPK_HUNGARIAN_GREEDY (BACKGROUND),
executor PRIORITY_TPG, guidance ENABLE + PriorityField PROGRAM. Axis = `LORR_WORLD_OBSERVE=0,1`
(new Phase-1 observe-only World substrate, default-off). dense = 50 scenarios × {off,on} = 100 cells.
10k ticks, real delay, p16×t1. Build clean 31.5s.

## Date
2026-07-16

## Verdict
Observe-only World substrate validated, default-off (byte-identical flagship). 0 crashes across
100 cells; Σ finished OFF vs ON flat (+0.31%, within dense noise); detection matches harness ground
truth (done_total vs numTaskFinished residual mean 0.017%, event-join (task_id,seq) 99.99–100%, FP≈0).

## Contents
- `benchmark_results.csv` — per-cell finished / throughput / timings for all 100 cells (header + 100 rows).
- 100 `out_*.json` NOT copied (too large).

## See also
- `solution/loop_ideas/world/phase1_test_results.md` — full test analysis.
- `solution/loop_ideas/world/phase1_results.md` — orchestrator verdict.
