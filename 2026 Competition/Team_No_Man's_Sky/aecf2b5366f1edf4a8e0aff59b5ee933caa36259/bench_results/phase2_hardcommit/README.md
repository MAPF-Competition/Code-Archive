# World substrate Phase 2 — continuous hard-commit idx-correction A/B — 2026-07-16

Raw CSV/log archive for Task 59 Phase 2 (branch `combined-1/world-per-tick-substrate`).
Flag `scheduler.continuous_hard_commit` / `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT`, default-off.

## Commands
```
# COMMAND 1 (primary — warehouse)
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 \
    --parallel 2 --threads 16 --steps 10000 --build-jobs 32

# COMMAND 2 (regression — small maps), run AFTER command 1 fully finished
./scripts/run_remote.sh --scenario dense \
    --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 \
    --parallel 16 --threads 1 --steps 10000 --build-jobs 32
```
Serial: command 1 ran to full completion (build+run+pull) before command 2 launched (shared remote
build dir; never overlapped).

## Config
Flagship kDefaults: planner PEPIBTX_LNS (STEP), scheduler TOPK_HUNGARIAN_GREEDY (BACKGROUND),
executor PRIORITY_TPG, guidance ENABLE + PriorityField PROGRAM. Axis =
`LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1` (default-off; ON auto-forces `world.observe=true`).
fulfill = fulfill-A/B × {off,on}, p2×t16; dense = 50 scenarios × {off,on} = 100 cells, p16×t1.
10k ticks, real delay. No planner/scheduler overrides.

## Date
2026-07-16

## Verdict — WALL (negative result), flag kept default-off
fulfill-A +0.513% (22412→22527), fulfill-B −0.139% (36612→36561) — mixed sign, both < 0.6%, deep
inside fulfill 1-run noise (~1-3%), far below the ≥2% KEEP threshold. dense within noise (clean
aggregate ex 2 bimodal tunnel outliers = −0.247%). `metrics.scheduler.reassign.*` counters OFF≈ON
(near-no-op). Root cause (code-verified): the unmodifiable harness `validate_task_assignment`
(`src/TaskManager.cpp:46-50`) already force-pins idx>0 agents on the live idx, so the committed-schedule
correction is redundant; only a second-order worker-solve residual was testable, and it is within noise.
Flag kept default-off (byte-identical flagship) as a reversible instrument.

## Contents
- `benchmark_results_fulfill-A.csv`, `benchmark_results_fulfill-B.csv` — per-scenario fulfill A/B cells.
- `fulfill_benchmark_results.csv` (+ `fulfill_extract.txt`) — combined fulfill run scalars
  (numTaskFinished, reassign.*, world.hard_commit_total).
- `dense_benchmark_results.csv` (100 rows) + `dense_extract.txt` — dense regression run.
- `phase2_run_cmd1.log`, `phase2_run_cmd2.log` — full run logs (cmd1 = fulfill, cmd2 = dense).
- per-cell `out_*.json` NOT copied (fulfill dumps wiped by cmd2 rsync --delete; scalars preserved in extracts).

## See also
- `solution/loop_ideas/world/phase2_results.md` — orchestrator verdict.
- `solution/loop_ideas/world/phase2_test_results.md` — full test analysis.
- `solution/loop_ideas/world/analyze_phase2.py` — analyzer (`fulfill` / `dense` modes).
