# Remaining run plan (serial — one build dir)

## Task A (branch planning-5, NO code change)
- [x] A1 EPIBTX small STEP d3,4,5,6 ×2 — DONE (d4 best)
- [~] A2a EPIBTX_LNS small STEP d3,4,5,6 — RUNNING (b9ruk5676, ~30min budget-bound)
- [ ] A2b EPIBTX_LNS small SYNC_STEP d3,4,5,6 — fast (~8min), recommended LNS small-map mode + cross-validate
      `PULL_JSON=0 ./scripts/run_remote.sh --scenarios simple tunel dense --planners EPIBTX_LNS --threads 1 --parallel 64 --build-jobs 64 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4,5,6 --env-sweep LORR_PLANNER_MODE=SYNC_STEP`
- [ ] A3 EPIBTX fulfill STEP d3,4,5 (p4×t16)
      `PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners EPIBTX --threads 16 --parallel 4 --build-jobs 64 --steps 10000 --env-sweep LORR_EPIBT_DEPTH=3,4,5`
- [SKIP] A4 EPIBTX_LNS fulfill — 2026-06-25 matrix УЖЕ имеет LNS fulfill d3/d4 (d4 НЕ окупается:
      A −12.5%, B ≈d3). d5 предсказуемо хуже (LNS budget-bound, глубже=меньше свипов=хуже). Цитирую
      матрицу + экстраполяцию вместо ~35-мин прогона → приоритет на Task B (не начат). Если останется
      время после Task B — догнать.
- [ ] Write research md, update BENCHMARK_BASELINES.md + readme/planners/results.md, commit, PR planning-5.

## Task B (branch planning-6, ADD single_pass flag)
Edits: config.hpp (field after solve_passes:737 + init after :1746 `.single_pass=false,`);
config.cpp (env after :335 + LOG :549); planner_dispatch.cpp:804 (single_pass→max_passes=1, bypass floor).
- [ ] build-smoke + B1 EPIBTX single_pass small STEP ×2  `--planners EPIBTX --env-sweep LORR_EPIBTX_SINGLE_PASS=0,1` (fast, not budget-bound)
- [ ] B2 EPIBTX_LNS double_base small SYNC ×2  `--planners EPIBTX_LNS --env-sweep LORR_LNS_DOUBLE_BASE=0,1 --env-sweep LORR_PLANNER_MODE=SYNC_STEP` (fast; baseline-pass effect clearer in SYNC)
- [ ] B3 fulfill: EPIBTX single_pass + LNS double_base STEP (p4×t16) — fulfill ships STEP
- [ ] Write Task B section, baselines + results.md, commit, PR planning-6.

## Noise protocol
small-map within-run depth deltas + EPIBTX measured 0.04% dense between-run anchor + cross-mode (STEP vs SYNC)
consistency. fulfill 1-run (~1-3% noise, noted). No 3-run median.
