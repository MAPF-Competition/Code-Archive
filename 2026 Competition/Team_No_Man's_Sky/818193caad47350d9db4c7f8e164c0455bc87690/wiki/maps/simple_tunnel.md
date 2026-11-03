# Map Families: Simple And Tunnel

## Current Evidence

- Evidence: [planner_mode_matrix_report.md](../../solution/readme/tooling/planner_mode_matrix_report.md)
  (consolidates pruned root `TESTING_REPORT.md` + `ALL_ALGOS_RESULTS.md`),
  `loop_ideas/CAPSTONE_ablation.md` (pruned, in git history)

## Mode Matrix Highlights

Simple:

- best in matrix: `EPIBTX TICK = 1017`
- `EPIBTX SYNC_STEP = 997`
- `EPIBTX STEP = 778`

Tunnel:

- best in matrix: `EPIBTX SYNC_STEP = 4378`
- `EPIBTX TICK = 3823`
- `EPIBTX STEP = 3656`

## Capstone

The capstone says tunnel improved around `+1.5%` from exponent changes, while
simple was roughly flat at `-0.5%`, likely noise.

## Next Check

Do not infer simple/tunnel behavior from dense-only results. Keep separate
validation when changing mode, reservation model, or robot power scoring.
