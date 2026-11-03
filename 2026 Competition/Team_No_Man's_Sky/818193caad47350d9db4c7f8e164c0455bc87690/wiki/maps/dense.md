# Map Family: Dense Maze / Room / Random

## Current Evidence

- Evidence: [planner_mode_matrix_report.md](../../solution/readme/tooling/planner_mode_matrix_report.md)
  (consolidates pruned root `TESTING_REPORT.md` + `ALL_ALGOS_RESULTS.md`),
  `loop_ideas/CAPSTONE_ablation.md` (pruned, in git history)

Dense maps include maze-A/B, room-A/B, and rand-A/B/C/D.

## Planner Matrix

Mode matrix highlights:

- `EPIBTX STEP = 32832`
- `EPIBTX SYNC_STEP = 34103`
- `MSEPIBTX STEP = 33085`
- `EPIBT27 SYNC_STEP = 37960` after fixing EPIBT18-33 SYNC_STEP dispatch

Interpretation: dense is sensitive to planner variant and mode. Current
`EPIBTX + STEP` is not the raw max in the historical matrix.

## Capstone Ablation

The dense SYNC capstone reported:

- compression only: `+4.0%`
- exponent only: `+1.4%`
- combined current: `+4.7%`

Per-map current vs original: room-A `+6.6%`, rand-C `+6.0%`, rand-A `+3.8%`,
room-B `+0.8%`, maze-B `0%`, maze-A `-4.4%` small absolute.

## Next Check

When changing dense behavior, use multi-run medians and separate maze/room/rand
because one family can hide another's regression.
