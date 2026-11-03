# Experiment: Planner Mode Matrix

## Source

- [planner_mode_matrix_report.md](../../solution/readme/tooling/planner_mode_matrix_report.md) — consolidates the pruned root `TESTING_REPORT.md` + `ALL_ALGOS_RESULTS.md` (moved 2026-06-22)

## Setup

- Metric: sum of finished tasks.
- Remote benchmark via `scripts/run_remote.sh`.
- `GG ENABLE`, depth `3`, delay enabled.
- Modes: `DEFAULT`, `STEP`, `SYNC_STEP`, `TICK`.

## Main Results

| Family | Best |
|---|---:|
| simple-1..8 | `EPIBTX TICK = 1017` |
| tunnel-2..24 | `EPIBTX SYNC_STEP = 4378` |
| dense maze/room/rand | `EPIBT27 SYNC_STEP = 37960` |

## Finding

Planner mode is family-dependent. Current `EPIBTX STEP` should be treated as a
pragmatic default, not as a universal best from this matrix.

## Follow-Up

If changing defaults, rerun the relevant family matrix with current code and
current scheduler/guidance/executor settings.
