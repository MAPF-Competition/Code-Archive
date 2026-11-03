# Planner: Heuristic Matrix

## Historical Critical Claim

- Status: historical but still important
- Evidence: `solution/research/MASTER_RESEARCH.md`,
  `solution/research/heuristic_matrix_deep.md`,
  `solution/research/_archive/heuristic_matrix_deep.md`,
  [solution/readme/guidance/heuristic_matrix.md](../../solution/readme/guidance/heuristic_matrix.md),
  [solution/readme/guidance/heuristic_matrix_benchmark.md](../../solution/readme/guidance/heuristic_matrix_benchmark.md)

The May synthesis identified the iron failure as a heuristic-matrix issue on a
multi-component map: ALT landmarks were selected inside a small component and
gave bad or zero signal for most pairs.

## Current Use

The current default planner is EPIBTX, not the old PMSEPIBTX stack, but HM still
feeds planner/scheduler decisions. Treat May HM findings as root-cause evidence
when debugging iron or disconnected maps.

## Stale Risk

The May documents mention specific submission numbers and old default planners.
Use the root cause, not the old "current flagship" labels.

## Next Check

Before implementing any HM fix, re-open current
`solution/src/environment/heuristic_matrix.*` and verify the current landmark,
fallback, and unreachable behavior by code.
