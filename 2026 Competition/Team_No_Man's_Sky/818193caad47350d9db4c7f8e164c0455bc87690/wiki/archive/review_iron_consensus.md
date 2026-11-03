# Archive Synthesis: Iron Consensus Review

## Raw Source

- `REVIEW_iron_consensus.md`

## Status

Historical but high-value root-cause review. It is one of the strongest sources
for iron/HM failure memory.

## Key Claims

- iron failure was attributed to a multi-component map and ALT landmarks chosen
  inside a small component.
- Broken cross-component HM distances could collapse MSEPIBTX smart-distance
  behavior.
- Preferred fix path was HM-level handling of components/unreachable pairs,
  not per-map planner fallback.
- A parser path for `LORR_HM_ALT_LANDMARKS=0` was identified as a backup route
  for forcing fallback behavior.

## Current Caveats

The exact line numbers and submission references are May-era. Re-open current
`heuristic_matrix.*` before implementing any fix.

## Maintained Links

- [planner/heuristic_matrix.md](../planner/heuristic_matrix.md)
- [maps/iron.md](../maps/iron.md)
- [archive/iron_root_cause.md](iron_root_cause.md)

## Next Check

Verify current landmark selection, unreachable handling, and iron benchmark
status through code plus remote run.
