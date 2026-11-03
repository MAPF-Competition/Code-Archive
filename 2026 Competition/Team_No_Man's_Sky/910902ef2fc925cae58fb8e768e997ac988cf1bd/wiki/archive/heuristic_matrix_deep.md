# Archive Synthesis: Heuristic Matrix Deep Dive

## Raw Source

- `heuristic_matrix_deep.md`

## Status

Historical HM internals source and iron-failure evidence.

## Key Claims

- Multi-component iron topology interacted badly with ALT landmark selection.
- The env parser for forcing ALT landmarks to zero was identified as a practical
  issue in the reviewed code.
- Fallback/unreachable handling needed to be explicit to avoid bogus distances.

## Current Caveats

Current HM code must be inspected before relying on exact parser or fallback
behavior.

## Maintained Links

- [planner/heuristic_matrix.md](../planner/heuristic_matrix.md)
- [maps/iron.md](../maps/iron.md)
- [archive/review_iron_consensus.md](review_iron_consensus.md)

## Next Check

Verify current `init_hm`, `pick_landmarks`, and `get()` behavior by code.
