# Archive Synthesis: bos And rand-A Analysis

## Raw Source

- `bos_randa_analysis.md`

## Status

Historical map-specific gap analysis for bos and rand-A.

## Key Claims

- bos regressions were tied to moving away from older DEFAULT-planner +
  TOPK/GREEDY scheduler stacks.
- `set_city()` / generic snake-style guidance was suspected to mismatch Boston
  topology.
- rand-A regression was tied to planner-stack changes under tight budget and
  high density.
- `PRIORITY_TPG_RANDOM_TIE` was identified as a plausible, not-yet-proven
  experiment for dense random pile-ups.

## Current Caveats

The document discusses submission history and leaderboard gaps from May. Do not
use it as current score truth without new evidence.

## Maintained Links

- [scheduler/assignment.md](../scheduler/assignment.md)
- [executor/dispatch.md](../executor/dispatch.md)
- [planner/guidance_graph.md](../planner/guidance_graph.md)

## Next Check

Reproduce current bos/rand-A baseline with remote paired runs before reviving
the map-specific hypotheses.
