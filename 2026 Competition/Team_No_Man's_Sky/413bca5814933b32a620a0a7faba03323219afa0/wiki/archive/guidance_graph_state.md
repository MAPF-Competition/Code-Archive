# Archive Synthesis: Guidance Graph State

## Raw Source

- `guidance_graph_state.md`

## Status

Historical GG architecture and roadmap source.

## Key Claims

- The source documented GG storage, weight semantics, `.txt` overrides, and
  map-specific `set_*` functions.
- Missing/weak dedicated overrides were identified for several maps.
- Visit-frequency feedback and MGGO-like one-way structures were highlighted as
  promising directions.

## Current Caveats

Recheck current GG loader/generator behavior before acting; `.txt` coverage and
dead-code status may have changed.

## Maintained Links

- [planner/guidance_graph.md](../planner/guidance_graph.md)
- [archive/review_gg_tfog.md](review_gg_tfog.md)

## Next Check

Audit current `solution/guidance_graphs/` and `GraphGuidance` constructor
dispatch.
