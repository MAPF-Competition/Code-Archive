# Archive Synthesis: GG + TFOG Review

## Raw Source

- `REVIEW_gg_tfog.md`

## Status

Historical consensus review from May 2026. Use it for GG/TFOG transfer ideas,
but recheck current code and benchmark context before changing defaults.

## Key Claims

- Dedicated GG coverage was missing or weak for iron, bos, and rand-A in the
  reviewed code.
- TFOG_PIBT used shared HM rather than a separate heavy preprocessing stack.
- The reviewed EPIBT paper evidence favored depth `3` as a common default, not
  depth `5` everywhere.
- Manual highway/GG quality was treated as a floor; optimized GGO/MGGO as a
  higher-ceiling direction.
- Visit-frequency feedback was called out as an underused GG improvement loop.

## Current Caveats

The review was written for a May flagship context. Current code default is
`EPIBTX + STEP`, so any transfer into the current planner must be revalidated.

## Maintained Links

- [planner/guidance_graph.md](../planner/guidance_graph.md)
- [planner/traffic_flow.md](../planner/traffic_flow.md)
- [maps/iron.md](../maps/iron.md)

## Next Check

Audit current `GraphGuidance` coverage and current TFLOW/TFOG dispatch before
running a GG or TFLOW experiment.
