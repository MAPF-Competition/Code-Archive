# Archive Synthesis: TFOG Deep Dive

## Raw Source

- `tfog_deep_dive.md`

## Status

Historical TFOG architecture source. Useful for traffic-flow transfer ideas.

## Key Claims

- TFOG_PIBT was described as a Guided-PIBT/Causal-PIBT-style planner with
  traffic-flow A* and Frank-Wolfe-like guide refresh.
- Its low per-tick reservation footprint was contrasted with MSEPIBTX-style
  multi-step reservation tables.
- TFOG_EPIBTX-style priority/deviation boost was presented as the directly
  portable part.

## Current Caveats

Later TFLOW fulfill-B evidence was inconclusive. Treat TFOG transfer ideas as
hypotheses until paired screens show signal.

## Maintained Links

- [planner/traffic_flow.md](../planner/traffic_flow.md)
- [experiments/tflow_fulfill_20260604.md](../experiments/tflow_fulfill_20260604.md)
- [archive/review_gg_tfog.md](review_gg_tfog.md)

## Next Check

Screen TFLOW/TFOG transfer on a lower-noise setup before using warehouse
LNS/STEP validation time.
