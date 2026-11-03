# Planner: Traffic Flow

## Current Status

- Status: paused / inconclusive for current EPIBTX fulfill workflow
- Evidence: `research_20260604_tflow_fulfill.md` pruned source,
  `solution/research/_archive/tfog_deep_dive.md`,
  `solution/research/_archive/REVIEW_gg_tfog.md`,
  [solution/readme/planners/epibtx/trafficflow_guide.md](../../solution/readme/planners/epibtx/trafficflow_guide.md)

The June 4 fulfill-B screen did not prove a TFLOW win. Baseline replicas ranged
from `38341` to `43723`, a spread larger than the expected `3%..5%` TFLOW
effect. Variants with mode 4 and lambda `1..3` landed inside baseline noise.

## Why It Matters

TFLOW competes with LNS and STEP timing for the same wall-clock budget. On
fulfill-B the tested run took about `33` minutes per cell at `20000` ticks, so
naive multi-run sweeps are expensive and noisy.

## Current Methodology Rule

Do not call TFLOW submission-ready from older v5 handoff claims alone. Use one
of these lower-noise setups first:

- paired baseline/variant ordering;
- plain EPIBTX without LNS for screening;
- shorter `10000` tick screens before `20000` tick validation.

## Important Env Surface

Evidence source lists these knobs:

- `LORR_EPIBTX_TFLOW_GUIDE`
- `LORR_EPIBTX_TFLOW_GUIDE_MODE`
- `LORR_EPIBTX_TFLOW_GUIDE_LAMBDA`
- `LORR_MSEPIBTX_TFLOW_PREFIX`
- `LORR_MSEPIBTX_TFLOW_RECOMPUTE_EVERY`
- `LORR_MSEPIBTX_TFLOW_DEADLINE_MS`
- `LORR_MSEPIBTX_TFLOW_CONGESTION_WEIGHT`
- `LORR_MSEPIBTX_TFLOW_EDGE_CONGESTION_WEIGHT`

## Next Check

Run a paired plain-EPIBTX screen on fulfill-B with baseline/variant
interleaving. Only promote winners to LNS + STEP validation.
