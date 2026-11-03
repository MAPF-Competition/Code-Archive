# Archive Synthesis: Warehouse Consensus Review

## Raw Source

- `REVIEW_warehouse_consensus.md`

## Status

Historical but detailed warehouse review. Useful for fulfill-A/B/C hypotheses
and contradictions.

## Key Claims

- A prior `op_weight_lambda` rollback explanation was corrected: the cited
  hotfix changed test flags, not lambda.
- fulfill-B cap was framed as structural plus tuning, not purely structural.
- depth `5` was not treated as proven for the May flagship; depth/cost semantics
  needed careful validation.
- Per-tick MSEPIBTX was considered plausible but not guaranteed to combine with
  parallel LNS.
- GG enablement and lambda tuning had contradictory evidence and needed sweeps.

## Current Caveats

Written around `PMSEPIBTX_LNS`; current code default is `EPIBTX + STEP`.

## Maintained Links

- [maps/warehouse.md](../maps/warehouse.md)
- [planner/traffic_flow.md](../planner/traffic_flow.md)
- [archive/fulfill_b_cap.md](fulfill_b_cap.md)
- [archive/per_tick_msepibtx_plan.md](per_tick_msepibtx_plan.md)

## Next Check

Use paired fulfill-B runs and keep GG/scheduler/planner factors separated.
