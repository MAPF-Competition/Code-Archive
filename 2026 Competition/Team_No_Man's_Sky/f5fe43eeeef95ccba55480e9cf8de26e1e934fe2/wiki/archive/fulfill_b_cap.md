# Archive Synthesis: fulfill-B Cap

## Raw Source

- `fulfill_b_cap.md`

## Status

Historical deep dive into fulfill-B throughput limits. Useful, but later
warehouse consensus challenged parts of it.

## Key Claims

- fulfill-B cap was attributed to reservation structure, GG softness, short
  horizon, scheduler limits, and stuck behavior.
- Per-tick reservation was proposed as a key path to recover train-following.
- Harder one-way / SCC-like guidance was proposed as a structural improvement.

## Current Caveats

The consensus review says the cap was not purely structural and that DEFAULT
planner evidence complicated the story. Read this source together with
[review_warehouse_consensus.md](review_warehouse_consensus.md).

## Maintained Links

- [maps/warehouse.md](../maps/warehouse.md)
- [planner/traffic_flow.md](../planner/traffic_flow.md)
- [archive/per_tick_msepibtx_plan.md](per_tick_msepibtx_plan.md)

## Next Check

Use paired warehouse runs that isolate planner, scheduler, GG, and executor
factors.
