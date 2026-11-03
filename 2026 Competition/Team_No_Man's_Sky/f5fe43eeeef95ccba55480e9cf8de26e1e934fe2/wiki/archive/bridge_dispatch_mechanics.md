# Archive Synthesis: Bridge Dispatch Mechanics

## Raw Source

- `bridge_dispatch_mechanics.md`

## Status

Historical architecture source for bridge/config dispatch. Useful, but exact
line references must be refreshed against current code.

## Key Claims

- Runtime planner/scheduler/executor selection flows through bridge helpers and
  the resolved config.
- Config is resolved once from `kDefaults` plus `LORR_*` env overrides.
- Some map-type-specific infrastructure exists for HM/GG initialization, but it
  differs from map-type-specific planner dispatch.
- Iron-fix paths were separated into fallback, HM tweak, flagship swap, and
  adaptive-thread options.

## Current Caveats

Bridge code can change quickly. Treat this as a reading map, not an API
guarantee.

## Maintained Links

- [current_state.md](../current_state.md)
- [planner/heuristic_matrix.md](../planner/heuristic_matrix.md)
- [archive/review_iron_consensus.md](review_iron_consensus.md)

## Next Check

Before touching bridge dispatch, inspect current `shared_env_bridge.cpp` and
`config.cpp` directly.
