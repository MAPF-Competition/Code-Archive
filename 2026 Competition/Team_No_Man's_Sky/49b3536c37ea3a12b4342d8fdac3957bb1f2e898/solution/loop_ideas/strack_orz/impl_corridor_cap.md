# Corridor-capacity route-load admission (LORR_SCHEDULER_CORRIDOR_CAP)

Default-off scheduler lever for the TOPK Hungarian scheduler. On sparse
single-lane maps (orz) the fleet-throttle keeps `ceil(ANF·N)` agents active;
`spread_active_zone` disperses them by SOURCE zone, but agents from different
source zones still funnel through the same trunk corridor → gridlock. This lever
balances the per-corridor route-load at the SAME throttle quota: when picking
WHICH newcomers fill the quota, it refuses to activate a newcomer whose proxy
route would push any single-lane corridor segment past a capacity.

## Env flag / semantics
- `LORR_SCHEDULER_CORRIDOR_CAP` (uint32, default `0` = OFF, byte-identical).
- Value = per-corridor-segment capacity: max active agents whose proxy route
  crosses that segment.
- Only has effect when the throttle quota is active (`active_nearest_fraction <
  1.0` so `allowed_newcomers < newcomers.size()`). With ANF=1.0 the whole
  throttle block is skipped → no-op regardless of cap.
- Precedence over `spread_active_zone`: if both are set, the corridor branch
  runs (spread is `else if`). Chosen over composing because it is the simpler
  correct option and the two are alternative newcomer-selection policies.

## Files changed
- `solution/src/utils/config.hpp`
  - `SchedulerConfig::corridor_cap` field (`:1911`, doc `:1897-1910`).
  - `kDefaults` `.corridor_cap = 0u` (`:3533`, between `.spread_capacity` and
    `.strack_profile` — designated-init order matches struct).
- `solution/src/utils/config.cpp:570` — env parse
  `LORR_SCHEDULER_CORRIDOR_CAP` via `parse_nonneg_uint_env`.
- `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.hpp`
  - members `corridor_cap`, `corridor_seg_`, `corridor_seg_count_`,
    `corridor_seg_built_`, `corridor_seg_load_` (`:124-128`).
  - method decls `build_corridor_segments()`, `collect_route_segments()`
    (`:210-211`).
- `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`
  - `#include <environment/map_topology.hpp>` (`:9`).
  - config copy `corridor_cap = get_config().scheduler.corridor_cap;` in
    `update()` (`:427`).
  - `build_corridor_segments()` (`:724`), `collect_route_segments()` (`:791`).
  - third admission branch in `apply_active_nearest_throttle()` (`:941-987`),
    per-branch parked count (`:940`, `:1097`).
- `src/motion_metrics.cpp:629` — `j["corridor_cap"]` in
  `scheduler_config_json()` → shows as a CSV config column.

## Corridor labeling (static, cached)
`build_corridor_segments()` (built once, guarded by `corridor_seg_built_`,
called lazily from the admission branch):
1. `topology::bridge_edges(map)` → per-cell uint8 bitmask (bit0 = EAST edge is a
   bridge, bit1 = SOUTH edge is a bridge; cells 1-based, size `map.get_size()`).
2. Union-find over cells: for each cell, `bit0` unites `cell↔cell+1`, `bit1`
   unites `cell↔cell+cols`; both endpoints marked incident. Path-halving find.
3. Compress incident cells' DSU roots to dense segment ids `[0,
   corridor_seg_count_)`. Non-corridor cells → `-1`.

A "corridor segment" = a connected component of the bridge-EDGE subgraph. Two
bridge cells share a segment iff connected by a bridge edge. O(V·α + E),
preprocess-only.

## Proxy route per newcomer
`collect_route_segments(robot, out)`: HM-gradient walk (same pattern as
`stamp_route_zones`) from `robots[robot].pos.get_pos()` to
`task_target[dp[robot][0].second]` (nearest task target). Each step goes to the
neighbor minimizing `hm_from_cell(cell, target)` (wall-respecting; walls have no
graph node → dist = UINT32_MAX), bounded by `kCorridorRouteStepCap = 512`. Along
the walk it collects the set of DISTINCT `corridor_seg_[cell] >= 0` crossed
(linear-scan dedup — a route crosses only a handful of segments). Empty `dp` /
cell 0 / no target → empty set (route crosses no corridor → freely admissible,
matches "no task").

## Admission algorithm (same quota, no extra throttle)
Inside `apply_active_nearest_throttle()`, when `allowed_newcomers <
newcomers.size()` and `corridor_cap > 0`:
1. Sort `newcomers` ascending by `(nearest_cost, robot)`.
2. Reset `corridor_seg_load_` (per-segment active route count) to 0.
3. Walk newcomers in that order. For each:
   - if `admitted >= allowed_newcomers` → park (`active_eligible_[r]=0`);
   - else compute its route segment set; if EVERY segment has
     `seg_load[seg] < corridor_cap` → ADMIT (keep active), `seg_load[seg]++` for
     each; else → park.
4. `parked_newcomers = newcomers.size() - admitted`; set
   `topk_.throttle_parked`. Parked newcomers are filtered out of `free_robots`
   by the existing post-loop code (unchanged). Owners / lookahead handling
   untouched.

The quota (`allowed_newcomers = ceil(ANF·N) − kept_active`) is NOT reduced; the
cap only rebalances WHICH newcomers fill it. If corridors saturate before the
quota is filled, the remainder are parked (that is the intended admission
control — the active count can end up below the quota when all remaining
newcomers are corridor-blocked).

## Complexity / cost
- Labeling: one-time O(V·α + E) (bridge Tarjan + union-find).
- Per tick (flag on): `sort(newcomers)` O(M log M) + per newcomer a bounded
  walk ≤ 512 steps × 4 `hm_from_cell` (each 4 O(1) HM lookups). ~M·512·16 O(1)
  lookups worst case; only when `corridor_cap>0` AND quota active.
- Off (`corridor_cap==0`): branch never entered, labeling never built → zero
  cost, byte-identical.

## Correctness / edge cases handled
- `corridor_cap==0` → new branch skipped entirely; behavior identical to today's
  spread/nearest path (byte-identical).
- `corridor_cap>0` but ANF=1.0 → throttle block never triggers → no-op, nothing
  built.
- No bridges on map (`corridor_seg_count_==0`): every route set empty → branch
  degenerates to pure nearest-cost admission (equivalent to the `nth_element`
  path) — a graceful fallback, not a bug.
- Empty `dp[r]`, cell 0, empty target, `allowed_newcomers==0`, empty
  `newcomers`: all guarded (empty set → admissible; `allowed_newcomers==0` →
  every newcomer parked). All vector indexing bounds-checked
  (`seg>=0 && seg<seg_load.size()`, `robot < dp.size()`, `target_task <
  task_target.size()`, `cell < corridor_seg_.size()`).

## Assumptions / risks
- Step cap 512: on very long orz trunk corridors a route may truncate before
  reaching the target → far segments missed. Soft degradation (fewer segments
  counted), not incorrect. Tune the constant if orz corridors run longer.
- Proxy route uses only the NEAREST task (`dp[r][0]`), not the assignment the
  Hungarian ultimately picks — a proxy, as specified. Route-load is approximate.
- Precedence (not composition) with `spread_active_zone`: when both are set,
  spread ordering is ignored. Composition (spread ordering, then corridor
  admission) is a future option if the two want to stack.

## A/B test (env-sweep)
Flag is default-off, so the flagship is untouched. To A/B on orz, keep the
throttle quota active and sweep the cap (spread off to isolate the lever):
```
LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.4 \
LORR_SCHEDULER_SPREAD_ACTIVE_ZONE=0 \
LORR_SCHEDULER_CORRIDOR_CAP={0,1,2,3,4}
```
`CORRIDOR_CAP=0` is the baseline (nearest-cost admission at ANF=0.4). Compare
`numTaskFinished` on orz vs that baseline; `corridor_cap` is emitted as a CSV
config column for tracking. Runs go through `scripts/run_remote.sh` (orz serial,
p1×t16) — not built/run here.
