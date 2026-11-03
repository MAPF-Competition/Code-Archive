# game_orz — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A6/A8/A9/A10,
> and `docs/lorr/runs/per_map_analysis.md`.

## Receipt construction

`extract_pipeline_endpoints` for orz — **AgentToTaskHotspot with zone-aware refinement**:

1. **Chokepoint detection** (preprocessing): scan free cells; flag any cell whose 4-neighbour-degree is 1 or 2 *and* whose 8-cell-neighbourhood has ≥ 6 obstacle cells as a chokepoint candidate. Cluster contiguous chokepoint cells into chokepoint segments.
2. **Zone decomposition:** flood-fill through free cells with chokepoints as virtual walls. Connected components are zones. Expect ~20–60 zones on orz900d.
3. **E_set:** unique agent-start cells.
4. **S_set:** top-K most-frequent first-errand cells. K = **64**.
5. **Pipeline construction:** vertex-disjoint Edmonds-Karp paths preferring intra-zone movement and minimizing chokepoint transits.

Expected output: ~64 pipelines, average length ~150 cells, makespan_bound ≈ 500.

## Scheduler bias

**Bias weight: medium.** orz already scores 0.776; over-aggressive bias risks regression. Strategy:

- Robot in zone Z, task pickup in zone Z: **strong prefer** (multiplier 5×).
- Robot in zone Z, pickup in adjacent zone (1 chokepoint): **prefer** (2×).
- ≥ 2 chokepoints away: default greedy (1×).

## Planner intervention (audit A9)

**High priority.** orz has many small chokepoints — chokepoint-aware path planning has high impact. Strategy:

- Stagger chokepoint arrival times across the team via reservation table.
- For routes that have multiple zone-crossing options, prefer the path through the **lowest-saturation chokepoint** at the planner's projected arrival tick.

Reservation table populated from receipt's pipeline assignments at preprocessing.

## Executor intervention (audit A10)

**Medium priority.** Chokepoint head-ons are the main collision pattern. Geometric-bubble preempt at chokepoint approach:

- If two agents are within 3 cells of a chokepoint with overlapping bubbles in the next tick, STOP the agent farther from its goal.
- Prefer letting the robot moving toward a less-saturated zone proceed.

## Preprocessing budget allocation

**~5 minutes** of the 30-min budget:

| Pass | Time | Output |
|---|---|---|
| Chokepoint detection | ~30s | `Vec<Cell>` |
| Zone decomposition (flood fill) | ~30s | zone id per free cell |
| Sparse all-pairs BFS (interesting cells only) | ~120s | distance matrix |
| K-best vertex-disjoint paths (K=8) | ~60s | path families |
| Pipeline extraction + reservation table | ~60s | `pipelines`, `reservations` |

Total: ~5 minutes.

## Tuning constants

```rust
const TOP_K_HOTSPOTS: usize = 64;
const CHOKEPOINT_DEGREE_MAX: u32 = 2;
const CHOKEPOINT_OBSTACLE_NEIGHBOURS_MIN: u32 = 6;
const SCHEDULER_BIAS_SAME_ZONE: f32 = 5.0;
const SCHEDULER_BIAS_ADJ_ZONE: f32 = 2.0;
const PLANNER_CHOKEPOINT_RESERVATION_HORIZON_TICKS: u32 = 30;
const EXECUTOR_CHOKEPOINT_PROXIMITY_CELLS: u32 = 3;
const PREPROCESSING_BUDGET_SEC: u32 = 300;
```

## Expected score lift

Current: orz 0.776 → contribution **0.776**.

| Intervention | orz target | Cumulative |
|---|---:|---:|
| A6 receipt only | 0.82 | +0.04 |
| + zone-aware scheduler | 0.85 | +0.07 |
| + A9 chokepoint-reservation planner | 0.89 | +0.11 |
| + A10 executor | 0.90 | +0.13 |
| + A2.2 substrate solve | 0.93 | +0.15 |

Diminishing returns after A9 — orz is already a strong score, additional gains require fine tuning rather than structural moves.

## Risk

- **Chokepoint detection misses long narrow corridors:** if a "chokepoint" is actually a multi-cell narrow corridor, single-cell detection won't capture it correctly. Use connected-component analysis of detected chokepoint cells to enumerate chokepoint *segments* properly.
- **Zone count uncertainty:** until preprocessing runs on the actual map, we don't know if there are 20 zones or 60. Validate during first preprocessing run, log to `docs/lorr/runs/orz_zones.md` for next-session reference.
- **Hidden orz fixture may use different `orz900d` variant:** other Dragon Age maps exist. Pipeline extraction is map-bound.
