# room — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A6/A8/A9/A10/A11,
> and `docs/lorr/runs/per_map_analysis.md`.

## Receipt construction

`extract_pipeline_endpoints` for room — **AgentToTaskHotspot with room-aware grouping**:

1. **Doorway enumeration:** during preprocessing, find all 1-cell-wide free passages between rooms. Expected count: **24–32 doorways**.
2. **Room decomposition:** flood-fill from each free cell with doorways treated as walls; 16 connected components = 16 rooms.
3. **E_set:** unique agent-start cells, grouped by their containing room. (For room-A with 2 tasks, this may degenerate; for room-B with 467 tasks it's the active path.)
4. **S_set:** top-K most-frequent first-errand cells. K = **min(64, agents_alive_per_room × num_rooms)** ≈ 64 for room-B.
5. **Pipeline construction:** vertex-disjoint paths via Edmonds-Karp through the room graph; pipelines are *sequences of (room, doorway, room, doorway, ..., room)*.

Expected output: ~30–60 pipelines with each pipeline crossing 1–4 doorways. `makespan_bound ≈ diameter (204)`.

## Scheduler bias (`TaskScheduler.cpp::plan`)

**Bias weight: medium-strong.** Doorway saturation is the main throughput limiter — over-committing pipelines is mostly safe because intra-room movement is unconstrained. So:

- Robot in room R, task pickup in room R: **strong prefer** (multiplier 6×). Same-room pickups never need a doorway.
- Robot in room R, pickup in adjacent room R' (1 doorway away): **prefer** (3×).
- Robot needs ≥ 2 doorway transits: **default** (1×).

Same-room same-room matching is the dominant lever — it should be the first sort key.

## Planner intervention (audit A9)

**Medium priority.** Inside a room the planner has full freedom (the full 64×64 grid is not the issue, only ~16×16 with full mobility). At doorway approaches the planner should:

- Stagger doorway arrival times across the team (so doorway tick-occupancy is single-agent).
- Prefer the path that uses a **less-saturated doorway** if multiple route to the same target room.

This is implementable as a **doorway-tick reservation table** populated by the receipt's pipeline assignments at preprocessing time. `MAPFPlanner::plan` consults the table when emitting paths.

## Executor intervention (audit A10)

**Low-medium priority.** Doorway head-ons are the main collision class. The geometric-bubble predicate (B1) catches them. Strategy:

- Reserve doorway tick-slots per-pipeline at preprocessing.
- At runtime, if two agents are both within 2 cells of a doorway and not both in the reservation window, STOP the one further from the doorway.

The room-A fixture (only 2 tasks) won't exercise this; room-B will.

## Preprocessing budget allocation

**~3 minutes** of the 30-min budget:

| Pass | Time | Output |
|---|---|---|
| Doorway enumeration | < 1s | `Vec<DoorwayDescriptor>` |
| Room decomposition (flood fill) | < 1s | `[u8; 4096]` room id per cell |
| All-pairs BFS distance | ~30s (3,646 free cells) | `[[u16; 3646]]` ≈ 27 MB |
| Per-room K-best disjoint paths (K=8) | ~60s | per-pair path family |
| Pipeline extraction | < 1s | `pipelines: Vec<Vec<Cell>>` |
| Doorway-tick reservation table | ~30s | `HashMap<(DoorwayId, u32), AgentId>` |

Total: ~2 minutes. Plenty of headroom inside 30 min.

## Tuning constants

```rust
const TOP_K_HOTSPOTS: usize = 64;
const SCHEDULER_BIAS_SAME_ROOM: f32 = 6.0;
const SCHEDULER_BIAS_ADJ_ROOM: f32 = 3.0;
const PLANNER_DOORWAY_RESERVATION_HORIZON_TICKS: u32 = 20;
const EXECUTOR_DOORWAY_PROXIMITY_CELLS: u32 = 2;
const PREPROCESSING_BUDGET_SEC: u32 = 180;
const NUM_ROOMS: usize = 16;
```

## Expected score lift

Current: room-A 0.482 / room-B 0.740 → combined contribution **1.222**.

| Intervention | room-A target | room-B target | Cumulative |
|---|---:|---:|---:|
| A6 receipt only | 0.65* | 0.82 | +0.21 |
| + room-aware scheduler bias | 0.75* | 0.86 | +0.32 |
| + A9 doorway-reservation planner | 0.85* | 0.90 | +0.41 |
| + A2.2 substrate solve | 0.95* | 0.95 | +0.51 |

\* room-A is **2 tasks**, so its score is binary in practice — either 0/2, 1/2, or 2/2 of the best. Its expected scores reflect the chance of completing both tasks before timeout under each intervention.

## Risk

- **room-A noise:** with only 2 tasks, a single tick's bad luck dominates. Improvement targets are estimates, not promises.
- **Doorway count varies by hidden fixture:** the leaderboard's room-A and room-B may use slightly different `room-64-64-16` variants or seeds; doorway enumeration is map-only so it's stable, but pipeline pre-computation is fixture-dependent.
- **Hot doorway saturation:** if all pipelines route through the central 4 doorways, those become single-thread bottlenecks. Mitigation: load-balance the K-best disjoint families across doorways, not just across cells.
