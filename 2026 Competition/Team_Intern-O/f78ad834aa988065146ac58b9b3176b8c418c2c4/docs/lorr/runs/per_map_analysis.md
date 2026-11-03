# Per-Map Analysis Dossier — A6 receipt generalization

> per `docs/lorr/05_audit_register.md` A6 (per-map receipt generalization),
> `docs/anchors/06_physics_information_matrix.md` §X.3 (throughput
> receipts), and `docs/anchors/02_engg_anchor.md` §11 (adapter contract).

Snapshot: 2026-04-25. Generated from the seven instance JSONs under
`example_problems/`. `Diameter` is a 2-sweep BFS estimate (4 random
seeds, max). All cell ids are row-major `row*cols + col`.

The submission scored **6.969** on the leaderboard versus a 6.941 baseline
(+0.028). The receipt-driven `TaskScheduler` only fired on the warehouse
map — every non-warehouse fixture fell back to default PIBT. Iron Harvest
(0.275) is the lowest score on the breakdown and is exactly where
vertex-disjoint pipelines should help most. This dossier is the input
side of the A6 generalization that lifts receipts onto the other six
domains.

## Strategy classification

| Strategy | When it fires | Endpoints |
|---|---|---|
| `EmitterToService` | grid has ≥1 `E` cell AND ≥1 `S` cell | E cells → S cells (existing warehouse Edmonds–Karp path) |
| `AgentToTaskHotspot` | no E/S markers, but `.agents` and `.tasks` parsed | unique agent-start cells → top-K most-frequent first-errand cells |

Both strategies feed the same downstream pipeline:
vertex-split unit-capacity max-flow on the cell graph, decoded
deterministically per `closure_receipt::max_flow_disjoint_paths`.

## Per-instance summary

| Domain | Instance | Map | H × W | Free | Obstacle | E | S | Agents | Tasks | Errand counts | Diameter (BFS-est) | Strategy |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---|
| city | bos-example_600 | Boston_0_256.map | 256 × 256 | 47,768 | 17,768 | 0 | 0 | 600 | 3,600 | all 2-errand | 544 | AgentToTaskHotspot |
| game | orz-example_1800 | orz900d.map | 656 × 1,491 | 96,603 | 881,493 | 0 | 0 | 1,800 | 7,200 | all 2-errand | 3,500 | AgentToTaskHotspot |
| iron_harvest | iron-example_10000 | scene_mp_2p_01.map | 1,912 × 1,800 | 2,217,759 | 1,223,841 | 0 | 0 | 10,000 | 25,000 | all 2-errand | 3,250 | AgentToTaskHotspot |
| maze | maze-example_40 | maze-32-32-2.map | 32 × 32 | 666 | 358 | 0 | 0 | 40 | 160 | all 2-errand | 142 | AgentToTaskHotspot |
| random | random-example_400 | random-64-64-10.map | 64 × 64 | 3,687 | 409 | 0 | 0 | 400 | 3,200 | 2/3/4 mix (1076/1071/1053) | 125 | AgentToTaskHotspot |
| room | room-example_150 | room-64-64-16.map | 64 × 64 | 3,646 | 450 | 0 | 0 | 250 | 1,375 | all 2-errand | 204 | AgentToTaskHotspot |
| warehouse | fulfill-example_2500 | warehouse_long_corridor_large.map | 140 × 500 | 38,643 | 31,357 | 352 | 28,144 | 2,500 | 22,500 | 2/3 mix (11273/11227) | 630 | EmitterToService |

Agents path / tasks path are deterministic siblings of the map: they live
under `<domain>/agents/` and `<domain>/tasks/` with the basename written
into the JSON. The `room` instance uses `room-example_250.agents` /
`room-example_250.tasks` despite the JSON being `room-example_150` —
the C++ side reads `teamSize` (150) from the JSON and truncates the agent
list. The receipt does not need to mirror that truncation; it only
samples unique start cells from whatever agents file the JSON points to.

## Top-10 first-errand cells per map

`(cell_id (row,col) [kind], frequency)`. The frequency tail is fat in
the warehouse case because tasks are revealed at a small set of
emitters; on every non-warehouse map the tail is flat (most cells appear
once or twice), so a single-cell hotspot is not the natural sink — we
take the top-K instead and let the max-flow distribute capacity.

### city.domain / bos-example_600
Top hotspot frequency: 3 (cell 24586 = (96,10)). All free.
Tail: 6 cells tied at 2.

### game.domain / orz-example_1800
Top hotspot frequency: 3 (cells 732948, 360178). Both free.

### iron_harvest.domain / iron-example_10000
Top hotspot frequency: 3 (cell 765872 = (425,872)). All free.

### maze.domain / maze-example_40
Top hotspot frequency: 3 (cells 203, 1020). All free. Note the small
free area (666 cells) — many tasks land on the same few corridors.

### random.domain / random-example_400
Top hotspot frequency: 5 (cells 2947, 397). All free. Density highest of
the non-warehouse maps because 3200 tasks share 3687 free cells.

### room.domain / room-example_150
Top hotspot frequency: 4 (cells 1710, 3206). All free.

### warehouse.domain / fulfill-example_2500
**All top-10 first errands are E cells**, with frequencies 80–87. This
is the structural reason the warehouse `EmitterToService` strategy
works: tasks are revealed exclusively at emitter cells.

## Errand-count distributions

Six of seven domains have **only 2-errand tasks** (pickup → delivery).
Two domains mix:

- `random.domain`: 2-errand 33.6%, 3-errand 33.5%, 4-errand 32.9% (uniform).
- `warehouse.domain`: 2-errand 50.1%, 3-errand 49.9%.

Receipt logic only consumes the **first** errand of each task (the
"pickup" location), so the additional errand mass in random/warehouse
does not affect endpoint extraction.

## What each map suggests for receipt design

- **city / orz / iron / maze**: agents start scattered across many free
  cells, tasks land on many free cells, no structural emitter set.
  Vertex-disjoint pipelines from the unique agent-start set into the
  top-K most-frequent first-errand cells should dominate single-target
  PIBT, especially on iron (10K agents, 2.2M free cells, fragmented
  obstacles).
- **random / room**: small dense maps. The flow-network is small enough
  that even `K = 64` hotspots will be saturated quickly; expect
  receipt path counts close to `min(unique_agent_starts, 64)`.
- **warehouse**: keep the existing path. The 352 emitters drive the
  whole pipeline.

## Why iron's 0.275 is the receipt's biggest opportunity

Iron has **10,000 agents on 2.2M free cells**. Default PIBT does
single-target greedy A* with collision-avoidance, which scales poorly
when agents fan out radially toward all hotspots — they cross-thread
and stall each other. A receipt with up to 10,000 vertex-disjoint
agent-start → hotspot paths gives every agent a "home pipeline" that
does not cross any other agent's preferred lane, so the scheduler can
issue tasks aligned with that lane and the planner's collision pressure
drops sharply. Even if only ~30–50% of agent-task pairs lie on a
pipeline, that is still ~3000–5000 fewer crossings per tick.

## Pointers

- Strategy + endpoint extraction:
  `crates/lorr-adapter/src/closure_receipt.rs`
  (`PipelineStrategy`, `extract_pipeline_endpoints`,
  `build_receipt_for_problem`).
- FFI entry point used by C++:
  `opoch_planner_init_from_problem(map_path, agents_path, tasks_path)`
  in `crates/lorr-adapter/src/ffi.rs`.
- Per-map regression: tests under
  `crates/lorr-adapter/tests/non_warehouse_receipts.rs` +
  `crates/lorr-adapter/tests/iron_receipt.rs`.
