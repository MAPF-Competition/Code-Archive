# maze — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A6/A8/A9/A10,
> and `docs/lorr/runs/per_map_analysis.md` ("What each map suggests for receipt design").

## Receipt construction

`extract_pipeline_endpoints` for maze should use the **AgentToTaskHotspot** strategy (no E/S markers exist) but with corridor-aware refinement:

1. **E_set:** unique agent-start cells (40 cells for maze-A's local fixture; potentially more for the hidden maze-B variant).
2. **S_set:** top-K most-frequent first-errand cells, with K capped at **|junctions| ≈ 30** rather than 64. Reason: corridors are 1-wide and pipelines through the same corridor cannot share — saturation is reached fast.
3. **Pipeline construction:** vertex-disjoint shortest paths via Edmonds-Karp on the vertex-split unit-capacity graph (existing infrastructure in `closure_receipt.rs`).
4. **Corridor-segment annotation:** as a 30-min preprocessing artefact (per `07_evaluation_environment_and_scoring.md` §2.1), pre-compute the connected-component decomposition into corridors-vs-junctions. Cache as `Vec<CorridorSegment>` on the receipt.

Expected output: ≤ 30 vertex-disjoint pipelines; each pipeline traverses 3–8 corridor segments and 2–6 junctions; `makespan_bound ≈ diameter (142)`.

## Scheduler bias (`TaskScheduler.cpp::plan`)

**Bias weight: low-to-medium.** Reasoning: corridors are forced — once an agent is on a corridor, the path is deterministic until the next junction. The scheduler's leverage is at **task-to-agent assignment**, not at routing choice. So:

- If the task pickup lies on a robot's home pipeline AND that robot is currently on the same corridor segment, **strongly prefer** that assignment (multiplier ≈ 5×).
- If pickup is on the home pipeline but the robot is on a different corridor, **mild prefer** (multiplier ≈ 1.5×).
- Otherwise, fall back to default greedy (minimum-makespan).

Stronger bias here than warehouse would over-commit the small number of pipelines and starve the rest.

## Planner intervention (audit A9)

**Low priority for maze.** The planner's job on a corridor is forced — there's only one direction to go. The places A9 helps are **junctions**, where multiple planning options exist. Specifically:

- At a junction, prefer the exit that keeps the agent on its home pipeline.
- Ties broken by exit that does NOT collide with another agent's home pipeline at the same tick.

This is a 2-bit decision at each junction visit, not a full path replan. Encode as a junction-exit lookup table built during preprocessing.

## Executor intervention (audit A10)

**Medium-high priority for maze.** Corridor head-on collisions are a known throughput killer. The geometric-bubble predicate (B1, `06_geometric_collision_model.md`) detects them mid-tick. Strategy:

- For each agent pair `(r1, r2)` with overlapping bubbles within next 2 ticks, identify which is closer to a junction and STOP the other.
- The receipt + corridor decomposition makes this O(1) per tick: each agent knows its next 3 cells; intersection test is a bubble overlap check.

Estimated head-on-collision reduction: 30–50% on the maze fixtures (most collisions are corridor-head-ons because junctions are the only branching points).

## Preprocessing budget allocation

**1 minute of the 30-min budget** suffices for maze:

| Pass | Time | Output |
|---|---|---|
| Connected-component / corridor extraction | < 1s | `Vec<CorridorSegment>` |
| Junction enumeration + capacity table | < 1s | `HashMap<Cell, u8>` |
| All-pairs BFS distance | ~5s (1024 sources × 666 free) | `[[u16; 666]; 666]` ≈ 1 MB |
| K-best vertex-disjoint paths (K=4) | ~10s | path family per (start, hotspot) pair |
| Pipeline extraction (`extract_pipeline_endpoints`) | < 1s | `pipelines: Vec<Vec<Cell>>` |

Total: ~30 seconds. The remaining 29 minutes are wasted on this map and could be redirected (per A11 — per-instance strategy switch).

## Tuning constants

Recommended values for `crates/lorr-adapter/src/strategies/maze.rs`:

```rust
const TOP_K_HOTSPOTS: usize = 30;            // floor(|junctions| × 1.0)
const SCHEDULER_BIAS_ON_PIPELINE_SAME_SEGMENT: f32 = 5.0;
const SCHEDULER_BIAS_ON_PIPELINE_DIFF_SEGMENT: f32 = 1.5;
const PLANNER_JUNCTION_EXIT_BIAS: f32 = 2.0;
const EXECUTOR_LOOKAHEAD_TICKS: u32 = 2;
const EXECUTOR_BUBBLE_OVERLAP_THRESHOLD: f32 = 0.95;  // axis-aligned overlap fraction
const PREPROCESSING_BUDGET_SEC: u32 = 60;
```

## Expected score lift

Current: maze-A 0.473 / maze-B 0.558 → combined contribution **1.031**.

| Intervention | maze-A target | maze-B target | Cumulative |
|---|---:|---:|---:|
| A6 receipt only (this dossier's strategy) | 0.55 | 0.65 | +0.17 |
| + A10 executor preempt | 0.65 | 0.72 | +0.30 |
| + A9 junction-exit bias | 0.72 | 0.78 | +0.39 |
| + A2.2 substrate solve | 0.85 | 0.88 | +0.55 |

Maze is high-leverage *percentage-wise* but low-leverage *absolute-task-wise* (only 78 + 126 = 204 tasks). The improvement matters mostly for **per-instance ratio** in the relative scoring formula.

## Risk

- **Pipeline starvation:** if all 30 pipelines saturate the same handful of corridors, the rest of the agents fall back to default PIBT and lose the corridor-aware advantage. Mitigation: K-best (K=4) disjoint families cached at preprocessing.
- **Junction deadlock:** geometric-bubble overlap at junctions may be more frequent than corridor head-ons. Need `tests/maze_junction_deadlock.rs` to validate A10 catches them.
- **Hidden maze-B has different structure:** the leaderboard's maze-B fixture (126 tasks) may use a different `.agents` distribution than our local maze-A. The `AgentToTaskHotspot` strategy is map-aware, not fixture-aware — it should generalise, but verify on first eval.
