# iron_harvest — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A6/A7/A8/A9/A10/A11,
> `docs/lorr/runs/per_map_analysis.md` ("Why iron's 0.275 is the receipt's biggest opportunity").

## Receipt construction

`extract_pipeline_endpoints` for iron — **AgentToTaskHotspot, scaled to 10K agents**:

1. **Quadrant decomposition** (preprocessing): partition the 1912×1800 grid into 4×4 = 16 quadrants of ~478×450 each. Optionally finer (8×8) if memory allows.
2. **Per-quadrant hotspot detection:** within each quadrant, find the top-4 task-pickup cells. Total hotspot pool ≈ 64 cells (matches the K=64 default).
3. **E_set:** unique agent-start cells, capped to 10,000.
4. **S_set:** the 64 cross-quadrant hotspots.
5. **Pipeline construction:** Edmonds-Karp vertex-disjoint paths on the goal-relevant cell subgraph (NOT the full 2.2M-cell graph — too large).
6. **Goal-relevant subgraph extraction** (preprocessing): take the union of task-pickup cells, task-delivery cells, and their geodesic neighbourhoods up to 100 cells. Estimated subgraph size: ~250,000 cells. This is what Edmonds-Karp runs on.

Expected output: ~64 pipelines covering ~64 × 100 ≈ 6,400 agent-positions per planning step. **64 / 10,000 = 0.64% of agents are pipeline-aligned** — the rest fall to default PIBT.

**A7 deferred follow-up:** if A6 alone doesn't move iron above 0.5, investigate **multi-source pipelines** (per audit A7 §4) — the Edmonds-Karp can be extended to find K-best disjoint families, putting up to K × 8 = 512 agents on structured lanes.

## Scheduler bias (`TaskScheduler.cpp::plan`)

**Bias weight: very high.** Iron has the most to gain. Strategy:

- Robot R has assigned home pipeline `p(R)` (only ~64 agents have this).
- Tasks whose pickup is on `p(R)`: **strongest preference** of any map (multiplier 10×).
- Other agents: default greedy with **distance-weighted task assignment** (no per-agent pipeline).
- Use **Hungarian algorithm** for minimum-cost task-to-agent matching among non-pipeline agents (weighted by minimum-makespan). With 10K agents and ~25K tasks, this is O(N³) = 10^12 — too expensive. Use **auction-based approximation** instead.

## Planner intervention (audit A9)

**HIGHEST priority for iron.** The planner's leverage on iron is enormous because:
- 10,000 agents fanning radially produces O(10^8) potential cross-thread collisions per tick.
- Default PIBT does single-target A* with collision avoidance — scales to maybe O(10^7) before becoming a bottleneck.
- Receipt-aware path planning that pre-allocates lanes can reduce collision-pair count by 50%+.

Specifically:

- For pipeline-aligned agents: plan the path along the pipeline.
- For non-pipeline agents: bias path choice away from high-betweenness cells.
- Use **A* with a precomputed heuristic table** (Manhattan or BFS distance to task) cached during preprocessing.

## Executor intervention (audit A10)

**HIGH priority for iron.** Even with pipelines and planner bias, residual collisions remain at ~10^6 per tick. The geometric-bubble-aware preempt is essential. Strategy:

- Cache pairwise potential collisions per quadrant (only check pairs within the same quadrant or adjacent quadrants — O(N) per tick instead of O(N²)).
- STOP whichever agent is farther from its goal.
- Special handling for "river" obstacles: agents crossing rivers have priority over agents fanning across.

## Preprocessing budget allocation

**~25 minutes** of the 30-min budget — iron deserves the lion's share. iron is **the** map where preprocessing matters most.

| Pass | Time | Output |
|---|---|---|
| Quadrant decomposition | ~10s | quadrant ids per cell |
| Per-quadrant hotspot detection | ~120s | top-K per quadrant |
| Goal-relevant subgraph extraction | ~120s | ~250K-cell subgraph |
| Goal-relevant all-pairs BFS | ~10 min | distance matrix |
| Betweenness ranking on subgraph | ~3 min | `Vec<(Cell, f32)>` |
| K-best disjoint paths (K=8) | ~6 min | path families |
| Per-quadrant collision-pair cache | ~3 min | quadrant adjacency lists |

Total: ~25 minutes. **This is the budget allocation iron requires.** Other maps each get 1–10 min; iron gets 25.

## Tuning constants

```rust
const QUADRANT_GRID: (u32, u32) = (4, 4);  // possibly (8, 8) if memory allows
const TOP_K_HOTSPOTS_PER_QUADRANT: usize = 4;
const TOP_K_HOTSPOTS: usize = 64;
const GOAL_RELEVANT_SUBGRAPH_RADIUS: u32 = 100;  // cells
const SCHEDULER_BIAS_HOME_PIPELINE: f32 = 10.0;
const PLANNER_BETWEENNESS_PENALTY: f32 = 0.10;
const PLANNER_PIPELINE_LANE_BONUS: f32 = 0.5;
const EXECUTOR_QUADRANT_NEIGHBOURHOOD: u32 = 1;
const EXECUTOR_LOOKAHEAD_TICKS: u32 = 3;
const PREPROCESSING_BUDGET_SEC: u32 = 1500;  // 25 min
```

## Expected score lift

Current: iron 0.275 → contribution **0.275**.

| Intervention | iron target | Cumulative |
|---|---:|---:|
| A6 receipt only (64 pipelines) | 0.45 | +0.18 |
| + scheduler bias 10× | 0.50 | +0.23 |
| + receipt-aware planner (A9) | 0.65 | +0.38 |
| + executor preempt (A10) | 0.72 | +0.45 |
| + multi-source / K=8 pipelines | 0.78 | +0.51 |
| + A2.2 substrate solve | 0.85 | +0.58 |

**iron from 0.275 → 0.78 is plausible.** Even reaching 0.5 is +0.225 — twice the entire current gap on city. iron is the **#1 priority for next submission** based on absolute leverage.

Per A7's framing: if A6 alone doesn't move iron above 0.5, the deferred investigation in `docs/lorr/08_iron_investigation.md` should explore:
- Whether the bottleneck is endpoint structure (A6 fixes), substrate density (A2.2 fixes), or iron-specific topology (multi-source pipelines, density-weighted matching).
- 3-tick simulator trace of first deadlock observed under default PIBT.

## Risk

- **Pipeline coverage is only 0.64% of agents.** The remaining 99.36% rely on default PIBT plus betweenness-deprioritization, which may not be enough. Multi-source pipelines (K=8) get coverage to ~5%; full A2.2 substrate solve gets 100%.
- **Memory pressure:** 2.2M free cells × full all-pairs BFS = 9 TB raw. **Must use sparse encoding restricted to goal-relevant subgraph** (~250K cells × 250K = 60 GB if dense; sparse matrix < 10 GB).
- **Preprocessing time may exceed 25 min on slower hardware.** Implement progress-based fallback: if 25-min budget is exhausted at the K-best step, ship with K=4 instead of K=8.
- **numTasksReveal = 1.0** (vs 1.5 for all other maps): tasks reveal at consumption rate, no buffer. Misallocations are costly because there's no slack.
- **A2.2 substrate solve may not converge in 250-5000ms `planCommTimeLimit`** for 10K agents. Fallback: hot-start from the receipt and only solve incrementally per planning cycle.
