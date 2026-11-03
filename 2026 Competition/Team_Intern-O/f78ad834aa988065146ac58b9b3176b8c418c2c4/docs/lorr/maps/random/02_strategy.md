# random — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A6/A8/A9/A10,
> and `docs/lorr/runs/per_map_analysis.md` ("random / room: small dense maps").

## Receipt construction

`extract_pipeline_endpoints` for random — **AgentToTaskHotspot, dense-grid variant**:

1. **E_set:** unique agent-start cells (≤ 400 unique starts).
2. **S_set:** top-K most-frequent first-errand cells. K = **64** is appropriate (per `runs/per_map_analysis.md`); the map will saturate at min(unique_starts, 64) pipelines anyway.
3. **Pipeline construction:** standard Edmonds-Karp vertex-disjoint flow.
4. **Betweenness pre-compute** (preprocessing): Brandes' algorithm on the 3,687-free-cell graph; cache top-200 highest-betweenness cells. These are the **micro-bottlenecks** the planner should detour around.

Expected output: **~64 pipelines**, average length ~30 cells, makespan_bound ≈ 80.

## Scheduler bias

**Bias weight: low-medium** (per `runs/per_map_analysis.md`: "weaker bias because greedy may dominate"). Random has no structural pipelines so any bias risks pulling agents off their otherwise-greedy-optimal target. So:

- Robot's home pipeline pickup has **mild** preference (multiplier 1.5×).
- Task pickup near a high-betweenness cell — **deprioritize slightly** (multiplier 0.8×). Reasoning: assigning a task there means a queue forms at the bottleneck.
- Otherwise default minimum-makespan greedy.

Multi-errand tasks (33% of tasks have 3 or 4 errands) should be biased toward agents who already have **compatible upcoming pipelines** — i.e. the next errand's pickup is on the same pipeline as the current errand's delivery. This needs the receipt to expose the pipeline-cell membership lookup: `O(1)` per cell.

## Planner intervention (audit A9)

**Medium priority.** The planner has more freedom on random than on maze/room (no structural bottlenecks), and that freedom is what causes the inefficiency — without bias, PIBT routes through the densest middle of the map. With A9:

- Bias path selection toward cells **NOT** in the top-betweenness set when alternatives exist.
- Specifically, if path A has total length L and routes through 3 high-betweenness cells, and path B has length L+2 routing through 0 high-betweenness cells, **prefer B**.

This is a soft cost-augmentation: `cost(path) = length + λ × Σ_{c ∈ path} betweenness(c)`. λ ≈ 0.05 keeps the heuristic admissible (path remains close to shortest).

## Executor intervention (audit A10)

**Medium priority.** Random has many small collision events but no big head-on patterns. The geometric-bubble predicate (B1) catches every pairwise overlap. Strategy:

- Standard preemptive STOP: if two bubbles overlap within next tick, the agent farther from its goal stops.
- No special tie-break logic needed (no rooms / doorways to prioritize).

The executor's leverage is reducing the 5–10% PIBT rollback cost into 1–2%.

## Preprocessing budget allocation

**~5 minutes** of the 30-min budget (random benefits most from preprocessing because no structure is available at runtime):

| Pass | Time | Output |
|---|---|---|
| All-pairs BFS (sparse encoding) | ~60s (3,687 sources) | distance matrix |
| Brandes' betweenness centrality | ~120s | `Vec<(Cell, f32)>` ranked list |
| K-best disjoint paths (K=10) | ~60s | path families |
| Pipeline extraction + betweenness deprioritization | ~30s | `pipelines`, `avoid_cells` |

Total: ~5 minutes. Substantial, but the betweenness pass is the only expensive one and it's a one-time computation per map — cache the result per session.

## Tuning constants

```rust
const TOP_K_HOTSPOTS: usize = 64;
const SCHEDULER_BIAS_HOME_PIPELINE: f32 = 1.5;
const SCHEDULER_BIAS_HIGH_BETWEENNESS_DEPRIORITIZE: f32 = 0.8;
const PLANNER_BETWEENNESS_PENALTY: f32 = 0.05;
const PLANNER_TOP_BETWEENNESS_FRACTION: f32 = 0.05;  // top 5% of cells get penalty
const EXECUTOR_LOOKAHEAD_TICKS: u32 = 2;
const PREPROCESSING_BUDGET_SEC: u32 = 300;
const NUM_SHORTEST_PATHS_K: u32 = 10;
```

## Expected score lift

Current: rand-A 0.763 → contribution **0.763**.

| Intervention | rand-A target | Cumulative |
|---|---:|---:|
| A6 receipt only | 0.80 | +0.04 |
| + betweenness-aware planner | 0.84 | +0.08 |
| + A10 executor | 0.86 | +0.10 |
| + A2.2 substrate solve | 0.92 | +0.16 |

Random has the **smallest absolute headroom** of any map (0.237) because we already do well on it. The 1.31× factor is explained by other teams running better PIBT-class solvers, not by structural exploitation we're missing.

## Risk

- **Multi-errand cascading:** if our scheduler bias improves agent-task assignment but the planner can't keep up with multi-errand chains, we lose throughput at task-handoff. Mitigation: pipeline-membership extension to multi-errand task chains (each errand's delivery should ideally be on the next errand's pickup pipeline).
- **Betweenness instability:** the betweenness ranking is map-specific but the live evaluator may use slightly different obstacle layouts. Validate top-N ranking is stable to ±10% perturbations.
- **High-betweenness deprioritization may hurt for sparse-task instances:** if tasks happen to land on high-betweenness cells (which is plausible since those cells are "central"), deprioritising assignments there reduces our task completion. Test with `λ ∈ {0, 0.02, 0.05, 0.1}`.
