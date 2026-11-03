# city — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A6/A8/A9/A10,
> and `docs/lorr/runs/per_map_analysis.md`.

## Receipt construction

`extract_pipeline_endpoints` for city — **AgentToTaskHotspot with arterial preference**:

1. **Arterial detection** (preprocessing): scan free cells; flag any cell whose 3-cell-wide neighbourhood has > 80% free cells as an "arterial cell". Connected arterial cells form named arterials.
2. **Intersection enumeration:** cells where 3+ arterials meet (graph-theoretic intersections, not 4-neighbour junctions).
3. **E_set:** unique agent-start cells (≤ 600).
4. **S_set:** top-K most-frequent first-errand cells. K = **64** (per `runs/per_map_analysis.md`).
5. **Pipeline construction:** vertex-disjoint paths preferring arterials. Modify Edmonds-Karp's BFS layer to **prefer** edges between arterial cells over edges between side-street cells.

Expected output: **~64 pipelines**, average length ~80 cells (most via arterials). `makespan_bound` ≈ 200.

## Scheduler bias

**Bias weight: medium.** city already scores 0.823 with default PIBT, so don't break what's working. Conservative bias:

- Robot's home pipeline pickup: **prefer** (multiplier 2×).
- Pickup on a major arterial near robot's current arterial: **mild prefer** (1.5×).
- Otherwise: default minimum-makespan greedy.

The 0.823 is a strong baseline — over-aggressive bias risks regression. Tune small.

## Planner intervention (audit A9)

**Medium-high priority.** Default PIBT routes via geometric shortest path which may use 1-cell alleys. Arterial preference should help substantially. Cost augmentation:

```
cost(path) = length + λ_alley × |alley_cells| - λ_arterial × |arterial_cells|
```

with `λ_alley ≈ 0.3, λ_arterial ≈ 0.1`. Net effect: an arterial-preferring path of length L+5 beats an alley-preferring path of length L if L+5 has ≥ 8 more arterial cells than alleys.

This is the single biggest A9 lever for city.

## Executor intervention (audit A10)

**Low priority.** city has wide arterials → bubble overlap is rare on arterials, common in alleys. If the planner already prefers arterials, the executor has little to do. Default geometric-bubble preempt is sufficient.

## Preprocessing budget allocation

**~10 minutes** of the 30-min budget (city is large — 47,768 free cells):

| Pass | Time | Output |
|---|---|---|
| Arterial detection (sliding 3×3 window) | ~30s | `Vec<ArterialDescriptor>` |
| Intersection enumeration | < 5s | `Vec<Cell>` |
| All-pairs BFS (sparse encoding, only "interesting" cells) | ~5 min (sample subset) | distance matrix |
| Arterial-preferring K-best (K=8) | ~3 min | path families |
| Pipeline extraction | ~1 min | `pipelines` |

Total: ~10 minutes. Substantial; plenty of headroom.

## Tuning constants

```rust
const TOP_K_HOTSPOTS: usize = 64;
const ARTERIAL_DETECTION_WINDOW: u32 = 3;
const ARTERIAL_FREE_FRACTION_THRESHOLD: f32 = 0.80;
const SCHEDULER_BIAS_HOME_PIPELINE: f32 = 2.0;
const SCHEDULER_BIAS_NEAR_ARTERIAL: f32 = 1.5;
const PLANNER_ALLEY_PENALTY: f32 = 0.3;
const PLANNER_ARTERIAL_BONUS: f32 = 0.1;
const EXECUTOR_LOOKAHEAD_TICKS: u32 = 2;
const PREPROCESSING_BUDGET_SEC: u32 = 600;
```

## Expected score lift

Current: bos 0.823 → contribution **0.823**.

| Intervention | bos target | Cumulative |
|---|---:|---:|
| A6 receipt only | 0.85 | +0.03 |
| + arterial-aware planner (A9) | 0.90 | +0.08 |
| + A10 executor | 0.91 | +0.09 |
| + A2.2 substrate solve | 0.95 | +0.13 |

Diminishing returns: city is already near the top of our score distribution. The 1.21× gap is small; closing it requires finely tuned arterial preference, not a new substrate. **Do not over-invest preprocessing time here** — divert to iron and fulfill instead.

## Risk

- **Arterial detection sensitivity to map noise:** Boston-style maps have irregular street widths. The 3-cell-wide neighbourhood threshold may misclassify edge cells. Validate on hand-picked arterial samples.
- **Live evaluator may use a different city map:** the leaderboard's "city" instance is described as `Boston_0_256` per the dossier-quoted competition page, but other Boston variants exist (`Boston_1_256`, etc.). Pipeline extraction is map-bound, not fixture-bound, so this is mostly OK; but the betweenness-style refinements are map-specific.
- **Over-biasing arterial preference:** if all 600 agents are pushed to the 30 arterials, those become bottlenecks. Mitigation: K-best disjoint families distributed across arterials, not concentrated on the few longest ones.
