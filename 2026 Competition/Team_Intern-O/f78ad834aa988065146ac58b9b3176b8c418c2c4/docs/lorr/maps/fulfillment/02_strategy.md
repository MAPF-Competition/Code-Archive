# fulfillment — Engineering strategy

> Per `docs/lorr/07_evaluation_environment_and_scoring.md` §6,
> `docs/lorr/05_audit_register.md` A2.2/A2.2-receipt/A2.3-receipt-scheduler/A6/A8/A9/A10,
> and `docs/lorr/runs/per_map_analysis.md`.

## Receipt construction

**Already in production** as of audit A2.2-receipt (commit `e2be610`). Strategy: `EmitterToService`. The 352 vertex-disjoint pipelines are extracted via Edmonds-Karp on the vertex-split unit-capacity graph and wired through the FFI to `TaskScheduler.cpp`.

**Refinements for the next submission:**

1. **Multi-errand pipeline extension:** because 50% of fulfillment tasks are 3-errand, the receipt should track *errand chains* — each pipeline becomes a sequence `(E → S → next_E → S → ...)`. This requires extending `MapClosureReceipt::paths` to `Vec<Vec<Vec<Cell>>>` (paths × errands).
2. **K-best disjoint families:** currently 1 path per pipeline (the Edmonds-Karp shortest disjoint). With K-best (K=4) the planner has fallback options under congestion.
3. **Per-pipeline capacity buffer:** if a pipeline is currently "owned" by robot R and R is delayed, the next-best pipeline should accept R's incoming task without breaking R's existing assignment.

## Scheduler bias

**Already biased** (audit A2.3-receipt-scheduler, commit `dc381ca`). Current strategy:

- Robot R has assigned home pipeline `p(R)`.
- Tasks whose pickup is on `p(R)` get **strong preference** (multiplier ~5×).
- Other tasks fall back to default greedy (minimum-makespan).

**Tuning suggestions:**

- Distinguish "pickup on home pipeline" from "pickup on adjacent pipeline" (8× / 3× / 1×).
- For 3-errand tasks, weight by **chain coherence**: if errand 1's delivery is near errand 2's pickup, prefer that task over a discontinuous 3-errand task.

## Planner intervention (audit A9)

**HIGH priority for fulfillment.** The planner currently gets the receipt's pipeline assignment via the FFI but doesn't *bias path selection* based on it. Strategy:

- For robot R with home pipeline `p(R)`, when planning a path, prefer cells along `p(R)`.
- Cost augmentation: `cost(path) = length + λ × |path - p(R)|` where the second term is the number of cells off-pipeline. λ ≈ 0.2.
- Falls back to default if `path` and `p(R)` don't share an endpoint.

This is the largest unimplemented lever for fulfillment. Estimated lift: **+0.05 to +0.10 per fulfill-* instance**.

## Executor intervention (audit A10)

**Medium priority.** Pipelines are vertex-disjoint by construction, so collisions are rare on pipelines themselves. The collision pattern is:
1. **Robot leaving pipeline to pick up an adjacent task** crosses another robot's pipeline.
2. **Robot returning to pipeline after delivery** crosses other robots.

Both cases benefit from geometric-bubble-aware preempt: STOP the robot leaving its pipeline if its bubble would overlap an on-pipeline robot.

## Preprocessing budget allocation

**~2 minutes** of the 30-min budget (most preprocessing already done, just needs the chained-errand extension):

| Pass | Time | Output |
|---|---|---|
| Edmonds-Karp 352 disjoint paths | ~30s (already in audit A2.2-receipt) | `paths: Vec<Vec<Cell>>` |
| K-best disjoint extension (K=4) | ~30s | `path_families: Vec<Vec<Vec<Cell>>>` |
| Multi-errand chain detection | ~20s | `errand_chains: Vec<...>` |
| Scheduler reservation table | ~30s | `HashMap<(PipelineId, u32), RobotId>` |

Total: ~2 minutes. The full A2.2 substrate solve (Dantzig-Wolfe) is the heavyweight compute that would consume the bulk of preprocessing budget — currently in flight per audit register.

## Tuning constants

```rust
const E_COUNT_EXPECTED: usize = 352;       // verified by audit A2.2-receipt
const SCHEDULER_BIAS_HOME_PIPELINE: f32 = 5.0;
const SCHEDULER_BIAS_ADJACENT_PIPELINE: f32 = 3.0;
const SCHEDULER_3ERRAND_CHAIN_BONUS: f32 = 1.5;
const PLANNER_OFF_PIPELINE_PENALTY: f32 = 0.2;
const PLANNER_K_BEST: u32 = 4;
const EXECUTOR_LOOKAHEAD_TICKS: u32 = 3;
const PREPROCESSING_BUDGET_SEC: u32 = 120;
```

## Expected score lift

Current per-fixture: A 0.775 / B 0.692 / C 0.612 → combined contribution **2.079**.

| Intervention | A | B | C | Combined Δ |
|---|---:|---:|---:|---:|
| Multi-errand chain bias | 0.80 | 0.73 | 0.65 | +0.10 |
| + receipt-aware MAPFPlanner (A9) | 0.85 | 0.78 | 0.70 | +0.16 |
| + A10 executor | 0.87 | 0.81 | 0.73 | +0.21 |
| + A2.2 substrate solve | 0.92 | 0.88 | 0.82 | +0.36 |

The **fulfill-C → fulfill-A trend** suggests our scheduler degrades with task volume. The biggest unlock is the **planner intervention** — bringing path selection into alignment with the receipt is what closes the per-instance ratio gap.

Target combined contribution: **2.4 (vs current 2.079)**, projected after A2.2 lands.

## Risk

- **Planner-scheduler coupling:** if the planner is biased toward pipeline cells and the scheduler is biased toward pipeline tasks, but the timing isn't synchronized, we get robots heading to wrong-pipeline tasks. Mitigation: integration test on `fulfill-example_2500.json` with both biases active before submitting.
- **Multi-errand chain assumption:** the assumption that errand-2 pickup is near errand-1 delivery is empirically untested. Validate with a histogram of `dist(errand_i_delivery, errand_{i+1}_pickup)` from `fulfill-example_2500.tasks`.
- **K-best disjoint families may not be 4-disjoint:** Edmonds-Karp's max-flow is 352 (verified). Asking for K=4 disjoint families per (E, S) pair *requires* at least 4 disjoint paths between most pairs, which the geometry may not provide. Validate experimentally.
- **A2.2 substrate solve compute cost:** master + 2,500-agent pricing per planning step is heavy. May exceed the 250–5000ms `planCommTimeLimit`. Fallback: precompute warm-start from the receipt and only solve incrementally.
