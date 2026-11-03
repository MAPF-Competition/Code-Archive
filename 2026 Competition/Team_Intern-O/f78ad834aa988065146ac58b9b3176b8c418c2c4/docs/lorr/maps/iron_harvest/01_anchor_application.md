# iron_harvest — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X,
> `docs/anchors/07_negation_action_anchor.md` §11 + §17,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

For iron_harvest the natural decomposition is **task-centred**: with 10,000 agents heading to ~25,000 tasks across 2.2M free cells, most cells never see more than 1 agent. The relevant predicates are:

- `agent_at(r, v, t)` — only ~1% of free cells are *ever* occupied at any tick. Substrate prunes hard.
- **`agent_in_quadrant(r, Q, t)`** — derived; iron is large enough that quadrant decomposition (e.g. 4×4 grid of 450×475-cell sub-regions) is a useful intermediate atom.
- **`agent_on_pipeline(r, p, t)`** — the most important derived predicate; with K = 64 pipelines and 10,000 agents, only 64 × pipeline_length agents-per-tick are pipeline-confirmed.
- `traverse_quadrant_boundary(r, b, t)` — flips on quadrant transitions.
- `z_{r,k,t}` and `phase(r, k, t)` per `01_problem_formulation.md` §6.1.

**Goal-relevant subset:** because tasks are extremely sparse (0.011 per free cell), the substrate is naturally *task-tube-restricted* — only cells within ~50 cells of a task pickup or delivery are goal-relevant. Estimated goal-relevant cell count: ~250,000 (10% of free).

## Generator set 𝒢 (action algebra)

Per `07_negation_action_anchor.md` §11 + §17, `g_S` actions:

- `S_FW` — `|S| = 2`.
- `S_FW` (across quadrant boundary) — `|S| = 3` if quadrant atom is tracked.
- `S_CR / S_CCR` — `|S| = 2`.
- `S_pickup / S_complete` — `|S| = 1–2`.

**Typical |S|** for iron: 2 per agent per tick. With team_size = 10,000, global per-tick action support is **~20,000** — the largest of any map. The action algebra `g_S = ⋃_r g_{S_r}` is dominated by `r` (per-agent decomposition) and **does not factor cleanly per region** — agents fan radially across the entire map.

**Critical observation:** because agents are densely interleaved across the map, the per-agent supports `S_r` overlap heavily across consecutive ticks (cells visited by many different agents). The substrate cannot decompose into independent sub-blocks without an explicit pipeline assignment that *forces* per-agent disjointness. **This is exactly what the OPOCH receipt provides** (per audit A6 generalization): once K pipelines are assigned, K agents have disjoint near-term `S_r` supports, and the action algebra factors per-pipeline.

## Closure substrate Σ_Π = μT_G

Backward closure on iron is *expensive without the pipeline scaffold*. With 10,000 agents and 25,000 tasks:

- **Level 0:** 25,000 task-completion atoms.
- **Level 1:** 25,000 pickup-cell-occupancy atoms with carrying state.
- **Level 2..D:** chained backward to start positions; each task's path is ~50 cells, so closure depth ≈ 50.

Substrate dimension if no pruning: 2.2M cells × 4 orient × 100 ticks × 10,000 agents ≈ **9 × 10^11 raw indicators**. Even the goal-relevant slice is ~10^9 indicators — the largest substrate of any map by 1–2 orders of magnitude.

**The pipeline-restricted slice** (after A6 lights up) is much smaller: 64 pipelines × 50-cell paths × 100 ticks × 10,000 agents ≈ 3 × 10^9 — manageable, especially because most agents will not be pipeline-aligned and fall to default PIBT.

## Quotient state space Q

For iron:

- **Per-quadrant agent permutations** quotient (with no pipeline assignment). Quadrant decomposition gives ~10–50 quadrants depending on grid choice.
- **Pipeline-aligned agents** are individually distinguishable (quotient class = 1).
- **Phase vector:** doesn't quotient.

The quotient compression is **moderate without pipelines** and **severe with pipelines** — pipeline assignment is the OPOCH discipline that forces fine-grained substrate distinguishability. This is why per-map receipts are predicted to help iron most (per A7's hypothesis).

## Receipt shape

```
IronHarvestClosureReceipt {
    quadrants: Vec<QuadrantDescriptor>,    // 4×4 = 16 quadrants of 450×475
    quadrant_boundaries: Vec<Cell>,         // boundary cells, low priority
    pipelines: Vec<Vec<Cell>>,             // up to K=64 vertex-disjoint paths
    avoid_zones: HashSet<Cell>,             // long horizontal "river" obstacles
    upper_cut: PigeonHoleCut {
        // weakest cut of any map — no structural |E| bound
        max_concurrent_pipeline_traffic: u32,   // == K
    },
}
```

The pigeonhole cut is **weak** for iron (no E/S structure). The receipt's value is **not in the cut** but in the **pipeline-disjoint factoring** of the action algebra — most of the lift comes from forcing 64 × (pipeline_length) agents into structured non-crossing lanes.

## Information matrix 𝕀_{Π_iron, G}

Per `06_physics_information_matrix.md` §X:

- **Hadamard residual = 0**.
- **Rank-one structure** is **mostly monolithic** without pipelines (similar to random) but **decomposes into K + 1 blocks** with pipelines (K rank-1 sub-projectors for the pipelines, plus 1 block for the unassigned-agent fallback).
- The information matrix is the **largest and least-decomposable** of any map. The pipeline overlay is the *only* meaningful block-decomposition available.

Reading degree `n_iron ≈ log2(|Q_iron|)` with pipelines: each pipeline contributes log2(50) ≈ 5.6 bits, so K=64 pipelines × 5.6 ≈ 360 bits + the unassigned-agent block. Total ~400 bits per planning step. Without pipelines, all 10,000 agents are individually distinguished — `n_iron ≈ 30 bits per agent × 10,000 ≈ 300,000` bits per planning step. The compression ratio from pipelines is ~750×.

This is the framework's strongest empirical prediction for iron: **the information matrix admits a compact decomposition only after pipeline assignment**. Without it, the substrate is intractable; with it, the per-pipeline rank-1 idempotents (per `05_canonical_math_anchor.md` §13) carry the readouts.
