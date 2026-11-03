# city — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X,
> `docs/anchors/07_negation_action_anchor.md` §11 + §17,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

For city the natural decomposition is **arterial vs. side-street**:

- `agent_at(r, v, t)` — full grid resolution (47,768 free cells).
- **`agent_on_arterial(r, A_id, t)`** — derived predicate, true when robot is on a wide street segment (width ≥ 3).
- `agent_at_intersection(r, I_id, t)` — true at cells where ≥ 3 streets meet.
- `traverse_intersection(r, I_id, t)` — flips on intersection traversal.
- `z_{r,k,t}` and `phase(r, k, t)` per `01_problem_formulation.md` §6.1.

**Goal-relevant subset:** because tasks are sparse (3,600 over 47,768 cells = 7.5% cell coverage), only a fraction of `agent_at` indicators are goal-relevant. The substrate can prune to **task-pickup-cells + delivery-cells + their union of shortest paths**.

## Generator set 𝒢 (action algebra)

Per §11, `g_S` actions; for city:

- `S_FW` — `|S| = 2`. Most common.
- `S_CR / S_CCR` — `|S| = 2`.
- `S_FW` (intersection traversal) — additionally flips `agent_at_intersection` and possibly `agent_on_arterial`. `|S| = 3`.
- `S_pickup / S_complete` — `|S| = 1–2`.

**Typical |S|** for city: 2–3 per agent per tick. With team_size = 600, global per-tick action support is `≈ 1,200`.

The action algebra **factors per-arterial** when no agent is at an intersection: `g_S = ∏_A g_{S_A}` with `S_A ⊆ Arterial_A`. There are typically **20–60 named arterials** on a Boston-style street grid.

## Closure substrate Σ_Π = μT_G

Backward closure:

- **Level 0:** delivery-cell occupancy + task completion.
- **Level 1:** pickup-cell traversal.
- **Levels 2..D:** chained intersection traversals back to agent start.

Closure depth ≈ longest task path / arterial segment length ≈ 544 / 30 ≈ 18 chained segments. Substrate dimension is **bounded by relevant cells** (~5,000 cells on task paths) × planning horizon (50 ticks) × team_size (600) ≈ 1.5 × 10^8 indicators — manageable per pricing-step (the master operates on the cell × tick aggregation).

## Quotient state space Q

For city:

- **Agents on the same arterial segment with same task assignment:** quotient (intra-arterial permutation symmetry — analogous to room's intra-room quotient).
- **Agents at different intersections** of the same task path: NOT quotient.
- **Task phase vector:** doesn't quotient.

The quotient compression ratio is between random (no compression) and room (heavy intra-room compression). Estimate `|Q_city| / |S_city| ≈ 0.01` — modest compression.

## Receipt shape

```
CityClosureReceipt {
    arterials: Vec<ArterialDescriptor>,   // wide-street segments
    intersections: Vec<Cell>,              // degree >= 3 free cells (probably wide)
    pipelines: Vec<Vec<Cell>>,             // agent_start -> task_hotspot via arterials
    arterial_capacity: HashMap<ArterialId, u32>,  // ~width of arterial
    upper_cut: PigeonHoleCut {
        // tighter than random's: arterial throughput is the limit
        max_concurrent_arterial_traffic: u32,
    },
}
```

The arterial-capacity-based pigeonhole cut is **moderately strong** (tighter than maze, weaker than warehouse's `|E| = 352`). For Boston_0_256 we expect ~30 arterials with capacities 3–8 each → upper-bound cut ≈ Σ capacity × planning_horizon.

## Information matrix 𝕀_{Π_city, G}

Per `06_physics_information_matrix.md` §X:

- **Hadamard residual = 0**.
- **Block-banded rank-one structure:** the projector `Π_n^∗` decomposes per-arterial, with off-diagonal coupling through intersection traversals. Like room but with more blocks (~30 vs 16) and weaker coupling (intersections are wider than doorways).
- The information matrix is **sparser than random** (because task locations are sparse) but **denser than warehouse** (because there's no E/S structure that perfectly disjointifies pipelines).

Reading degree `n_city ≈ log2(|Q_city|) ≈ 30` per planning step. Idempotent verifiable via three-check protocol per `05_canonical_math_anchor.md` §13. The block structure says: arterial-aware planning is anchor-faithful for city.
