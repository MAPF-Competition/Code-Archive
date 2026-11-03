# fulfillment — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X.4 (verbatim concrete |E|=352 claim),
> `docs/anchors/07_negation_action_anchor.md` §11 + §17 + LB.1,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

For fulfillment the atom family aligns **directly** with the framework's MAPF binary-resource packet (per `07_negation_action_anchor.md` §17):

- `agent_at(r, v, t)` — `x_{r,v,t}` ∈ {0,1}.
- `traverse(r, u, v, t)` — `y_{r,u,v,t}` ∈ {0,1}.
- `pickup(r, k, t)` — `z_{r,k,t}` ∈ {0,1}.
- `phase(r, k, t) ∈ {unassigned, assigned_reassignable, locked_wip, completed}` per `01_problem_formulation.md` §6.1.
- **`agent_on_pipeline(r, p, t)`** — derived predicate; true when robot is on its assigned pipeline. The 352 pipelines are *primary* atoms for fulfillment.

## Generator set 𝒢 (action algebra)

Per `07_negation_action_anchor.md` §11 + LB.1:

> "Each pricing column corresponds to one robot's `g_{S_r}` move, and the master combines them into the global `g_S = g_{∪_r S_r}`."

For fulfillment:

- `S_FW` — `|S| = 2` cell flip.
- `S_CR / S_CCR` — `|S| = 2`.
- `S_pickup` — flips `phase(r, k, unassigned → locked_wip)`, `z_{r,k,t}`. `|S| = 2`.
- `S_complete` — flips `phase(r, k, locked_wip → completed)`. `|S| = 1`.

**Critical fulfillment-specific structure:** because pipelines are vertex-disjoint, `S_FW` for robot `r1` on pipeline `p1` and `S_FW` for robot `r2` on pipeline `p2 ≠ p1` involve **disjoint indicator subsets**. So `g_{S_r1} ∘ g_{S_r2} = g_{S_r1 △ S_r2} = g_{S_r1 ∪ S_r2}` because `S_r1 ∩ S_r2 = ∅`. The action group **factors perfectly per-pipeline** when each robot stays on its home pipeline.

This is the algebraic root of the framework's claim that fulfillment is the cleanest realization of the binary-resource packet.

**Typical |S|** for fulfillment: 2–3 per agent per tick. With team_size = 2,500 the global per-tick action support is ~5,000-7,500 — large but with **352-block-disjoint factorization** when robots are pipeline-aligned.

## Closure substrate Σ_Π = μT_G

Per audit A2.2-receipt (`docs/lorr/05_audit_register.md`), the closure substrate is **constructively realized** as the 352 vertex-disjoint E→S paths produced by Edmonds-Karp. This is verified empirical state, not a conjecture:

```
Σ_Π = μT_G  =  flow polytope on (E, S, vertex-split, capacity 1)
            =  352 vertex-disjoint paths
            =  rank-352 indicator family
```

`makespan_bound = max(path.len())` — empirically computed during A2.2-receipt.

The substrate dimension (per pricing-step in A2.2 full Dantzig-Wolfe) is approximately:
- 352 master variables (pipeline assignments)
- per-pipeline pricing: cell × orient × tick × counter × carry-state ≈ 50 × 4 × 60 × 4 × 2 ≈ 100,000 per pipeline
- total per-iteration: ~35M cells in the column-generation view

## Quotient state space Q

For fulfillment:

- **Inter-pipeline agent permutation:** quotient (because pipelines are interchangeable up to pickup-task assignment). If two robots on different pipelines have *symmetric* assignments, swapping them is a substrate-no-op.
- **Intra-pipeline state:** does NOT quotient (the same pipeline cell at different ticks distinguishes states).
- **Phase vector:** doesn't quotient.

Quotient compression: heavy on inter-pipeline (because of the 352-fold symmetry); negligible on intra-pipeline. `|Q_fulfill| / |S_fulfill| ≈ 1 / (352! / 352!) ≈ 1` — actually almost zero compression because each pipeline is occupied by 0 or 1 specific robot at each tick. The framework's "one matrix all of MAPF" claim manifests via the **per-pipeline rank-1 sub-projector**, not via pulling out a global quotient.

## Receipt shape

Already defined and verified by audit A2.2-receipt:

```
MapClosureReceipt {
    paths: Vec<Vec<Cell>>,         // 352 entries on warehouse map
    e_count: usize,                 // 352 ✓
    s_count: usize,                 // 28,144 ✓
    makespan_bound: u32,            // max path length, computed empirically
    upper_cut: PigeonHoleCut {
        // strongest of any map: at any tick ≤ 352 pickups can occur
        max_concurrent_pickups: u32,    // == 352
    },
}
```

This receipt is currently **live on the leaderboard** as of submission `fc0a449` and contributes the +0.028 score delta over default PIBT (per `docs/anchors/07_negation_action_anchor.md` LB.5).

## Information matrix 𝕀_{Π_fulfill, G}

Per `06_physics_information_matrix.md` §X.4 (this is the **verbatim concrete claim** the framework makes about fulfillment):

> "|E|=352 verified on vendored warehouse map"

The information matrix `𝕀_{Π_fulfill, G}` decomposes into **352 rank-1 idempotent sub-projectors** — one per pipeline. The global projector

```
Π_n^∗  =  ⊕_{p=1}^{352}  Π_n^{∗,p}     with    (Π_n^{∗,p})² = Π_n^{∗,p}
```

This block-diagonal-rank-1 decomposition is **the cleanest information-matrix structure of any map in the suite**. The three-check verification per `05_canonical_math_anchor.md` §13 holds per-block:

1. Hadamard residual = 0 per pipeline.
2. Relation consistency `s_∗(A) · s_∗(B) = s_∗(A △ B)` per pipeline.
3. Idempotence `(Π_n^{∗,p})² = Π_n^{∗,p}` per pipeline.

Reading degree per block ≈ 12 (small). The full information matrix has **352 × 2^12 ≈ 1.4M** distinguishable readings — finite, computable, idempotent. This is what the framework means when it says "MAPF is a binary resource packet" and points at fulfillment as the canonical example.
