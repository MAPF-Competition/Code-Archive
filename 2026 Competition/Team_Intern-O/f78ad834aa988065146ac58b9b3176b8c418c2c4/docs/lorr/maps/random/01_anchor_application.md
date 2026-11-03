# random — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X,
> `docs/anchors/07_negation_action_anchor.md` §11 + §17,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

Per `07_negation_action_anchor.md` §17 the indicator family is the same. For random the **goal-relevant subset** is large because there's no structural decomposition:

- `agent_at(r, v, t)` — full grid resolution required (no room/corridor abstraction available).
- `agent_orient(r, θ, t)` — 4 orientations.
- `z_{r,k,t}` — task service.
- `phase(r, k, t)` — 4-state phase per `01_problem_formulation.md` §6.1.

There is no natural "intermediate" predicate (no `agent_in_room`, no `agent_in_corridor`); the substrate slice operates at raw cell level.

**Goal-relevant fraction:** because tasks are ~uniformly distributed across the 3,687 free cells, *every* `agent_at` indicator is goal-relevant on some task. The substrate cannot prune the cell space.

## Generator set 𝒢 (action algebra)

Per §11, `g_S` actions; for random:

- `S_FW` — `|S| = 2` (cell flip).
- `S_CR / S_CCR` — `|S| = 2` (orientation flip).
- `S_pickup / S_complete` — `|S| = 1–2` (phase flip).

**Typical |S|** for random: same as other maps (2 per agent per tick). With team_size = 400 the global per-tick action support is `≈ 800`. The action algebra does NOT factor cleanly per spatial sub-region — `g_S = ⋃_r g_{S_r}` is the only decomposition, and the per-agent supports overlap (since multiple agents may flip indicators in the same cell across consecutive ticks).

**Multi-errand twist (random-specific):** when a task has 3 or 4 errands, the `phase(r, k, t)` atom is a 3- or 4-state automaton, not a 2-state one. The action support for `S_advance_errand` flips `phase(r, k, e_old, t) ↔ phase(r, k, e_new, t+1)`, `|S| = 2`. The composition rule `g_S ∘ g_T = g_{S △ T}` still holds.

## Closure substrate Σ_Π = μT_G

Backward closure starting from `B_0 = {G, Score, P_Π}`:

- **Level 0:** task-completion atoms (per task, per errand).
- **Level 1:** "agent at delivery cell carrying matching errand".
- **Level 2..D:** chain back through pickup cells of all errands, all the way to agent start positions.

The **closure depth** is bounded by the longest task path: `≤ 4 errands × diameter(125) ≈ 500 ticks`. Substrate dimension ≈ 3,687 cells × 4 orient × 500 ticks × 400 agents ≈ 3 × 10^9 raw indicators — large, but sparse (most are zero or implied). The HiGHS-resolvable slice is per-pricing-step `< 10^6` indicators.

## Quotient state space Q

Two states are quotiented iff every `Σ_Π` predicate agrees. For random:

- **Agent-permutation quotient is weak:** because no two agents have the same task assignment in general, swapping agents on the same cell creates a substrate-distinguishable state.
- **Cell-content multiset quotient:** for cells *not* on any agent's near-term path, the substrate doesn't care which agent is there. But "near-term path" includes all 400 agents' next ~10 cells, so the unaffected fraction is small.

Effectively `|Q_random| ≈ |S_random|` — random has the **least quotient compression** of any map. This is why the substrate is naturally bigger here: there's nothing to fold.

## Receipt shape

```
RandomClosureReceipt {
    pipelines: Vec<Vec<Cell>>,          // agent_start -> task_hotspot
    betweenness_ranking: Vec<(Cell, f32)>,  // top-N highest-betweenness cells
    avoid_cells: HashSet<Cell>,         // cells to deprioritize in routing
    upper_cut: PigeonHoleCut {
        // weakest cut of all maps: |free_cells|/2 (one agent per ~2 cells max)
        max_concurrent_agents: u32,
    },
}
```

The pigeonhole upper cut is **weak** for random — there's no `|E| = 352`-style sharp bound. The interesting sub-receipt artefact is the **betweenness ranking**: high-betweenness cells (cells lying on many shortest paths) are the ones whose congestion most degrades global throughput. Compute via Brandes' algorithm in preprocessing.

## Information matrix 𝕀_{Π_random, G}

Per `06_physics_information_matrix.md` §X:

- **Hadamard residual = 0** trivially.
- **Rank-one structure** of the projector `Π_n^∗` does NOT factor into spatial blocks (no rooms / corridors). It's monolithic.
- The information matrix is **dense** in the sense that off-diagonal entries `𝒾^∗(A, B)` are non-trivial across most atom pairs — there's no sparsity to exploit at the algebra level.

Reading degree `n_random ≈ log2(|Q_random|)` ≈ 35 per planning step (large). The projector is idempotent in principle (verifiable by the three checks per `05_canonical_math_anchor.md` §13), but the computational cost of even forming a representative slice is non-trivial — random is the map where the **substrate solve A2.2 hurts most**.

The framework predicts: random benefits least from per-map receipts and most from the full Dantzig-Wolfe substrate solve (A2.2). This matches the empirical leaderboard signal (random-A 0.763 is already strong; the headroom is small).
