# maze — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X,
> `docs/anchors/07_negation_action_anchor.md` §11 + §17,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

The packet `Π_maze` is the LoRR binary-resource packet specialised to `maze-32-32-2`. Per `07_negation_action_anchor.md` §17, the substrate variables are indicators; the natural atom families on this map are:

- `agent_at(r, v, t)` — robot `r` occupies free cell `v` at tick `t`. (`x_{r,v,t}` in §17 / engg §12.)
- `traverse(r, u, v, t)` — robot `r` executes edge `(u,v)` starting at tick `t`. (`y_{r,u,v,t}`.)
- `pickup(r, k, t)` / `deliver(r, k, t)` — task service indicators. (`z_{r,k,t}`.)
- `phase(r, k, t) ∈ {unassigned, assigned, locked, completed}` per `01_problem_formulation.md` §6.1.

**Goal-relevant subset for maze:** because corridors have `degree(v) = 2` for the majority of free cells, **most `traverse` indicators are redundant** with `agent_at`. The substrate `Σ_{Π_maze} = μT_G` collapses traversal to "agent-at-corridor + direction-of-motion". The minimal non-redundant atom family is:

```
𝒜_maze = { agent_at(r, v, t) : v ∈ Free, t ∈ [0,H) }
       ∪ { agent_orient(r, θ, t) : θ ∈ {N,E,S,W}, t ∈ [0,H) }
       ∪ { z_{r,k,t} : k ∈ Tasks, t ∈ [0,H) }
```

Edge / phase atoms are derivable from these via the closure step.

## Generator set 𝒢 (action algebra)

Per `07_negation_action_anchor.md` §11, every legal transition is `g_S : ε_i ↦ -ε_i if i ∈ S else ε_i`. For maze the **action support** `S` is highly localized:

- `S_FW(r, t)` — flips `agent_at(r, v_old, t)`, `agent_at(r, v_new, t+1)`, possibly `traverse(r, v_old, v_new, t)`. **|S| = 2 or 3.**
- `S_CR(r, t) / S_CCR(r, t)` — flips two `agent_orient` bits. **|S| = 2.**
- `S_W(r, t)` — flips `agent_at(r, v, t) → agent_at(r, v, t+1)` (no spatial change). **|S| = 2 or 0** under gauge.
- `S_pickup(r, k, t)` — flips `phase(r, k) : unassigned → locked`, `z_{r,k,t}`. **|S| = 2.**
- `S_complete(r, k, t)` — flips `phase(r, k) : locked → completed`. **|S| = 1.**

**Typical |S|** on maze: **2–3** per agent per tick. The composition `g_S ∘ g_T = g_{S △ T}` (§11) means the global per-tick action is `g_{∪_r S_r}` with size `≤ 3 × team_size = 120` for maze-A (`team=40`). This is *small* — the substrate's information-matrix slice has few simultaneously flipping bits, so per-tick updates touch a sparse Walsh support.

## Closure substrate Σ_Π = μT_G

Initialise on `B_0 = {G, Score, P_Π}` where `G = ⋂_k completed(k)` and `P_Π = 𝒜_maze`. Backward closure through `f ∘ F_a` for each action `a ∈ 𝒢` yields:

```
B_1 = B_0 ∪ {predicates that one legal action away reach completion}
B_2 = ...
μT_G = ⋃_n B_n
```

For maze the **dominant new predicates** at each level are *corridor-occupancy chains*: "if at junction `J` heading east at `t`, then will be at the next junction `J'` at `t + dist(J, J')`". Because corridors are deterministic (only forward or wait), the closure depth is bounded by the **diameter ÷ corridor-segment length** ≈ 142 / 5 ≈ 30 chained segments.

**Substrate dimension (relevant slice):** the goal-closed Walsh algebra restricted to `agent_at` predicates has rank approximately `|Free| × |H_planning|` ≈ 666 × 50 ≈ 33,000 indicator bits per instance — modest, well within HiGHS reach for A2.2.

## Quotient state space Q

Per `02_engg_anchor.md` §4, two states `s, s' ∈ S` are quotiented iff every predicate in `Σ_Π` agrees on them. For maze:

- Two configurations with the **same agent-cell multiset and same task phase vector** but different *orientations* are NOT quotiented (rotation changes the next legal `FW`).
- Two configurations differing in `agent_at(r1, v) / agent_at(r2, v)` (i.e. swapping two interchangeable agents on the same corridor) **are** quotiented if both agents have identical task assignments on that corridor — no predicate distinguishes them.
- Two configurations with agents on **disjoint corridor segments**, both off any junction, are quotiented modulo the agent permutation within each segment.

So `|Q_maze| << |S_maze|` — the corridor structure provides natural symmetry classes the planner should respect.

## Receipt shape

Per `02_engg_anchor.md` §9 the receipt is `(answer, witness, replay, upper, residual, status)`. For maze the natural `MapClosureReceipt` extension:

```
MazeClosureReceipt {
    corridor_segments: Vec<CorridorSegment>,    // contiguous degree-2 runs
    junctions: Vec<Cell>,                        // degree >= 3 free cells
    pipelines: Vec<Vec<Cell>>,                   // agent_start -> task_hotspot paths (A6)
    junction_capacity: HashMap<Cell, u8>,        // # of free 4-neighbours
    upper_cut: PigeonHoleCut {
        // at any tick, ≤ |junctions| agents can transit a junction
        max_concurrent_junction_traffic: u32,
    },
}
```

The **upper-bound certificate** for maze is naturally the **junction-throughput pigeonhole**: a junction admits at most 1 transit per tick (vertex collision), so `Σ_t pickups ≤ junctions × planning_horizon ÷ avg_segment_length`. Far less interesting than warehouse's `|E| = 352` cut, but still verifiable.

## Information matrix 𝕀_{Π_maze, G}

Per `06_physics_information_matrix.md` §X, the packet-restricted information matrix `𝕀_{Π,G} = Σ_Π = μT_G` is the slice of `𝒾_∞^∗` indexed by atoms in 𝒜_maze. At reading degree

```
n_maze = log2(|Q_maze|)  ≈  log2(666 × 4 × 4!^40)  ≈  18 (per planning step)
```

the projector `Π_n^∗ = 2^{-n} s_n s_n^T` is idempotent (verifiable by the three-check protocol per `05_canonical_math_anchor.md` §13). For maze:

- **Hadamard residual = 0** trivially — the `agent_at` indicator vector is a Boolean observable with finite Walsh support.
- **Rank-one structure** is *partial*: the full projector is rank-1 over the actuality character `s_∗`, but the *substrate-restricted* slice for maze decomposes into rank-1 sub-blocks per *connected corridor component*. There are ~10–20 such components on `maze-32-32-2`. Each component is its own rank-1 idempotent — the global projector is a block-diagonal sum.

This block structure is the math reason why **per-corridor scheduling is anchor-faithful**: the closure's natural decomposition is into corridor-local sub-projectors.
