# game_orz — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X,
> `docs/anchors/07_negation_action_anchor.md` §11 + §17,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

For game_orz:

- `agent_at(r, v, t)` — full grid resolution but only over the 96,603 free cells.
- **`agent_in_zone(r, Z, t)`** — derived; orz has natural "open zones" (clearings) connected by chokepoints. Zone decomposition needed at preprocessing.
- `traverse_chokepoint(r, c, t)` — flips when robot crosses a chokepoint.
- `z_{r,k,t}` and `phase(r, k, t)` per `01_problem_formulation.md` §6.1.

**Goal-relevant subset:** because tasks are sparse (7,200 over 96,603 free cells = 7.4%), the substrate prunes to **task-cells + chokepoint-cells + their geodesic union**.

## Generator set 𝒢 (action algebra)

Per `07_negation_action_anchor.md` §11, `g_S` actions:

- `S_FW` — `|S| = 2` (cell flip).
- `S_FW` (across chokepoint) — `|S| = 3` (also flips zone membership atom).
- `S_CR / S_CCR` — `|S| = 2`.
- `S_pickup / S_complete` — `|S| = 1–2`.

**Typical |S|** for orz: 2 per agent per tick. With team_size = 1,800, global per-tick action support is ~3,600 — comparable to fulfillment's 5,000-7,500 but spread over a much sparser free-cell graph.

The action algebra **factors per-zone** when no agent is at a chokepoint. Number of zones on `orz900d` is uncharacterized — needs preprocessing to enumerate. Estimate: 20–60 zones based on visual inspection of the .map.

## Closure substrate Σ_Π = μT_G

Backward closure:

- **Level 0:** task delivery occupancy.
- **Level 1:** "agent at delivery cell carrying task k".
- **Levels 2..D:** chained chokepoint traversals back to start.

Closure depth ≈ longest task path / chokepoint-spacing ≈ 3500 / 100 ≈ 35 chained zones. Substrate dimension ≈ 96,603 × 4 × 50 × 1,800 ≈ 3.5 × 10^10 raw indicators — large but only the task-relevant slice matters (~10^7 in practice).

## Quotient state space Q

For orz:

- **Intra-zone agent permutations:** quotient (open zones don't distinguish agents).
- **Chokepoint-traversal state:** does NOT quotient.
- **Phase vector:** doesn't quotient.

Quotient compression similar to room — zones are the analogue of rooms, chokepoints of doorways. Estimated `|Q_orz| / |S_orz| ≈ 10^-3` to 10^-2.

## Receipt shape

```
GameOrzClosureReceipt {
    zones: Vec<ZoneDescriptor>,             // zones found by free-cell flood-fill cut at chokepoints
    chokepoints: Vec<Cell>,                 // narrow passes (degree drops to 1-2)
    pipelines: Vec<Vec<Cell>>,              // agent_start -> task_hotspot
    chokepoint_capacity: HashMap<ChokepointId, u8>,
    upper_cut: PigeonHoleCut {
        max_concurrent_chokepoint_traffic: u32,
    },
}
```

The chokepoint-capacity-based pigeonhole cut is **strong** for orz — chokepoints are the narrowest free passages and admit at most 1 transit per tick. We expect ~20–40 chokepoints on this map.

## Information matrix 𝕀_{Π_orz, G}

Per `06_physics_information_matrix.md` §X:

- **Hadamard residual = 0**.
- **Block-banded rank-one structure:** zones are the blocks, chokepoints are the off-diagonal couplings. Like room and city but with **larger blocks** (zones can be 1000+ cells) and **fewer of them** (~30 zones vs 16 rooms).
- The information matrix has medium sparsity — denser than warehouse (because no clean E/S structure) but sparser than random (because zone decomposition exists).

Reading degree `n_orz ≈ log2(|Q_orz|) ≈ 28` per planning step. Idempotent verifiable per the three-check protocol per `05_canonical_math_anchor.md` §13.
