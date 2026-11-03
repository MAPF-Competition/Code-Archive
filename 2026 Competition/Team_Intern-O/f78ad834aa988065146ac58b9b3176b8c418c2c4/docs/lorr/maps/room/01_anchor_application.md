# room — OPOCH framework application

> Per `docs/anchors/05_canonical_math_anchor.md` §11–§13,
> `docs/anchors/06_physics_information_matrix.md` §X,
> `docs/anchors/07_negation_action_anchor.md` §11 + §17,
> `docs/anchors/02_engg_anchor.md` §3 + §12.

## Atom set 𝒜

Per `07_negation_action_anchor.md` §17 the indicator family `(x_{r,v,t}, y_{r,u,v,t}, z_{r,k,t})` applies. For room the **goal-relevant subset** has natural decomposition:

- `agent_at(r, v, t)` — ditto §17.
- **`agent_in_room(r, R, t)`** — *derived* from `agent_at` via the room-decomposition function `room_of(v)`. Anchored as a closure-substrate observable in `μT_G` because intra-room movement is mostly indistinguishable.
- `traverse_doorway(r, d, t)` — flips when robot crosses doorway `d`. **Critical** atom: doorways are 1-bit-per-tick channels.
- `pickup_in_room(r, k, R, t)` / `pickup_in_doorway(r, k, d, t)` — task service, room/doorway-localised.

Predicate-grain extraction (per `07_negation_action_anchor.md` §18 — though §18 is ARC-flagged, the same predicate-grain principle applies here): the right level of abstraction is **doorway × room × task-phase**, not raw `(cell × tick)`.

## Generator set 𝒢 (action algebra)

Per §11, `g_S` actions; for room:

- `S_FW` (intra-room) — flips `agent_at(r, v_old, t) ↔ agent_at(r, v_new, t+1)`. **|S| = 2.** Common, low-cost.
- `S_FW` (through doorway) — additionally flips `traverse_doorway(r, d, t)` and `agent_in_room(r, R_old, t) ↔ agent_in_room(r, R_new, t+1)`. **|S| = 4.** Rare, expensive (doorway capacity = 1).
- `S_CR / S_CCR` — orientation flips. **|S| = 2.**
- `S_pickup / S_complete` — phase flips. **|S| = 1–2.**

**Typical |S|** on room: most ticks `|S| = 2` per agent (intra-room movement); a doorway transit costs `|S| = 4`. With team_size = 150 the global per-tick action support is `≈ 300` (mostly intra-room).

The action algebra factors **per-room** when no agent is at a doorway: the global `g_S` decomposes as `g_{S_R1} ∘ g_{S_R2} ∘ ... ∘ g_{S_R16}`. This is the algebraic root of why **per-room scheduling is cheap**.

## Closure substrate Σ_Π = μT_G

Backward closure starting from `B_0 = {G, Score, P_Π}`:

- **Level 0:** task-completion atoms.
- **Level 1:** "agent at task delivery cell" + "carrying matching task".
- **Level 2:** "agent at task pickup cell with capacity" → traces backward through doorway transits.
- **Levels 3..D:** chain of doorway transits all the way back to the agent's initial room.

The **closure depth** is bounded by the maximum number of room-traversals on any task path. With 16 rooms in a 4×4 arrangement, max room-traversals = 6 (Manhattan diagonal). Substrate dimension ≈ 16 rooms × 50 doorways × 50 ticks × 150 agents ≈ 6 M raw indicator bits, but the **room-quotient** collapses this to ~16 × 50 × 50 ≈ 40,000 substrate-relevant bits.

## Quotient state space Q

Two states are quotiented iff every closure predicate agrees. For room:

- **Intra-room agent permutations** quotient: as long as the multiset of `(agent_at, task_assignment)` pairs in a room is identical, the substrate cannot tell them apart.
- **Doorway-occupancy state** does NOT quotient: which agent is *in transit* through a doorway is a substrate-level distinction.
- **Task-phase vector** does not quotient.

So `|Q_room| = (intra-room permutation classes) × (doorway-occupancy patterns) × (phase vector)`. The intra-room quotient is the **dominant compression** — for a room with 10 agents and uniform task assignments, `10! ≈ 3.6M` raw states collapse to 1 quotient class.

## Receipt shape

```
RoomClosureReceipt {
    rooms: Vec<RoomDescriptor>,                // 16 rooms, each with bounding box + cell list
    doorways: Vec<DoorwayDescriptor>,          // (cell, room_a, room_b, capacity=1)
    pipelines: Vec<Vec<Cell>>,                 // agent_start -> task_hotspot via doorway sequence
    doorway_capacity_per_tick: HashMap<DoorwayId, u8>,
    upper_cut: PigeonHoleCut {
        // at any tick, ≤ |doorways| transits — strongest cut for this map
        max_concurrent_doorway_traffic: u32,   // == |doorways|
    },
}
```

The `|doorways|` count for `room-64-64-16` is approximately **24–32** (need to enumerate during preprocessing); this is the analogue of `|E| = 352` for warehouse. The pigeonhole upper cut is **strict** and **easy to verify** — replay-PASS becomes "no doorway saw two agents in the same tick".

## Information matrix 𝕀_{Π_room, G}

Per `06_physics_information_matrix.md` §X:

- **Hadamard residual** is zero on Boolean indicators.
- **Block-diagonal rank-one structure:** the projector `Π_n^∗` decomposes per-room, with off-diagonal coupling through doorway-transit atoms. So the global information matrix is a **block-banded rank-1 sum** with 16 diagonal blocks (one per room) and ~24–32 off-diagonal coupling blocks (one per doorway).
- The block structure is the math foundation for the audit A11 strategy "per-instance class" — room is a **modular** packet, the matrix tells us the modules.

Reading degree `n_room ≈ log2(intra-room permutation classes × doorway transit states)` ≈ 25 per planning step. Idempotence verifiable via the three-check protocol per `05_canonical_math_anchor.md` §13.
