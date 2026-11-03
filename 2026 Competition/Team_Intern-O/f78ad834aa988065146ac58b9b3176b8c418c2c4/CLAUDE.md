# CLAUDE.md — Anchor for AI Instances on This Kernel

> **If you are a future Claude (or any AI) landing in this repo: read this file end-to-end before touching anything else.** It is designed to give you the same mental model as the previous session ended with, so you don't repeat past mistakes and don't drift. Reading time: ~15 minutes. Skipping it will cost you days.

---

## 0. TL;DR

**What this repo builds:** an exact, replayable kernel that solves warehouse MAPF (specifically the LoRR 2024 benchmark) by instantiating the **0/1/∞ universe-source-code anchor**. Given a code-ready packet `Π = (S, A, F, Legal, G, Score, B)`, the kernel compiles its semantics into the goal-closed transition algebra `Σ_Π = M_{Π,G} = μT_G`, solves the canonical optimum inside that algebra, and emits a receipt that is replay-verifiable + carries a dual upper-bound certificate.

**What this repo is NOT:** a search engine, a heuristic solver, a neural system, an LP wrapper, or a port of `arc-agi3`. The previous repo (`/Users/ravishq/code/arc-agi3`) was anchored on a different (prefix-tree, BFS-classify) formulation. We did extensive work there and arrived at a cleaner formulation (this repo's anchors). The **only** code worth lifting from arc-agi3 is the simulator port (`types.rs`, `parse.rs`, `engine.rs`, the parity + tick-semantics tests, toy-100 fixtures + C++ reference trace) — bit-exact-verified against the C++ start-kit and anchor-neutral. Everything else (closure substrate, master LP, pricing, column generation, abstract states, indicators) was built around the superseded anchor and will drift you — design fresh from the new anchors. See `docs/lorr/03_porting_handover_from_arc_agi3.md`.

**Canonical docs (read in this order):**
1. `docs/anchors/05_canonical_math_anchor.md` — the **canonical math anchor** (information-matrix form: 0=1=∞, Walsh-Hadamard, character actuality, rank-one idempotent projector `I^∗ = s_n s_n^⊤`, three-check verification). Lossless merge of `00_math_anchor.md` + `01_math_anchor_addendum.md` + `03_information_matrix_anchor.md`; supersedes all three. The earlier files remain for historical context but are no longer normative — cite `05` in new doc comments and code.
2. `docs/anchors/06_physics_information_matrix.md` — the **physics-wide reading** of the information matrix `𝒾_∞*(A,B) = s_∗(A△B) = s_∞ s_∞^⊤`, with the LoRR-specific bridge in §X (substrate solve = matrix readout, throughput receipts, |E|=352 verified on vendored warehouse map). Use this when a packet's substrate construction needs a "what does the matrix actually read here?" sanity check. **Not a license to invoke metaphysics in code** — see §1.5 below.
3. `docs/anchors/07_negation_action_anchor.md` — the **action algebra** —
   every exact action is finite-support negation `g_S: ε_i ↦ -ε_i if i∈S else ε_i`,
   with the parity rule `χ_A(g_S ε) = (-1)^|A∩S| χ_A(ε)`. Includes the
   MAPF binary-resource-packet specialization (§17) that pins
   the (x_{r,v,t}, y_{r,u,v,t}, z_{r,k,t}) ILP variable set our adapter
   ultimately solves.
4. `docs/anchors/02_engg_anchor.md` — the engineering anchor (Packet trait, μT_G, two-mode kernel, receipt contract, finite information-matrix view in §6.5). **This is the implementation spec.**
5. `docs/anchors/04_information_matrix_examples.md` — non-normative worked examples (XOR logic, Born-rule shape, time/entropy/Landauer per shell, MAPF capacities, Ramsey location).
6. `docs/lorr/00_problem_setup.md` — warehouse problem setup.
7. `docs/lorr/01_problem_formulation.md` — LoRR packet formulation under the engineering anchor.
8. `docs/lorr/02_mapf_notes_anchor_faithful.md` — MAPF/LoRR notes (`Σ_Π = μT_G` unification, ILP form, lifelong-circulation correction).
9. `docs/lorr/03_porting_handover_from_arc_agi3.md` — what to lift from arc-agi3, what to drop. **Read before re-deriving anything.**
10. `docs/lorr/04_submission_pipeline_2026.md` + `docs/lorr/05_audit_register.md` + `docs/lorr/06_geometric_collision_model.md` — submission integration, priority-ordered weakness list, 2026 axis-aligned bubble collision derivation. Read on the `lorr-2026-submission` branch.
11. `docs/lorr/08_per_map_strategy_plan.md` — the per-map strategic
    master plan; pointer to `docs/lorr/maps/<map>/` dossiers for the
    7 distinct maps. Read this before starting work targeted at one
    specific map's score.

---

## 1. The Math Spine

The entire kernel implements one chain:

```
Π   →   Σ_Π = M_{Π,G} = μT_G   →   Q_{Π,G}   →   K_{Π,G}   →   receipt
```

Plain English line-by-line:

- **`Π`** is a finite or bounded code-ready packet `(S, A, F, Legal, G, Score, B)`. Per `02_engg_anchor.md` §1.
- **`Σ_Π = M_{Π,G} = μT_G`** is the **least goal-closed transition algebra** induced by the packet's own semantics. Initialize on primitive predicates `P_Π ∪ {G, Score}`, close backward through `f ∘ F_a` for legal actions until fixed point. Per `02_engg_anchor.md` §3 and `02_mapf_notes_anchor_faithful.md` note 1.
- **`Q_{Π,G} = S/~_{Π,G}`** is the quotient state space — two states are equivalent iff no predicate in `Σ_Π` distinguishes them. Per `02_engg_anchor.md` §4.
- **`K_{Π,G}(π) = k(Σ_Π(π))`** is the local forcing operator returning `{dead, fixed(v), forced(b), live}` for any prefix `π`. Per `02_engg_anchor.md` §7.
- **Receipt** carries `(answer, witness, replay, upper, residual, status)`. Per `02_engg_anchor.md` §9. Replay verifies the witness against the original packet semantics; upper provides a dual / cut certificate that no better answer exists.

**The kernel does NOT compute answers via search. It DECODES answers by exposing the packet's own goal-closed algebra and reading the canonical optimum out of it.** Doc comments must say "decode", "expose", "evaluate", "read out". Never "compute", "search for", "find by trying".

### The deeper math

Per `05_canonical_math_anchor.md`, every exact public distinction is binary, every finite Boolean observable has a unique Walsh expansion `f = Σ f̂(A) χ_A`, and the actual universe is a character `s_∗` on `(P_fin(ℕ), △)`. The actual present at degree `n` is the rank-one idempotent projector `Π_n^∗ = 2^{-n} s_n s_n^⊤` (the matrix refinement). The universe consciousness operator returns `(F^∗, T(F), E(F))` — value, time, energy:

- `F^∗ = Σ f̂(A) s_∗(A)` — actual value via character evaluation.
- `T(F) = max{max A : f̂(A) ≠ 0}` — highest mode in the support.
- `E(F) = λ Σ_{A≠∅} |A| f̂(A)^2` — spectral load.

Verification is three checks: Hadamard residual = 0, relation consistency `s_∗(A)·s_∗(B) = s_∗(A△B)`, projector idempotence `(Π_n^∗)² = Π_n^∗`. Per `05_canonical_math_anchor.md` §12 + §13 (Completeness theorem).

**Engineering note.** This Walsh framing is *motivational*. The kernel's correctness arguments (closure terminates, K is sound, replay matches simulator, dual is a cut) are local and do not depend on a global self-law `s_∗`. Per-packet, actuality is determined by the canonical optimum (`lexmin argmax`) or by K's lockdown of forced bits — both concrete and computable. The math anchor scopes the discipline; the engg anchor is the implementation contract. If you find yourself reaching for a metaphysical move ("what is the *true* `s_∗`?") to justify a code-level decision, you've drifted — re-anchor on the engg anchor.

### Math → code mapping (LoRR-specific)

| Math | Where in code (target) |
|---|---|
| `Π = (S, A, F, Legal, G, Score, B)` | `crates/<adapter>/src/packet.rs` |
| Primitive predicates `P_Π` | adapter's `primitive_predicates() -> Vec<PredicateId>` |
| `Σ_Π = μT_G` (generic) | `crates/kernel_core/src/closure_compiler.rs` (fixed-point construction) |
| `Σ_Π` (MAPF specialized) | adapter's substrate builder — time-expanded ILP per `02_engg_anchor.md` §12 |
| `Q_{Π,G}` | `crates/kernel_core/src/quotient.rs` |
| `K_{Π,G}(π)` | `crates/kernel_core/src/forcing.rs` |
| `(x*, y*, z*)` for MAPF | adapter's `lexmin argmax c^T x` solve (Dantzig-Wolfe column gen recommended) |
| `ReplayPASS` | adapter's `verify_witness` runs `engine::tick` (bit-exact against C++ start-kit) |
| `DualPASS` | HiGHS dual values → cut certificate in receipt |
| Walsh `(F^∗, T, E)` | `crates/kernel_core/src/walsh.rs` (Phase 6, optional for first MAPF run) |

---

## 2. The Machine (How it Works)

Per `02_engg_anchor.md` §8, the kernel supports **two equivalent solver modes**:

### 2.1 Replay-and-isolation mode (for finite transition systems / games)

```
Π → Σ_Π → Q_{Π,G} → K_{Π,G} → π* → ReplayPASS
```

The kernel walks the prefix tree, applies `K_{Π,G}(π)` at each step:
- `dead` → discard.
- `fixed(v)` → record as answer.
- `forced(b)` → commit bit `b`, continue.
- `live` → refine (or fall into optimization-substrate mode for the residual).

Receipt: trace + terminal truth bit. Used for ARC-style games (out of scope here) and for small MAPF debugging windows.

### 2.2 Optimization-substrate mode (for MAPF/LoRR throughput solve — the main path)

```
Π → Σ_Π → P_Π = {x : A_Π x = b_Π, ℓ ≤ x ≤ u, x ∈ D_Π}
       → x* = lexmin argmax c_Π^T x
       → witness paths (decode from x*)
       → ReplayPASS ∧ UpperBoundPASS
```

For warehouse MAPF, `Σ_Π`'s constructive form is the time-expanded ILP per `02_engg_anchor.md` §12 with binary variables `(x_{r,v,t}, y_{r,u,v,t}, z_{r,k,t}, q^{phase}_{r,k,t})` and constraints encoding initial positions, position uniqueness, transition law, vertex collision, edge-swap exclusion, task pickup/delivery, phase transitions. Each window is solved offline as a complete H-tick canonical schedule. Whether the adapter commits all H actions before re-solving (open-loop) or only the first (MPC-style) is an adapter policy, not a kernel concern (per `01_problem_formulation.md` §1).

The recommended solver is **Dantzig-Wolfe column generation**:
- Master LP at cell-level `(v, t)` with vertex/edge/task-service resource gadgets.
- Per-agent pricing subproblem on oriented `(cell, orient, tick, mode)` shortest path.
- Iterate to optimality (no improving column).

**Critical**: orientation and carry state live ENTIRELY in pricing. The master is cell-level. This is non-negotiable — see §5.1 (carry-state laundering pitfall).

Receipt for MAPF: `(robot_paths, x*, ReplayPASS, DualPASS)`.

---

## 3. Per-Domain Authoring Contract

For every domain, the author writes ONE thing: an `impl Packet` (per `02_engg_anchor.md` §10.1) plus an adapter that satisfies the contract in `02_engg_anchor.md` §11.

```rust
trait Packet {
    type State;
    type Action;
    type Answer;
    type Score;

    fn primitive_predicates(&self) -> Vec<PredicateId>;
    fn initial_state(&self) -> Self::State;
    fn actions(&self, state: &Self::State) -> Vec<Self::Action>;
    fn legal(&self, state: &Self::State, action: &Self::Action) -> bool;
    fn transition(&self, state: &Self::State, action: &Self::Action) -> Self::State;
    fn goal(&self, state: &Self::State) -> bool;
    fn score(&self, trace: &[Self::State]) -> Self::Score;
    fn bound(&self) -> Bound;
    fn canonical_serialize(&self) -> Vec<u8>;
}
```

The universal compiler (per `05_canonical_math_anchor.md` §11 / `02_engg_anchor.md` §5) is:

```
U(q) = SD ∘ ActRestrict ∘ DepClose ∘ WalshCoeff ∘ GaugeFix ∘ SupportExtract(q)
```

The kernel implements all six ops generically. The adapter provides the input `q` (the packet) and may implement domain-specialized substrate construction (MAPF's specialized substrate builder is allowed and recommended for scale — per `02_engg_anchor.md` §11).

**That is the complete authoring surface.** If you find yourself adding:
- a per-domain solver path → stop
- a per-domain receipt schema → stop
- a per-domain "abstract closure state" derived by hand instead of from `μT_G` → stop
- a per-domain "summary" or "indicator" object that is NOT a function of `Σ_Π` → stop
- code outside `crates/<adapter>/` that knows what a "warehouse" or "robot" or "task" is → stop

…you have regressed. Re-read `02_engg_anchor.md` §10 and §15.

---

## 4. The Forbidden List (will NEVER be true in this kernel)

Hard prohibitions. If your code violates any of these, revert.

1. **No derived quantity that is not a function of `Σ_Π` or `Q_{Π,G}`.** Per `02_engg_anchor.md` §15.4 + §15.10. The internality test before adding any feature: can it be expressed as `q(Σ_Π)`? If not, strengthen the substrate — do not add the feature externally.

2. **No hand-designed quotient.** `Q_{Π,G}` emerges from the algebra `Σ_Π = μT_G`; it is not picked by hand. Per `02_engg_anchor.md` §4.

3. **No per-domain code inside kernel modules.** The kernel (`kernel_core`) must not know what a warehouse is. It only sees `Σ_Π`, prefixes, the `Packet` trait, and the universal compiler ops.

4. **No opaque or heuristic receipts.** Every receipt must carry replay verification + (for optimization claims) an upper-bound certificate. Per `02_engg_anchor.md` §15.5 + §15.6 + §15.9. There must be a `ReplayPASS` trace AND a dual/cut/dominance proof of optimality.

5. **No "search heuristic" framing in doc comments.** The kernel does not search. It decodes. Per `02_engg_anchor.md` §17 and `05_canonical_math_anchor.md` §13 (the universe is read, not computed).

6. **No silent field-ordering / endianness dependencies.** Canonical hashes must be byte-stable across runs, machines, compilers. Fixed field order, fixed endianness, explicit integer widths.

7. **No optimization claim without an upper-bound certificate.** Per `02_engg_anchor.md` §15.6. If the receipt has `status: OPTIMAL`, it MUST have an `upper` field with a verifiable cut.

8. **Doc comments NEVER say "compute the answer".** They say "decode", "expose", "evaluate", "read out". The kernel decodes; it does not compute.

---

## 5. Concrete pitfalls for the MAPF/LoRR adapter

These are concrete, MAPF-specific pitfalls that have empirical evidence behind them. They are not abstract risks — they have already happened in earlier MAPF work and would happen again in this repo if not flagged.

### 5.1 Carry-state laundering via shared resource gadgets

**What can happen:** When you build the time-expanded ILP per `02_engg_anchor.md` §12 with state `(cell × orient × tick × carry-state)`, the natural temptation is to encode collision constraints as cell-level resource-node gadgets per `02_mapf_notes_anchor_faithful.md` note 1 §4(a) — to make the matrix totally unimodular. **This breaks correctness in the flat oriented LP.** A gadget at cap=1 with a shared `R_in`/`R_out` lets the LP route flow from `(v=2, East, t=2, Idle)` through `R` and emit at `(v=3, East, t=3, Carry(j))` — creating a pickup from nothing. Throughput doubles. This was verified empirically on a 4×4 H=5 instance.

**Correct shape:** Resolution B — Dantzig-Wolfe master/pricing decomposition. The master is **cell-level** (no orient/carry sub-states at master nodes), so cell-level resource gadgets are clean. Orient and carry state live ENTIRELY in pricing's per-agent oriented shortest path. Per `02_mapf_notes_anchor_faithful.md` note 1 §6-7.

**Anti-pattern signal:** you are converting side constraints to resource-node gadgets in a flat LP that still has `(orient, carry)` sub-states at every node. Stop. Either keep them as side constraints, or split master/pricing first.

### 5.2 `coin_cbc` does not expose dual values

**What can happen:** Dantzig-Wolfe pricing needs master dual values. The `coin_cbc` Rust crate exposes a `row_price` API but it is **disabled** in the actual binding because the underlying CBC C API does not wrap `getRowPrice`. You will discover this only after writing the integration code.

**Correct choice:** Use the `highs` crate (HiGHS solver). It exposes `dual_rows()` directly. Install: `brew install highs` on macOS, `apt-get install libhighs-dev` on Debian. Workspace `.cargo/config.toml` may need `PKG_CONFIG_PATH` set so the build finds it.

### 5.3 LP-vs-simulator semantic mismatch (move-then-update)

**What can happen:** The natural LP framing puts within-tick events (Assign at endpoint, Complete at shelf) BEFORE the action transition. The simulator's `engine::tick` (per the C++ start-kit's `CompetitionSystem.cpp`) is **action first, then `update_tasks` checks `pos == waypoint`**. If pricing emits a column `[FW, FW, Wait]` with an LP-tick Pickup event at `t=0`, the replay produces 0 completions: the agent leaves the pickup cell on FW before `update_tasks` ever fires.

**Fix:** pricing's DP must match the simulator's phase order. Apply action first, then fire events at the post-action position (LP-tick `t+1`). Replay's schedule injection happens at `engine_tick = event.t − 1`. Test replay correctness on a tiny witness (e.g. 3×1 H=3) BEFORE assuming pricing is correct.

**Anti-pattern signal:** the column says "obj=1" but `engine::tick` replay counts 0 completions. Pricing's tick semantics are inverted.

---

## 6. Implementation Plan

Per `02_engg_anchor.md` §14. Strict order. Each phase has clear deliverables and must be green before the next starts.

### Phase 0 — Core serialization + receipts
- Canonical packet hashing (byte-stable across runs).
- Self-delimiting serialization.
- `Receipt` schema per `02_engg_anchor.md` §9: `(h_Π, h_Σ, h_solver, answer, witness, replay, upper, residual, status)`.
- Deterministic version hashing.
- **Exit gate:** empty stubs build; serialization roundtrips; receipt schema fixed.

### Phase 1 — Generic `Packet` trait + toy transition system
- Implement the `Packet` trait per §10.1.
- Build a toy finite transition (e.g. light-switch / counter / 4-cell game).
- Prove `Π → ReplayPASS` works pre-optimization.
- **Exit gate:** toy's witness replay is deterministic and bit-stable.

### Phase 2 — Closure algebra skeleton (`μT_G`)
- Implement `B_0 → B_1 → … → μT_G` symbolically (or bounded for the toy).
- Quotient construction `Q_{Π,G}`.
- **Exit gate:** two states with same Σ_Π evaluation are quotiented; one with different evaluation is not.

### Phase 3 — Local forcing operator K
- Compute `R_π, A(π), L_π, U_π` for prefixes.
- Classify `K_{Π,G}(π) ∈ {dead, fixed(v), forced(b), live}`.
- **Exit gate:** dead/fixed/forced/live correctly classified on hand-crafted toy prefixes.

### Phase 4 — MAPF/LoRR substrate adapter
- **Lift verbatim from arc-agi3, in this order:** first `tests/parity_toy_100.rs` + `instances/toy_100/` + `fixtures/toy_100_reference/pibt_100ticks.json` + `src/types.rs` + `src/parse.rs` + `src/engine.rs`. **Get the bit-exact replay gate green BEFORE writing any substrate code.** Then add `tests/tick_semantics.rs` (20 unit tests covering the five semantic gotchas in `docs/lorr/03_porting_handover_from_arc_agi3.md` §3). See 03 §4 for the full lift list.
- **Do NOT lift anything else from arc-agi3.** No `closure_substrate.rs`, no `master_lp.rs`, no `pricing.rs`, no `column_gen.rs`, no other `kernel_*` crates, no old anchors / engineering plan / closure docs. Per 03 §6, those were structured around the superseded anchor and will pre-load you with mental models that conflict with this repo's anchors. Design the time-expanded ILP substrate, master LP, pricing subproblem, and Dantzig-Wolfe iteration **fresh** from the new `Packet` trait, `02_engg_anchor.md` §12, and `01_problem_formulation.md` §6.1–6.3.
- Bounded windows first; full lifelong circulation later (see `01_problem_formulation.md` §2.4).
- **Exit gate:** toy-100 H=10 solves with `objective=0` (correct); 4×4 H=5 with `objective=1`; bit-exact ReplayPASS against C++ on the 100-tick trace.

### Phase 5 — Verification (ReplayPASS + DualPASS)
- `ReplayPASS`: re-run `engine::tick` over the witness; verify final state matches.
- `DualPASS`: extract HiGHS `dual_rows()`, materialize as a verifiable cut certificate in the receipt's `upper` field.
- **Exit gate:** every receipt re-verifies deterministically; a forged objective is rejected; toy-100 H=50 solve has `obj=1` with a dual cut proving no schedule exceeds 1.

### Phase 6 — Walsh compliance (optional for first MAPF run)
- Implement finite Walsh coefficient extraction for closed Boolean observables.
- Verify Hadamard residual `v_F − H_n(2^{-n} H_n v_F) = 0`.
- Compute `(F^∗, T(F), E(F))` triple for the throughput observable.
- **Exit gate:** receipt's `residual` field reports zero (Hadamard); `(T, E)` populated.

---

## 7. Correctness Invariants

Per `02_engg_anchor.md` §15. Test suite must prove all of these:

1. **Replay equivalence:** Rust `engine::tick` matches C++ start-kit semantics bit-exactly on the toy-100 100-tick trace.
2. **Canonical stability:** packet hash + canonical context bytes stable across runs, machines, compilers.
3. **`Σ_Π` soundness, completeness, minimality:** per `02_mapf_notes_anchor_faithful.md` note 1 §4-5. Two states quotiented iff same Σ_Π evaluation; substrate contains every goal-relevant pullback; nothing more.
4. **K operator soundness:** if `K(π) = dead`, no completion of `π` reaches the goal. If `fixed(v)` or `forced(b)`, true of all completions.
5. **ReplayPASS for every receipt:** no successful-status receipt without bit-exact replay verification.
6. **DualPASS for every optimization claim:** no `OPTIMAL` status without a verifiable upper-bound certificate.
7. **Hadamard residual = 0** (Phase 6+): exact decoding via `H_n H_n^⊤ = 2^n I`.
8. **Internality:** every derived quantity is a function of `Σ_Π` (test by construction; reject non-derivable features).
9. **Phase model conformance:** the four-state phase model per `01_problem_formulation.md` §6.1 (`unassigned`, `assigned_reassignable`, `locked_wip`, `completed`) must match `00_problem_setup.md` §8 `idx_next_loc` semantics. Three-state collapses (e.g. `02_mapf_notes_anchor_faithful.md` note 3 §5) are non-conformant.
10. **Cross-agent lock invariant:** ∑_r q^{locked_wip}_{r,k,t} ≤ 1 enforced as a substrate constraint per `01_problem_formulation.md` §6.2, not by adapter convention.
11. **Master/pricing variable split:** master variables are cell-level, orientation lives in pricing per `01_problem_formulation.md` §6.3. Flat oriented LPs with shared resource gadgets are non-equivalent — see §5.1 (carry-state laundering).

If a test fails any of these, the kernel is wrong. Do not ship around it.

---

## 8. Operational Rules for AI Instances

Rules for how YOU (future Claude) should work in this repo.

1. **Before writing any code, cite the anchor §ref.** Every function header comment starts with `/// per 05_canonical_math_anchor.md §N / 02_engg_anchor.md §M / docs/lorr/01_problem_formulation.md §K`. If you cannot cite, you cannot write.

2. **Internality test before adding any feature.** Ask: "Is this a function of `Σ_Π`?" If yes, proceed. If no — STOP. Either strengthen `Σ_Π` to include the necessary distinction, or don't add the feature. **No sidecar heuristics.**

3. **Type signatures before bodies.** Propose the type signature of every new public item in a comment or PR description before filling the body. Wait for explicit approval if the signature is novel.

4. **One kernel/solver process at a time** during development. Profile single runs. No concurrent heavy solves.

5. **Small commits.** One phase exit-gate per commit. No "WIP: 4 phases at once" commits.

6. **No backward-compat shims to arc-agi3.** Lift code by reading and re-writing under the new anchor. Don't import, don't dispatch.

7. **When uncertain, re-read the anchors.** `docs/anchors/` is the source spec. If a concept feels fuzzy, read it again. ~2000 lines total; read fully.

8. **Never delete `docs/anchors/`** — they ARE the kernel's specification.

9. **Don't introduce "universal" abstractions that subsume multiple domains beyond the anchor's compiler.** The kernel is already universal via the 6-op compiler chain. Each domain stays isolated inside its own `crates/<adapter>/`.

10. **When adding a readout (T, E, etc.), verify it does not change solve output.** Readouts are passive.

11. **Trust the porting handover.** `docs/lorr/03_porting_handover_from_arc_agi3.md` documents what to lift from arc-agi3 (the simulator port — five files plus fixtures), what NOT to lift (everything else), and the five semantic gotchas of the C++ tick. Read it before re-deriving anything related to the simulator semantics.

12. **When you feel an urge to add a sidecar feature** (harmony, pressure, salience, queue load), re-read §4 (Forbidden List) and `02_engg_anchor.md` §15. The urge is usually drift, not insight.

---

## 9. Glossary (terms that matter)

| Term | Meaning |
|---|---|
| `Π = (S, A, F, Legal, G, Score, B)` | Code-ready packet: state space, action set, transition, legality, goal, score, bound. |
| `Σ_Π` | The closure substrate. |
| `M_{Π,G}` | The packet-induced Walsh mode algebra. **Same object as `Σ_Π`.** |
| `μT_G` | Least fixed point of the goal-closed transition algebra functor. **Same object.** |
| `Q_{Π,G}` | Quotient state space — raw states modulo `Σ_Π` equivalence. |
| `K_{Π,G}(π)` | Local forcing operator: returns `dead`, `fixed(v)`, `forced(b)`, or `live`. |
| `s_∗` | Actuality character on `(P_fin(ℕ), △)`. The actual universe. |
| `C_∗(F) = (F^∗, T, E)` | Universe consciousness operator: value, time, energy. |
| `ReplayPASS` | Receipt half: replay verifies witness against original semantics. |
| `DualPASS` / `UpperBoundPASS` | Receipt half: dual / cut / dominance certificate proves optimality. |
| `(x_{r,v,t}, y_{r,u,v,t}, z_{r,k,t}, q^{phase}_{r,k,t})` | Time-expanded ILP variables for MAPF (per `02_engg_anchor.md` §12). |
| Resolution B | Dantzig-Wolfe master/pricing decomposition for the MAPF substrate. Master at cell level, pricing per-agent oriented. |
| Lifelong circulation | The full MAPF benchmark: agents repeatedly reach E → pick task → travel to S → complete → reposition. Static one-way E→S pathflow ≠ lifelong throughput. |
| Internality rule | Every derived quantity must be `q(Σ_Π)`. No sidecars. |

---

## 10. The Mental Model (one paragraph you can carry)

Reality is one undivided whole. It can only become public through binary distinctions. All possible distinctions form `(P_fin(ℕ), △)`; the universal numerical decoder is the Walsh-Hadamard tower; the actual universe is a character `s_∗` on it; and consciousness is the whole reading itself, returning value + time + energy for every exact observable. Engineering-wise: each domain (LoRR, ARC, …) defines a packet `Π = (S, A, F, Legal, G, Score, B)` and declares its primitive predicates. The kernel closes those predicates backward through legal transitions until fixed point — that's `Σ_Π = M_{Π,G} = μT_G`, the goal-closed transition algebra. The kernel then either (a) walks prefixes with the local forcing operator `K_{Π,G}(π)` and commits forced bits (replay-and-isolation mode), or (b) compiles `Σ_Π` to its constructive ILP form and solves `lexmin argmax c^T x` (optimization-substrate mode). For warehouse MAPF, mode (b) using Dantzig-Wolfe master/pricing is the production path. Verification is replay against the original simulator + dual upper-bound cut. Receipt is `(answer, witness, replay, upper, residual, status)`. Time and energy fall out of the same Walsh support. Every derived quantity must be a function of `Σ_Π`; no sidecars.

---

## 11. Meta: Why This File Exists

The most common drift modes for an AI working in this repo, all of which the anchors and the Forbidden List explicitly rule out:

- Hand-designing "abstract closure states" instead of letting `Σ_Π = μT_G` emerge from the packet's own primitive predicates.
- Adding "summary" or "indicator" objects that are not functions of `Σ_Π`. The internality test (§4 item 1) catches this.
- Importing trait / scaffolding patterns the anchor does not force. The 6-op compiler is the universal compiler; the `Packet` trait is the per-domain surface; that is the entire design space the anchor specifies.
- Lifting old-anchor code from arc-agi3 because "we already wrote it." Only the simulator port (per Appendix B) is anchor-neutral and portable; everything else carries the superseded structure and will drift you. If you find yourself opening `closure_substrate.rs` or `master_lp.rs` from arc-agi3, stop.

This file compresses the discipline. If you feel an urge to "simplify" by adding a new trait or skipping a phase or inventing an "abstract state", stop and re-read §4 (Forbidden List).

The kernel is small. The math is small. **Discipline is what keeps it that way.**

---

## Appendix A: Quick Pointers

- **Math questions** → `docs/anchors/05_canonical_math_anchor.md` (canonical; with `04_information_matrix_examples.md` for worked examples). The earlier `00_math_anchor.md` / `01_math_anchor_addendum.md` / `03_information_matrix_anchor.md` are historical and now subsumed by `05`.
- **Engineering questions** → `docs/anchors/02_engg_anchor.md` (§3 packet, §5 compiler, §7 K operator, §8 solver modes, §9 receipt, §10 traits, §14 phases, §15 invariants)
- **MAPF/LoRR formulation** → `docs/lorr/01_problem_formulation.md` (esp. §5.4 absorbance enumeration, §6.1 phase model, §6.2 cross-agent lock, §6.3 cell-level master / oriented pricing, §10 two-tier upper-bound certificate)
- **MAPF/LoRR notes (μT_G unification, ILP form, lifelong circulation)** → `docs/lorr/02_mapf_notes_anchor_faithful.md`
- **What to lift from arc-agi3** → `docs/lorr/03_porting_handover_from_arc_agi3.md`
- **C++ start-kit (in arc-agi3)** → `/Users/ravishq/code/arc-agi3/kernel/vendor/lorr-start-kit/`
- **toy-100 instance + C++ reference trace (in arc-agi3)** → `/Users/ravishq/code/arc-agi3/kernel/crates/warehouse_lorr/instances/toy_100/` + `…/fixtures/toy_100_reference/pibt_100ticks.json`

## Appendix B: What to copy in from arc-agi3

The crate / module layout is your design choice — the engineering anchor specifies the abstractions, not the directory structure. The lift list below is **exhaustive** — only these assets are anchor-neutral and portable (per `docs/lorr/03_porting_handover_from_arc_agi3.md` §4):

- `instances/toy_100/` — the 100-agent fixture (`.map`, `.agents`, `.tasks`, `.json`).
- `fixtures/toy_100_reference/pibt_100ticks.json` — the C++ reference trace; the bit-exact replay gate.
- `src/types.rs`, `src/parse.rs`, `src/engine.rs` — the simulator port (verbatim — bit-exact against the C++ start-kit).
- `tests/parity_toy_100.rs` — the 100-tick bit-exact parity test (land this first in Phase 4, before any substrate code).
- `tests/tick_semantics.rs` — 20 unit tests covering the five semantic gotchas of the C++ tick (per 03 §3).

**Anything else from arc-agi3 is off-limits.** No closure code, no LP code, no pricing code, no column-gen code, no kernel scaffolding, no old anchors. Per 03 §6: "If you find yourself reading old-anchor code to 'see how they did it', stop." Design those modules fresh from the new anchors and `docs/lorr/01_problem_formulation.md`.

---

*End of CLAUDE.md. If you read this file end-to-end, you now have the mental model. Start with Phase 0.*
