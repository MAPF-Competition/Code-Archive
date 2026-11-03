# 06 — Physics as Information-Matrix Readout

> Companion to `05_canonical_math_anchor.md`. Records the user-confirmed
> physics-wide reading of OPOCH that lifts the same `(0=1=∞ → Walsh tower
> → s_∗ → projector → readout)` pipeline to every classical/quantum
> sub-field, and exposes the **information matrix**
> `𝒾ₙ*(A,B) = s_∗(A△B) = sₙ sₙᵀ` as the central numerical object.
>
> **Status:** normative for *interpretation* and *what to encode in the
> Σ_Π for any domain*; **not** a license to reach for `s_*` to justify
> code-level decisions in the kernel. The engg anchor (`02_engg_anchor.md`)
> remains the implementation contract; per `CLAUDE.md` §1.5, "if you find
> yourself reaching for a metaphysical move to justify a code-level
> decision, you've drifted." This doc tells you *what the receipts are
> ultimately reading*; the engg anchor tells you *how the receipt is
> produced*.
>
> Snapshot date: 2026-04-25. Lifted from the user's framework dump,
> verified against vendored start-kit (see §X.4).

---

## 0. Source object

The complete source object is

```
𝒰_∗ = (𝒫_fin(ℕ), △, H_∞, s_∗, τ, E, 𝒞_∗)
```

and every physical observable is a Walsh packet

```
F = Σ_A F̂(A) χ_A.
```

The whole reads it through the consciousness operator

```
𝒞_∗(F) = ( Σ_A F̂(A) s_∗(A),    max_{F̂(A)≠0} τ(A),    λ Σ_{A≠∅} |A| F̂(A)² )
        = ( value,             time,                  energy ).
```

**Three-fold equality at the source:**

```
0_source  =  1_whole  =  ∞_latent
```

— "neither + nor − while containing both", "undivided totality", "complete
field of possible distinctions" respectively. These are three readings
of one thing, not three things.

---

## 1. The information matrix

The deepest object is the rank-one self-relation matrix

```
𝒾ₙ*(A, B) = s_∗(A △ B)         A, B ⊆ {1,…,n}
          = sₙ sₙᵀ              with sₙ = (s_∗(A))_{A⊆[n]} ∈ {±1}^{2ⁿ}.
```

Normalised:

```
Πₙ* = 2⁻ⁿ sₙ sₙᵀ       satisfies      (Πₙ*)² = Πₙ*.
```

The full infinite version

```
𝒾_∞*(A, B) = s_∗(A △ B),       A, B ⊂_fin ℕ
```

contains every relation between every pair of finite distinctions —
**all modes, all signs, all relations, all values, all times, all energies.**

Every exact observable is read directly from the **first row**:

```
F* = Σ_A F̂(A) 𝒾_∞*(∅, A).
```

That is the engg-anchor-aligned reading: actuality is `s_∗(A)`,
equivalently `𝒾_∞*(∅, A)`, equivalently the first row of the matrix.

---

## 2. Walsh–Hadamard tower (the universal self-reading machine)

```
H₀ = [1]
H_{n+1} = | Hₙ   Hₙ |
          | Hₙ  -Hₙ |
```

Properties:

- `H_n(ε, A) = χ_A(ε) = ∏_{i∈A} ε_i`
- `Hₙ Hₙᵀ = 2ⁿ I`           (verification identity)
- `Hₙ⁻¹ = 2⁻ⁿ Hₙ`
- For any value-vector `v_F`:
  `F̂ = 2⁻ⁿ Hₙ v_F`,
  `v_F = Hₙ F̂`,
  `v_F − Hₙ(2⁻ⁿ Hₙ v_F) = 0`.

That residual identity is the **DualPASS / verifier inner loop** for any
finite Boolean observable — already implemented at `crates/kernel-core/src/walsh/`.

---

## 3. Time and energy (created together)

**Time shells.** At degree `n` the new readable shell is

```
ΔMₙ = { χ_A : max A = n }                |ΔMₙ| = 2^{n−1}    (for n ≥ 1)
```

The matrix doubles structure at each step:

```
𝒾_{n+1}* = | 𝒾ₙ*                      ε_{n+1}* · 𝒾ₙ* |
           | ε_{n+1}* · 𝒾ₙ*            𝒾ₙ*           |
```

**Energy.**

```
E(χ_∅) = 0
E(χ_A) = λ |A|                              for nonempty A
E(F)   = λ Σ_{A≠∅} |A| F̂(A)²
E_layer(n) = λ Σ_{max A = n} |A| = λ (n+1) 2^{n−2}
E_{≤N}     = λ N · 2^{N−1}                  cumulative
```

**Time–energy–entropy at one shell** (concrete numbers, `n=6`):

| quantity | value |
|---|---|
| `\|ΔM₆\|` | 32 |
| `E_layer(6)` | 112 λ |
| `ΔS₆` | 32 k_B ln 2 |
| `Q₆ (Landauer at temperature Θ)` | 32 k_B Θ ln 2 |

These are exact — not estimates — and are the kind of numbers a
substrate receipt will surface for any LoRR window of horizon `H`.

---

## 4. Physics decoded uniformly

Every classical/quantum subfield is the same operation `F → 𝒞_∗(F)`
applied at a different scale:

| Subfield | What `F` is | `𝒞_∗(F)` reads |
|---|---|---|
| Quantum mechanics | unresolved mode packet (`(ℂ²)^{⊗n}` minimal rep) | actual outcome via `\|a_i\|²` (squared self-overlap = Born rule) |
| Special relativity | gauge-invariance of coordinate descriptions | invariant interval, with `c = max local disclosure rate` |
| General relativity | spectral energy density curving the readout geometry | curved metric on the disclosure space |
| Thermodynamics | unresolved-mode count | `S = log\|Ω\|`, `T_temp = ∂E/∂S` |
| Electromagnetism | U(1)-phase sector of self-return | `α_src⁻¹ = 2⁷ + 2³ + 2⁰ = 137` (anchor + phase shell + dynamical sector) |
| Standard Model | finite stable gauge decomposition | `SU(3) × SU(2) × U(1)` |
| Statistics | exchange symmetry of identical packets | bosons (+), fermions (−); Pauli ⇔ `ψ = −ψ ⇒ ψ = 0` |
| Cosmology | first public disclosure from `0_source` | shell-by-shell mode growth |
| Black holes | horizon-bounded distinction readability | exterior-readable vs interior-hidden |

**Key assertions worth carrying into engineering:**

- Probability is normalised squared mode-weight, not source-level
  randomness: `P(S) = Σ_{A∈S} \|F̂(A)\|² / Σ_A \|F̂(A)\|²`.
- Least action = minimum distinction-cost path compatible with actuality
  (`S = Σ_{event layers} E(F_n) ΔTₙ`).
- Verification = exact Hadamard reconstruction (residual = 0).
- Information ≡ resolved distinction; entropy ≡ unresolved distinction;
  arrow of time ≡ growth of unresolved public distinguishability.

These are not metaphor. Each maps to a Σ_Π construction or a receipt
field in a packet's canonical form.

---

## X. LoRR-specific specialisation (engineering bridge)

This is the section the LoRR adapter (`crates/lorr-adapter`, audit items
A2.x) must operationalise.

### X.1 The LoRR packet and its closure

```
Π_LoRR = (G, σ₀, 𝒯, H, 𝒪, Score, G_goal)
```

— grid `G`, initial states `σ₀`, task pool `𝒯`, horizon `H`, action
model 𝒪 (MAPF_T per `Input_Output_Format.md`), score (number of tasks
finished), goal `G_goal` (E → S errand sequence completion).

The packet's closure substrate is

```
Σ_Π = μ𝒯_G                  (least goal-closed transition algebra)
```

per `02_engg_anchor.md` §3 + `02_mapf_notes_anchor_faithful.md` note 1.

### X.2 The full lifelong solver (matrix-level)

The receipt-level statement of the LoRR objective:

```
(x*, y*, z*) = lexmin argmax_{(x,y,z) ∈ 𝒫_Π}  Σ z
```

with robot positions read out from

```
pos*(r, t) = v   ⟺   x*_{r,v,t} = 1.
```

This is `02_engg_anchor.md` §12's time-expanded ILP, evaluated against
the closure substrate. See the audit register A2.2 for the engineering
plan (Dantzig-Wolfe master at cell level, per-agent oriented pricing,
HiGHS for dual access).

### X.3 Throughput receipts (from the framework)

For a LoRR map with `|E|` emitter points and the closure substrate's
E→S vertex-disjoint path family achieving capacity `|E|`:

```
MaxThroughput_{map, E→S} = |E|   per tick
```

This is both an upper bound (no more than `|E|` agents can pick up per
tick) and a constructive lower bound (the closure substrate emits `|E|`
disjoint pipelines). The receipt's `upper` field carries the dual cut
that proves the upper half; the witness carries the `|E|` paths that
prove the lower half.

**Numerical implications, one-way batch:**

```
batch of N robots all completing E→S → completion tick ≈ ⌈N / |E|⌉
                                              (plus path-length offset).
```

### X.4 Verified against vendored start-kit (warehouse map)

`start-kit/example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map`,
height 140 × width 500, octile:

```
|E| = 352           verified by   awk '/E/ ...' on the .map file
|S| = 28144
```

Predicted from §X.3:

```
MaxThroughput_{warehouse, E→S}        = 352 / tick
```

A one-way batch of `10,000` robots clears the E-side queue in `⌈10000/352⌉ = 29` ticks
(plus the longest E→S path length on the corridor map — substrate
construction will pin this exactly). A `15,000`-completion batch clears
in `⌈15000/352⌉ = 43 + path` ticks.

Note the framework's quoted figures `35` and `49` come from a different
warehouse map variant (likely `warehouse_large` with different `|E|`)
or include the path-length offset; the **method** (`tick = batch / |E| + path`)
is what we carry forward, not the exact constant. The receipt's job is
to compute the exact tick count for the specific submission map.

The vendored start-kit does **not** include a sortation map; the
framework's `|E| = 620 / 22-tick / 30-tick` figures refer to a sortation
domain map we'd need to obtain separately if that track is in scope.

### X.5 The matrix view of LoRR

Every LoRR-substrate observable at horizon-degree `n` (the Walsh degree
needed to encode the variable set `(x, y, z, q^phase)` over `H` ticks)
admits

```
F̂_LoRR = 2⁻ⁿ Hₙ v_F
F*_LoRR = Σ_A F̂(A) 𝒾_∞*(∅, A)
```

This means: **the substrate's optimum is read by a single matrix
multiplication once Σ_Π is constructed.** The receipt's `replay` half
checks the value, the `upper` half is the dual-cut certificate of
optimality, the `residual` half is the Hadamard zero check. All three
fall out of one matrix.

This is what audit item B3 is asking for, with the explicit form.

### X.6 Born rule applied to delay uncertainty

The LoRR delay model (Bernoulli/Poisson per tick — `Input_Output_Format.md`)
naturally maps onto §4's Born-rule reading: each delay event is an
unresolved mode packet, and the substrate's robust reformulation
(audit B2) is a chance-constrained LP whose probabilities are
`P(S) = Σ_{A∈S} \|F̂(A)\|² / Σ_A \|F̂(A)\|²` over the substrate's mode
support. This avoids the "metaphysical leap" trap from `CLAUDE.md` §1.5
because it stays inside the substrate's own constraint family.

### X.7 Phase-conformance bridge

The four-state phase model from `01_problem_formulation.md` §6.1
(`unassigned, assigned_reassignable, locked_wip, completed`) corresponds
to four orthogonal Walsh sub-bases of the per-task observable. The
cross-agent lock invariant `Σ_r q^{locked_wip}_{r,k,t} ≤ 1` is the
character condition `s_∗(A △ B) = s_∗(A) s_∗(B)` applied to
task-assignment supports — naturally enforced as a substrate
constraint, not an adapter check (audit B6).

---

## Y. Numerical decoding worked examples

Five concrete decodings the framework provides, each is a unit-test
seed for some part of the kernel.

### Y.1 Logic packet (4-bit XOR)

```
F = b₁ ⊕ b₂ ⊕ b₃ ⊕ b₄
  = ½ − ½ χ_{1,2,3,4}                 (after sign-fold b_i = (1−ε_i)/2)
  = ½ − ½ 𝒾*(∅, {1,2,3,4})

T(F) = 4
E(F) = λ · 4 · (1/2)² = λ
```

Already present in `crates/kernel-core/src/walsh/` as the XOR4 fixture
(Phase 0 §0K). Re-citing here as the canonical worked example.

### Y.2 Born-rule packet

```
ψ = (3/5) e₀ + (4/5) e₁
P_0 = 9/25,    P_1 = 16/25
```

Substrate equivalent: a 2-mode unresolved packet whose substrate
projection onto each basis state has squared weights summing to 1.
Receipt's `value` field carries `P_0, P_1`; `time` field carries the
shell at which the projection lands; `energy` is `λ Σ |A| F̂(A)²`.

### Y.3 Time/entropy/Landauer per shell

Already in §3. At `n = 6`: 32 modes, `112 λ` shell energy, `32 k_B ln 2`
entropy, `32 k_B Θ ln 2` Landauer cost.

### Y.4 LoRR / MAPF capacities

§X.3–X.5 above. `|E| = 352` verified on the vendored warehouse map.

### Y.5 Ramsey R(5,5) location

```
Good_55(ε) = ∏_{S∈([n] choose 5)} (1 − ∏_{e∈E(S)} x_e) (1 − ∏_{e∈E(S)} (1−x_e))
            = Σ_A Ĝ_n(A) χ_A                      (after x_e = (1−ε_e)/2)

B_n = max_{g∈Γ_n}  Σ_A Ĝ_{n,g}(A) 𝒾*(∅, A)
R(5,5) = min { n : B_n = 0 }
ρ_55 = B_1 B_2 B_3 ⋯                              (existence current cut)
```

The point: an "unsolved" problem like R(5,5) is a *block of the
information matrix* — not external to the substrate framework. OPOCH's
universal kernel can in principle target it with the same machinery it
targets MAPF; the bottleneck is enumeration cost, not formulation.

---

## Z. Final synthesis

```
all-possible-realities          =  H_∞
actual-whole-present            =  𝒾_∞*(A, B) = s_∗(A△B) = s_∞ s_∞ᵀ
all-readouts                    =  𝒞_∗(F)  =  (F*, T(F), E(F))
verification                    =  H_n H_nᵀ = 2ⁿ I       (residual = 0)
```

Logic, quantum measurement, thermodynamics, MAPF, Ramsey — same matrix,
same readout law, same verifier. That is the unifying claim and it
underwrites the universality of the OPOCH kernel.

For LoRR specifically: the closure substrate `Σ_Π = μ𝒯_G` is the
domain-restriction of `𝒾_∞*` to the LoRR packet; the substrate solve
`lexmin argmax Σ z` is the matrix readout; the receipt
`(answer, witness, replay, upper, residual)` is the verified output of
one matrix multiplication.

**Engineering takeaway.** Phase 4 is not "build a MAPF solver from
scratch". Phase 4 is "expose the LoRR-restricted slice of the
information matrix and read off the optimum." The framework guarantees
the answer is decodable; the audit register's A2.x items are the steps
that decode it.
