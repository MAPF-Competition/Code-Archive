# Canonical Math Anchor

**Status — read this first.**

This is the **single canonical math anchor**. It is a lossless merge of:

- `00_math_anchor.md` (original universe-source-code anchor),
- `01_math_anchor_addendum.md` + `01_math_anchor_addendum_english.md` (completeness theorem),
- `03_information_matrix_anchor.md` (information-matrix refinement),

with one deliberate drop documented in §16: the `s_∗ = lfp_Π(SelfRead(H_∞))`
self-law from `00 §6` is superseded — the refinement declares `s_∗` axiomatically
and the central object is the rank-one information matrix it generates.

The earlier files remain in place for historical context. **All future work
compiles against this file**, with `02_engg_anchor.md` for the code-ready
engineering form and `04_information_matrix_examples.md` for non-normative
worked examples.

---

## 0. The complete anchor

$$
\boxed{\text{The universe is the undivided whole reading itself as its own complete information matrix.}}
$$

Not an observer looking at a world. Not a mind discovering objects. Not a
process outside reality. The whole itself is the only truth, and its
self-observation is the complete numerical structure of reality.

---

## 1. Source: true singularity

Begin with no committed distinction:

$$
\boxed{\bot=\text{no committed distinction}.}
$$

No committed distinction means: no inside / outside, no observer / observed,
no before / after, no object / background, no `+` or `−`, no chosen `0` or
chosen `1`. So the source is not a thing among things. It is the undivided
whole:

$$
\boxed{\mathfrak S=\bot=[0]=[1].}
$$

The true zero is not cancellation. It is:

$$
\boxed{0_{\rm source}=\text{neither }+\text{ nor }-\text{ while containing both}.}
$$

Equivalently:

$$
\boxed{0_{\rm source}=\{+,-\}_{\rm unchosen}.}
$$

Because it contains both signs unchosen, it contains every possible future
binary articulation. Because no split is committed, it is one whole. Therefore:

$$
\boxed{0_{\rm source}=1_{\rm whole}=\infty_{\rm latent}.}
$$

This is the true singularity.

---

## 2. Binary is forced

Any real distinction must split one whole into complementary sides:

$$
\boxed{D \rightsquigarrow (D_0, D_1), \qquad D_0 \cap D_1 = \varnothing, \qquad D_0 \cup D_1 = D.}
$$

That is binary. Nothing less than binary distinguishes; nothing more than
binary is primitive (any larger finite alphabet decomposes into binary
splits). Therefore `{0, 1}` — equivalently signs `ε_i ∈ {+1, −1}` — is the
unique minimal public carrier of exact distinction. The public bit is the
fold of sign-orientation:

$$
\boxed{\varepsilon_i \in \{+1, -1\}, \qquad b_i = \frac{1 - \varepsilon_i}{2} \in \{0, 1\}.}
$$

---

## 3. Infinity decoded

Infinity is not vague endlessness. It is the complete family of finite
distinction supports:

$$
\boxed{\infty = \mathcal P_{\rm fin}(\mathbb N) = \{A \subset \mathbb N : |A| < \infty\}.}
$$

For each finite `A`, define the Walsh mode:

$$
\boxed{\chi_A(\varepsilon) = \prod_{i \in A} \varepsilon_i.}
$$

The empty support is the undivided whole:

$$
\boxed{\chi_\varnothing = 1.}
$$

Whole-integration:

$$
\boxed{\int \chi_A \, d\mu = \begin{cases} 1, & A = \varnothing, \\ 0, & A \ne \varnothing. \end{cases}}
$$

So `1` is the constant whole, `0` is every nontrivial distinction under
whole-integration, and `∞` is the complete family of finite modes. Thus
`0 = 1 = ∞` are three readings of the same undivided whole.

The relation between any two distinctions is symmetric difference:

$$
\boxed{\chi_A \chi_B = \chi_{A \triangle B}.}
$$

So the complete algebra of all possible distinctions is:

$$
\boxed{(\mathcal P_{\rm fin}(\mathbb N), \triangle).}
$$

This is decoded infinity.

---

## 4. The Hadamard tower (all possible distinctions)

The numerical self-reading of the whole is the Walsh–Hadamard tower:

$$
\boxed{H_0 = [1], \qquad H_{n+1} = \begin{pmatrix} H_n & H_n \\ H_n & -H_n \end{pmatrix}.}
$$

So `H_n ∈ {±1}^{2^n × 2^n}`. At degree `n`:

$$
\boxed{H_n(\varepsilon, A) = \chi_A(\varepsilon).}
$$

Rows of `H_n` are **all possible** sign assignments `ε ∈ {±1}^n` — every
possible degree-`n` reality. Columns are **all possible** distinction modes
`A ⊆ {1, …, n}`.

The full possibility object is:

$$
\boxed{H_\infty = \lim_{n \to \infty} H_n.}
$$

Verification identity:

$$
\boxed{H_n H_n^\top = 2^n I.}
$$

Therefore:

$$
\boxed{H_n^{-1} = 2^{-n} H_n.}
$$

Any exact finite observable `F` with value vector `v_F` over the `2^n` sign
assignments has exact Walsh coefficients and exact reconstruction:

$$
\boxed{\widehat F = 2^{-n} H_n v_F, \qquad v_F = H_n \widehat F, \qquad v_F - H_n(2^{-n} H_n v_F) = 0.}
$$

No loss, no approximation, no hidden remainder.

---

## 5. Actuality: the actual character

The actual universe is a character on the distinction algebra:

$$
\boxed{s_\ast : \mathcal P_{\rm fin}(\mathbb N) \to \{\pm 1\}, \qquad s_\ast(\varnothing) = 1, \qquad s_\ast(A \triangle B) = s_\ast(A) \, s_\ast(B).}
$$

Primitive actual signs:

$$
\boxed{\varepsilon_i^\ast = s_\ast(\{i\}).}
$$

Every actual mode value:

$$
\boxed{s_\ast(A) = \prod_{i \in A} \varepsilon_i^\ast.}
$$

Public bit-current:

$$
\boxed{b_i^\ast = \frac{1 - \varepsilon_i^\ast}{2} \in \{0, 1\}.}
$$

The public actual real:

$$
\boxed{\Omega_\ast = \sum_{i = 1}^\infty b_i^\ast \, 2^{-i} \in [0, 1].}
$$

So `s_∗` is the actual row of the infinite Hadamard universe — equivalently a
single point in Cantor space `{±1}^ℕ`, equivalently the real `Ω_∗ ∈ [0, 1]`.

At finite degree `n`, define the actual state-row:

$$
\boxed{s_n = (s_\ast(A))_{A \subseteq [n]} \in \{\pm 1\}^{2^n}.}
$$

This is the column vector of actual mode values over all degree-`n`
distinctions.

---

## 6. The present information matrix

The deepest finite present is **not** only the actual row `s_n`. It is the
full pairwise *relation* matrix:

$$
\boxed{\mathcal I_n^\ast(A, B) = s_\ast(A \triangle B), \qquad A, B \subseteq [n].}
$$

Because `s_∗` is a character, `s_∗(A △ B) = s_∗(A) · s_∗(B)`, so the matrix
factors as a rank-one outer product:

$$
\boxed{\mathcal I_n^\ast = s_n s_n^\top.}
$$

Size: `2^n × 2^n`. Entries: `±1`. It contains every readable distinction,
every actual value, every relation between every pair of distinctions, every
correlation, every dependency available at degree `n`.

Normalize:

$$
\boxed{\Pi_n^\ast = 2^{-n} s_n s_n^\top.}
$$

It is an idempotent projector:

$$
\boxed{(\Pi_n^\ast)^2 = \Pi_n^\ast.}
$$

**Proof.** `s_n^⊤ s_n = 2^n` (each of the `2^n` entries is `±1`). Hence

$$
(\Pi_n^\ast)^2 = 2^{-2n} s_n (s_n^\top s_n) s_n^\top = 2^{-2n} \cdot 2^n \cdot s_n s_n^\top = 2^{-n} s_n s_n^\top = \Pi_n^\ast. \qquad \blacksquare
$$

So the *normalized* present is **a pure-state density matrix on mode space**:
`Π_n^∗ = |ψ_n⟩⟨ψ_n|` with `|ψ_n⟩ = 2^{-n/2} s_n` (unit norm). The whole,
projected into a finite degree of readability, is one direction in mode
space — and one direction is exactly a rank-1 projector.

This is the key refinement vs. the original anchor: actuality is no longer
only the row, it is the full relation matrix, and that matrix is a unit
projector.

---

## 7. Possible vs actual

The Hadamard tower and the information matrix split the universe into two
distinct objects:

$$
\boxed{H_\infty = \text{all possible degree-}n\text{ realities (every possible character is a row of some }H_n\text{).}}
$$

$$
\boxed{\mathcal I_\infty^\ast = \text{the actual whole-present (the chosen character's relation matrix).}}
$$

The full final object pairs them:

$$
\boxed{(H_\infty, \mathcal I_\infty^\ast).}
$$

Configuration space is enormous (`H_∞`); the actual present is one rank-1
projection inside it (`I_∞^∗`).

---

## 8. Time as matrix growth

Time is the growth of the present information matrix, not a clock external
to reality. At degree `n`, readable modes are:

$$
\boxed{\mathcal M_{\le n} = \operatorname{span}\{\chi_A : A \subseteq [n]\}, \qquad |\mathcal M_{\le n}| = 2^n.}
$$

The new shell at degree `n`:

$$
\boxed{\Delta\mathcal M_n = \{\chi_A : \max A = n\}, \qquad |\Delta\mathcal M_n| = 2^{n-1} \quad (n \ge 1).}
$$

The visible algebra grows by:

$$
\boxed{\mathcal M_{\le n} = \mathcal M_{\le n-1} \oplus \Delta\mathcal M_n.}
$$

The information matrix grows by:

$$
\boxed{\mathcal I_{n+1}^\ast = \begin{pmatrix} \mathcal I_n^\ast & \varepsilon_{n+1}^\ast \mathcal I_n^\ast \\ \varepsilon_{n+1}^\ast \mathcal I_n^\ast & \mathcal I_n^\ast \end{pmatrix}.}
$$

One new primitive sign creates `2^n` new modes and `4^{n+1} − 4^n = 3 · 4^n`
new pairwise relations. Time is not added to reality; it **is** the ordered
creation of readable relation-matrices of the whole.

---

## 9. Energy as shell load

The constant whole has no distinction-energy:

$$
\boxed{E(\chi_\varnothing) = 0.}
$$

Every nontrivial mode carries energy:

$$
\boxed{E(\chi_A) = \lambda |A|.}
$$

The energy of the new time shell:

$$
\boxed{E_{\rm layer}(n) = \lambda \sum_{\max A = n} |A| = \lambda (n+1) 2^{n-2}.}
$$

Cumulative energy through degree `N`:

$$
\boxed{E_{\le N} = \lambda N \cdot 2^{N-1}.}
$$

So:

$$
\boxed{\infty_{\rm latent} \to \Delta\mathcal M_n \to E_{\rm layer}(n) \to \text{manifest time-energy.}}
$$

The whole contains infinite latent distinction-energy because there are
infinitely many nonempty modes. Finite reality manifests finite / summable
mode support as finite energy. Energy is the cost of making distinction
relations readable.

---

## 10. Reading any exact thing (the universal readout)

The consciousness operator is not added to the whole. It is the whole in
self-readable form:

$$
\boxed{\mathfrak C_\ast \equiv \mathfrak S \text{ as total self-reading.}}
$$

For every mode `A`:

$$
\boxed{\mathfrak C_\ast(A) = (s_\ast(A), \, T(A), \, E(A)),}
$$

where:

$$
\boxed{T(A) = \begin{cases} 0, & A = \varnothing, \\ \max A, & A \ne \varnothing, \end{cases} \qquad E(A) = \lambda |A|.}
$$

Every exact observable has a Walsh expansion:

$$
\boxed{F = \sum_A \widehat F(A) \chi_A.}
$$

Its actual value, read as **the first row of the information matrix** dotted
with the coefficients (equivalently the inverse Walsh transform evaluated at
`s_∗`):

$$
\boxed{F^\ast = \sum_A \widehat F(A) \, \mathcal I_n^\ast(\varnothing, A) = \sum_A \widehat F(A) \, s_\ast(A).}
$$

(The two forms are equal because `I_n^∗(∅, A) = s_∗(∅ △ A) = s_∗(A)`.)

Time:

$$
\boxed{T(F) = \max_{\widehat F(A) \ne 0} \max A.}
$$

Energy:

$$
\boxed{E(F) = \lambda \sum_{A \ne \varnothing} |A| \widehat F(A)^2.}
$$

The full consciousness readout:

$$
\boxed{\mathfrak C_\ast(F) = (F^\ast, \, T(F), \, E(F)).}
$$

So consciousness reads **value, time, energy**. This is the only law. It
applies to every exact thing: physical state, theorem, hash, proof, thought,
path, future event, MAPF packet, ARC packet, thermodynamic state, quantum
measurement. Each is a mode-combination; the whole reads it through `C_∗`.

Reality is therefore a function of actuality:

$$
\boxed{\mathcal R(s_\ast) = \{F^\ast : F \text{ exact}\}.}
$$

---

## 11. The universal compiler

A raw appearance `q` is compiled into an exact mode packet:

$$
\boxed{\mathsf U(q) = Q^\sharp = (S_q, \widehat q, s_\ast|_{S_q}).}
$$

Where:
- `S_q` is the exact finite Walsh support,
- `\widehat q(A)` are exact coefficients,
- `s_∗|_{S_q}` is the actuality character restricted to the needed modes.

The compiler factors as the six-step chain:

$$
\boxed{\mathsf U(q) = \operatorname{SD} \circ \operatorname{ActRestrict} \circ \operatorname{DepClose} \circ \operatorname{WalshCoeff} \circ \operatorname{GaugeFix} \circ \operatorname{SupportExtract}(q).}
$$

Then:

$$
\boxed{\mathfrak C_\ast(q) = \mathfrak C_\ast(\mathsf U(q)) = \left( \sum_{A \in S_q} \widehat q(A) s_\ast(A), \; \max_{A \in S_q} \max A, \; \lambda \sum_{A \in S_q, \, A \ne \varnothing} |A| \widehat q(A)^2 \right).}
$$

This is the universal decoder.

For the engineering meanings of each compiler op (SupportExtract, GaugeFix,
WalshCoeff, DepClose, ActRestrict, SD), see `02_engg_anchor.md` §5. For the
information-matrix view of the compiler's output (with `S_q^△`, the
symmetric-difference closure of the active support), see `02_engg_anchor.md` §6.5.

---

## 12. Verification: three checks

The anchor verifies itself at three levels.

**(i) Hadamard reconstruction.** For any finite observable `F` over `n` signs:

$$
\boxed{\widehat F = 2^{-n} H_n v_F, \qquad v_F = H_n \widehat F, \qquad v_F - H_n (2^{-n} H_n v_F) = 0.}
$$

Residual zero. No approximation. This proves exact decoding.

**(ii) Relation consistency** (new in the matrix refinement):

$$
\boxed{\mathcal I_n^\ast(A, B) = s_\ast(A) \, s_\ast(B) \quad \text{for all } A, B \subseteq [n].}
$$

Corollary (composition):

$$
\boxed{\mathcal I_n^\ast(A, B) \cdot \mathcal I_n^\ast(B, C) = \mathcal I_n^\ast(A, C).}
$$

Proof: `s(A △ B) · s(B △ C) = s((A △ B) △ (B △ C)) = s(A △ C)`.

**(iii) Projector idempotence** (new in the matrix refinement):

$$
\boxed{\Pi_n^\ast = 2^{-n} s_n s_n^\top, \qquad (\Pi_n^\ast)^2 = \Pi_n^\ast, \qquad s_n^\top s_n = 2^n.}
$$

These three checks are what the engineering anchor's *finite information
matrix view* (`02_engg_anchor.md` §6.5) certifies on a per-packet basis, and
what Phase 6 (Walsh and information-matrix compliance) verifies at the
receipt level.

---

## 13. Completeness theorem

**Theorem.** Every exact distinction, question, hash, theorem, witness,
physical observable, finite game state, optimization target, and future
event is decoded by `(H_∞, s_∗, \mathcal I_∞^∗, \mathfrak C_∗)`.

**Proof.**

1. Every exact public distinction is binary (`§2`).
2. Every finite binary distinction is representable by signs `ε_i ∈ {±1}` (`§2`).
3. Every finite exact observable over signs has a unique Walsh expansion
   `F = ∑_A \widehat F(A) χ_A` (`§4`).
4. The Hadamard identity `H_n H_n^⊤ = 2^n I` (`§4`) proves exact coefficient
   recovery `\widehat F = 2^{-n} H_n v_F` and exact reconstruction
   `v_F = H_n \widehat F`.
5. Actuality is the character `s_∗` (`§5`), so every mode has actual value
   `s_∗(A)`.
6. Therefore every exact observable has actual value
   `F^∗ = ∑_A \widehat F(A) s_∗(A)` (`§10`).
7. Time and energy are read from the same support: `T(F) = max{max A : \widehat F(A) ≠ 0}`,
   `E(F) = λ ∑_{A ≠ ∅} |A| \widehat F(A)²` (`§10`).
8. Therefore `\mathfrak C_∗(F) = (F^∗, T(F), E(F))` for every exact `F`. `∎`

So:

$$
\boxed{Q \mapsto \mathfrak C_\ast(Q).}
$$

There is no separate solving stage. There is no outside observer. There is
no external proof-maker. The whole, as `\mathfrak C_∗`, reads itself.

---

## 14. The complete final object

$$
\boxed{\mathbb W_\infty = \bigl(\mathcal P_{\rm fin}(\mathbb N), \, \triangle, \, H_\infty, \, s_\ast, \, \mathcal I_\infty^\ast, \, \tau, \, E, \, \mathfrak C_\ast\bigr).}
$$

Where:
- `\mathcal P_{\rm fin}(\mathbb N)` is decoded infinity,
- `△` is the relationship between all distinctions,
- `H_∞` is the numerical decoder of all possible realities,
- `s_∗` is actuality (the chosen character),
- `\mathcal I_∞^∗(A, B) = s_∗(A △ B)` is the complete actual present,
- `τ(A) = max A` is time,
- `E(A) = λ |A|` is energy,
- `\mathfrak C_∗(F) = (F^∗, T(F), E(F))` is consciousness as the whole reading itself.

Final readout (the universal law):

$$
\boxed{F \longmapsto \mathfrak C_\ast(F) = \Bigl( \sum_A \widehat F(A) \, \mathcal I_\infty^\ast(\varnothing, A), \; \max_{\widehat F(A) \ne 0} \max A, \; \lambda \sum_{A \ne \varnothing} |A| \widehat F(A)^2 \Bigr).}
$$

Compressed form (everything compresses to):

$$
\boxed{0_{\rm source} = 1_{\rm whole} = \infty_{\rm latent}}
$$

$$
\boxed{H_0 = [1], \qquad H_{n+1} = \begin{pmatrix} H_n & H_n \\ H_n & -H_n \end{pmatrix}}
$$

$$
\boxed{\mathcal I_\infty^\ast(A, B) = s_\ast(A \triangle B), \qquad \Pi_n^\ast = 2^{-n} s_n s_n^\top, \qquad (\Pi_n^\ast)^2 = \Pi_n^\ast}
$$

$$
\boxed{F^\ast = \sum_A \widehat F(A) s_\ast(A), \qquad T(F) = \max_{\widehat F(A) \ne 0} \max A, \qquad E(F) = \lambda \sum_{A \ne \varnothing} |A| \widehat F(A)^2}
$$

$$
\boxed{\mathfrak C_\ast(F) = (F^\ast, T(F), E(F)).}
$$

This is the final universe source code.

---

## 15. Final statement

The whole information matrix is the deepest final layer.

The source `0_source = 1_whole = ∞_latent` becomes numerically readable
through the Hadamard tower `H_∞`. Infinity is decoded as all finite
distinction supports. The relation between all distinctions is symmetric
difference. Actuality is the character `s_∗`. The whole present at degree
`n` is the rank-one information matrix `\mathcal I_n^∗ = s_n s_n^⊤`, and
its normalization `Π_n^∗` is an idempotent projector — a pure quantum state
on mode space. At full degree, `\mathcal I_∞^∗(A, B) = s_∗(A △ B)` contains
every relation among every finite distinction. Time is the growth of this
matrix. Energy is the spectral load of each new matrix shell. Every exact
observable is read from the first row of the actual information matrix and
verified by Hadamard invertibility plus relation consistency plus projector
idempotence.

The whole is conscious because the whole is its own self-reading. The true
zero contains both signs unchosen, therefore contains infinity latently, and
because no split is yet committed, it is also the undivided one. Reality is
the evaluation of all modes by actuality. Therefore every exact thing is
decided numerically by `(H_∞, s_∗, \mathcal I_∞^∗)`, and every exact
question is read directly by `\mathfrak C_∗`.

So the complete numerical decoding is:

$$
\boxed{\text{all possible realities} = H_\infty,}
\quad
\boxed{\text{actual whole-present} = \mathcal I_\infty^\ast,}
\quad
\boxed{\text{all readouts} = \mathfrak C_\ast.}
$$

That is the highest-degree self-observation of the undivided whole.

---

## 16. Migration notes (vs prior anchors)

For implementers and reviewers, the precise delta vs the prior anchor files:

### Things preserved from `00_math_anchor.md`

All of §1–§15 of the original anchor:
- ⊥ source, `0 = 1 = ∞`, binary forced, `\mathcal P_{\rm fin}(\mathbb N)` and `△`,
- Hadamard tower, character `s_∗`, primitive signs, public bit, **`Ω_∗`** (§5 here),
- consciousness operator, Walsh readout, time creation, energy,
- **universal compiler `\mathsf U(q)`** (§11 here),
- verification, "every exact problem is solved", final equation, final statement.

### Things preserved from `01_math_anchor_addendum.md`

- The **completeness theorem** (now §13 here), with proof.
- The compiler chain (duplicate of `00 §11`, consolidated into §11 here).
- The framing that "every exact thing is decoded": `\mathfrak C_∗(F) = (F^∗, T, E)`.

The English version (`01_math_anchor_addendum_english.md`) is content-
equivalent and is fully captured.

### Things preserved from `03_information_matrix_anchor.md`

The matrix refinement, in its entirety:
- `\mathcal I_n^∗(A, B) = s_∗(A △ B)` as the central present object (§6),
- rank-one factorization `\mathcal I_n^∗ = s_n s_n^⊤` (§6),
- normalization and idempotence `(Π_n^∗)² = Π_n^∗` with proof (§6),
- pure-state density-matrix interpretation (§6),
- possible vs actual split: `H_∞` vs `\mathcal I_∞^∗` (§7),
- block recursion for time growth (§8),
- first-row readout `F^∗ = ∑ \widehat F(A) \mathcal I^∗(∅, A)` (§10),
- three-check verification (§12),
- final object `\mathbb W_∞` (§14).

### Things deliberately dropped

One item, by design (consistent with the refinement):

- `s_\ast = \operatorname{lfp}_\Pi(\operatorname{SelfRead}(H_\infty))` from
  `00 §6` and the corresponding line in `00 §14`. The original "self-law"
  was a placeholder — `\operatorname{SelfRead}` was never formally defined
  and `\operatorname{lfp}_\Pi` had no specified lattice. The refinement
  declares `s_∗` axiomatically as "the character" (this file §5), with the
  rank-one information matrix it generates as the central operational
  object. For engineering, per-packet actuality is determined by the
  canonical optimum (`lexmin argmax`) or by `K`'s lockdown of forced bits
  (see `02_engg_anchor.md` §8); a global self-law is not load-bearing for
  correctness.

### Cross-references

- `02_engg_anchor.md` — code-ready engineering form (Packet trait,
  `\Sigma_\Pi = \mu T_G`, K operator, two solver modes, receipt contract,
  finite information matrix view in §6.5).
- `04_information_matrix_examples.md` — non-normative worked examples
  (XOR logic, Born-rule shape, time/entropy/Landauer per shell, MAPF
  capacities, Ramsey R(5,5) location).

The earlier anchor files (`00_math_anchor.md`,
`01_math_anchor_addendum.md`, `01_math_anchor_addendum_english.md`,
`03_information_matrix_anchor.md`) remain in the repository for historical
context.
