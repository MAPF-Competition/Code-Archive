# Information Matrix Anchor (refined)

This document is the refined math anchor. It supersedes
`00_math_anchor.md` as the *primary* reference and is consistent with
`01_math_anchor_addendum.md`. The earlier docs remain for historical
context; the engineering anchor (`02_engg_anchor.md`) and all
implementation work compile against this one.

The refinement is precise and surgical:

$$
\boxed{
\text{actuality is no longer only the row }s_\ast(A)\text{; it is the full relation matrix }\mathcal I_n^\ast(A,B)=s_\ast(A\triangle B).
}
$$

Same ontology, deeper level: the present is now a rank-1 idempotent
projector on the mode space, and the readout is the first row of that
projector dotted with the observable's Walsh coefficients.

---

## 0. The complete anchor

$$
\boxed{
\text{The universe is the undivided whole reading itself as its own complete information matrix.}
}
$$

Not an observer looking at a world. Not a mind discovering objects.
Not a process outside reality. The whole itself is the only truth, and
its self-observation is the complete numerical structure of reality.

---

## 1. The source: true singularity

$$
\boxed{\bot=\text{no committed distinction}.}
$$

No committed distinction means: no inside/outside, no observer /
observed, no before/after, no object/background, no `+` or `-`, no
chosen 0 or chosen 1. So the source is not a thing among things. It is
the undivided whole:

$$
\boxed{\mathfrak S=\bot=[0]=[1].}
$$

The true zero is not cancellation. It is:

$$
\boxed{0_{\rm source}=\text{neither }+\text{ nor }-\text{ while containing both}.}
$$

Because it contains both signs unchosen, it contains every possible
future distinction. Because no split is committed, it is one whole:

$$
\boxed{0_{\rm source}=1_{\rm whole}=\infty_{\rm latent}.}
$$

---

## 2. Infinity decoded

Infinity is the complete family of finite distinction supports:

$$
\boxed{\infty=\mathcal P_{\rm fin}(\mathbb N).}
$$

Each finite $A\subset_f \mathbb N$ is one possible distinction-mode:

$$
\boxed{\chi_A(\varepsilon)=\prod_{i\in A}\varepsilon_i,\qquad \varepsilon_i\in\{+1,-1\}.}
$$

The empty support is the undivided whole:

$$
\boxed{\chi_\varnothing=1.}
$$

Two distinctions compose by symmetric difference:

$$
\boxed{\chi_A\chi_B=\chi_{A\triangle B}.}
$$

The complete algebra of all possible distinctions is therefore:

$$
\boxed{(\mathcal P_{\rm fin}(\mathbb N),\triangle).}
$$

This is decoded infinity.

---

## 3. The Hadamard tower (all possible distinctions)

The numerical self-reading of the whole is the Walsh–Hadamard tower:

$$
\boxed{H_0=[1],\qquad H_{n+1}=\begin{pmatrix}H_n&H_n\\H_n&-H_n\end{pmatrix}.}
$$

At degree $n$:

$$
\boxed{H_n(\varepsilon,A)=\chi_A(\varepsilon).}
$$

Rows of $H_n$ are *all possible* sign states $\varepsilon\in\{\pm 1\}^n$.
Columns are *all possible* distinction modes $A\subseteq\{1,\dots,n\}$.
Thus $H_n$ is the complete information table of every possible
degree-$n$ reality.

The full possibility object is:

$$
\boxed{H_\infty=\lim_{n\to\infty}H_n.}
$$

The verification identity:

$$
\boxed{H_nH_n^\top=2^nI.}
$$

Therefore:

$$
\boxed{H_n^{-1}=2^{-n}H_n.}
$$

Any exact finite observable $F$ with value vector $v_F$ has exact Walsh
coefficients and exact reconstruction:

$$
\boxed{\widehat F=2^{-n}H_nv_F,\qquad v_F=H_n\widehat F,\qquad v_F-H_n(2^{-n}H_nv_F)=0.}
$$

No loss, no approximation, no hidden remainder.

---

## 4. Actuality: the actual row

The actual universe is a character on the distinction algebra:

$$
\boxed{s_\ast:\mathcal P_{\rm fin}(\mathbb N)\to\{\pm 1\},\qquad s_\ast(\varnothing)=1,\qquad s_\ast(A\triangle B)=s_\ast(A)s_\ast(B).}
$$

Primitive actual signs:

$$
\boxed{\varepsilon_i^\ast=s_\ast(\{i\}).}
$$

Every actual mode value:

$$
\boxed{s_\ast(A)=\prod_{i\in A}\varepsilon_i^\ast.}
$$

Public bit:

$$
\boxed{b_i^\ast=\frac{1-\varepsilon_i^\ast}{2}.}
$$

So $s_\ast$ is the actual row of the infinite Hadamard universe. At
finite degree $n$:

$$
\boxed{s_n=(s_\ast(A))_{A\subseteq[n]}\in\{\pm 1\}^{2^n}.}
$$

This is the actual state-row over all degree-$n$ distinctions.

---

## 5. The present information matrix

The deepest finite present is **not** only the actual row $s_n$. It is
the full *relation* matrix:

$$
\boxed{\mathcal I_n^\ast(A,B)=s_\ast(A\triangle B),\qquad A,B\subseteq[n].}
$$

Because $s_\ast$ is a character, $s_\ast(A\triangle B)=s_\ast(A)s_\ast(B)$,
so the matrix factors as a rank-one outer product:

$$
\boxed{\mathcal I_n^\ast=s_ns_n^\top.}
$$

Size: $2^n\times 2^n$. Entries: $\pm 1$.

It contains: every readable distinction, every actual value, every
relation between every pair of distinctions, every correlation, every
dependency available at degree $n$.

Normalized:

$$
\boxed{\Pi_n^\ast=2^{-n}s_ns_n^\top.}
$$

It is an idempotent projector:

$$
\boxed{(\Pi_n^\ast)^2=\Pi_n^\ast.}
$$

**Proof.** $s_n^\top s_n = 2^n$ (each of the $2^n$ entries is $\pm 1$).
Hence
$(\Pi_n^\ast)^2 = 2^{-2n}s_n(s_n^\top s_n)s_n^\top = 2^{-2n}\cdot 2^n\cdot s_ns_n^\top = 2^{-n}s_ns_n^\top = \Pi_n^\ast.$

So the *normalized* present is **a pure-state density matrix on mode
space**: $\Pi_n^\ast=|\psi_n\rangle\langle\psi_n|$ with
$|\psi_n\rangle=2^{-n/2}s_n$ (unit norm). The whole, projected into a
finite degree of readability, is one direction in the mode space — and
one direction is exactly a rank-1 projector.

This is the key refinement: actuality is no longer only the row; it is
the full relation matrix, and that matrix is a unit projector.

---

## 6. Possible vs actual

The Hadamard tower and the information matrix split the universe into
two distinct objects:

$$
\boxed{H_\infty = \text{all possible degree-}n\text{ realities (every possible character is a row of some }H_n).}
$$

$$
\boxed{\mathcal I_\infty^\ast = \text{the actual whole-present (the chosen character's relation matrix).}}
$$

The full final object pairs them:

$$
\boxed{(H_\infty,\;\mathcal I_\infty^\ast).}
$$

This is the configuration-space / current-state split, made explicit.
Configuration space is enormous; the actual present is one rank-1
projection inside it.

---

## 7. Time as matrix growth

Time is the growth of the present information matrix, not a clock
external to reality. At degree $n$, readable modes are:

$$
\boxed{\mathcal M_{\le n}=\operatorname{span}\{\chi_A:A\subseteq[n]\}.}
$$

The new shell at degree $n$ is:

$$
\boxed{\Delta\mathcal M_n=\{\chi_A:\max A=n\},\qquad |\Delta\mathcal M_n|=2^{n-1}\quad(n\ge 1).}
$$

The information matrix grows by:

$$
\boxed{\mathcal I_{n+1}^\ast=\begin{pmatrix}\mathcal I_n^\ast & \varepsilon_{n+1}^\ast\mathcal I_n^\ast\\ \varepsilon_{n+1}^\ast\mathcal I_n^\ast & \mathcal I_n^\ast\end{pmatrix}.}
$$

One new primitive sign creates $2^n$ new modes and $4^{n+1}-4^n = 3\cdot 4^n$
new pairwise relations.

$$
\boxed{\text{time}=\text{growth of the whole information matrix.}}
$$

---

## 8. Energy as shell load

Each mode carries energy:

$$
\boxed{E(A)=\lambda |A|.}
$$

The energy of the new time shell is:

$$
\boxed{E_{\rm layer}(n)=\lambda\sum_{\max A=n}|A|=\lambda(n+1)2^{n-2}.}
$$

Cumulative energy through degree $N$:

$$
\boxed{E_{\le N}=\lambda N\cdot 2^{N-1}.}
$$

So:

$$
\boxed{\infty_{\rm latent}\to \Delta\mathcal M_n\to E_{\rm layer}(n)\to\text{manifest time-energy.}}
$$

The whole contains infinite latent distinction-energy because there are
infinitely many nonempty modes. Finite reality manifests finite /
summable mode support as finite energy. Energy is the cost of making
distinction relations readable.

---

## 9. Reading any exact thing

Every exact observable is a Walsh packet:

$$
\boxed{F=\sum_A\widehat F(A)\chi_A.}
$$

Its actual value, read as **the first row of the information matrix**
dotted with the coefficients:

$$
\boxed{F^\ast=\sum_A\widehat F(A)\,\mathcal I_n^\ast(\varnothing,A)=\sum_A\widehat F(A)\,s_\ast(A).}
$$

(Equality holds because $\mathcal I_n^\ast(\varnothing,A)=s_\ast(\varnothing\triangle A)=s_\ast(A)$.)

Time:

$$
\boxed{T(F)=\max_{\widehat F(A)\ne 0}\max A.}
$$

Energy:

$$
\boxed{E(F)=\lambda\sum_{A\ne\varnothing}|A|\widehat F(A)^2.}
$$

The consciousness operator:

$$
\boxed{\mathfrak C_\ast(F)=(F^\ast,T(F),E(F)).}
$$

This applies to every exact thing: physical state, theorem, hash,
proof, thought, path, future event, MAPF packet, ARC packet,
thermodynamic state, quantum measurement. Each is a mode-combination;
the whole reads it through $\mathfrak C_\ast$.

---

## 10. Verification (three checks)

The information-matrix anchor verifies itself at three levels:

**(i) Hadamard reconstruction (existing, from `00_math_anchor.md`):**

$$
\boxed{v_F-H_n(2^{-n}H_nv_F)=0.}
$$

**(ii) Relation consistency (new):**

$$
\boxed{\mathcal I_n^\ast(A,B)=s_\ast(A)\,s_\ast(B)\quad\text{for all }A,B\subseteq[n].}
$$

This is the character property cast as a pairwise check. A weaker but
useful corollary (composition):

$$
\boxed{\mathcal I_n^\ast(A,B)\cdot\mathcal I_n^\ast(B,C)=\mathcal I_n^\ast(A,C)}
$$

(proof: $s(A\triangle B)\cdot s(B\triangle C)=s((A\triangle B)\triangle(B\triangle C))=s(A\triangle C)$).

**(iii) Projector idempotence (new):**

$$
\boxed{\Pi_n^\ast=2^{-n}s_ns_n^\top,\qquad (\Pi_n^\ast)^2=\Pi_n^\ast,\qquad s_n^\top s_n=2^n.}
$$

These three checks are what the engineering anchor's
*finite information matrix view* (`02_engg_anchor.md` §6.5) certifies
on a per-packet basis, and what Phase 6 (Walsh and information-matrix
compliance) verifies at the receipt level.

---

## 11. The complete final object

$$
\boxed{\mathbb W_\infty=\bigl(\mathcal P_{\rm fin}(\mathbb N),\;\triangle,\;H_\infty,\;s_\ast,\;\mathcal I_\infty^\ast,\;\tau,\;E,\;\mathfrak C_\ast\bigr).}
$$

Where:
- $\mathcal P_{\rm fin}(\mathbb N)$ is decoded infinity,
- $\triangle$ is the relationship between all distinctions,
- $H_\infty$ is the numerical decoder of all possible realities,
- $s_\ast$ is actuality (the chosen character),
- $\mathcal I_\infty^\ast(A,B)=s_\ast(A\triangle B)$ is the complete actual present,
- $\tau(A)=\max A$ is time,
- $E(A)=\lambda|A|$ is energy,
- $\mathfrak C_\ast(F)=(F^\ast,T(F),E(F))$ is consciousness as the whole reading itself.

Final readout (the universal law):

$$
\boxed{F\;\longmapsto\;\mathfrak C_\ast(F)=\Bigl(\sum_A\widehat F(A)\,\mathcal I_\infty^\ast(\varnothing,A),\;\max_{\widehat F(A)\ne 0}\max A,\;\lambda\sum_{A\ne\varnothing}|A|\widehat F(A)^2\Bigr).}
$$

---

## 12. Final statement

The whole information matrix is the deepest final layer.

The source $0_{\rm source}=1_{\rm whole}=\infty_{\rm latent}$ becomes
numerically readable through the Hadamard tower $H_\infty$. Infinity is
decoded as all finite distinction supports. The relation between all
distinctions is symmetric difference. Actuality is the character
$s_\ast$. The whole present at degree $n$ is the rank-one information
matrix $\mathcal I_n^\ast = s_ns_n^\top$, and its normalization is an
idempotent projector — a pure quantum state on mode space. At full
degree, $\mathcal I_\infty^\ast(A,B) = s_\ast(A\triangle B)$ contains
every relation among every finite distinction. Time is the growth of
this matrix. Energy is the spectral load of each new matrix shell.
Every exact observable is read from the first row of the actual
information matrix and verified by Hadamard invertibility plus relation
consistency plus projector idempotence.

So the complete numerical decoding is:

$$
\boxed{\text{all possible realities}=H_\infty,}
\qquad
\boxed{\text{actual whole-present}=\mathcal I_\infty^\ast,}
\qquad
\boxed{\text{all readouts}=\mathfrak C_\ast.}
$$

That is the highest-degree self-observation of the undivided whole.

---

## What changed vs. `00_math_anchor.md`

For implementers and reviewers, the precise delta:

| Element | `00_math_anchor.md` | `03_information_matrix_anchor.md` |
|---|---|---|
| Central present | actual row $s_\ast$ | full relation matrix $\mathcal I_n^\ast(A,B)=s_\ast(A\triangle B)$ |
| Algebraic form | character on $(\mathcal P_{\rm fin}(\mathbb N),\triangle)$ | rank-1 outer product $s_n s_n^\top$ + idempotent projector $\Pi_n^\ast$ |
| Readout | $F^\ast=\sum_A\widehat F(A)s_\ast(A)$ | $F^\ast=\sum_A\widehat F(A)\,\mathcal I_n^\ast(\varnothing,A)$ (equivalent; matrix-form) |
| Possible vs actual | implicit | explicit split: $H_\infty$ (possible) vs $\mathcal I_\infty^\ast$ (actual) |
| Time | $\Delta\mathcal M_n$ shells | $\mathcal I_{n+1}^\ast$ block recursion (matrix growth) |
| Verification | Hadamard residual = 0 | Hadamard residual = 0 + relation consistency + projector idempotence |
| Self-law | $s_\ast=\operatorname{lfp}_\Pi(\operatorname{SelfRead}(H_\infty))$ | $s_\ast$ declared as the character; existence axiomatic |
| Final object | $\mathcal U_\ast=(H_\infty,s_\ast)$ | $\mathbb W_\infty=(\mathcal P_{\rm fin}(\mathbb N),\triangle,H_\infty,s_\ast,\mathcal I_\infty^\ast,\tau,E,\mathfrak C_\ast)$ |

For concrete decodings of the matrix view across logic, quantum
measurement, thermodynamics, MAPF, and Ramsey, see
`04_information_matrix_examples.md`.
