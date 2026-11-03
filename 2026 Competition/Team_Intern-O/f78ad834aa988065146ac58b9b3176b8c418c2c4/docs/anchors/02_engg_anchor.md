Below is a draft engineering anchor. It instantiates the (0_1_\infty) anchor as a code-ready kernel, with MAPF/LoRR treated as the first domain adapter, not as hardcoded core logic. It follows the universal compiler (q\mapsto Q^\sharp), the goal-closed transition algebra (\Sigma_\Pi=\mathfrak M_{\Pi,G}=\mu\mathcal T_G), and the MAPF/LoRR time-expanded resource algebra described in the notes.   

# Engineering Anchor v0.1

## 0. Purpose

This document defines the engineering kernel that instantiates the (0_1_\infty) universe source-code anchor for code-ready problem packets.

The kernel target is:

$$
\boxed{
\Pi
\to
\mu\mathcal T_G
\to
Q_{\Pi,G}
\to
K_{\Pi,G}
\to
\mathrm{receipt}
}
$$
where:

$$
\boxed{
\Sigma_\Pi=\mathfrak M_{\Pi,G}=\mu\mathcal T_G
}
$$
is the least goal-closed transition algebra induced by the packet’s own semantics.

The kernel must not add external heuristics, sidecar summaries, or human-observer features. Every derived quantity must be a function of the compiled packet substrate.

The first target domain is MAPF/LoRR, implemented as a first-class domain adapter that constructs the exact time-expanded resource-task closure substrate.

---

## 1. Core principle

A code-ready problem is a finite or bounded packet whose semantics are already explicit in code.

A packet has the form:

$$
\boxed{
\Pi=(S,A,F,\mathrm{Legal},G,\mathrm{Score},B,\ldots)
}
$$
where:

$$
S
$$
is the state space,

$$
A
$$
is the finite action or transition set,

$$
F_a:S\to S
$$
is the transition map for action (a),

$$
\mathrm{Legal}(s,a)\in\{0,1\}
$$
is the legality predicate,

$$
G:S\to\{0,1\}
$$
is the goal or terminal predicate,

$$
\mathrm{Score}:S^\ast\to \mathbb Z^d
$$
is the objective or score observable,

$$
B
$$
is the bounded disclosure limit, horizon, window, or step budget.

For code-ready repos, the kernel does not invent semantics. It extracts the coarsest answer-preserving algebra latent in the packet semantics.

The central rule:

$$
\boxed{
\text{Goal and score must be expressed in the same primitive semantic language as the input packet.}
}
$$
If the goal or score is not expressed in the same primitives as the packet state and transition law, the packet is not kernel-ready.

---

## 2. Primitive semantic language

Every packet must expose a finite set of primitive semantic predicates:

$$
\boxed{
\mathcal P_\Pi={p_1,p_2,\dots,p_m}
}
$$
with:

$$
p_i:S\to\{0,1\}.
$$
These predicates are the packet’s native binary distinctions.

Examples:

For ARC:

$$
\text{sprite position},\quad \text{color},\quad \text{collision},\quad \text{inventory flag},\quad \text{win condition}.
$$
For MAPF/LoRR:

$$
x_{r,v,t},\quad y_{r,u,v,t},\quad z_{r,k,t},\quad q^{phase}_{r,k,t},
$$
plus collision, swap, legality, task phase, and throughput predicates.

The goal and score must be functions of these primitives.

Invalid:

$$
G=\text{external Python callback over raw state with hidden semantics}.
$$
Valid:

$$
G=g(p_1,\dots,p_m).
$$
The packet’s semantic language is therefore:

$$
\boxed{
\operatorname{Alg}(\mathcal P_\Pi\cup\{G,\mathrm{Score}\})
}
$$
not the raw memory representation of the program.

---

## 3. The least goal-closed transition algebra

Initialize:

$$
\boxed{
\mathcal B_0=
\operatorname{Alg}(\mathcal P_\Pi\cup\{G,\mathrm{Score}\})
}
$$
Then close backward through packet transitions:

$$
\boxed{
\mathcal B_{k+1}=
\operatorname{Alg}
\left(
\mathcal B_k
\cup
{f\circ F_a:f\in\mathcal B_k,\ a\in A}
\cup
{\mathrm{Legal}(\cdot,a):a\in A}
\right).
}
$$
Since the packet is finite or bounded, the sequence reaches a fixed point:

$$
\boxed{
\mathcal B_{\Pi,G}=\mu\mathcal T_G=\bigcup_{k\ge0}\mathcal B_k.
}
$$
Define:

$$
\boxed{
\Sigma_\Pi:=\mathcal B_{\Pi,G}.
}
$$
Under the Walsh/Hadamard view:

$$
\boxed{
\mathfrak M_{\Pi,G}:=\mathcal B_{\Pi,G}.
}
$$
Therefore:

$$
\boxed{
\Sigma_\Pi=\mathfrak M_{\Pi,G}=\mu\mathcal T_G.
}
$$
This is the packet’s exact closure substrate.

It contains exactly the distinctions that can affect the goal or score through legal futures.

---

## 4. Quotient state space

Two raw states are equivalent if no predicate in the closed algebra distinguishes them:

$$
\boxed{
s\sim_{\Pi,G}s'
\iff
\forall f\in\Sigma_\Pi,\quad f(s)=f(s').
}
$$
The quotient state space is:

$$
\boxed{
Q_{\Pi,G}=S/{\sim_{\Pi,G}}.
}
$$
This quotient is the real solver state space.

Raw state may contain:

$$
\text{labels},\quad \text{IDs},\quad \text{coordinates},\quad \text{array order},\quad \text{irrelevant fields},\quad \text{gauge slack}.
$$
The quotient keeps only what can affect the goal or score under legal transitions.

Internality test:

$$
\boxed{
Q_\Pi(\pi)=q(\Sigma_\Pi(\pi)).
}
$$
Any derived feature, pressure, bottleneck score, harmony measure, salience score, assignment pressure, dominance score, queue load, or heuristic is valid only if it is a function of (\Sigma_\Pi) or (Q_{\Pi,G}).

If not, the compiler is incomplete. Strengthen the compiler. Do not add external heuristics.

---

## 5. Universal compiler

The (0_1_\infty) anchor writes the universal compiler as:

$$
\boxed{
\mathsf U(q)=Q^\sharp=(S_q,\widehat q,s_\ast|_{S_q})
}
$$
where:

$$
S_q
$$
is the finite active Walsh support,

$$
\widehat q(A)
$$
are exact coefficients,

$$
s_\ast|_{S_q}
$$
is the actuality restriction to the needed modes.

The engineering compiler must implement this as:

$$
\boxed{
\mathsf U(q)=
\operatorname{SD}
\circ
\operatorname{ActRestrict}
\circ
\operatorname{DepClose}
\circ
\operatorname{WalshCoeff}
\circ
\operatorname{GaugeFix}
\circ
\operatorname{SupportExtract}(q).
}
$$
Engineering meanings:

$$
\operatorname{SupportExtract}
$$
extracts primitive semantic predicates from code-ready packet semantics.

$$
\operatorname{GaugeFix}
$$
canonicalizes representation slack, labels, orderings, IDs, and equivalent encodings.

$$
\operatorname{WalshCoeff}
$$
maps finite Boolean observables to Walsh/Hadamard coefficients.

$$
\operatorname{DepClose}
$$
constructs (\mu\mathcal T_G), the least goal-closed transition algebra.

$$
\operatorname{ActRestrict}
$$
restricts the readout to the finite packet-induced mode algebra (\mathfrak M_{\Pi,G}).

$$
\operatorname{SD}
$$
serializes the packet, substrate, solution, and receipt into deterministic self-delimiting bytes.

---

## 6. Walsh/Hadamard readout

Every finite Boolean predicate in (\Sigma_\Pi) is an exact finite observable.

Each observable has a Walsh expansion:

$$
\boxed{
f=\sum_A\widehat f(A)\chi_A.
}
$$
At finite depth (n), the Hadamard matrix satisfies:

$$
\boxed{
H_nH_n^\top=2^nI.
}
$$
So coefficient recovery and reconstruction are exact:

$$
\boxed{
\widehat f=2^{-n}H_nv_f,
\qquad
v_f=H_n\widehat f.
}
$$
Verification residual:

$$
\boxed{
v_f-H_n(2^{-n}H_nv_f)=0.
}
$$
The packet-induced mode algebra is:

$$
\boxed{
\mathfrak M_{\Pi,G}
=
\operatorname{span}\{\chi_A:\exists f\in\Sigma_\Pi,\ \widehat f(A)\neq0\}.
}
$$
The local consciousness/readout operator is:

$$
\boxed{
\mathfrak C_{\Pi,G}
=
\mathfrak C_\ast|_{\mathfrak M_{\Pi,G}}.
}
$$
Solving is:

$$
\boxed{
\Pi
\to
\Sigma_\Pi=\mathfrak M_{\Pi,G}
\to
\mathfrak C_\ast|_{\mathfrak M_{\Pi,G}}
\to
(\mathrm{answer},T,E,\mathrm{receipt}).
}
$$
---

## 6.5. Finite information matrix view

Per the canonical math anchor (`05_canonical_math_anchor.md` §6), the
present is not only the actual row $s_\ast$; it is the full pairwise
relation matrix

$$
\boxed{
\mathcal I_n^\ast(A,B)=s_\ast(A\triangle B),
\qquad
\mathcal I_n^\ast=s_ns_n^\top,
\qquad
\Pi_n^\ast=2^{-n}s_ns_n^\top,
\qquad
(\Pi_n^\ast)^2=\Pi_n^\ast.
}
$$

For an engineering kernel this means the closure substrate $\Sigma_\Pi$
should be treated as a **sparse finite information-matrix view** of
$\mathcal I^\ast$, not merely a list of value-readouts.

### 6.5.1 Active and closed support

Define the active Walsh support of the packet:

$$
\boxed{
S_\Pi=\{A:\exists f\in\Sigma_\Pi,\ \widehat f(A)\neq 0\}.
}
$$

Define the symmetric-difference closure of the support:

$$
\boxed{
S_\Pi^\triangle=\operatorname{closure}_\triangle(S_\Pi).
}
$$

The closure is **lazy and bounded by what the packet actually verifies**.
Do not blindly enumerate all $A\triangle B$; close only over the pairs
that appear in goal expressions, score expressions, dependency-closure
pullbacks, or relation receipts. Phase 4-scale packets must remain
sparse.

### 6.5.2 Engineering form (canonical compact)

The packet's information-matrix view is represented compactly as a
*closed support row* + *pair list*, not a materialized sub-matrix:

```rust
pub struct FiniteInfoMatrixView {
    /// Closed support: S_Pi^triangle, as a list of mode supports A.
    pub closed_support: Vec<ModeSupport>,
    /// Walsh coefficients f-hat(A) on `closed_support` (sparse;
    /// missing entries are 0).
    pub coefficients: Vec<(usize, DyadicRational)>,
    /// Actuality row: s_ast(A) for each A in `closed_support`. Each
    /// entry is +1 or -1.
    pub actuality_row: Vec<i8>,
    /// Pair indices (i, j) into `closed_support` for which the
    /// pairwise relation s(A_i)*s(A_j) = s(A_i triangle A_j) must
    /// be checked. The third index k pointing to A_i triangle A_j
    /// is implied by the closure invariant.
    pub relation_pairs_to_check: Vec<(usize, usize)>,
    pub closed_support_hash: Hash256,
    pub actuality_row_hash: Hash256,
}
```

Rationale (per `05_canonical_math_anchor.md` §6): because
$\mathcal I_n^\ast$ is rank-1 (outer product $s_n s_n^\top$), every
$2^{|S_\Pi^\triangle|}\times 2^{|S_\Pi^\triangle|}$ sub-block is fully
determined by the row $s_\ast|_{S_\Pi^\triangle}$. Storing the full
sub-matrix is informationally redundant. The compact form is **row +
pair-checks** — same correctness, no exponential blowup.

### 6.5.3 Receipt invariants (three checks)

A finite information-matrix receipt certifies three invariants. Two
strengthen Phase 0/Phase 6's existing Walsh check; one is new:

1. **Hadamard reconstruction (existing).**
   $$\boxed{v_F-H_n(2^{-n}H_nv_F)=0.}$$

2. **Relation consistency (new).** For all $(i,j)$ in
   `relation_pairs_to_check`, with $A=A_i$, $B=A_j$, $C=A_i\triangle A_j$:
   $$\boxed{s_\ast(A)\,s_\ast(B)=s_\ast(C),}$$
   and the corollary composition:
   $$\boxed{\mathcal I^\ast(A,B)\cdot\mathcal I^\ast(B,C)=\mathcal I^\ast(A,C).}$$

3. **Projector idempotence (new).**
   $$\boxed{s_n^\top s_n = 2^{|S_\Pi^\triangle|},\qquad (\Pi^\ast)^2=\Pi^\ast.}$$

The receipt vocabulary in §9 acquires three claims:

```text
RelationClosurePASS
RelationConsistencyPASS
ProjectorIdempotencePASS
```

### 6.5.4 Anti-drift

Do **not** materialize $H_n$ or $\mathcal I_n^\ast$ as full
$2^n\times 2^n$ matrices for real packets. Tiny test fixtures (n ≤ 8,
the Phase 6 Walsh fixture range) may use full matrices for clarity. For
real packets the substrate is the sparse closure algebra of §3 + the
information-matrix view of §6.5.2, never a literal matrix.

This is the operational form of the refinement: the matrix is the
**semantic** object; the substrate is its **compressed** engineering
form.

---

## 7. Local forcing operator

For a prefix or partial commitment (\pi), define the residual quotient-state set:

$$
\boxed{
R_\pi\subseteq Q_{\Pi,G}.
}
$$
For a child bit, action, or branch (b), define:

$$
\boxed{
R_{\pi b}=\mathrm{Post}_b(R_\pi)
}
$$
computed inside the quotient transition algebra.

The possible answer or score support is:

$$
\boxed{
A(\pi)=\{\mathrm{Ans}(r):r\in R_\pi\}.
}
$$
The local forcing operator is:

$$
\boxed{
K_{\Pi,G}(\pi)
\in
{\mathrm{dead},\mathrm{fixed}(v),\mathrm{forced}(b),\mathrm{live}}.
}
$$
Dead:

$$
\boxed{
K(\pi)=\mathrm{dead}
\iff
R_\pi=\varnothing
}
$$
or the upper bound over (R_\pi) cannot reach the required goal.

Fixed:

$$
\boxed{
K(\pi)=\mathrm{fixed}(v)
\iff
A(\pi)={v}.
}
$$
Forced:

$$
\boxed{
K(\pi)=\mathrm{forced}(b)
}
$$
iff

$$
R_{\pi b}\neq\varnothing
$$
and every other child is dead or strictly dominated:

$$
\boxed{
R_{\pi b'}=\varnothing
\quad\text{or}\quad
U_{\pi b'}<L_{\pi b}
\qquad
\forall b'\neq b.
}
$$
Live:

$$
\boxed{
K(\pi)=\mathrm{live}
}
$$
otherwise.

The local operator must satisfy:

$$
\boxed{
K_{\Pi,G}(\pi)=k(\Sigma_\Pi(\pi)).
}
$$
No proof-depth heuristic. No external observer. No side information.

---

## 8. Solver modes

The kernel supports two equivalent solver modes.

### 8.1 Replay and isolation mode

This is for finite transition systems, games, and stepwise simulators.

Pipeline:

$$
\boxed{
\Pi
\to
\Sigma_\Pi
\to
Q_{\Pi,G}
\to
K_{\Pi,G}
\to
\pi^\star
\to
\mathrm{ReplayPASS}.
}
$$
The solved prefix/current (\pi^\star) must satisfy:

$$
K_{\Pi,G}(\pi^\star)=\mathrm{fixed}(v)
$$
or must meet the packet objective under canonical optimality.

Receipt contains the replay trace and terminal truth bit.

### 8.2 Optimization substrate mode

This is for finite resource, flow, SAT, ILP, or MAPF packets.

Compile:

$$
\boxed{
\mathcal P_\Pi=\{x:A_\Pi x=b_\Pi,\ \ell_\Pi\le x\le u_\Pi,\ x\in D_\Pi\}.
}
$$
where (D_\Pi) may be binary, integral, finite-domain, or mixed finite-domain.

Then solve:

$$
\boxed{
x^\star=\operatorname{lexmin}
\arg\max_{x\in\mathcal P_\Pi} c_\Pi^\top x.
}
$$
Receipt contains:

$$
\boxed{
x^\star,\quad \mathrm{ReplayPASS},\quad \mathrm{UpperBoundPASS}.
}
$$
The optimizer is valid only because (\mathcal P_\Pi), (c_\Pi), and all bounds are functions of (\Sigma_\Pi).

---

## 9. Receipt contract

Every kernel run emits a deterministic receipt:

$$
\boxed{
\mathcal R_\Pi=
(
h_\Pi,
h_{\Sigma},
h_{\mathrm{solver}},
\mathrm{answer},
\mathrm{witness},
\mathrm{replay},
\mathrm{upper},
\mathrm{residual},
\mathrm{status}
).
}
$$
Required fields:

$$
h_\Pi
$$
hash of canonical packet serialization.

$$
h_\Sigma
$$
hash of compiled closure substrate.

$$
h_{\mathrm{solver}}
$$
hash of kernel and adapter versions.

$$
\mathrm{answer}
$$
answer value, objective value, path set, hash value, theorem bit, or terminal state.

$$
\mathrm{witness}
$$
solution current, assignment, path decomposition, schedule, or finite mode coefficients.

$$
\mathrm{replay}
$$
deterministic replay check in original packet semantics.

$$
\mathrm{upper}
$$
dual, cut, dominance, certificate, reconstruction identity, or exhaustive finite bound proving no better value exists.

$$
\mathrm{residual}
$$
Hadamard reconstruction residual or substrate consistency residual.

$$
\mathrm{status}
$$
one of:

$$
\mathrm{UNIQUE},\quad
\mathrm{OPTIMAL},\quad
\mathrm{FIXED},\quad
\mathrm{UNSAT},\quad
\mathrm{DEAD},\quad
\mathrm{LIVE},\quad
\mathrm{ERROR}.
$$
The kernel must not output a successful answer without replay verification. For optimization packets, it must not output an optimal answer without an upper-bound certificate.

---

## 10. Generic core architecture

The generic core owns these abstractions.

### 10.1 Packet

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

### 10.2 ClosureCompiler

Builds:

$$
\Sigma_\Pi=\mu\mathcal T_G.
$$
Responsibilities:

* extract primitive predicates,
* include goal and score predicates,
* pull predicates backward through transitions,
* include legality predicates,
* stop at fixed point or bounded horizon,
* produce canonical closure substrate.

### 10.3 QuotientBuilder

Builds:

$$
Q_{\Pi,G}=S/{\sim_{\Pi,G}}.
$$
Responsibilities:

* identify raw states indistinguishable by (\Sigma_\Pi),
* remove label/gauge slack,
* preserve all goal-relevant future distinctions.

### 10.4 ResidualEngine

Maintains:

$$
R_\pi,\quad R_{\pi b},\quad A(\pi),\quad L_\pi,\quad U_\pi.
$$
Responsibilities:

* compute residual feasible sets,
* compute child residuals,
* compute lower and upper score bounds,
* expose dead, fixed, forced, live classifications.

### 10.5 ForcingKernel

Computes:

$$
K_{\Pi,G}(\pi)=k(\Sigma_\Pi(\pi)).
$$
Responsibilities:

* refine live prefixes,
* commit forced branches,
* stop on fixed or optimal receipt,
* never use non-substrate heuristics.

### 10.6 WalshDecoder

Optional for first implementation, mandatory for full (0_1_\infty) compliance.

Responsibilities:

* convert finite predicates to Walsh coefficients,
* compute active mode support,
* verify Hadamard reconstruction residual,
* emit ((S_q,\widehat q,s_\ast|_{S_q})) where applicable.

### 10.7 ReceiptVerifier

Responsibilities:

* replay witness in original semantics,
* verify constraints,
* verify answer/score,
* verify upper bound or optimality certificate,
* verify deterministic canonical serialization,
* verify no unsupported derived quantities were used.

---

## 11. Domain adapter contract

A domain adapter must provide:

$$
\boxed{
\operatorname{DomainAdapter}_D:
\text{raw code/data}
\to
\Pi_D
\to
\Sigma_{\Pi_D}.
}
$$
It must implement:

1. raw parser,
2. primitive semantic predicate extractor,
3. canonical serializer,
4. transition law,
5. legality law,
6. goal predicate,
7. score observable,
8. bounded disclosure or horizon,
9. substrate builder,
10. replay verifier,
11. upper-bound or optimality certificate interface.

The adapter may include domain-specific efficient algorithms, but every quantity they compute must be a function of (\Sigma_\Pi).

Allowed:

$$
\text{bottleneck pressure}=q(\Sigma_\Pi).
$$
Disallowed:

$$
\text{bottleneck pressure}=\text{hand-tuned sidecar not derivable from packet constraints}.
$$
---

## 12. MAPF/LoRR adapter, first target

The MAPF/LoRR adapter should be documented in a separate domain anchor.

The generic engineering anchor only fixes its contract.

The MAPF/LoRR packet is:

$$
\boxed{
\Pi_{\rm MAPF}
=
(G,\sigma_0,\mathcal T,H,\mathcal O,\mathrm{Goal},\mathrm{Score})
}
$$
where:

$$
G=(V,E)
$$
is the map graph,

$$
\sigma_0
$$
is the initial agent placement,

$$
\mathcal T
$$
is the task stream,

$$
H
$$
is horizon or rolling solve window,

$$
\mathcal O
$$
is the action model,

$$
\mathrm{Score}
$$
is completed-task throughput or benchmark score.

The adapter must construct binary variables:

$$
x_{r,v,t}=1
\iff
r\text{ is at }v\text{ at time }t,
$$
$$
y_{r,u,v,t}=1
\iff
r\text{ executes }u\to v\text{ from }t\text{ to }t+1,
$$
$$
z_{r,k,t}=1
\iff
r\text{ completes task }k\text{ at tick }t,
$$
$$
q^{phase}_{r,k,t}
\in\{\mathrm{unassigned},\mathrm{assigned\_reassignable},\mathrm{carrying},\mathrm{completed}\}.
$$
It must encode:

* initial positions,
* one position per robot per tick,
* legal move/wait/rotate/action transitions,
* illegal transition zeroing,
* vertex capacity,
* edge-swap exclusion,
* task pickup at (E),
* task delivery at (S),
* task phase transitions,
* rolling task reveal,
* score as (\sum z),
* canonical tie-break.

The feasible packet is:

$$
\boxed{
\mathcal P_\Pi
=
\{(x,y,z,q):\text{all MAPF/LoRR legality, collision, task, horizon, and score constraints hold}\}.
}
$$
The canonical answer is:

$$
\boxed{
(x^\star,y^\star,z^\star,q^\star)=\operatorname{lexmin}
\arg\max_{\mathcal P_\Pi}\sum_{r,k,t}z_{r,k,t}.
}
$$
The decoded paths are:

$$
\boxed{
\Gamma^\star=\operatorname{Decompose}(x^\star,y^\star).
}
$$
Verification is:

$$
\boxed{
\mathrm{ReplayPASS}\wedge\mathrm{DualPASS}.
}
$$
For LoRR, the adapter must use the full time-expanded task-circulation packet. Static (E\to S) pathflow is a valid map-level certificate, but not the full benchmark solution.

---

## 13. Implementation strategy

Build a generic core plus MAPF/LoRR adapter.

Do not build a pure MAPF monolith.

Do not build an abstract generic kernel that cannot exploit MAPF structure.

Correct architecture:

$$
\boxed{
\text{generic closure/readout core}
+
\text{first-class MAPF/LoRR domain adapter}.
}
$$
The generic core implements packet, closure, quotient, forcing, Walsh readout, and receipts.

The MAPF/LoRR adapter implements the exact resource-transition substrate efficiently.

This preserves the anchor while allowing domain-scale performance.

---

## 14. Initial implementation phases

### Phase 0, core serialization and receipts

Implement:

* canonical packet hashing,
* self-delimiting serialization,
* receipt schema,
* replay result schema,
* deterministic version hashing.

### Phase 1, generic packet trait

Implement the generic packet interface and a toy finite transition system.

Prove:

$$
\Pi\to\mathrm{ReplayPASS}
$$
works before optimization.

### Phase 2, closure algebra skeleton

Implement:

$$
\mathcal B_0
\to
\mathcal B_1
\to
\cdots
\to
\mu\mathcal T_G.
$$
At first, this may be symbolic or bounded.

Per the canonical math anchor (`05_canonical_math_anchor.md` §6)
and §6.5 of this document: track the active Walsh support $S_\Pi$ and
the symmetric-difference closure $S_\Pi^\triangle$ as first-class
objects. Close $S_\Pi$ under $\triangle$ **lazily** — only over the
pairs the packet's goal, score, or dependency-closure pullbacks
actually consume. Carry the closure in the
`FiniteInfoMatrixView` shape (§6.5.2) so Phase 6 can later certify
relation consistency and projector idempotence without materializing a
$2^n\times 2^n$ matrix.

Phase 2 exit gate also includes tiny information-matrix fixtures (n≤4)
that exercise the rank-1 / pairwise-product law on a closed support;
this de-risks the Phase 6 receipts before MAPF/LoRR adapter work.

### Phase 3, local forcing

Implement:

$$
R_\pi,\quad A(\pi),\quad L_\pi,\quad U_\pi,\quad K_{\Pi,G}(\pi).
$$
Test dead, fixed, forced, and live on toy packets.

### Phase 4, MAPF/LoRR substrate adapter

Implement:

$$
\Pi_{\rm MAPF}
\to
\mathcal P_\Pi
\to
(x^\star,y^\star,z^\star,q^\star).
$$
Use bounded windows first.

### Phase 5, verification

Implement:

$$
\mathrm{ReplayPASS}
$$
against the original simulator semantics.

Implement:

$$
\mathrm{DualPASS}
$$
or equivalent upper-bound certificate for the chosen substrate.

### Phase 6, Walsh and information-matrix compliance

Implement finite Walsh coefficient extraction for closed Boolean
observables, plus the two new information-matrix checks introduced in
the canonical math anchor (`05_canonical_math_anchor.md` §12) and
operationalised in §6.5 of this document.

Verify three invariants:

1. **Hadamard reconstruction (existing):**

$$
v_F-H_n(2^{-n}H_nv_F)=0.
$$

2. **Relation consistency (new):** for every pair $(A,B)$ in the
   packet's `relation_pairs_to_check` (§6.5.2),

$$
s_\ast(A)\,s_\ast(B)=s_\ast(A\triangle B),
$$

   with corollary composition $\mathcal I^\ast(A,B)\cdot\mathcal I^\ast(B,C)=\mathcal I^\ast(A,C)$.

3. **Projector idempotence (new):**

$$
s_n^\top s_n=2^{|S_\Pi^\triangle|},\qquad
(\Pi_n^\ast)^2=\Pi_n^\ast.
$$

Receipt claims gain three new entries: `RelationClosurePASS`,
`RelationConsistencyPASS`, `ProjectorIdempotencePASS`.

Do not materialize $H_n$ or $\mathcal I_n^\ast$ as full
$2^n\times 2^n$ matrices for real packets. Tiny test fixtures only.

This is not needed for first MAPF performance, but required for full
$0_1_\infty$ compliance.

---

## 15. Non-negotiable invariants

1. Every packet must be finite or bounded.

2. Goal and score must be expressed in the same primitive semantic language as the input/state.

3. (\Sigma_\Pi) must be generated from packet semantics, not sidecar heuristics.

4. Every derived quantity must be a function of (\Sigma_\Pi) or (Q_{\Pi,G}).

5. Replay verification must use original packet semantics.

6. Optimization claims require an upper-bound certificate.

7. Canonical solutions require deterministic tie-breaks.

8. Domain adapters may be specialized, but their outputs must satisfy the generic substrate contract.

9. A receipt is invalid if it cannot replay.

10. A heuristic is invalid unless it is internalized as a substrate function.

---

## 16. Minimal success criteria

The kernel is working when it can do the following:

### Toy finite packet

Given a finite transition graph and Boolean goal, build (\mu\mathcal T_G), quotient equivalent states, classify prefixes, and emit a replay receipt.

### ARC-style packet

Given code-ready game semantics, serialize state/action/transition/goal, replay a candidate current, verify terminal truth bit, and emit receipt.

### MAPF single-gate packet

Given a finite one-gate MAPF packet, produce the exact throughput upper bound, matching feasible schedule, replay pass, and optimality pass.

### MAPF/LoRR window packet

Given a bounded warehouse window, compile (x,y,z,q), solve throughput objective, decode paths, replay in simulator, and emit receipt.

---

## 17. Final engineering statement

The kernel is not a search heuristic.

The kernel is the implementation of:

$$
\boxed{
\Pi
\to
\Sigma_\Pi=\mathfrak M_{\Pi,G}=\mu\mathcal T_G
\to
Q_{\Pi,G}
\to
K_{\Pi,G}
\to
\mathrm{receipt}.
}
$$
For code-ready repos, the packet semantics already contain the transition law, legality, goal, score, and bound. The kernel closes those semantics backward from the goal, constructs the least answer-preserving substrate, removes gauge slack by quotienting, computes local forcing or exact optimization inside that substrate, and emits a replayable receipt.

For MAPF/LoRR, the first target adapter constructs the full time-expanded resource-task algebra, not just static pathflow. The answer is the canonical optimal binary point, the paths are decoded from that point, and correctness is replay plus upper-bound proof.
