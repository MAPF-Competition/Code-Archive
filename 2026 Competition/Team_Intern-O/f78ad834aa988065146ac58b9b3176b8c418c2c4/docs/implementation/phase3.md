Phase 3 is the **local forcing and residual classification phase**.

It is directly affected by the new canonical math anchor, but surgically. The forcing operator remains:

[
K_{\Pi,G}(\pi)=k(\Sigma_\Pi(\pi)).
]

The new anchor merge adds one stronger interpretation:

[
K_{\Pi,G}(\pi)=k(\mathcal I_\Pi^\ast(\pi)),
]

where (\mathcal I_\Pi^\ast) is represented through the sparse finite information-matrix view of (\Sigma_\Pi), not as a literal matrix. The engineering anchor already defines local forcing, residual sets, answer supports, bounds, and the finite information-matrix view.  The canonical math anchor makes the matrix relation explicit through (\mathcal I_n^\ast(A,B)=s_\ast(A\triangle B)), rank-one factorization, and projector idempotence. 

# Phase 3: Local Forcing and Residual Classification

## 0. Phase objective

Phase 3 consumes the closure substrate from Phase 2 and implements the local forcing operator.

Input:

[
\Pi,\quad \Sigma_\Pi,\quad Q_{\Pi,G},\quad \pi.
]

Output:

[
K_{\Pi,G}(\pi)\in
{\mathrm{dead},\mathrm{fixed}(v),\mathrm{forced}(b),\mathrm{live}}.
]

Phase 3 does not solve MAPF/LoRR.
Phase 3 does not implement an optimizer.
Phase 3 does not implement a planner.
Phase 3 implements exact prefix classification.

The core object:

[
\boxed{
\Pi
\to
\Sigma_\Pi
\to
R_\pi
\to
A(\pi),L_\pi,U_\pi
\to
K_{\Pi,G}(\pi)
\to
\mathrm{ForcingReceipt}.
}
]

---

## 1. Phase 3 depends on Phase 2

Phase 3 assumes Phase 2 already provides:

```text id="wqdfpv"
ClosureSubstrate
ClosedPredicate
DependencyGraph
FiniteInfoMatrixView
SubstrateBuildReceipt
```

Phase 3 must not rebuild closure.

It may read:

[
\Sigma_\Pi,
\quad
S_\Pi,
\quad
S_\Pi^\triangle,
\quad
\text{relation_pairs_to_check}.
]

It must not mutate (\Sigma_\Pi).

If a forcing classification needs a predicate, support, or relation not present in (\Sigma_\Pi), return:

```text id="xqo9zi"
ForcingStatus::IncompleteSubstrate
```

Do not add side information.

---

## 2. Core definitions

A prefix (\pi) is a partial commitment.

In replay domains, (\pi) may be an action prefix.

In optimization domains, (\pi) may be a partial variable assignment.

In the core, keep it abstract.

```rust id="a6zowv"
pub struct Prefix {
    pub choices: Vec<BranchChoice>,
    pub prefix_hash: Hash256,
}
```

```rust id="lvda03"
pub enum BranchChoice {
    Bit(bool),
    Symbol(String),
    Assign {
        variable_id: String,
        value: CValue,
    },
}
```

A residual is the set of quotient states or feasible completions compatible with (\pi):

[
\boxed{
R_\pi\subseteq Q_{\Pi,G}.
}
]

A child residual is:

[
\boxed{
R_{\pi b}=\mathrm{Post}*b(R*\pi).
}
]

The answer support is:

[
\boxed{
A(\pi)={\mathrm{Ans}(r):r\in R_\pi}.
}
]

Bounds are:

[
\boxed{
L_\pi\le \mathrm{Score}(r)\le U_\pi
\qquad r\in R_\pi.
}
]

---

## 3. ResidualProvider interface

Do not hardcode residuals into the core. Define a trait.

```rust id="ydq0zr"
pub trait ResidualProvider {
    type Residual;

    fn root_residual(
        &self,
        substrate: &ClosureSubstrate,
    ) -> Result<Self::Residual, ResidualError>;

    fn residual_for_prefix(
        &self,
        substrate: &ClosureSubstrate,
        prefix: &Prefix,
    ) -> Result<Self::Residual, ResidualError>;

    fn children(
        &self,
        substrate: &ClosureSubstrate,
        prefix: &Prefix,
        residual: &Self::Residual,
    ) -> Result<Vec<ChildResidual<Self::Residual>>, ResidualError>;

    fn answer_support(
        &self,
        substrate: &ClosureSubstrate,
        residual: &Self::Residual,
    ) -> Result<AnswerSupport, ResidualError>;

    fn score_bounds(
        &self,
        substrate: &ClosureSubstrate,
        residual: &Self::Residual,
    ) -> Result<ScoreBounds, ResidualError>;

    fn residual_hash(
        &self,
        residual: &Self::Residual,
    ) -> Hash256;
}
```

```rust id="yf2uq9"
pub struct ChildResidual<R> {
    pub choice: BranchChoice,
    pub residual: R,
    pub residual_hash: Hash256,
}
```

For Phase 3, implement this only for toy finite packets.

For MAPF/LoRR later, the Phase 4 adapter will implement residuals as resource/constraint subsets, not enumerated states.

---

## 4. AnswerSupport

```rust id="mbnqgv"
pub enum AnswerSupport {
    Empty,
    Bool {
        possible_false: bool,
        possible_true: bool,
    },
    FiniteValues {
        values: Vec<CValue>,
    },
    ScoreInterval {
        lower: ScoreValue,
        upper: ScoreValue,
    },
}
```

Rules:

```text id="5gujxv"
Empty means dead.
Bool with exactly one possible value means fixed.
FiniteValues with one value means fixed.
ScoreInterval with equal lower and upper may be fixed if score is the answer.
```

---

## 5. ScoreBounds

```rust id="tib67g"
pub struct ScoreBounds {
    pub lower: Option<ScoreValue>,
    pub upper: Option<ScoreValue>,
    pub objective_sense: ObjectiveSense,
    pub certificate_kind: BoundCertificateKind,
    pub exact: bool,
}
```

```rust id="4f65w7"
pub enum BoundCertificateKind {
    ExhaustiveFinite,
    ClosureDerived,
    DomainCertificate,
    None,
}
```

Phase 3 may use bounds only if they are exact or certified.

No heuristic bounds.

No probabilistic bounds.

No learned scores.

---

## 6. Forcing classification

```rust id="j4qmch"
pub enum ForcingClass {
    Dead,
    Fixed(CValue),
    Forced(BranchChoice),
    Live,
    IncompleteSubstrate,
    Error(String),
}
```

Classification rules:

### Dead

[
\boxed{
K(\pi)=\mathrm{dead}
\iff
R_\pi=\varnothing.
}
]

Also dead if the certified upper bound cannot reach the desired threshold.

For maximization:

[
\boxed{
U_\pi < G_{\min}
\Rightarrow
\mathrm{dead}.
}
]

### Fixed

[
\boxed{
K(\pi)=\mathrm{fixed}(v)
\iff
A(\pi)={v}.
}
]

For Boolean goals:

```text id="uwm70m"
possible_true = true, possible_false = false  => fixed(true)
possible_true = false, possible_false = true  => fixed(false)
```

### Forced

[
\boxed{
K(\pi)=\mathrm{forced}(b)
}
]

iff one child is non-dead and every other child is dead, or one child strictly dominates all others.

For maximization:

[
\boxed{
L_{\pi b}>\max_{b'\ne b}U_{\pi b'}
\Rightarrow
\mathrm{forced}(b).
}
]

If there is equality, do not force unless the canonical tie-break is explicitly encoded in (\Sigma_\Pi) and certified.

### Live

[
\boxed{
K(\pi)=\mathrm{live}
}
]

iff more than one child remains possible and no fixed or forced classification is certified.

---

## 7. ForcingKernel

```rust id="n7rsyu"
pub struct ForcingKernel<P: ResidualProvider> {
    pub residual_provider: P,
}
```

```rust id="ozanc2"
impl<P: ResidualProvider> ForcingKernel<P> {
    pub fn classify(
        &self,
        packet_id: PacketId,
        substrate: &ClosureSubstrate,
        prefix: &Prefix,
    ) -> Result<ForcingOutput, ForcingError> {
        // implemented in Phase 3
    }
}
```

```rust id="f9khv3"
pub struct ForcingOutput {
    pub packet_id: PacketId,
    pub substrate_id: SubstrateId,
    pub prefix_hash: Hash256,
    pub residual_hash: Hash256,

    pub class: ForcingClass,
    pub answer_support: AnswerSupport,
    pub score_bounds: ScoreBounds,

    pub child_summaries: Vec<ChildSummary>,
    pub evidence: ForcingEvidence,
}
```

```rust id="aondcr"
pub struct ChildSummary {
    pub choice: BranchChoice,
    pub residual_hash: Hash256,
    pub class_preview: Option<ForcingClass>,
    pub answer_support: Option<AnswerSupport>,
    pub score_bounds: Option<ScoreBounds>,
}
```

---

## 8. ForcingEvidence and new anchor influence

The new canonical anchor requires the finite packet to be treated as a sparse information-matrix view, not merely a list of predicates.

So every forcing output must include evidence that its classification is internal to (\Sigma_\Pi).

```rust id="q6j01i"
pub struct ForcingEvidence {
    pub predicates_used: Vec<PredicateId>,
    pub dependency_edges_used: Vec<DependencyEdgeId>,
    pub mode_supports_used: Vec<ModeSupportId>,
    pub relation_pairs_used: Vec<(usize, usize)>,
    pub substrate_hash: SubstrateId,
    pub finite_info_view_hash: Option<Hash256>,
}
```

Rules:

```text id="ctdt94"
Every answer support must cite predicates in Sigma_Pi.
Every bound must cite predicates or certified bound objects in Sigma_Pi.
Every relation-derived claim must cite relation_pairs_to_check.
No forcing reason can cite raw state fields outside Sigma_Pi.
```

If a relation claim needs a missing pair:

```text id="4g11kb"
return IncompleteSubstrate
```

Do not silently create a new relation in Phase 3.

This is the direct Phase 3 impact of the information-matrix merge.

---

## 9. Algorithm

```text id="005okh"
classify(packet_id, substrate, prefix):

1. Validate packet_id and substrate_id.
2. Validate prefix canonical bytes.
3. Compute residual R_pi.
4. If R_pi is empty:
       return Dead.
5. Compute answer support A(pi).
6. Compute score bounds L_pi, U_pi.
7. If A(pi) is singleton:
       return Fixed(value).
8. Compute child residuals R_{pi b}.
9. For each child:
       compute child emptiness,
       answer support,
       score bounds.
10. If exactly one child is non-dead:
       return Forced(child).
11. If one child strictly dominates all other children by certified bounds:
       return Forced(child).
12. Otherwise:
       return Live.
13. Emit ForcingReceipt.
```

No recursion required in Phase 3.

A helper may repeatedly commit forced branches in toy tests, but it must be explicitly bounded and must not be called a planner.

---

## 10. ForcingReceipt

Add receipt kind:

```rust id="qrkg2g"
ReceiptKind::ForcingClassification
```

Payload:

```rust id="xzx85v"
pub struct ForcingReceipt {
    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub substrate_id: SubstrateId,

    pub prefix_hash: Hash256,
    pub residual_hash: Hash256,

    pub class: ForcingClass,
    pub answer_support: AnswerSupport,
    pub score_bounds: ScoreBounds,

    pub child_summaries_hash: Hash256,
    pub evidence_hash: Hash256,

    pub checks: Vec<Check>,
}
```

Required checks:

```text id="ts9nh8"
PacketIdMatches
SemanticsIdMatches
SubstrateIdMatches
PrefixCanonical
ResidualComputed
AnswerSupportComputed
ScoreBoundsCertifiedOrAbsent
ChildrenComputedWhenNeeded
ClassificationRuleApplied
EvidenceInternalToSubstrate
NoExternalHeuristics
ReceiptCanonical
```

New matrix-aware checks:

```text id="rw9k3x"
FiniteInfoViewReferenced
RelationPairsAvailableWhenUsed
NoFullMatrixMaterialization
```

Do not require `RelationConsistencyPASS` or `ProjectorIdempotencePASS` here. Those are Phase 6. Phase 3 only references the finite information-matrix view.

---

## 11. Toy finite residual provider

Extend CounterWorld.

State:

```text id="6h9bm5"
counter: 0..N
step: 0..B
```

Actions:

```text id="u3r4v8"
Inc
Dec
Stay
```

Goal:

```text id="7w428m"
counter_eq[target]
```

Score:

```text id="250dwz"
counter
```

Residual for prefix (\pi):

```text id="l1xquj"
all states reachable after replaying pi,
plus all legal completions up to bound.
```

For toy finite packets, enumeration is allowed.

Do not make enumeration a generic requirement.

---

## 12. Required toy forcing cases

### Case 1: fixed true

```text id="891qos"
N = 5
target = 3
bound = 3
prefix = Inc, Inc, Inc
```

Expected:

```text id="3pk4ev"
Replay reaches counter 3.
No steps remain.
K(prefix)=fixed(true).
```

### Case 2: fixed false

```text id="19kcsj"
N = 5
target = 3
bound = 2
prefix = Inc, Inc
```

Expected:

```text id="2etp8z"
No steps remain.
Counter is 2.
K(prefix)=fixed(false).
```

### Case 3: dead

```text id="rsv9v9"
N = 5
target = 5
bound = 2
prefix = empty
```

Expected:

```text id="kxqj80"
Target unreachable within bound.
K(empty)=dead.
```

### Case 4: forced

```text id="17nyma"
N = 5
target = 3
bound = 3
prefix = Inc, Inc
```

Remaining one step. Only `Inc` reaches target.

Expected:

```text id="50kdg8"
K(prefix)=forced(Inc).
```

### Case 5: live

```text id="sf9hq0"
N = 5
target = 3
bound = 5
prefix = Inc
```

Some continuations reach target, some do not.

Expected:

```text id="vk1xwc"
K(prefix)=live.
```

---

## 13. Optional prefix commit helper

For toy tests only, implement:

```rust id="yy2dly"
pub fn commit_forced_until_stop(
    substrate: &ClosureSubstrate,
    prefix: Prefix,
    max_commits: u64,
) -> Vec<ForcingOutput>;
```

Rules:

```text id="6hc9tb"
commit only Forced(child),
stop on Dead, Fixed, Live, Error,
bounded by max_commits.
```

Do not call this a planner.

Do not use it for MAPF.

---

## 14. CLI

Add:

```bash id="dkl6i1"
kernel force classify \
  --packet <packet.okp> \
  --substrate <substrate.oks> \
  --prefix <prefix.okpfx> \
  --output <forcing.receipt>
```

Add:

```bash id="6fla3l"
kernel force inspect \
  --receipt <forcing.receipt>
```

Add:

```bash id="lk502k"
kernel toy counter prefix \
  --actions Inc,Inc \
  --output prefix.okpfx
```

Add:

```bash id="6qfwof"
kernel toy counter force \
  --n 5 \
  --target 3 \
  --bound 3 \
  --actions Inc,Inc \
  --output counter.force.receipt
```

Optional toy helper:

```bash id="xb05kl"
kernel toy counter force-commit \
  --n 5 \
  --target 3 \
  --bound 3 \
  --actions Inc,Inc \
  --max-commits 4 \
  --output counter.force.trace.receipt
```

Debug output is not canonical.

---

## 15. Repository layout

Add:

```text id="i2h29e"
crates/
  kernel-core/
    src/
      forcing/
        mod.rs
        prefix.rs
        residual.rs
        provider.rs
        classify.rs
        evidence.rs
        receipt.rs
        errors.rs
      toy/
        counter_residual.rs
        counter_forcing.rs
```

Keep MAPF out of core.

Keep optimization out of core.

---

## 16. Golden tests

### Classification tests

```text id="zddt9k"
counter_force_fixed_true
counter_force_fixed_false
counter_force_dead
counter_force_forced_inc
counter_force_live
```

### Receipt tests

```text id="wd13or"
forcing_receipt_verifies
mutated_prefix_invalidates_receipt
mutated_substrate_invalidates_receipt
evidence_must_reference_substrate
missing_relation_pair_returns_incomplete_substrate
```

### Bound tests

```text id="o8ze30"
dead_when_upper_bound_below_goal
forced_when_single_child_non_dead
forced_when_child_strictly_dominates
not_forced_on_equal_bounds_without_tiebreak_certificate
```

### Matrix influence tests

```text id="92avqf"
finite_info_view_hash_in_forcing_receipt
relation_pairs_referenced_when_used
no_full_matrix_materialization_in_forcing
```

### Anti-regression

```text id="nsmi5s"
phase0_receipts_still_pass
phase1_replay_still_passes
phase2_substrate_receipt_still_passes
q_phase_four_variant_metadata_still_roundtrips
```

---

## 17. Acceptance criteria

Phase 3 is complete only when:

1. `Prefix` and `BranchChoice` exist.

2. `ResidualProvider` exists.

3. `ForcingKernel` exists.

4. `ForcingClass` supports `Dead`, `Fixed`, `Forced`, `Live`, `IncompleteSubstrate`, and `Error`.

5. CounterWorld residual provider works.

6. CounterWorld fixed true case passes.

7. CounterWorld fixed false case passes.

8. CounterWorld dead case passes.

9. CounterWorld forced case passes.

10. CounterWorld live case passes.

11. Forcing receipt verifies.

12. Forcing evidence cites only substrate predicates, dependency edges, support entries, and relation pairs.

13. Missing relation support yields `IncompleteSubstrate`, not heuristic fallback.

14. Strict dominance requires certified bounds.

15. Equal bounds do not force unless tie-break is certified.

16. No planner exists.

17. No optimizer exists.

18. No MAPF/LoRR code exists in `kernel-core`.

19. No full Hadamard or information matrix is materialized.

20. Phase 0, 1, and 2 tests still pass.

---

## 18. Anti-drift rules for Claude Code

Do not implement MAPF.

Do not implement a planner.

Do not implement an optimizer.

Do not implement search over live prefixes except bounded toy helper.

Do not make finite enumeration a generic requirement.

Do not use heuristic bounds.

Do not force on equal bounds without a tie-break certificate.

Do not classify using raw state fields outside (\Sigma_\Pi).

Do not mutate (\Sigma_\Pi) in Phase 3.

Do not materialize full (H_n).

Do not materialize full (\mathcal I_n^\ast).

Do not call `Live` a failure.

Do not call `Fixed(false)` a replay failure.

Do not emit a final solution claim from Phase 3.

Phase 3 emits classifications, not full solutions.

---

# Exact Claude Code handoff

```text id="8z7qx3"
Implement Phase 3 of the OPOCH kernel.

Scope:
- Prefix and BranchChoice
- ResidualProvider trait
- AnswerSupport and ScoreBounds
- ForcingClass
- ForcingKernel::classify
- ForcingEvidence
- ForcingReceipt
- CounterWorld residual provider
- CounterWorld forcing fixtures
- forcing CLI commands
- golden tests

Use Phase 2 ClosureSubstrate as the only substrate source.

Respect the canonical math anchor:
the present is the sparse information matrix I*(A,B)=s*(A△B), represented through Sigma_Pi and FiniteInfoMatrixView.

Phase 3 impact of the matrix anchor:
- every forcing classification must cite substrate predicates or finite-info-matrix relation evidence,
- no classification may use raw external state fields,
- missing relation support must return IncompleteSubstrate,
- no full matrices may be materialized.

Do not implement:
- planner
- optimizer
- MAPF/LoRR
- residual forcing for real resource packets
- full Walsh extraction
- full Hadamard matrices
- full information matrices
```

## Phase 3 summary

Phase 3 implements:

[
\boxed{
\Sigma_\Pi+\pi
\to
R_\pi
\to
A(\pi),L_\pi,U_\pi
\to
K_{\Pi,G}(\pi)
\to
\mathrm{ForcingReceipt}.
}
]

It turns the closure substrate from Phase 2 into an exact local classifier.

The new information-matrix anchor affects Phase 3 only by strengthening evidence and receipts: every classification must be internal to the sparse finite information-matrix substrate. The algorithm still operates on (\Sigma_\Pi), residuals, answer support, and certified bounds. Phase 4 will instantiate this pattern for MAPF/LoRR through a domain-specific residual provider and resource-task substrate.
