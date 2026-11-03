# Phase 2: Closure Algebra Skeleton and Sparse Information-Matrix Substrate

## 0. Phase objective

Phase 2 is the first real closure phase.

Phase 0 gave deterministic bytes and receipts.

Phase 1 gave executable packet semantics and replay.

Phase 2 must build the packet’s least goal-closed transition algebra:

[
\boxed{
\Sigma_\Pi=\mathcal B_{\Pi,G}=\mu\mathcal T_G.
}
]

This is the object that later feeds quotienting, local forcing, optimization, Walsh compliance, and MAPF/LoRR.

Phase 2 should not solve MAPF.

Phase 2 should not implement planning.

Phase 2 should not implement local forcing.

Phase 2 should produce the closure substrate.

The output is:

[
\boxed{
\Pi
\to
\Sigma_\Pi
\to
\mathrm{SubstrateBuildReceipt}.
}
]

It must also introduce the sparse finite information-matrix view:

[
\boxed{
S_\Pi,\quad S_\Pi^\triangle,\quad \mathrm{FiniteInfoMatrixView}.
}
]

Do this sparsely. No full Hadamard matrices except tiny fixtures.

---

## 1. Scope

Phase 2 includes:

```text
ClosureCompiler trait
ClosureSubstrate data model
predicate normal form
transition pullback interface
bounded closure iteration
closure receipts
tiny quotient preview for finite toy worlds
sparse finite information-matrix view
tiny Walsh/information-matrix fixtures
CLI for closure build and inspect
golden tests
```

Phase 2 excludes:

```text
local forcing K
residual engine R_pi
planner
optimizer
MAPF/LoRR adapter
full Walsh extraction for large packets
full Hadamard matrices
full information matrices
```

---

## 2. Core object

Define:

[
\boxed{
\mathcal B_0=
\operatorname{Alg}(\mathcal P_\Pi\cup{G,\mathrm{Score}})
}
]

Then:

[
\boxed{
\mathcal B_{k+1}
================

\operatorname{Alg}
\left(
\mathcal B_k
\cup
{f\circ F_a:f\in\mathcal B_k,\ a\in A}
\cup
{\mathrm{Legal}(\cdot,a):a\in A}
\right).
}
]

The bounded or fixed closure is:

[
\boxed{
\mathcal B_{\Pi,G}=\mu\mathcal T_G.
}
]

Engineering name:

```rust
ClosureSubstrate
```

Mathematical name:

[
\Sigma_\Pi.
]

Walsh name:

[
\mathfrak M_{\Pi,G}.
]

All three denote the same object.

---

## 3. ClosureSubstrate data model

Implement:

```rust
pub struct ClosureSubstrate {
    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub substrate_version: String,

    pub status: ClosureStatus,
    pub max_depth: u64,
    pub reached_fixed_point: bool,

    pub predicates: Vec<ClosedPredicate>,
    pub generations: Vec<ClosureGeneration>,

    pub dependency_graph: DependencyGraph,
    pub finite_info_view: Option<FiniteInfoMatrixView>,

    pub substrate_hash: SubstrateId,
}
```

```rust
pub enum ClosureStatus {
    FixedPoint,
    Bounded,
    Error,
}
```

```rust
pub struct ClosureGeneration {
    pub depth: u64,
    pub added_predicates: Vec<PredicateId>,
    pub total_predicates: u64,
    pub generation_hash: Hash256,
}
```

---

## 4. ClosedPredicate

A closed predicate is a canonical semantic observable in the packet algebra.

```rust
pub struct ClosedPredicate {
    pub id: PredicateId,
    pub expr: ClosedExpr,
    pub value_kind: ClosedValueKind,
    pub origin: PredicateOrigin,
    pub depth: u64,
    pub deps: Vec<PredicateId>,
    pub canonical_hash: Hash256,
}
```

```rust
pub enum ClosedValueKind {
    Bool,
    Int,
    Enum(Vec<String>),
    ScoreComponent,
}
```

```rust
pub enum PredicateOrigin {
    Primitive,
    Goal,
    Score,
    Legal { action_schema_id: ActionSchemaId },
    Pullback {
        source_predicate: PredicateId,
        action_schema_id: ActionSchemaId,
        source_depth: u64,
    },
    CanonicalDerived,
}
```

`ClosedExpr` should reuse the Phase 1 expression AST where possible:

```rust
pub enum ClosedExpr {
    Bool(BoolExpr),
    Int(IntExpr),
    Enum(EnumExpr),
    Score(ScoreExpr),
}
```

Do not store arbitrary Rust closures as predicates.

Every predicate must be canonical bytes plus hash.

---

## 5. Predicate normal form

Phase 2 needs deduplication. Deduplication must happen by canonical expression form, not by pointer identity.

Implement a normalizer:

```rust
pub trait NormalizeExpr {
    fn normalize(&self) -> Self;
    fn canonical_hash(&self) -> Hash256;
}
```

Required normalizations:

```text
sort commutative And / Or / Add children by canonical bytes
remove duplicate And / Or children
constant fold obvious cases
flatten nested And / Or / Add
normalize Not(Const)
normalize Eq(x,x) where safely structural
preserve semantic IDs exactly
```

Do not implement aggressive logical minimization.

Do not call an SMT solver.

Do not rewrite expressions in ways that require domain knowledge.

The goal is deterministic closure, not theorem proving.

---

## 6. Transition pullback interface

Generic Rust code cannot infer symbolic preimages from arbitrary transition functions. Phase 2 must make pullback explicit.

Add:

```rust
pub trait PullbackProvider {
    fn action_schemas(&self) -> Vec<ActionSchema>;

    fn legal_expr(
        &self,
        action: &ActionSchema,
    ) -> Result<BoolExpr, PullbackError>;

    fn pullback_bool(
        &self,
        expr: &BoolExpr,
        action: &ActionSchema,
    ) -> Result<BoolExpr, PullbackError>;

    fn pullback_int(
        &self,
        expr: &IntExpr,
        action: &ActionSchema,
    ) -> Result<IntExpr, PullbackError>;

    fn pullback_enum(
        &self,
        expr: &EnumExpr,
        action: &ActionSchema,
    ) -> Result<EnumExpr, PullbackError>;
}
```

For Phase 2 toy packets, implement this directly.

For future MAPF/LoRR, the domain adapter will supply symbolic pullbacks through resource-transition constraints.

This avoids pretending the core can introspect arbitrary Rust transition code.

---

## 7. Closure algorithm

Algorithm:

```text
B = canonical set of primitives + goal + score components
generation 0 = B

for depth in 0..bound.max_steps:
    additions = empty

    for action_schema in packet.action_schemas():
        additions += legal_expr(action_schema)

    for predicate f in B:
        for action_schema in packet.action_schemas():
            additions += pullback(f, action_schema)

    normalize all additions
    dedupe by canonical_hash
    add only new predicates to B

    record generation

    if no new predicates:
        status = FixedPoint
        stop

if max depth reached and new predicates still appear:
    status = Bounded
```

Important distinction:

```text
FixedPoint means no new predicates appeared.
Bounded means closure is valid only up to the declared packet bound.
```

Both are allowed in Phase 2.

For MAPF later, bounded closure is normal.

---

## 8. Score handling

Do not treat `Score` as a primitive kind.

Score is an expression over primitives.

For closure, decompose score into components:

```rust
pub struct ScoreComponents {
    pub components: Vec<IntExpr>,
    pub objective_sense: ObjectiveSense,
    pub tie_break: TieBreakPolicy,
}
```

Each score component enters (\mathcal B_0) as a `ScoreComponent`.

Pull score components backward the same way as other `IntExpr` observables.

This is required because local forcing and upper/lower bounds in Phase 3 will depend on score support.

---

## 9. Closure receipt

Add `SubstrateBuildReceipt`.

```rust
pub struct SubstrateBuildReceipt {
    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub substrate_id: SubstrateId,

    pub status: ClosureStatus,
    pub max_depth: u64,
    pub reached_fixed_point: bool,

    pub primitive_count: u64,
    pub initial_predicate_count: u64,
    pub final_predicate_count: u64,
    pub generation_count: u64,

    pub closure_hash: Hash256,
    pub dependency_graph_hash: Hash256,
    pub finite_info_view_hash: Option<Hash256>,

    pub checks: Vec<Check>,
}
```

Required checks:

```text
PacketIdMatches
SemanticsIdMatches
PrimitiveRegistryPresent
GoalExprPresent
ScoreExprPresent
GoalRefsDeclared
ScoreRefsDeclared
PullbackProviderPresent
LegalExprsIncluded
PullbacksGenerated
PredicatesCanonical
PredicatesDeduped
ClosureBoundRespected
GenerationHashesStable
SubstrateHashStable
NoExternalHeuristics
```

Status claims:

```text
ClosureFixedPoint
ClosureBounded
ClosureError
```

---

## 10. Dependency graph

Build a graph:

[
f\to f\circ F_a.
]

Engineering form:

```rust
pub struct DependencyGraph {
    pub nodes: Vec<PredicateId>,
    pub edges: Vec<DependencyEdge>,
}
```

```rust
pub struct DependencyEdge {
    pub from: PredicateId,
    pub to: PredicateId,
    pub kind: DependencyKind,
}
```

```rust
pub enum DependencyKind {
    Pullback { action_schema_id: ActionSchemaId },
    Legal { action_schema_id: ActionSchemaId },
    GoalSeed,
    ScoreSeed,
    PrimitiveSeed,
}
```

This graph is needed later for:

```text
DepClose receipts
debugging closure explosion
Phase 3 residual explanation
Phase 6 relation-support tracking
```

---

## 11. Finite information-matrix view

Phase 2 must introduce the sparse view, not full matrix computation.

Use the structure already in `02_engg_anchor.md`:

```rust
pub struct FiniteInfoMatrixView {
    pub closed_support: Vec<ModeSupport>,
    pub coefficients: Vec<(usize, DyadicRational)>,
    pub actuality_row: Vec<i8>,
    pub relation_pairs_to_check: Vec<(usize, usize)>,
    pub closed_support_hash: Hash256,
    pub actuality_row_hash: Hash256,
}
```

Phase 2 should implement this as a **skeleton plus tiny fixtures**.

For real packets, do not require exact Walsh coefficients yet.

Use:

```rust
pub enum SupportStatus {
    DependencyOnly,
    ExactWalshTiny,
    ExactWalshFull,
}
```

```rust
pub struct ModeSupport {
    pub primitive_refs: Vec<PrimitiveRef>,
    pub support_status: SupportStatus,
}
```

Rules:

```text
For normal closure predicates:
  track dependency support exactly from expression refs.

For tiny fixtures n <= 4:
  compute exact Walsh support and coefficients.

For real packets:
  do not claim exact Walsh coefficients until Phase 6.
```

This prevents a false claim that dependency support equals exact Walsh support.

---

## 12. Relation support closure

Implement lazy symmetric-difference closure.

Given supports (A,B), define:

[
C=A\triangle B.
]

Add (C) only when needed for a relation check.

Do not enumerate all pairs by default.

```rust
pub struct RelationSupport {
    pub left: usize,
    pub right: usize,
    pub xor: usize,
}
```

Add:

```rust
pub fn ensure_relation_pair(
    view: &mut FiniteInfoMatrixView,
    a: ModeSupport,
    b: ModeSupport,
) -> Result<RelationSupport, ClosureError>;
```

For tiny fixtures, verify:

[
s(A)s(B)=s(A\triangle B).
]

For real packets, record the pair for Phase 6 unless actuality row is available.

---

## 13. Tiny information-matrix fixtures

Add tiny fixtures now. These de-risk Phase 6.

### Fixture 1: single-bit predicate

Primitive:

[
p=b_1.
]

Expected support:

[
{\varnothing,{1}}.
]

Relation checks:

[
{1}\triangle{1}=\varnothing.
]

### Fixture 2: XOR2

[
F=b_1\oplus b_2.
]

Expected Walsh form:

[
F=\frac12-\frac12\chi_{{1,2}}.
]

Check:

[
s({1,2})=s({1})s({2}).
]

### Fixture 3: XOR4

[
F=b_1\oplus b_2\oplus b_3\oplus b_4.
]

Expected:

[
F=\frac12-\frac12\chi_{{1,2,3,4}}.
]

### Fixture 4: rank-one projector

For a tiny sign row (s_n), build:

[
\Pi_n^\ast=2^{-n}s_ns_n^\top.
]

Verify:

[
(\Pi_n^\ast)^2=\Pi_n^\ast.
]

Only tiny fixtures may materialize matrices.

---

## 14. Toy finite closure packet

Extend CounterWorld from Phase 1.

State:

```text
counter: 0..N
step: 0..B
```

Actions:

```text
Inc
Dec
Stay
```

Goal:

```text
counter_eq[target]
```

Score:

```text
counter
```

Implement symbolic pullbacks.

Examples:

[
\operatorname{pullback}(\mathrm{counter_eq}(3), \mathrm{Inc})
=============================================================

\mathrm{counter_eq}(2)
]

[
\operatorname{pullback}(\mathrm{counter_eq}(3), \mathrm{Dec})
=============================================================

\mathrm{counter_eq}(4)
]

bounded by domain.

Expected closure contains:

```text
counter_eq[target]
counter_eq[target - 1]
counter_eq[target - 2]
...
counter_eq[target + 1]
...
legal_inc
legal_dec
legal_stay
score_counter
pullback score components
```

Exit condition:

```text
closure reaches fixed point or bounded status deterministically.
```

---

## 15. Optional quotient preview

Phase 2 can include a lightweight quotient preview for finite toy packets.

This is not the full Phase 3 quotient builder.

For finite enumerable states:

```rust
pub struct StateSignature {
    pub state_hash: Hash256,
    pub predicate_values: Vec<CValue>,
}
```

Two states are equivalent when predicate values match.

Output:

```rust
pub struct QuotientPreview {
    pub class_count: u64,
    pub classes: Vec<Vec<Hash256>>,
    pub signature_hash: Hash256,
}
```

Use only for CounterWorld and tiny finite fixtures.

Do not make finite enumeration a generic core requirement.

---

## 16. CLI

Add:

```bash
kernel closure build \
  --packet <packet.okp> \
  --output <substrate.oks>
```

Add:

```bash
kernel closure inspect \
  --substrate <substrate.oks>
```

Add:

```bash
kernel receipt substrate \
  --substrate <substrate.oks> \
  --output <substrate.receipt>
```

Add:

```bash
kernel toy counter closure \
  --n 5 \
  --target 3 \
  --bound 5 \
  --output counter.substrate
```

Add:

```bash
kernel info-matrix fixture \
  --name xor4 \
  --output xor4.info.receipt
```

Debug output is not canonical.

Canonical hashes must come only from canonical bytes.

---

## 17. Repository layout

Add:

```text
crates/
  kernel-core/
    src/
      closure/
        mod.rs
        substrate.rs
        compiler.rs
        generation.rs
        predicate.rs
        normalize.rs
        pullback.rs
        dependency_graph.rs
        receipt.rs
        errors.rs
      info_matrix/
        mod.rs
        mode_support.rs
        finite_view.rs
        tiny_fixtures.rs
        relation.rs
      toy/
        counter_closure.rs
```

Do not add MAPF/LoRR logic to `kernel-core`.

Keep only stubs:

```text
domains/
  mapf-lorr/
    README.md
```

---

## 18. Golden tests

### Closure tests

```text
counter_closure_builds
counter_closure_deterministic_hash
counter_closure_reaches_fixed_or_bounded
counter_pullback_inc_goal_eq
counter_pullback_dec_goal_eq
counter_legal_exprs_included
counter_score_component_included
closure_dedupes_predicates
closure_generation_hash_stable
```

### Predicate normalization tests

```text
and_children_sorted
or_children_sorted
add_children_sorted
nested_and_flattened
duplicate_and_child_removed
constant_not_folded
same_expr_same_hash
different_expr_different_hash
```

### Receipt tests

```text
substrate_receipt_verifies
mutated_substrate_invalidates_receipt
missing_pullback_provider_rejects
unbounded_packet_rejects
opaque_goal_rejects
opaque_score_rejects
```

### Information-matrix tiny tests

```text
single_bit_support_fixture_pass
xor2_walsh_fixture_pass
xor4_walsh_fixture_pass
relation_pair_xor_pass
rank_one_projector_idempotence_pass
no_full_matrix_for_large_support
```

### Anti-regression tests

```text
phase0_packet_hash_still_stable
phase1_replay_still_passes
q_phase_four_variant_metadata_still_roundtrips
```

---

## 19. Acceptance criteria

Phase 2 is complete only when:

1. `ClosureCompiler` exists.

2. `PullbackProvider` exists.

3. `ClosureSubstrate` canonicalizes and hashes deterministically.

4. (\mathcal B_0) includes primitives, goal, and score components.

5. Closure iteration adds legal expressions and transition pullbacks.

6. Closure stops at fixed point or declared bound.

7. Substrate receipt verifies.

8. CounterWorld closure builds.

9. CounterWorld closure hash is deterministic.

10. Predicate normalization dedupes equivalent syntax.

11. Tiny information-matrix fixtures pass.

12. `FiniteInfoMatrixView` exists.

13. Symmetric-difference relation pairs are tracked lazily.

14. Full (H_n) and (\mathcal I_n^\ast) are never materialized for real packets.

15. Phase 0 and Phase 1 tests still pass.

16. No planner exists.

17. No local forcing exists.

18. No MAPF/LoRR solver exists in core.

---

## 20. Anti-drift rules for Claude Code

Do not implement planning.

Do not implement MAPF.

Do not implement residual forcing.

Do not implement optimization.

Do not infer symbolic pullbacks from arbitrary Rust functions.

Do not use external heuristics.

Do not call dependency support exact Walsh support.

Do not materialize full Hadamard matrices except tiny fixtures.

Do not materialize full information matrices except tiny fixtures.

Do not add timestamps, paths, or nondeterministic metadata to substrate hashes.

Do not treat `ClosureBounded` as failure.

Do not treat `ClosureFixedPoint` as solvedness.

Do not emit an answer from Phase 2.

Phase 2 emits a substrate, not a solution.

---

# Exact Claude Code handoff

```text
Implement Phase 2 of the OPOCH kernel.

Scope:
- ClosureCompiler
- ClosureSubstrate
- ClosedPredicate and PredicateOrigin
- predicate normalization and canonical hashing
- PullbackProvider interface
- bounded closure iteration B0 -> B1 -> ... -> mu T_G
- DependencyGraph
- SubstrateBuildReceipt
- FiniteInfoMatrixView skeleton
- lazy symmetric-difference relation support
- tiny information-matrix fixtures
- CounterWorld closure adapter
- closure CLI commands
- golden tests

Carry forward Phase 0 and Phase 1 invariants.

Use the canonical math anchor as source of truth:
the present is the information matrix I*(A,B)=s*(A△B), represented sparsely for engineering.

Use the engineering anchor as implementation contract:
Sigma_Pi = M_{Pi,G} = mu T_G.

Do not implement:
- planner
- optimizer
- local forcing K
- residual engine
- MAPF/LoRR adapter
- full Walsh extraction for large packets
- full Hadamard matrices for real packets

Important:
Track dependency support separately from exact Walsh support.
For real packets, support may be DependencyOnly.
Exact Walsh support is required only for tiny Phase 2 fixtures and later Phase 6 compliance.

Fix MAPF q_phase documentation to four variants:
unassigned,
assigned_reassignable,
carrying,
completed.
```

## Phase 2 summary

Phase 2 builds the first true kernel substrate:

[
\boxed{
\Pi
\to
\Sigma_\Pi=\mu\mathcal T_G
\to
\mathrm{SubstrateBuildReceipt}.
}
]

It does not solve. It does not plan. It does not optimize.

It compiles the packet’s own primitive semantics, goal, score, legality, and transition pullbacks into the least goal-closed algebra. It also introduces the sparse information-matrix view needed for the refined canonical anchor and Phase 6 verification.

After Phase 2, the kernel has the object Phase 3 needs for local forcing, and the object Phase 4 needs for MAPF/LoRR domain substrate construction.
