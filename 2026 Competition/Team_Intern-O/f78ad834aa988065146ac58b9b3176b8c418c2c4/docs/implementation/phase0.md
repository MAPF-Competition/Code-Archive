Below is the expanded **Phase 0: Core Serialization and Receipts** spec.

Use this as the first implementation brief for Claude Code. Phase 0 should not solve MAPF/LoRR yet. It should make every later packet, substrate, witness, replay, and optimality claim deterministic, hashable, replayable, and receipt-bearing.

The anchor requires a universal compiler ending in deterministic self-delimiting serialization, and exact finite verification by reconstruction or replay.  The addendum requires the code-ready packet to compile into the least goal-closed transition algebra, with no external heuristic or sidecar.  MAPF/LoRR receipts must eventually prove feasibility by replay and optimality by upper-bound or cut certificate. 

# Phase 0: Core Serialization and Receipts

## 0.0 Phase objective

Phase 0 creates the deterministic substrate for the entire kernel.

It must implement:

[
\boxed{
\text{raw code-ready packet}
\to
\text{canonical packet bytes}
\to
\text{packet hash}
\to
\text{receipt envelope}
\to
\text{receipt verification}
}
]

It must not implement solving yet.

It must not implement MAPF path planning yet.

It must not implement heuristic ranking.

It must not create any domain-specific sidecar logic.

It only creates the canonical chain of custody.

The output of Phase 0 is a working, tested, deterministic Rust core that can say:

[
\boxed{
\text{this packet is exactly this byte object, with this hash, this declared semantic interface, and this receipt}
}
]

If Phase 0 is sloppy, every later claim becomes unverifiable.

---

## 0.1 Non-negotiable invariants

Phase 0 must enforce these invariants.

1. Same logical packet always produces identical canonical bytes.

2. Identical canonical bytes always produce identical hash.

3. No hash depends on host machine, file ordering, hashmap ordering, timestamp, random seed, thread schedule, or platform.

4. Goal and score must be explicitly declared in the same primitive semantic language as the packet.

5. Every receipt must reference exact hashes of the packet, substrate, witness, replay, and verifier version where applicable.

6. No successful receipt can omit the packet hash.

7. No replay receipt can omit the original packet semantics hash.

8. No optimization receipt can claim optimality without an upper-bound certificate field, even if empty in Phase 0.

9. Debug JSON is allowed, but canonical hashes must come from canonical bytes only.

10. Any nondeterministic metadata, such as wall-clock time, must be excluded from canonical hashes.

---

# Phase 0A: Canonical bytes

## Purpose

Implement a deterministic, self-delimiting canonical byte format.

This is the engineering meaning of the anchor’s (\operatorname{SD}) step:

[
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
]

Phase 0 only implements (\operatorname{SD}), plus enough schema structure to make future compiler stages safe.

## Canonical value model

Implement a core enum:

```rust
pub enum CValue {
    Null,
    Bool(bool),
    U64(u64),
    I64(i64),
    Bytes(Vec<u8>),
    Text(String),
    List(Vec<CValue>),
    Map(Vec<(CValue, CValue)>),
    Struct {
        type_name: String,
        fields: Vec<(String, CValue)>,
    },
}
```

Rules:

* `Map` keys must be unique.
* `Map` entries must be sorted by canonical key bytes.
* `Struct` fields must be sorted by field name.
* `Text` must be valid UTF-8.
* For semantic identifiers, restrict to ASCII:
  [
  [A-Za-z0-9_-./:]+
  ]
* Arbitrary opaque text should be stored as `Bytes`, not `Text`.
* No floats in Phase 0.
* Rationals, if needed later, must be encoded as canonical signed numerator and positive denominator.

## Binary encoding

Use type tags.

Suggested v0 tags:

```text
0x00 Null
0x01 Bool(false)
0x02 Bool(true)
0x10 U64
0x11 I64
0x20 Bytes
0x21 Text
0x30 List
0x31 Map
0x40 Struct
```

Lengths are minimal unsigned LEB128.

Integers:

* `U64`: minimal ULEB128.
* `I64`: ZigZag to U64, then minimal ULEB128.

Bytes:

```text
0x20 | len | raw bytes
```

Text:

```text
0x21 | len | utf8 bytes
```

List:

```text
0x30 | len | item_1 | ... | item_n
```

Map:

```text
0x31 | len | key_1 | value_1 | ... | key_n | value_n
```

Struct:

```text
0x40 | type_name | field_count | field_name_1 | field_value_1 | ...
```

Add a document prefix:

```text
"OPOCH-KERNEL-CANONICAL-V0\0"
```

This prevents accidental hash collisions across incompatible formats.

## Required APIs

```rust
pub trait CanonicalEncode {
    fn canonical_value(&self) -> CValue;
    fn canonical_bytes(&self) -> Vec<u8> {
        encode_cvalue(&self.canonical_value())
    }
}
```

```rust
pub fn encode_cvalue(value: &CValue) -> Vec<u8>;
pub fn decode_cvalue(bytes: &[u8]) -> Result<CValue, CanonicalError>;
pub fn assert_canonical(bytes: &[u8]) -> Result<(), CanonicalError>;
```

`decode(encode(x))` must round-trip.

`encode(decode(bytes)) == bytes` must hold for canonical bytes.

## Rejection cases

Reject:

* duplicate map keys,
* unsorted canonical maps,
* unsorted struct fields,
* non-minimal varints,
* invalid UTF-8,
* floats,
* NaN,
* platform-dependent integers,
* unrecognized version prefix,
* extra trailing bytes.

---

# Phase 0B: Domain-separated hashes

## Purpose

Every artifact gets a stable identity.

Use SHA-256 for v0 canonical identity unless your repo already standardizes another hash. Domain-separate every hash.

```rust
pub struct Hash256([u8; 32]);
```

Hash functions:

```rust
pub fn hash_packet(bytes: &[u8]) -> Hash256 {
    sha256(b"OPOCH:packet:v0\0" || bytes)
}
```

```rust
pub fn hash_semantics(bytes: &[u8]) -> Hash256 {
    sha256(b"OPOCH:semantics:v0\0" || bytes)
}
```

```rust
pub fn hash_substrate(bytes: &[u8]) -> Hash256 {
    sha256(b"OPOCH:substrate:v0\0" || bytes)
}
```

```rust
pub fn hash_witness(bytes: &[u8]) -> Hash256 {
    sha256(b"OPOCH:witness:v0\0" || bytes)
}
```

```rust
pub fn hash_receipt(bytes: &[u8]) -> Hash256 {
    sha256(b"OPOCH:receipt:v0\0" || bytes)
}
```

Never reuse the same raw hash namespace across packet, witness, substrate, and receipt.

## IDs

Define typed IDs:

```rust
pub struct PacketId(Hash256);
pub struct SemanticsId(Hash256);
pub struct SubstrateId(Hash256);
pub struct WitnessId(Hash256);
pub struct ReceiptId(Hash256);
pub struct VerifierId(Hash256);
```

No untyped `String` hashes in internal APIs.

---

# Phase 0C: Packet envelope

## Purpose

Create a domain-neutral canonical packet envelope.

This is not the full domain packet. It is the outer structure all domain packets must fit into.

```rust
pub struct PacketEnvelope {
    pub schema_version: String,
    pub domain: String,
    pub instance_id: String,

    pub source_manifest: SourceManifest,
    pub semantics_manifest: SemanticsManifest,
    pub primitive_manifest: PrimitiveManifest,
    pub goal_manifest: GoalManifest,
    pub score_manifest: ScoreManifest,
    pub bound_manifest: BoundManifest,

    pub domain_payload: CValue,
    pub canonicalization_policy: CanonicalizationPolicy,
}
```

## SourceManifest

Records exact source inputs.

```rust
pub struct SourceManifest {
    pub files: Vec<SourceFile>,
    pub inline_blobs: Vec<SourceBlob>,
}
```

```rust
pub struct SourceFile {
    pub logical_path: String,
    pub content_hash: Hash256,
    pub byte_len: u64,
}
```

Rules:

* Sort files by logical path.
* Path separators must be normalized to `/`.
* Do not include absolute local machine paths.
* Do not include modification time.
* Do not include user home directory.
* Include content hash and byte length.

## SemanticsManifest

Records the code-ready semantics.

```rust
pub struct SemanticsManifest {
    pub state_schema_hash: Hash256,
    pub action_schema_hash: Hash256,
    pub transition_semantics_hash: Hash256,
    pub legality_semantics_hash: Hash256,
    pub goal_semantics_hash: Hash256,
    pub score_semantics_hash: Hash256,
    pub replay_semantics_hash: Hash256,
}
```

This is where code-ready repos become special. The semantics are already in code. Phase 0 must make their identity explicit.

## PrimitiveManifest

```rust
pub struct PrimitiveManifest {
    pub primitives: Vec<PrimitiveDecl>,
}
```

```rust
pub struct PrimitiveDecl {
    pub id: String,
    pub kind: PrimitiveKind,
    pub arity: u32,
    pub domain: Vec<String>,
    pub codomain: String,
    pub semantics_hash: Hash256,
}
```

For MAPF/LoRR later, examples will be:

```text
x[r,v,t]
y[r,u,v,t]
z[r,k,t]
q_phase[r,k,t]
legal[r,a,t]
collision[v,t]
swap[u,v,t]
score_completed_tasks
```

Phase 0 should not implement these variables yet. It should support declaring them.

## GoalManifest and ScoreManifest

Goal and score must reference primitives.

```rust
pub struct GoalManifest {
    pub goal_id: String,
    pub primitive_refs: Vec<String>,
    pub expression_hash: Hash256,
}
```

```rust
pub struct ScoreManifest {
    pub score_id: String,
    pub primitive_refs: Vec<String>,
    pub objective_sense: ObjectiveSense,
    pub expression_hash: Hash256,
    pub tie_break_policy: TieBreakPolicy,
}
```

Validation rule:

[
\boxed{
\text{goal.refs} \subseteq \text{primitive.ids}
}
]

[
\boxed{
\text{score.refs} \subseteq \text{primitive.ids}
}
]

If this fails, reject the packet.

This enforces the core instruction: goal and score must be expressed in the same primitive language as input/state.

## BoundManifest

```rust
pub struct BoundManifest {
    pub horizon: Option<u64>,
    pub max_steps: Option<u64>,
    pub window_start: Option<u64>,
    pub window_len: Option<u64>,
    pub disclosure_limit: Option<u64>,
}
```

Every Phase 0 packet must be finite or explicitly bounded.

Reject unbounded packets in Phase 0.

---

# Phase 0D: Canonicalization policy

## Purpose

Make gauge choices explicit.

```rust
pub struct CanonicalizationPolicy {
    pub sort_policy: String,
    pub id_policy: String,
    pub tie_break_policy: TieBreakPolicy,
    pub map_order_policy: String,
    pub action_order_policy: String,
    pub variable_order_policy: String,
}
```

Suggested defaults:

```text
sort_policy = "canonical_bytes_lexicographic"
id_policy = "stable_semantic_ids"
tie_break_policy = "lexicographic_min"
map_order_policy = "row_major_then_col_major_if_grid_else canonical_vertex_id"
action_order_policy = "domain_declared_then_canonical"
variable_order_policy = "lexicographic_by_semantic_tuple"
```

No hidden tie-breaks.

Every tie-break must be serialized into the packet envelope.

---

# Phase 0E: Receipt envelope

## Purpose

Every kernel output is a receipt.

No stage should print an answer without a receipt.

```rust
pub struct ReceiptEnvelope {
    pub receipt_version: String,
    pub receipt_kind: ReceiptKind,

    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub substrate_id: Option<SubstrateId>,
    pub witness_id: Option<WitnessId>,
    pub verifier_id: VerifierId,

    pub status: ReceiptStatus,
    pub claims: Vec<Claim>,
    pub checks: Vec<Check>,
    pub artifacts: Vec<ArtifactRef>,

    pub canonical_payload: CValue,
}
```

No wall-clock timestamp in canonical receipt bytes.

Optional display metadata may include local time, machine name, etc., but it must be explicitly excluded from canonical hash.

## ReceiptKind

```rust
pub enum ReceiptKind {
    PacketCanonicalization,
    SemanticsManifest,
    SubstrateBuild,
    ReplayVerification,
    OptimalityVerification,
    WalshVerification,
    KernelRun,
}
```

## ReceiptStatus

```rust
pub enum ReceiptStatus {
    Pass,
    Fail,
    Error,
    Incomplete,
}
```

## Claim

```rust
pub struct Claim {
    pub claim_type: ClaimType,
    pub value: CValue,
    pub support: Vec<Hash256>,
}
```

Examples:

```text
PacketCanonical
GoalInPrimitiveLanguage
ScoreInPrimitiveLanguage
ReplayPASS
DualPASS
OptimalityPASS
HadamardResidualZero
```

## Check

```rust
pub struct Check {
    pub name: String,
    pub status: ReceiptStatus,
    pub expected: Option<CValue>,
    pub observed: Option<CValue>,
    pub evidence_hash: Option<Hash256>,
}
```

All checks must be deterministic.

---

# Phase 0F: Packet canonicalization receipt

## Purpose

Verify packet bytes, semantic manifests, and primitive references.

A packet canonicalization receipt must prove:

1. packet decodes,
2. packet re-encodes identically,
3. packet hash is stable,
4. source manifest is sorted,
5. primitive IDs are unique,
6. goal refs exist in primitive manifest,
7. score refs exist in primitive manifest,
8. finite or bounded condition holds,
9. canonicalization policy exists,
10. no forbidden nondeterministic fields appear.

Receipt claims:

```text
PacketCanonical = true
GoalInPrimitiveLanguage = true
ScoreInPrimitiveLanguage = true
BoundedPacket = true
NoNondeterministicMetadata = true
```

Failure examples:

```text
DuplicatePrimitiveId
UnknownGoalPrimitiveRef
UnknownScorePrimitiveRef
UnboundedPacket
NonCanonicalBytes
UnsortedSourceManifest
ForbiddenTimestampInCanonicalPayload
```

Required CLI:

```bash
kernel canon packet --input raw_packet.json --output packet.okp
kernel inspect packet --input packet.okp
kernel hash packet --input packet.okp
kernel receipt packet --input packet.okp --output packet.receipt
kernel verify receipt --input packet.receipt
```

---

# Phase 0G: Semantics manifest receipt

## Purpose

For code-ready repos, semantics must be explicit and hashable.

The semantics receipt proves:

[
\boxed{
\text{this packet’s transition, legality, goal, score, and replay semantics are exactly these code objects}
}
]

It must include hashes for:

* state schema,
* action schema,
* transition code or normalized transition declaration,
* legality code or declaration,
* goal expression,
* score expression,
* replay verifier.

This is not yet proof that the semantics are correct. It is proof that all future receipts refer to the same semantics.

Receipt claims:

```text
SemanticsManifestComplete
TransitionSemanticsHashed
LegalitySemanticsHashed
GoalSemanticsHashed
ScoreSemanticsHashed
ReplaySemanticsHashed
```

Reject if goal or score exists only as an opaque external callback without primitive refs.

---

# Phase 0H: Witness schema

## Purpose

Define witness containers now, even before solving.

The witness is the object replayed or verified later.

Generic witness:

```rust
pub enum Witness {
    ActionStream(ActionStreamWitness),
    Assignment(AssignmentWitness),
    Schedule(ScheduleWitness),
    ModeCoefficients(ModeCoefficientWitness),
}
```

## ActionStreamWitness

For ARC-like replay:

```rust
pub struct ActionStreamWitness {
    pub action_symbols: Vec<String>,
    pub encoded_bits: Vec<u8>,
    pub action_schema_hash: Hash256,
}
```

## AssignmentWitness

For optimization packets:

```rust
pub struct AssignmentWitness {
    pub variables_schema_hash: Hash256,
    pub assignments: Vec<(String, CValue)>,
}
```

Rules:

* assignments sorted by canonical variable ID,
* no duplicate variable IDs,
* values must match declared domain.

## ScheduleWitness

For MAPF/LoRR later:

```rust
pub struct ScheduleWitness {
    pub horizon: u64,
    pub agent_count: u64,
    pub path_encoding: CValue,
    pub task_events: CValue,
}
```

Phase 0 only defines the schema. MAPF adapter fills it later.

## ModeCoefficientWitness

For Walsh verification:

```rust
pub struct ModeCoefficientWitness {
    pub finite_depth: u64,
    pub support: Vec<ModeSupport>,
    pub coefficients: Vec<Rational>,
}
```

Phase 0 may only define types.

---

# Phase 0I: Replay receipt schema

## Purpose

Define replay verification contract before domain-specific replay exists.

```rust
pub struct ReplayReceipt {
    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub witness_id: WitnessId,

    pub initial_state_hash: Hash256,
    pub final_state_hash: Hash256,
    pub trace_hash: Hash256,

    pub goal_value: CValue,
    pub score_value: CValue,

    pub checks: Vec<Check>,
}
```

For MAPF/LoRR later, checks must include:

```text
InitialPositionsPASS
LegalTransitionsPASS
VertexCollisionPASS
EdgeSwapPASS
TaskPickupPASS
TaskDeliveryPASS
TaskPhasePASS
ScorePASS
HorizonPASS
```

The last MAPF note states that full LoRR proof must include feasible schedule replay, all moves legal, no vertex conflicts, no edge swaps, valid task events, score matching, plus a dual or cut certificate for optimality. 

Phase 0 only builds the receipt schema and generic verifier harness.

---

# Phase 0J: Optimality receipt schema

## Purpose

Optimization claims require upper-bound proof.

```rust
pub struct OptimalityReceipt {
    pub packet_id: PacketId,
    pub substrate_id: SubstrateId,
    pub witness_id: WitnessId,

    pub primal_value: CValue,
    pub upper_bound_value: CValue,
    pub objective_sense: ObjectiveSense,

    pub certificate_kind: CertificateKind,
    pub certificate_hash: Hash256,

    pub checks: Vec<Check>,
}
```

Certificate kinds:

```rust
pub enum CertificateKind {
    ExhaustiveFinite,
    DualLinearProgram,
    CutBound,
    TotalUnimodularity,
    ConflictClosure,
    DomainSpecific,
}
```

Validation rule:

For maximization:

[
\boxed{
\mathrm{primal_value}=\mathrm{upper_bound_value}
\Rightarrow
\mathrm{OptimalityPASS}.
}
]

For minimization:

[
\boxed{
\mathrm{primal_value}=\mathrm{lower_bound_value}
\Rightarrow
\mathrm{OptimalityPASS}.
}
]

For MAPF/LoRR, this will become:

[
\boxed{
\mathrm{ReplayPASS}\wedge\mathrm{DualPASS}\Rightarrow\mathrm{OptimalityPASS}.
}
]

Phase 0 only defines this structure.

---

# Phase 0K: Walsh verification receipt schema

## Purpose

Support the (0_1_\infty) finite decoder contract.

The anchor says finite observables decode and reconstruct by:

[
\widehat F=2^{-n}H_nv_F,
\qquad
v_F=H_n\widehat F,
]

with residual zero. 

Define:

```rust
pub struct WalshReceipt {
    pub finite_depth: u64,
    pub value_vector_hash: Hash256,
    pub coefficient_hash: Hash256,
    pub reconstruction_hash: Hash256,
    pub residual_norm: Rational,
    pub checks: Vec<Check>,
}
```

Phase 0 can implement a tiny finite Walsh verifier for (n\le 8) as a sanity test.

Do not wire this into MAPF yet.

Phase 0 acceptance only requires:

* exact integer/rational coefficients,
* reconstruction pass,
* residual zero on small fixtures.

---

# Phase 0L: Verifier identity and versioning

## Purpose

Every receipt must say which verifier checked it.

```rust
pub struct VerifierManifest {
    pub verifier_name: String,
    pub verifier_version: String,
    pub git_commit: Option<String>,
    pub build_profile: String,
    pub source_hash: Hash256,
    pub supported_receipt_versions: Vec<String>,
}
```

Rules:

* `source_hash` must hash the verifier source manifest, not compiled binary only.
* `git_commit` is display metadata unless included deterministically.
* Do not include wall-clock build time.
* Do not include absolute build path.
* Do not include machine hostname.

Verifier ID:

[
\boxed{
\mathrm{VerifierId}=\mathrm{hash_semantics}(\mathrm{canonical}(\mathrm{VerifierManifest}))
}
]

---

# Phase 0M: Repository layout

Suggested Rust layout:

```text
crates/
  kernel-core/
    src/
      canonical/
        mod.rs
        cvalue.rs
        encode.rs
        decode.rs
        errors.rs
      hash/
        mod.rs
        ids.rs
        sha256.rs
      packet/
        mod.rs
        envelope.rs
        manifest.rs
        primitive.rs
        goal.rs
        score.rs
        bound.rs
        validate.rs
      receipt/
        mod.rs
        envelope.rs
        packet_receipt.rs
        semantics_receipt.rs
        replay_receipt.rs
        optimality_receipt.rs
        walsh_receipt.rs
        verify.rs
      witness/
        mod.rs
        action_stream.rs
        assignment.rs
        schedule.rs
        mode_coefficients.rs
      cli/
        mod.rs
  kernel-cli/
    src/main.rs
  tests/
    golden/
      packet_minimal.json
      packet_minimal.okp
      packet_minimal.hash
      packet_minimal.receipt
      walsh_xor4.json
```

Do not put MAPF/LoRR logic inside `kernel-core`.

MAPF/LoRR starts later as:

```text
domains/
  mapf-lorr/
    src/
      parser.rs
      packet.rs
      variables.rs
      constraints.rs
      replay.rs
      receipts.rs
```

Phase 0 may create this directory with empty stubs only.

---

# Phase 0N: Minimal CLI contract

Implement:

```bash
kernel canon packet --input <raw> --output <packet.okp>
```

Canonicalizes a raw packet envelope.

```bash
kernel hash packet --input <packet.okp>
```

Prints packet hash.

```bash
kernel inspect packet --input <packet.okp>
```

Prints debug JSON projection. This output is not canonical.

```bash
kernel receipt packet --input <packet.okp> --output <packet.receipt>
```

Creates packet canonicalization receipt.

```bash
kernel verify receipt --input <packet.receipt>
```

Verifies receipt hash, packet hash, checks, and canonical structure.

```bash
kernel walsh verify --input <finite_observable.json> --output <walsh.receipt>
```

Optional Phase 0. Verifies tiny finite Hadamard reconstruction.

---

# Phase 0O: Golden tests

Implement golden tests before any domain adapter.

## Canonical bytes tests

1. Same struct field order changed in input, same canonical bytes.

2. Same map key order changed in input, same canonical bytes.

3. Duplicate map key rejected.

4. Non-minimal varint rejected.

5. Unknown version rejected.

6. Extra trailing bytes rejected.

7. Hash remains stable across repeated runs.

## Packet validation tests

1. Minimal packet with one primitive, one goal, one score passes.

2. Goal references missing primitive, reject.

3. Score references missing primitive, reject.

4. No bound or horizon, reject.

5. Source files unsorted, canonicalizer sorts.

6. Duplicate primitive ID, reject.

7. Hidden opaque goal callback, reject.

## Receipt tests

1. Receipt verifies against packet.

2. Modified packet invalidates receipt.

3. Modified receipt invalidates receipt hash.

4. Missing packet hash rejects.

5. Missing verifier ID rejects.

6. Missing replay checks allowed only for `PacketCanonicalization`, not for `ReplayVerification`.

7. Optimality receipt without upper-bound field rejects.

## Walsh tests

1. XOR4 observable reconstructs with zero residual.

2. Constant observable has only empty support.

3. Single-bit observable has one nonempty support.

4. Corrupted coefficient fails reconstruction.

---

# Phase 0P: Acceptance criteria

Phase 0 is complete only when all are true.

1. `kernel-core` builds.

2. `kernel-cli` builds.

3. Canonical encoding round-trips.

4. Canonical bytes are stable across repeated runs.

5. Packet hash is stable.

6. Packet receipt verifies.

7. Mutating any canonical packet byte invalidates receipt.

8. Goal and score primitive-reference validation works.

9. No timestamp, random seed, path, or host name appears in canonical bytes.

10. Receipt schema supports future replay and optimality receipts.

11. Walsh tiny fixture verifies exact zero residual.

12. No MAPF solving code is included in core.

13. MAPF/LoRR adapter boundary exists but is not implemented in core.

---

# Phase 0Q: Anti-drift rules for Claude Code

Do not implement a planner.

Do not implement MAPF pathfinding.

Do not implement search.

Do not implement heuristics.

Do not use floats.

Do not use JSON as canonical hash source.

Do not use `HashMap` iteration order for canonical output.

Do not include timestamps in canonical receipt hashes.

Do not include absolute paths.

Do not emit an “answer” without a receipt.

Do not accept a goal or score not expressed in registered primitive predicates.

Do not call a quantity “internal” unless it is a function of (\Sigma_\Pi), (Q_{\Pi,G}), or a declared packet primitive.

---

# Phase 0R: Deliverables for Claude Code

The exact task for Claude Code:

```text
Implement Phase 0 of the OPOCH kernel.

Scope:
- canonical self-delimiting bytes,
- domain-separated hashes,
- packet envelope,
- primitive/goal/score/bound manifests,
- packet canonicalization receipt,
- semantics manifest receipt,
- replay/optimality/Walsh receipt schemas,
- receipt verifier,
- minimal CLI,
- golden tests.

Do not implement solver logic.
Do not implement MAPF/LoRR adapter logic yet.
Do not add heuristics.
Do not allow hidden goal/score semantics.
```

Expected final output:

```text
cargo test passes
kernel canon packet works
kernel hash packet works
kernel receipt packet works
kernel verify receipt works
tiny walsh verification fixture passes
golden files stable
```

---

# Phase 0 summary

Phase 0 is the trust layer.

It turns the abstract anchor into deterministic engineering discipline:

[
\boxed{
q
\to
\operatorname{SD}(q)
\to
h_q
\to
\mathcal R_q
\to
\mathrm{VerifyPASS}.
}
]

After Phase 0, every later object in the chain has a stable identity:

[
\Pi,\quad
\Sigma_\Pi,\quad
Q_{\Pi,G},\quad
K_{\Pi,G},\quad
x^\star,\quad
\Gamma^\star,\quad
\mathrm{ReplayPASS},\quad
\mathrm{OptimalityPASS}.
]

That is why it comes before MAPF/LoRR. The solver can be fast only after the chain of custody is exact.
