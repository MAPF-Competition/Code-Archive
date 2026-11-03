## Phase 0 callouts

### 1. `q_phase[r,k,t]` versus three separate phase primitives

This needs attention, but not as a Phase 0 blocker.

Your Claude Code is right. Phase 0 only declares primitive families. It does not enforce MAPF/LoRR phase semantics. The four-state task phase model must be enforced in the MAPF/LoRR adapter phase, not in canonical serialization.

However, we should add a Phase 1 guard so the semantic layer can represent enum-valued primitive families cleanly.

Add this to Phase 1:

```rust
PrimitiveKind::EnumFamily {
    variants: Vec<String>,
    exactly_one: bool,
}
```

For MAPF/LoRR later, declare:

```text
q_phase[r,k,t] : EnumFamily {
  variants = [
    unassigned,
    assigned_reassignable,
    carrying,
    completed
  ],
  exactly_one = true
}
```

Do not collapse this to:

```text
q_unassigned
q_carrying
q_completed
```

because that loses the assigned-but-reassignable phase.

Verdict:

```text
Action now: add Phase 1 representation support.
Enforcement later: Phase 4 MAPF/LoRR adapter.
Do not ignore.
```
---

# Phase 1: Generic Packet Semantics and Replay

## 1. Phase objective

Phase 1 turns the Phase 0 trust layer into an executable code-ready packet interface.

Phase 0 established:

```text
canonical bytes,
hashes,
packet envelopes,
primitive manifests,
receipt schemas.
```

Phase 1 must establish:

```text
packet semantics,
primitive expression language,
state/action codecs,
deterministic replay,
goal/score evaluation,
ReplayPASS receipt.
```

Phase 1 still does **not** implement solving, closure algebra, quotienting, MAPF/LoRR, or optimization.

It only proves:

[
\boxed{
\Pi + \text{witness current}
\to
\mathrm{ReplayPASS}
}
]

The anchor requires raw appearances to become exact packets through support extraction, gauge fixing, dependency closure, Walsh coefficients, actuality restriction, and self-delimiting serialization. Phase 0 implemented the serialization and receipt trust layer. Phase 1 now implements the code-ready semantic layer needed before (\mu\mathcal T_G) can be built. 

---

## 2. Phase 1 scope

Phase 1 includes:

```text
semantic primitive registry,
goal and score expression AST,
replayable packet trait,
state/action canonical codecs,
deterministic replay engine,
toy finite packet adapter,
ReplayReceipt generation,
golden tests.
```

Phase 1 excludes:

```text
closure algebra construction,
quotient state space,
local forcing operator,
MAPF/LoRR adapter,
optimizer,
planner,
search,
Walsh mode extraction beyond existing tiny fixtures.
```

The least goal-closed transition algebra starts in Phase 2. It is the object:

[
\Sigma_\Pi=\mathfrak M_{\Pi,G}=\mu\mathcal T_G,
]

built by closing the packet’s own semantics backward from goal and score. 

---

# Phase 1A: Semantic primitive registry

## Purpose

The kernel must know what semantic atoms the packet exposes.

A primitive is not a raw memory field. It is a binary or finite-domain distinction with declared meaning.

Implement:

```rust
pub struct PrimitiveRegistry {
    pub primitives: Vec<PrimitiveDecl>,
}
```

```rust
pub struct PrimitiveDecl {
    pub id: PrimitiveId,
    pub kind: PrimitiveKind,
    pub arity: u32,
    pub domain: Vec<DomainSort>,
    pub codomain: Codomain,
    pub semantics_id: Hash256,
}
```

```rust
pub enum PrimitiveKind {
    BoolPredicate,
    IntValue,
    EnumFamily {
        variants: Vec<String>,
        exactly_one: bool,
    },
}
```

```rust
pub enum Codomain {
    Bool,
    Int,
    Enum(Vec<String>),
}
```

Required validation:

```text
primitive ids unique,
primitive ids canonical ASCII,
domains canonicalized,
enum variants unique,
enum variants sorted or declared-order canonical,
exactly_one accepted only for EnumFamily,
semantics_id present.
```

This is where the `q_phase` concern gets handled structurally.

Phase 1 does not enforce MAPF’s four task phases, but it must support representing them.

---

# Phase 1B: Primitive expression language

## Purpose

Goal and score must be expressed in the same primitive semantic language as the packet.

This is non-negotiable.

Implement a small expression AST.

```rust
pub enum Expr {
    Bool(BoolExpr),
    Int(IntExpr),
    Score(ScoreExpr),
}
```

```rust
pub enum BoolExpr {
    Const(bool),
    Primitive(PrimitiveRef),
    Not(Box<BoolExpr>),
    And(Vec<BoolExpr>),
    Or(Vec<BoolExpr>),
    EqInt(IntExpr, IntExpr),
    EqEnum(EnumExpr, String),
    Le(IntExpr, IntExpr),
    Ge(IntExpr, IntExpr),
}
```

```rust
pub enum IntExpr {
    Const(i64),
    PrimitiveInt(PrimitiveRef),
    Ite {
        cond: Box<BoolExpr>,
        then_v: Box<IntExpr>,
        else_v: Box<IntExpr>,
    },
    Add(Vec<IntExpr>),
    Sub(Box<IntExpr>, Box<IntExpr>),
}
```

```rust
pub enum ScoreExpr {
    Scalar(IntExpr),
    Lex(Vec<IntExpr>),
}
```

`PrimitiveRef` must reference registered primitive IDs.

Validation rule:

[
\boxed{
\mathrm{Refs}(G)\cup\mathrm{Refs}(\mathrm{Score})
\subseteq
\mathcal P_\Pi
}
]

Reject opaque callbacks.

Reject goals or scores that cannot be expressed as this AST.

Allowed:

```text
goal = BoolExpr over registered primitives
score = Sum registered completion primitives
```

Disallowed:

```text
goal = call arbitrary function pointer
score = hidden domain callback
```

This preserves the code-ready bridge: the packet semantics generate the algebra, not sidecar summaries.

---

# Phase 1C: State and action codecs

## Purpose

The replay engine needs deterministic state and action identities.

Define:

```rust
pub trait CanonicalState {
    fn state_schema_id(&self) -> Hash256;
    fn canonical_state_value(&self) -> CValue;
    fn state_hash(&self) -> Hash256 {
        hash_state(&encode_cvalue(&self.canonical_state_value()))
    }
}
```

```rust
pub trait CanonicalAction {
    fn action_schema_id(&self) -> Hash256;
    fn canonical_action_value(&self) -> CValue;
    fn action_hash(&self) -> Hash256 {
        hash_action(&encode_cvalue(&self.canonical_action_value()))
    }
}
```

Add domain-separated hashes:

```rust
hash_state(b"OPOCH:state:v0\0" || bytes)
hash_action(b"OPOCH:action:v0\0" || bytes)
hash_trace(b"OPOCH:trace:v0\0" || bytes)
```

No state or action hash may depend on pointer address, enum memory layout, hashmap order, or debug formatting.

---

# Phase 1D: Primitive valuation

## Purpose

The replay engine needs to evaluate primitive predicates on states and traces.

Implement:

```rust
pub trait PrimitiveEvaluator {
    type State;
    type Trace;

    fn eval_bool(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        trace: &Self::Trace,
    ) -> Result<bool, EvalError>;

    fn eval_int(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        trace: &Self::Trace,
    ) -> Result<i64, EvalError>;

    fn eval_enum(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        trace: &Self::Trace,
    ) -> Result<String, EvalError>;
}
```

Expression evaluation must use only:

```text
PrimitiveEvaluator,
registered primitive IDs,
declared AST,
current state,
trace.
```

No hidden callbacks.

No global mutable state.

No clock.

No randomness.

---

# Phase 1E: Replayable packet trait

## Purpose

Do not define the core around planning. Define it around replay.

This avoids forcing MAPF/LoRR into impossible joint-action enumeration.

Implement:

```rust
pub trait ReplayablePacket {
    type State: CanonicalState + Clone;
    type Step: CanonicalAction + Clone;
    type Trace;

    fn packet_id(&self) -> PacketId;
    fn semantics_id(&self) -> SemanticsId;
    fn primitive_registry(&self) -> &PrimitiveRegistry;

    fn initial_state(&self) -> Self::State;
    fn bound(&self) -> Bound;

    fn legal(
        &self,
        state: &Self::State,
        step: &Self::Step,
        t: u64,
    ) -> bool;

    fn transition(
        &self,
        state: &Self::State,
        step: &Self::Step,
        t: u64,
    ) -> Result<Self::State, TransitionError>;

    fn goal_expr(&self) -> &BoolExpr;
    fn score_expr(&self) -> &ScoreExpr;

    fn primitive_evaluator(&self) -> &dyn PrimitiveEvaluator<
        State = Self::State,
        Trace = Self::Trace,
    >;

    fn empty_trace(&self, initial: &Self::State) -> Self::Trace;

    fn append_trace(
        &self,
        trace: Self::Trace,
        step: &Self::Step,
        next_state: &Self::State,
    ) -> Self::Trace;
}
```

Important design rule:

```text
ReplayablePacket consumes a witness.
It does not generate candidate solutions.
```

A toy domain may also expose `actions(state)`, but that must not become a core solver requirement.

---

# Phase 1F: Witness current

## Purpose

Phase 1 verifies a proposed current.

Use Phase 0 `Witness` schema, then add executable support for action streams.

```rust
pub struct ActionStreamWitness<Step> {
    pub steps: Vec<Step>,
    pub encoded_bits: Vec<u8>,
    pub action_schema_id: Hash256,
}
```

Validation:

```text
action_schema_id matches packet action schema,
step count within bound,
encoded_bits canonical if present,
steps canonicalizable,
no duplicate hidden payload,
no unknown action symbol.
```

For Phase 1, action stream is enough.

Schedule and assignment witnesses remain schemas until later.

---

# Phase 1G: Deterministic replay engine

## Purpose

Implement replay over a witness.

```rust
pub struct ReplayEngine;
```

```rust
pub struct ReplayOutput {
    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub witness_id: WitnessId,

    pub initial_state_hash: Hash256,
    pub final_state_hash: Hash256,
    pub trace_hash: Hash256,

    pub step_count: u64,
    pub goal_value: bool,
    pub score_value: ScoreValue,

    pub checks: Vec<Check>,
    pub status: ReplayStatus,
}
```

Algorithm:

```text
state = packet.initial_state()
trace = packet.empty_trace(state)
check initial state canonical

for each step at time t:
    check t < bound
    check action canonical
    check legal(state, step, t)
    if illegal: emit ReplayFAIL with failing t
    next_state = transition(state, step, t)
    check next_state canonical
    trace = append_trace(trace, step, next_state)
    state = next_state

goal_value = eval(goal_expr, final_state, trace)
score_value = eval(score_expr, final_state, trace)
emit ReplayReceipt
```

Replay checks:

```text
PacketIdMatches
SemanticsIdMatches
WitnessIdMatches
InitialStateCanonical
AllActionsCanonical
BoundRespected
AllStepsLegal
TransitionsDeterministic
FinalStateCanonical
GoalExprEvaluated
ScoreExprEvaluated
TraceHashStable
```

For Phase 1, `ReplayPASS` means:

```text
all replay checks pass
```

It does not mean goal true unless the receipt claim specifically says:

```text
TerminalGoalTrue = true
```

Keep those separate.

---

# Phase 1H: Replay receipt

Use Phase 0 receipt envelope.

Add concrete `ReplayVerification` payload.

```rust
pub struct ReplayVerificationPayload {
    pub step_count: u64,
    pub initial_state_hash: Hash256,
    pub final_state_hash: Hash256,
    pub trace_hash: Hash256,
    pub goal_value: bool,
    pub score_value: ScoreValue,
    pub first_failure: Option<ReplayFailure>,
}
```

```rust
pub enum ReplayFailure {
    NonCanonicalInitialState,
    NonCanonicalAction { t: u64 },
    BoundExceeded { t: u64 },
    IllegalAction { t: u64 },
    TransitionError { t: u64, code: String },
    GoalEvalError { code: String },
    ScoreEvalError { code: String },
}
```

Receipt claims:

```text
ReplayPASS
TerminalGoalTrue
ScoreValue
BoundRespected
AllActionsLegal
```

A receipt may be:

```text
ReplayPASS + TerminalGoalTrue=false
```

This means the witness replayed legally but did not win.

Do not treat legal replay as solvedness.

---

# Phase 1I: Toy finite packet

## Purpose

Test the full generic semantic and replay layer before MAPF.

Implement a small deterministic packet:

```text
CounterWorld
```

State:

```text
counter: 0..N
step: 0..B
```

Actions:

```text
Inc, Dec, Stay
```

Transition:

```text
Inc: counter = min(counter + 1, N)
Dec: counter = max(counter - 1, 0)
Stay: counter unchanged
step += 1
```

Primitives:

```text
counter_eq[i]
counter_ge[i]
step_eq[t]
goal_counter_eq[target]
score_counter_value
```

Goal:

```text
counter_eq[target]
```

Score:

```text
counter
```

Witness:

```text
Inc, Inc, Inc
```

Expected:

```text
ReplayPASS=true
TerminalGoalTrue=true when target=3
ScoreValue=3
```

Also test a failing witness:

```text
Inc, Stay
```

Expected:

```text
ReplayPASS=true
TerminalGoalTrue=false
ScoreValue=1
```

And illegal witness if bound exceeded:

```text
too many actions
```

Expected:

```text
ReplayPASS=false
BoundExceeded
```

This toy packet proves the generic packet semantics are executable.

---

# Phase 1J: Primitive expression tests

Test:

```text
goal refs all declared primitives, pass
goal refs unknown primitive, reject
score refs unknown primitive, reject
BoolExpr evaluates correctly
IntExpr evaluates correctly
ScoreExpr scalar evaluates correctly
ScoreExpr lex evaluates deterministically
EnumFamily declaration round-trips
EnumFamily exactly_one metadata preserved
```

Add a specific metadata test for the MAPF phase concern:

```text
q_phase[r,k,t] declared as EnumFamily with 4 variants:
unassigned,
assigned_reassignable,
carrying,
completed.
```

This does not implement MAPF. It proves the manifest can carry the four-state phase model without collapsing it.

---

# Phase 1K: CLI additions

Add:

```bash
kernel replay \
  --packet <packet.okp> \
  --witness <witness.okw> \
  --output <replay.receipt>
```

Add:

```bash
kernel toy counter packet \
  --n 5 \
  --target 3 \
  --bound 5 \
  --output counter.okp
```

Add:

```bash
kernel toy counter witness \
  --actions Inc,Inc,Inc \
  --output counter.okw
```

Add:

```bash
kernel verify receipt \
  --input replay.receipt
```

Optional debug:

```bash
kernel inspect replay \
  --input replay.receipt
```

Debug output is not canonical.

---

# Phase 1L: Repository layout additions

Add:

```text
crates/
  kernel-core/
    src/
      semantics/
        mod.rs
        primitive.rs
        expr.rs
        eval.rs
        errors.rs
      replay/
        mod.rs
        packet.rs
        engine.rs
        output.rs
        errors.rs
      toy/
        mod.rs
        counter_world.rs
  kernel-cli/
    src/
      replay.rs
      toy_counter.rs
```

Keep MAPF out of core.

Create stubs only:

```text
domains/
  mapf-lorr/
    README.md
```

The README should say:

```text
MAPF/LoRR starts in Phase 4.
Do not add MAPF logic to kernel-core.
```

---

# Phase 1M: Golden tests

Required golden tests:

## Replay tests

```text
counter_success_replay
counter_goal_false_replay
counter_bound_exceeded_fail
counter_illegal_action_fail
counter_receipt_mutation_invalidates
counter_packet_mutation_invalidates
```

## Primitive language tests

```text
goal_refs_declared_pass
goal_unknown_ref_reject
score_unknown_ref_reject
enum_family_four_phase_roundtrip
expr_bool_and_or_not_eval
expr_int_add_sub_eval
score_scalar_eval
score_lex_eval
```

## Determinism tests

```text
same packet + same witness = same replay receipt hash
same packet + changed witness = changed witness hash
same packet + changed transition semantics hash = replay receipt invalid
same logical expression with different input field order = same canonical bytes
```

## Anti-regression tests for Phase 0 callouts

```text
assert_canonical_rejects_noncanonical_bytes
assert_canonical_does_not_claim_semantic_identity
packet_id_changes_on_arbitrary_mutation
dyadic_rational_roundtrip
```

---

# Phase 1N: Acceptance criteria

Phase 1 is complete only when:

1. `ReplayablePacket` trait exists.

2. `PrimitiveRegistry` supports `BoolPredicate`, `IntValue`, and `EnumFamily`.

3. Goal and score expressions cannot reference undeclared primitives.

4. Opaque goal callbacks are rejected.

5. Opaque score callbacks are rejected.

6. `ReplayEngine` can replay an action-stream witness.

7. Replay produces deterministic `ReplayReceipt`.

8. Legal replay and terminal success are separate claims.

9. CounterWorld success fixture passes.

10. CounterWorld goal-false fixture passes.

11. CounterWorld illegal/bound failure fixtures fail deterministically.

12. Receipt verification catches packet mutation.

13. Receipt verification catches witness mutation.

14. Four-state `q_phase` metadata is representable.

15. No closure algebra is implemented yet.

16. No planner is implemented.

17. No MAPF/LoRR logic is added to kernel-core.

---

# Phase 1O: Anti-drift rules for Claude Code

Do not implement search.

Do not implement a planner.

Do not implement MAPF.

Do not implement quotient state space.

Do not implement (\mu\mathcal T_G) yet.

Do not implement local forcing.

Do not allow hidden goal callbacks.

Do not allow hidden score callbacks.

Do not represent `q_phase` as three booleans.

Do not make `ReplayPASS` mean `GoalTrue`.

Do not use floats.

Do not use wall-clock time.

Do not use random seeds.

Do not use host paths.

Do not put domain-specific logic into `kernel-core`.

---

# Phase 1P: Exact Claude Code handoff

```text
Implement Phase 1 of the OPOCH kernel.

Scope:
- semantic primitive registry,
- primitive expression AST,
- goal and score primitive-reference validation,
- ReplayablePacket trait,
- canonical state/action codecs,
- action-stream witness execution,
- deterministic replay engine,
- ReplayReceipt generation,
- CounterWorld toy adapter,
- CLI replay commands,
- golden tests.

Carry forward Phase 0 invariants.

Special requirement:
Represent phase primitives as enum families. Add a golden test showing q_phase[r,k,t] can be declared as a four-variant EnumFamily:
unassigned,
assigned_reassignable,
carrying,
completed.
Do not enforce MAPF phase transitions yet. That belongs to Phase 4.

Do not implement:
- planner,
- optimizer,
- closure algebra,
- quotient builder,
- local forcing,
- MAPF/LoRR adapter,
- heuristics.
```

Expected result:

```text
cargo test passes

kernel toy counter packet works
kernel toy counter witness works
kernel replay works
kernel verify receipt works

Replay receipts are deterministic.
Goal and score must reference declared primitives.
EnumFamily q_phase four-state metadata round-trips.
```

---

## Phase 1 summary

Phase 1 is the executable semantics layer.

After Phase 1, the kernel can take a code-ready packet and a witness current, replay it under exact packet semantics, evaluate goal and score in the packet’s primitive language, and emit a deterministic receipt.

The kernel chain after Phase 1 is:

[
\boxed{
\Pi + w
\to
\mathrm{Replay}_\Pi(w)
\to
(G,\mathrm{Score})
\to
\mathrm{ReplayReceipt}
}
]

Phase 2 then builds:

[
\boxed{
\Sigma_\Pi=\mu\mathcal T_G
}
]

from those same packet semantics. This is where closure starts.
