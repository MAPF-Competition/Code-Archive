//! Replay engine integration tests (`docs/implementation/phase1.md`
//! §1E – §1H).
//!
//! Uses a minimal `TickCounter` packet (NOT the §1I CounterWorld — that
//! lands in commit 5 with full CLI + acceptance integration) to exercise:
//! - successful replay (ReplayPASS, TerminalGoalTrue),
//! - successful replay with goal-false outcome (ReplayPASS but
//!   TerminalGoalTrue=false — these are distinct claims per §1H),
//! - bound exceeded surfaces as ReplayFailure,
//! - illegal action surfaces with the failing `t`,
//! - transition error surfaces with the domain code,
//! - witness vs step action_schema_id mismatch surfaces structurally,
//! - witness id, state ids, trace hash, receipt round-trips.

use kernel_core::canonical::{decode_cvalue, CValue, CanonicalEncode};
use kernel_core::hash::{Hash256, PacketId, SemanticsId, VerifierId};
use kernel_core::packet::BoundManifest;
use kernel_core::receipt::{ReceiptKind, ReceiptStatus, VerifierManifest};
use kernel_core::replay::{
    build_replay_receipt, ActionStreamWitness, Bound, BoundSource, CanonicalAction, CanonicalState,
    ReplayEngine, ReplayFailure, ReplayablePacket, TransitionError,
};
use kernel_core::semantics::{
    BoolExpr, Codomain, EvalError, IntExpr, PrimitiveDecl, PrimitiveEvaluator, PrimitiveId,
    PrimitiveKind, PrimitiveRef, PrimitiveRegistry, ScoreExpr, ScoreValue,
};

// ---------------------------------------------------------------------------
// TickCounter: a minimal ReplayablePacket
// ---------------------------------------------------------------------------

const STATE_SCHEMA: Hash256 = Hash256::new([0xC0; 32]);
const ACTION_SCHEMA: Hash256 = Hash256::new([0xCA; 32]);

#[derive(Debug, Clone, PartialEq, Eq)]
struct TickState(u64);

impl CanonicalState for TickState {
    fn state_schema_id(&self) -> Hash256 {
        STATE_SCHEMA
    }
    fn canonical_state_value(&self) -> CValue {
        CValue::Struct {
            type_name: "TickState".into(),
            fields: vec![("counter".into(), CValue::U64(self.0))],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Inc,
    Stay,
    /// A "forbidden" step the packet's `legal` predicate rejects. Used to
    /// drive the IllegalAction failure path without altering Inc/Stay.
    Forbidden,
    /// Triggers `transition` to return a `TransitionError`. Used to drive
    /// the TransitionError failure path.
    Boom,
}

impl CanonicalAction for Step {
    fn action_schema_id(&self) -> Hash256 {
        ACTION_SCHEMA
    }
    fn canonical_action_value(&self) -> CValue {
        let kind = match self {
            Step::Inc => "inc",
            Step::Stay => "stay",
            Step::Forbidden => "forbidden",
            Step::Boom => "boom",
        };
        CValue::Struct {
            type_name: "Step".into(),
            fields: vec![("kind".into(), CValue::Text(kind.into()))],
        }
    }
}

struct CounterEvaluator;

impl PrimitiveEvaluator for CounterEvaluator {
    type State = TickState;
    type Trace = ();

    fn eval_bool(
        &self,
        primitive: &PrimitiveRef,
        _state: &Self::State,
        _trace: &Self::Trace,
    ) -> Result<bool, EvalError> {
        Err(EvalError::UnknownPrimitive(
            primitive.id.as_str().to_string(),
        ))
    }

    fn eval_int(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        _trace: &Self::Trace,
    ) -> Result<i64, EvalError> {
        match primitive.id.as_str() {
            "counter" => Ok(state.0 as i64),
            other => Err(EvalError::UnknownPrimitive(other.into())),
        }
    }

    fn eval_enum(
        &self,
        primitive: &PrimitiveRef,
        _state: &Self::State,
        _trace: &Self::Trace,
    ) -> Result<String, EvalError> {
        Err(EvalError::UnknownPrimitive(
            primitive.id.as_str().to_string(),
        ))
    }
}

struct TickCounter {
    target: i64,
    bound: Bound,
    registry: PrimitiveRegistry,
    goal: BoolExpr,
    score: ScoreExpr,
    evaluator: CounterEvaluator,
}

impl TickCounter {
    fn new(target: i64, max_steps: u64) -> Self {
        let registry = PrimitiveRegistry {
            primitives: vec![PrimitiveDecl {
                id: PrimitiveId::new("counter").unwrap(),
                kind: PrimitiveKind::IntValue,
                arity: 0,
                domain: vec![],
                codomain: Codomain::Int,
                semantics_id: Hash256::new([0x11; 32]),
            }],
        };
        let goal = BoolExpr::EqInt(
            IntExpr::PrimitiveInt(PrimitiveRef {
                id: PrimitiveId::new("counter").unwrap(),
                args: vec![],
            }),
            IntExpr::Const(target),
        );
        let score = ScoreExpr::Scalar(IntExpr::PrimitiveInt(PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        }));
        Self {
            target,
            bound: Bound {
                max_steps,
                sources: vec![BoundSource::Horizon],
                window_start: None,
                disclosure_limit: None,
            },
            registry,
            goal,
            score,
            evaluator: CounterEvaluator,
        }
    }
}

impl ReplayablePacket for TickCounter {
    type State = TickState;
    type Step = Step;
    type Trace = ();

    fn packet_id(&self) -> PacketId {
        PacketId::new(Hash256::new([0xAB; 32]))
    }
    fn semantics_id(&self) -> SemanticsId {
        SemanticsId::new(Hash256::new([0xCD; 32]))
    }
    fn primitive_registry(&self) -> &PrimitiveRegistry {
        &self.registry
    }
    fn initial_state(&self) -> Self::State {
        TickState(0)
    }
    fn bound(&self) -> Bound {
        self.bound.clone()
    }
    fn legal(&self, _state: &Self::State, step: &Self::Step, _t: u64) -> bool {
        !matches!(step, Step::Forbidden)
    }
    fn transition(
        &self,
        state: &Self::State,
        step: &Self::Step,
        _t: u64,
    ) -> Result<Self::State, TransitionError> {
        match step {
            Step::Inc => Ok(TickState(state.0 + 1)),
            Step::Stay => Ok(state.clone()),
            Step::Forbidden => Ok(state.clone()), // never reached: legal == false
            Step::Boom => Err(TransitionError::new("boom", "exploded on demand")),
        }
    }
    fn goal_expr(&self) -> &BoolExpr {
        &self.goal
    }
    fn score_expr(&self) -> &ScoreExpr {
        &self.score
    }
    fn primitive_evaluator(
        &self,
    ) -> &dyn PrimitiveEvaluator<State = Self::State, Trace = Self::Trace> {
        &self.evaluator
    }
    fn empty_trace(&self, _initial: &Self::State) -> Self::Trace {}
    fn append_trace(
        &self,
        _trace: Self::Trace,
        _step: &Self::Step,
        _next_state: &Self::State,
    ) -> Self::Trace {
    }
}

impl TickCounter {
    /// Read the configured target. Not used by the trait; kept so the
    /// `target` field is referenced and clippy doesn't flag dead code.
    #[allow(dead_code)]
    fn target(&self) -> i64 {
        self.target
    }
}

fn witness(steps: Vec<Step>) -> ActionStreamWitness<Step> {
    ActionStreamWitness::new(ACTION_SCHEMA, steps)
}

fn fresh_verifier_id() -> VerifierId {
    VerifierManifest {
        verifier_name: "kernel-core-test".into(),
        verifier_version: "0.1.0".into(),
        git_commit: None,
        build_profile: "test".into(),
        source_hash: Hash256::new([0xEE; 32]),
        supported_receipt_versions: vec!["0.1.0".into()],
    }
    .id()
    .unwrap()
}

// ---------------------------------------------------------------------------
// Bound::from_manifest
// ---------------------------------------------------------------------------

#[test]
fn bound_from_manifest_takes_min_of_step_like_fields() {
    let m = BoundManifest {
        horizon: Some(10),
        max_steps: Some(20),
        window_len: Some(5), // tightest
        disclosure_limit: Some(15),
        window_start: Some(1),
    };
    let b = Bound::from_manifest(&m);
    assert_eq!(b.max_steps, 5);
    assert!(b.sources.contains(&BoundSource::Horizon));
    assert!(b.sources.contains(&BoundSource::WindowLen));
    assert_eq!(b.window_start, Some(1));
    assert_eq!(b.disclosure_limit, Some(15));
}

#[test]
fn bound_unbounded_when_no_size_field_is_set() {
    let m = BoundManifest {
        window_start: Some(0),
        ..Default::default()
    };
    let b = Bound::from_manifest(&m);
    assert_eq!(b.max_steps, u64::MAX);
    assert!(b.sources.is_empty());
    assert_eq!(b.window_start, Some(0));
}

// ---------------------------------------------------------------------------
// Replay: success path (goal true)
// ---------------------------------------------------------------------------

#[test]
fn replay_success_with_goal_true() {
    let pkt = TickCounter::new(/*target=*/ 3, /*max_steps=*/ 5);
    let w = witness(vec![Step::Inc, Step::Inc, Step::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &w).expect("encode");
    assert!(payload.replay_pass(), "expected ReplayPASS");
    assert_eq!(payload.step_count, 3);
    assert!(payload.goal_value, "counter==3 should be true");
    assert_eq!(payload.score_value, ScoreValue::Scalar(3));
    assert!(payload.first_failure.is_none());
}

#[test]
fn replay_success_with_goal_false() {
    // Phase 1 §1H: ReplayPASS != TerminalGoalTrue. A legal replay that
    // doesn't reach the goal should still ReplayPASS.
    let pkt = TickCounter::new(3, 5);
    let w = witness(vec![Step::Inc, Step::Stay]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass());
    assert!(
        !payload.goal_value,
        "counter==3 should be false (counter=1)"
    );
    assert_eq!(payload.score_value, ScoreValue::Scalar(1));
}

#[test]
fn replay_success_zero_steps() {
    let pkt = TickCounter::new(0, 5);
    let w = witness(vec![]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass());
    assert_eq!(payload.step_count, 0);
    assert!(payload.goal_value, "counter==0 at initial state");
    assert_eq!(payload.score_value, ScoreValue::Scalar(0));
    assert_eq!(payload.initial_state_hash, payload.final_state_hash);
}

// ---------------------------------------------------------------------------
// Replay: failure paths
// ---------------------------------------------------------------------------

#[test]
fn replay_bound_exceeded() {
    let pkt = TickCounter::new(0, /*max_steps=*/ 2);
    let w = witness(vec![Step::Stay, Step::Stay, Step::Stay]); // 3 > 2
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(!payload.replay_pass());
    assert!(matches!(
        payload.first_failure,
        Some(ReplayFailure::BoundExceeded { t: 2 })
    ));
}

#[test]
fn replay_illegal_action_at_t() {
    let pkt = TickCounter::new(0, 5);
    let w = witness(vec![Step::Inc, Step::Forbidden, Step::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(!payload.replay_pass());
    assert!(matches!(
        payload.first_failure,
        Some(ReplayFailure::IllegalAction { t: 1 })
    ));
    assert_eq!(payload.step_count, 1, "step_count is the failing index");
}

#[test]
fn replay_transition_error_surfaces_code() {
    let pkt = TickCounter::new(0, 5);
    let w = witness(vec![Step::Inc, Step::Boom]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(!payload.replay_pass());
    match payload.first_failure {
        Some(ReplayFailure::TransitionError { t, code }) => {
            assert_eq!(t, 1);
            assert_eq!(code, "boom");
        }
        other => panic!("expected TransitionError, got {other:?}"),
    }
}

#[test]
fn replay_action_schema_mismatch_short_circuits() {
    let pkt = TickCounter::new(0, 5);
    // Build a witness whose declared schema doesn't match the steps'.
    let bad = ActionStreamWitness::new(Hash256::new([0x99; 32]), vec![Step::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &bad).unwrap();
    assert!(!payload.replay_pass());
    assert!(matches!(
        payload.first_failure,
        Some(ReplayFailure::ActionSchemaMismatch { .. })
    ));
    assert_eq!(payload.step_count, 0);
}

// ---------------------------------------------------------------------------
// Determinism + hashes
// ---------------------------------------------------------------------------

#[test]
fn replay_same_inputs_produce_identical_payload_bytes() {
    let pkt = TickCounter::new(2, 5);
    let w = witness(vec![Step::Inc, Step::Inc]);
    let p1 = ReplayEngine::new().replay(&pkt, &w).unwrap();
    let p2 = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert_eq!(p1.canonical_bytes().unwrap(), p2.canonical_bytes().unwrap());
}

#[test]
fn replay_different_witnesses_produce_different_trace_hashes() {
    let pkt = TickCounter::new(0, 5);
    let p1 = ReplayEngine::new()
        .replay(&pkt, &witness(vec![Step::Inc, Step::Stay]))
        .unwrap();
    let p2 = ReplayEngine::new()
        .replay(&pkt, &witness(vec![Step::Stay, Step::Inc]))
        .unwrap();
    // Same final state (counter=1) but different action sequences.
    assert_eq!(p1.final_state_hash, p2.final_state_hash);
    assert_ne!(
        p1.trace_hash, p2.trace_hash,
        "trace hash must depend on action order"
    );
}

#[test]
fn witness_id_is_deterministic() {
    let w1 = witness(vec![Step::Inc, Step::Stay]);
    let w2 = witness(vec![Step::Inc, Step::Stay]);
    assert_eq!(w1.witness_id().unwrap(), w2.witness_id().unwrap());
}

// ---------------------------------------------------------------------------
// Receipt builder
// ---------------------------------------------------------------------------

#[test]
fn build_replay_receipt_pass_emits_replay_pass_and_terminal_goal_claims() {
    let pkt = TickCounter::new(2, 5);
    let w = witness(vec![Step::Inc, Step::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();

    let envelope = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();

    assert_eq!(envelope.status, ReceiptStatus::Pass);
    assert_eq!(envelope.receipt_kind, ReceiptKind::ReplayVerification);
    let claim_kinds: Vec<_> = envelope
        .claims
        .iter()
        .map(|c| c.claim_type.as_str())
        .collect();
    assert!(claim_kinds.contains(&"replay_pass"));
    assert!(claim_kinds.contains(&"terminal_goal_true"));
    assert!(envelope.checks.is_empty());

    // The TerminalGoalTrue claim records the actual goal_value:
    let g = envelope
        .claims
        .iter()
        .find(|c| c.claim_type.as_str() == "terminal_goal_true")
        .unwrap();
    assert_eq!(g.value, CValue::Bool(true));
}

#[test]
fn build_replay_receipt_replay_pass_with_goal_false_is_still_pass() {
    let pkt = TickCounter::new(/*target=*/ 99, 5);
    let w = witness(vec![Step::Inc]); // counter ends at 1, not 99
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    assert!(payload.replay_pass(), "legal replay");
    assert!(!payload.goal_value, "goal not reached");

    let envelope = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();

    // ReplayPass is true; TerminalGoalTrue claim records false.
    assert_eq!(envelope.status, ReceiptStatus::Pass);
    let goal_claim = envelope
        .claims
        .iter()
        .find(|c| c.claim_type.as_str() == "terminal_goal_true")
        .unwrap();
    assert_eq!(goal_claim.value, CValue::Bool(false));
}

#[test]
fn build_replay_receipt_fail_records_check_with_failure_payload() {
    let pkt = TickCounter::new(0, 5);
    let w = witness(vec![Step::Forbidden]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();

    let envelope = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();

    assert_eq!(envelope.status, ReceiptStatus::Fail);
    assert!(envelope.claims.is_empty(), "no claims on fail");
    assert_eq!(envelope.checks.len(), 1);
    assert_eq!(envelope.checks[0].name, "IllegalAction");
}

#[test]
fn replay_receipt_canonical_bytes_round_trip() {
    let pkt = TickCounter::new(1, 5);
    let w = witness(vec![Step::Inc]);
    let payload = ReplayEngine::new().replay(&pkt, &w).unwrap();
    let envelope = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        w.witness_id().unwrap(),
        fresh_verifier_id(),
        &payload,
    )
    .unwrap();
    let bytes = envelope.canonical_bytes().unwrap();
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, envelope.canonical_value());
}
