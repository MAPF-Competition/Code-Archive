//! CounterWorld — Phase 1's toy `ReplayablePacket`.
//!
//! Per `docs/implementation/phase1.md` §1I. Smallest non-trivial domain
//! that exercises every layer Phase 1 ships: PrimitiveRegistry,
//! expression AST + evaluator, state/action codecs, ReplayablePacket
//! trait, ReplayEngine, ReceiptEnvelope. No warehouse, no MAPF, no
//! sidecar logic.
//!
//! Configuration:
//!
//! ```text
//! n      = max counter value (counter is clamped to [0, n])
//! target = goal value (counter == target ⇒ goal_value = true)
//! bound  = max number of transitions
//! ```
//!
//! State: `(counter, step)` where `step` is the tick index.
//! Step actions: `Inc / Dec / Stay`.
//! Transition: counter clamped to `[0, n]`; `step += 1` after every action.
//! Goal: `counter == target`.
//! Score: `counter` (scalar).

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{hash_action, hash_state, ActionId, Hash256, PacketId, SemanticsId, StateId};
use crate::packet::{
    BoundManifest, CanonicalizationPolicy, GoalManifest, ObjectiveSense, PacketEnvelope,
    ScoreManifest, SemanticsManifest, SourceManifest, TieBreakPolicy,
};
use crate::replay::{
    ActionStreamWitness, Bound, BoundSource, CanonicalAction, CanonicalState, ReplayablePacket,
    TransitionError,
};
use crate::semantics::{
    BoolExpr, Codomain, EvalError, IntExpr, PrimitiveDecl, PrimitiveEvaluator, PrimitiveId,
    PrimitiveKind, PrimitiveRef, PrimitiveRegistry, ScoreExpr,
};

pub const COUNTER_WORLD_DOMAIN: &str = "counter_world";

const STATE_SCHEMA_HASH: Hash256 = Hash256::new([0xC0; 32]);
const ACTION_SCHEMA_HASH: Hash256 = Hash256::new([0xCA; 32]);
const TRANSITION_SEMANTICS_HASH: Hash256 = Hash256::new([0xC1; 32]);
const LEGALITY_SEMANTICS_HASH: Hash256 = Hash256::new([0xC2; 32]);
const GOAL_SEMANTICS_HASH: Hash256 = Hash256::new([0xC3; 32]);
const SCORE_SEMANTICS_HASH: Hash256 = Hash256::new([0xC4; 32]);
const REPLAY_SEMANTICS_HASH: Hash256 = Hash256::new([0xC5; 32]);
const COUNTER_PRIMITIVE_HASH: Hash256 = Hash256::new([0xC6; 32]);
const STEP_PRIMITIVE_HASH: Hash256 = Hash256::new([0xC7; 32]);

// ---------------------------------------------------------------------------
// CounterWorldConfig
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CounterWorldConfig {
    pub n: u64,
    pub target: i64,
    pub bound: u64,
}

impl CanonicalEncode for CounterWorldConfig {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "CounterWorldConfig".into(),
            fields: vec![
                ("bound".into(), CValue::U64(self.bound)),
                ("n".into(), CValue::U64(self.n)),
                ("target".into(), CValue::I64(self.target)),
            ],
        }
    }
}

impl CounterWorldConfig {
    pub fn from_cvalue(v: &CValue) -> Option<Self> {
        let CValue::Struct { type_name, fields } = v else {
            return None;
        };
        if type_name != "CounterWorldConfig" {
            return None;
        }
        let mut bound = None;
        let mut n = None;
        let mut target = None;
        for (k, val) in fields {
            match k.as_str() {
                "bound" => {
                    if let CValue::U64(x) = val {
                        bound = Some(*x);
                    }
                }
                "n" => {
                    if let CValue::U64(x) = val {
                        n = Some(*x);
                    }
                }
                "target" => {
                    if let CValue::I64(x) = val {
                        target = Some(*x);
                    }
                }
                _ => {}
            }
        }
        Some(Self {
            n: n?,
            target: target?,
            bound: bound?,
        })
    }
}

// ---------------------------------------------------------------------------
// State + Action
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CounterWorldState {
    pub counter: u64,
    pub step: u64,
}

impl CanonicalState for CounterWorldState {
    fn state_schema_id(&self) -> Hash256 {
        STATE_SCHEMA_HASH
    }

    fn canonical_state_value(&self) -> CValue {
        CValue::Struct {
            type_name: "CounterWorldState".into(),
            fields: vec![
                ("counter".into(), CValue::U64(self.counter)),
                ("step".into(), CValue::U64(self.step)),
            ],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CounterStep {
    Inc,
    Dec,
    Stay,
}

impl CounterStep {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim() {
            "Inc" | "inc" => Some(Self::Inc),
            "Dec" | "dec" => Some(Self::Dec),
            "Stay" | "stay" | "W" | "w" => Some(Self::Stay),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Inc => "Inc",
            Self::Dec => "Dec",
            Self::Stay => "Stay",
        }
    }
}

impl CanonicalAction for CounterStep {
    fn action_schema_id(&self) -> Hash256 {
        ACTION_SCHEMA_HASH
    }

    fn canonical_action_value(&self) -> CValue {
        CValue::Struct {
            type_name: "CounterStep".into(),
            fields: vec![(
                "kind".into(),
                CValue::Text(
                    match self {
                        Self::Inc => "inc",
                        Self::Dec => "dec",
                        Self::Stay => "stay",
                    }
                    .into(),
                ),
            )],
        }
    }
}

// ---------------------------------------------------------------------------
// Evaluator
// ---------------------------------------------------------------------------

struct CounterEvaluator;

impl PrimitiveEvaluator for CounterEvaluator {
    type State = CounterWorldState;
    type Trace = ();

    fn eval_bool(
        &self,
        primitive: &PrimitiveRef,
        _state: &Self::State,
        _trace: &Self::Trace,
    ) -> Result<bool, EvalError> {
        Err(EvalError::KindMismatch {
            primitive: primitive.id.as_str().to_string(),
            expected: "bool",
        })
    }

    fn eval_int(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        _trace: &Self::Trace,
    ) -> Result<i64, EvalError> {
        match primitive.id.as_str() {
            "counter" => Ok(state.counter as i64),
            "step" => Ok(state.step as i64),
            other => Err(EvalError::UnknownPrimitive(other.into())),
        }
    }

    fn eval_enum(
        &self,
        primitive: &PrimitiveRef,
        _state: &Self::State,
        _trace: &Self::Trace,
    ) -> Result<String, EvalError> {
        Err(EvalError::KindMismatch {
            primitive: primitive.id.as_str().to_string(),
            expected: "enum",
        })
    }
}

// ---------------------------------------------------------------------------
// CounterWorld
// ---------------------------------------------------------------------------

pub struct CounterWorld {
    config: CounterWorldConfig,
    registry: PrimitiveRegistry,
    goal: BoolExpr,
    score: ScoreExpr,
    bound: Bound,
    evaluator: CounterEvaluator,
    packet_id: PacketId,
    semantics_id: SemanticsId,
}

impl CounterWorld {
    pub fn new(config: CounterWorldConfig) -> Self {
        let registry = PrimitiveRegistry {
            primitives: vec![
                PrimitiveDecl {
                    id: PrimitiveId::new("counter").unwrap(),
                    kind: PrimitiveKind::IntValue,
                    arity: 0,
                    domain: vec![],
                    codomain: Codomain::Int,
                    semantics_id: COUNTER_PRIMITIVE_HASH,
                },
                PrimitiveDecl {
                    id: PrimitiveId::new("step").unwrap(),
                    kind: PrimitiveKind::IntValue,
                    arity: 0,
                    domain: vec![],
                    codomain: Codomain::Int,
                    semantics_id: STEP_PRIMITIVE_HASH,
                },
            ],
        };

        let goal = BoolExpr::EqInt(
            IntExpr::PrimitiveInt(PrimitiveRef {
                id: PrimitiveId::new("counter").unwrap(),
                args: vec![],
            }),
            IntExpr::Const(config.target),
        );

        let score = ScoreExpr::Scalar(IntExpr::PrimitiveInt(PrimitiveRef {
            id: PrimitiveId::new("counter").unwrap(),
            args: vec![],
        }));

        let bound = Bound {
            max_steps: config.bound,
            sources: vec![BoundSource::Horizon],
            window_start: None,
            disclosure_limit: None,
        };

        // Build the envelope-derived ids so packet_id and semantics_id are
        // content-addressable.
        let envelope = build_envelope(&config, &registry);
        let envelope_bytes = envelope.canonical_bytes().expect("encode envelope");
        let packet_id = PacketId::from_canonical_bytes(&envelope_bytes);
        let semantics_bytes = envelope
            .semantics_manifest
            .canonical_bytes()
            .expect("encode semantics");
        let semantics_id = SemanticsId::from_canonical_bytes(&semantics_bytes);

        Self {
            config,
            registry,
            goal,
            score,
            bound,
            evaluator: CounterEvaluator,
            packet_id,
            semantics_id,
        }
    }

    pub fn config(&self) -> CounterWorldConfig {
        self.config
    }

    pub fn packet_id(&self) -> PacketId {
        self.packet_id
    }

    pub fn semantics_id(&self) -> SemanticsId {
        self.semantics_id
    }

    pub fn to_envelope(&self) -> PacketEnvelope {
        build_envelope(&self.config, &self.registry)
    }

    /// Reconstruct a `CounterWorld` from a previously-encoded envelope.
    /// Returns `None` if `domain != "counter_world"` or the
    /// `domain_payload` shape is unexpected.
    pub fn from_envelope(env: &PacketEnvelope) -> Option<Self> {
        if env.domain != COUNTER_WORLD_DOMAIN {
            return None;
        }
        let cfg = CounterWorldConfig::from_cvalue(&env.domain_payload)?;
        Some(Self::new(cfg))
    }

    pub fn witness_from_steps(&self, steps: Vec<CounterStep>) -> ActionStreamWitness<CounterStep> {
        ActionStreamWitness::new(ACTION_SCHEMA_HASH, steps)
    }
}

fn build_envelope(config: &CounterWorldConfig, registry: &PrimitiveRegistry) -> PacketEnvelope {
    let goal_manifest = GoalManifest {
        goal_id: "counter_eq_target".into(),
        primitive_refs: vec!["counter".into()],
        expression_hash: GOAL_SEMANTICS_HASH,
    };
    let score_manifest = ScoreManifest {
        score_id: "counter_value".into(),
        primitive_refs: vec!["counter".into()],
        objective_sense: ObjectiveSense::Maximize,
        expression_hash: SCORE_SEMANTICS_HASH,
        tie_break_policy: TieBreakPolicy::lex_min(),
    };
    let semantics_manifest = SemanticsManifest {
        state_schema_hash: STATE_SCHEMA_HASH,
        action_schema_hash: ACTION_SCHEMA_HASH,
        transition_semantics_hash: TRANSITION_SEMANTICS_HASH,
        legality_semantics_hash: LEGALITY_SEMANTICS_HASH,
        goal_semantics_hash: GOAL_SEMANTICS_HASH,
        score_semantics_hash: SCORE_SEMANTICS_HASH,
        replay_semantics_hash: REPLAY_SEMANTICS_HASH,
    };
    let bound_manifest = BoundManifest {
        horizon: Some(config.bound),
        ..Default::default()
    };
    PacketEnvelope {
        schema_version: "0.2.0".into(),
        domain: COUNTER_WORLD_DOMAIN.into(),
        instance_id: format!(
            "n{}_target{}_bound{}",
            config.n, config.target, config.bound
        ),
        source_manifest: SourceManifest::default(),
        semantics_manifest,
        primitive_manifest: registry.clone(),
        goal_manifest,
        score_manifest,
        bound_manifest,
        domain_payload: config.canonical_value(),
        canonicalization_policy: CanonicalizationPolicy::defaults(),
    }
}

impl ReplayablePacket for CounterWorld {
    type State = CounterWorldState;
    type Step = CounterStep;
    type Trace = ();

    fn packet_id(&self) -> PacketId {
        self.packet_id
    }
    fn semantics_id(&self) -> SemanticsId {
        self.semantics_id
    }
    fn primitive_registry(&self) -> &PrimitiveRegistry {
        &self.registry
    }
    fn initial_state(&self) -> Self::State {
        CounterWorldState {
            counter: 0,
            step: 0,
        }
    }
    fn bound(&self) -> Bound {
        self.bound.clone()
    }
    fn legal(&self, _state: &Self::State, _step: &Self::Step, _t: u64) -> bool {
        // CounterWorld has no illegal steps (counter clamps inside transition).
        true
    }
    fn transition(
        &self,
        state: &Self::State,
        step: &Self::Step,
        _t: u64,
    ) -> Result<Self::State, TransitionError> {
        let counter = match step {
            CounterStep::Inc => state.counter.saturating_add(1).min(self.config.n),
            CounterStep::Dec => state.counter.saturating_sub(1),
            CounterStep::Stay => state.counter,
        };
        Ok(CounterWorldState {
            counter,
            step: state.step + 1,
        })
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

// Suppress "unused" lints for diagnostic helpers that exist for the
// `domains/mapf-lorr/README.md` cross-reference but aren't called by the
// crate itself.
#[allow(dead_code)]
fn _state_id_helper(s: &CounterWorldState) -> StateId {
    StateId::from_canonical_bytes(&s.canonical_state_bytes().unwrap())
}

#[allow(dead_code)]
fn _action_id_helper(a: &CounterStep) -> ActionId {
    ActionId::from_canonical_bytes(&a.canonical_action_bytes().unwrap())
}

#[allow(dead_code)]
fn _state_hash_helper(bytes: &[u8]) -> Hash256 {
    hash_state(bytes)
}

#[allow(dead_code)]
fn _action_hash_helper(bytes: &[u8]) -> Hash256 {
    hash_action(bytes)
}
