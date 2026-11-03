//! Deterministic replay engine.
//!
//! Per `docs/implementation/phase1.md` §1G + §1H. Takes a
//! `ReplayablePacket` and a typed `ActionStreamWitness<Step>`, replays
//! step by step under exact packet semantics, evaluates goal and score in
//! the packet's primitive language, and produces a
//! `ReplayVerificationPayload`. The payload is the canonical-payload field
//! of a `ReceiptKind::ReplayVerification` `ReceiptEnvelope`.
//!
//! Important Phase 1 invariant (§1H):
//! `ReplayPASS` claims that the witness was *legal under the semantics*.
//! It does **not** claim that the goal evaluates to true. Goal truth is a
//! separate `TerminalGoalTrue` claim. Conflating the two would let a
//! "I won the game" claim pass even when the witness only reached a
//! legal-but-unwinning state.

use crate::canonical::{CValue, CanonicalEncode, CanonicalError};
use crate::hash::{
    hash_trace, ActionId, Hash256, PacketId, ReceiptId, SemanticsId, VerifierId, WitnessId,
};
use crate::receipt::{Check, Claim, ClaimType, ReceiptEnvelope, ReceiptKind, ReceiptStatus};
use crate::semantics::{EvalError, ScoreValue};

use super::codecs::{CanonicalAction, CanonicalState};
use super::packet::ReplayablePacket;
use super::witness::ActionStreamWitness;

const RECEIPT_VERSION: &str = "0.1.0";

// ---------------------------------------------------------------------------
// ReplayVerificationPayload + ReplayFailure
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReplayVerificationPayload {
    pub step_count: u64,
    pub initial_state_hash: Hash256,
    pub final_state_hash: Hash256,
    pub trace_hash: Hash256,
    /// Whether `packet.goal_expr` evaluates to `true` against the final
    /// state and trace. Independent of `ReplayPASS`.
    pub goal_value: bool,
    pub score_value: ScoreValue,
    /// Set iff the witness did not replay legally end-to-end. The engine
    /// stops at the first failure and reports its `t` index when applicable.
    pub first_failure: Option<ReplayFailure>,
}

impl ReplayVerificationPayload {
    pub fn replay_pass(&self) -> bool {
        self.first_failure.is_none()
    }
}

impl CanonicalEncode for ReplayVerificationPayload {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ReplayVerificationPayload".into(),
            fields: vec![
                (
                    "final_state_hash".into(),
                    self.final_state_hash.canonical_value(),
                ),
                (
                    "first_failure".into(),
                    self.first_failure
                        .as_ref()
                        .map(|f| f.canonical_value())
                        .unwrap_or(CValue::Null),
                ),
                ("goal_value".into(), CValue::Bool(self.goal_value)),
                (
                    "initial_state_hash".into(),
                    self.initial_state_hash.canonical_value(),
                ),
                ("score_value".into(), self.score_value.canonical_value()),
                ("step_count".into(), CValue::U64(self.step_count)),
                ("trace_hash".into(), self.trace_hash.canonical_value()),
            ],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReplayFailure {
    BoundExceeded {
        t: u64,
    },
    IllegalAction {
        t: u64,
    },
    TransitionError {
        t: u64,
        code: String,
    },
    GoalEvalError {
        code: String,
    },
    ScoreEvalError {
        code: String,
    },
    /// The witness's declared `action_schema_id` did not match the schema
    /// id of the actual `Step` instances in `witness.steps`. This is a
    /// type-level coherence check independent of any specific step.
    ActionSchemaMismatch {
        witness_schema: Hash256,
        step_schema: Hash256,
    },
}

impl CanonicalEncode for ReplayFailure {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::BoundExceeded { t } => CValue::Struct {
                type_name: "ReplayFailure".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("bound_exceeded".into())),
                    ("t".into(), CValue::U64(*t)),
                ],
            },
            Self::IllegalAction { t } => CValue::Struct {
                type_name: "ReplayFailure".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("illegal_action".into())),
                    ("t".into(), CValue::U64(*t)),
                ],
            },
            Self::TransitionError { t, code } => CValue::Struct {
                type_name: "ReplayFailure".into(),
                fields: vec![
                    ("code".into(), CValue::Text(code.clone())),
                    ("kind".into(), CValue::Text("transition_error".into())),
                    ("t".into(), CValue::U64(*t)),
                ],
            },
            Self::GoalEvalError { code } => CValue::Struct {
                type_name: "ReplayFailure".into(),
                fields: vec![
                    ("code".into(), CValue::Text(code.clone())),
                    ("kind".into(), CValue::Text("goal_eval_error".into())),
                ],
            },
            Self::ScoreEvalError { code } => CValue::Struct {
                type_name: "ReplayFailure".into(),
                fields: vec![
                    ("code".into(), CValue::Text(code.clone())),
                    ("kind".into(), CValue::Text("score_eval_error".into())),
                ],
            },
            Self::ActionSchemaMismatch {
                witness_schema,
                step_schema,
            } => CValue::Struct {
                type_name: "ReplayFailure".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("action_schema_mismatch".into())),
                    ("step_schema".into(), step_schema.canonical_value()),
                    ("witness_schema".into(), witness_schema.canonical_value()),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// ReplayEngine
// ---------------------------------------------------------------------------

#[derive(Debug, Default)]
pub struct ReplayEngine;

impl ReplayEngine {
    pub fn new() -> Self {
        Self
    }

    /// Replay `witness` against `packet`. Returns `Err(CanonicalError)`
    /// only on internal canonical-encoding failures (a domain bug). All
    /// domain failures are reported via `payload.first_failure`.
    pub fn replay<P>(
        &self,
        packet: &P,
        witness: &ActionStreamWitness<P::Step>,
    ) -> Result<ReplayVerificationPayload, CanonicalError>
    where
        P: ReplayablePacket,
    {
        let initial_state = packet.initial_state();
        let initial_state_id = initial_state.state_id()?;
        let initial_state_hash = *initial_state_id.as_hash();

        // Action schema cross-check: empty witness -> trivially OK.
        // Non-empty -> all steps must declare the same schema as the
        // witness header.
        if let Some(first) = witness.steps.first() {
            let step_schema = first.action_schema_id();
            if step_schema != witness.action_schema_id {
                return Ok(ReplayVerificationPayload {
                    step_count: 0,
                    initial_state_hash,
                    final_state_hash: initial_state_hash,
                    trace_hash: compute_trace_hash(&initial_state_hash, &[]),
                    goal_value: false,
                    score_value: ScoreValue::Scalar(0),
                    first_failure: Some(ReplayFailure::ActionSchemaMismatch {
                        witness_schema: witness.action_schema_id,
                        step_schema,
                    }),
                });
            }
        }

        let bound = packet.bound();
        if witness.steps.len() as u64 > bound.max_steps {
            return Ok(ReplayVerificationPayload {
                step_count: witness.steps.len() as u64,
                initial_state_hash,
                final_state_hash: initial_state_hash,
                trace_hash: compute_trace_hash(&initial_state_hash, &[]),
                goal_value: false,
                score_value: ScoreValue::Scalar(0),
                first_failure: Some(ReplayFailure::BoundExceeded { t: bound.max_steps }),
            });
        }

        let mut state = initial_state.clone();
        let mut trace = packet.empty_trace(&state);
        let mut step_hashes: Vec<Hash256> = Vec::with_capacity(witness.steps.len());

        for (i, step) in witness.steps.iter().enumerate() {
            let t = i as u64;

            if !packet.legal(&state, step, t) {
                return Ok(ReplayVerificationPayload {
                    step_count: i as u64,
                    initial_state_hash,
                    final_state_hash: *state.state_id()?.as_hash(),
                    trace_hash: compute_trace_hash(&initial_state_hash, &step_hashes),
                    goal_value: false,
                    score_value: ScoreValue::Scalar(0),
                    first_failure: Some(ReplayFailure::IllegalAction { t }),
                });
            }

            let next_state = match packet.transition(&state, step, t) {
                Ok(s) => s,
                Err(e) => {
                    return Ok(ReplayVerificationPayload {
                        step_count: i as u64,
                        initial_state_hash,
                        final_state_hash: *state.state_id()?.as_hash(),
                        trace_hash: compute_trace_hash(&initial_state_hash, &step_hashes),
                        goal_value: false,
                        score_value: ScoreValue::Scalar(0),
                        first_failure: Some(ReplayFailure::TransitionError { t, code: e.code }),
                    });
                }
            };

            let step_id: ActionId = step.action_id()?;
            step_hashes.push(*step_id.as_hash());
            trace = packet.append_trace(trace, step, &next_state);
            state = next_state;
        }

        let final_state_hash = *state.state_id()?.as_hash();
        let trace_hash = compute_trace_hash(&initial_state_hash, &step_hashes);

        let evaluator = packet.primitive_evaluator();

        let goal_value = match packet.goal_expr().eval(evaluator, &state, &trace) {
            Ok(b) => b,
            Err(e) => {
                return Ok(ReplayVerificationPayload {
                    step_count: witness.steps.len() as u64,
                    initial_state_hash,
                    final_state_hash,
                    trace_hash,
                    goal_value: false,
                    score_value: ScoreValue::Scalar(0),
                    first_failure: Some(ReplayFailure::GoalEvalError {
                        code: eval_error_code(&e),
                    }),
                });
            }
        };

        let score_value = match packet.score_expr().eval(evaluator, &state, &trace) {
            Ok(s) => s,
            Err(e) => {
                return Ok(ReplayVerificationPayload {
                    step_count: witness.steps.len() as u64,
                    initial_state_hash,
                    final_state_hash,
                    trace_hash,
                    goal_value,
                    score_value: ScoreValue::Scalar(0),
                    first_failure: Some(ReplayFailure::ScoreEvalError {
                        code: eval_error_code(&e),
                    }),
                });
            }
        };

        Ok(ReplayVerificationPayload {
            step_count: witness.steps.len() as u64,
            initial_state_hash,
            final_state_hash,
            trace_hash,
            goal_value,
            score_value,
            first_failure: None,
        })
    }
}

fn eval_error_code(e: &EvalError) -> String {
    match e {
        EvalError::UnknownPrimitive(_) => "unknown_primitive".into(),
        EvalError::KindMismatch { .. } => "kind_mismatch".into(),
        EvalError::InvalidArgument { .. } => "invalid_argument".into(),
        EvalError::StateOutOfRange { .. } => "state_out_of_range".into(),
        EvalError::IntOverflow => "int_overflow".into(),
        EvalError::Custom(s) => s.clone(),
    }
}

fn compute_trace_hash(initial: &Hash256, step_hashes: &[Hash256]) -> Hash256 {
    let mut bytes = Vec::with_capacity(32 + 32 * step_hashes.len());
    bytes.extend_from_slice(initial.as_bytes());
    for h in step_hashes {
        bytes.extend_from_slice(h.as_bytes());
    }
    hash_trace(&bytes)
}

// ---------------------------------------------------------------------------
// Receipt builder
// ---------------------------------------------------------------------------

/// Build a `ReceiptKind::ReplayVerification` envelope wrapping `payload`.
///
/// The envelope's `canonical_payload` is the canonical encoding of the
/// `ReplayVerificationPayload`. Status is `Pass` iff `replay_pass()`;
/// claims include `ReplayPass` (legal replay) and `TerminalGoalTrue`
/// (separate from replay legality, per §1H).
pub fn build_replay_receipt(
    packet_id: PacketId,
    semantics_id: SemanticsId,
    witness_id: WitnessId,
    verifier_id: VerifierId,
    payload: &ReplayVerificationPayload,
) -> Result<ReceiptEnvelope, CanonicalError> {
    let mut claims = Vec::new();
    let mut checks = Vec::new();

    let support = vec![
        *packet_id.as_hash(),
        *semantics_id.as_hash(),
        *witness_id.as_hash(),
    ];

    if payload.replay_pass() {
        claims.push(Claim {
            claim_type: ClaimType::ReplayPass,
            value: CValue::Bool(true),
            support: support.clone(),
        });
        // TerminalGoalTrue is *separate* from ReplayPass.
        claims.push(Claim {
            claim_type: ClaimType::Custom("terminal_goal_true".into()),
            value: CValue::Bool(payload.goal_value),
            support: support.clone(),
        });
    } else if let Some(failure) = &payload.first_failure {
        let name = match failure {
            ReplayFailure::BoundExceeded { .. } => "BoundExceeded",
            ReplayFailure::IllegalAction { .. } => "IllegalAction",
            ReplayFailure::TransitionError { .. } => "TransitionError",
            ReplayFailure::GoalEvalError { .. } => "GoalEvalError",
            ReplayFailure::ScoreEvalError { .. } => "ScoreEvalError",
            ReplayFailure::ActionSchemaMismatch { .. } => "ActionSchemaMismatch",
        };
        checks.push(Check {
            name: name.into(),
            status: ReceiptStatus::Fail,
            expected: None,
            observed: Some(failure.canonical_value()),
            evidence_hash: None,
        });
    }

    let status = if payload.replay_pass() {
        ReceiptStatus::Pass
    } else {
        ReceiptStatus::Fail
    };

    let envelope = ReceiptEnvelope {
        receipt_version: RECEIPT_VERSION.into(),
        receipt_kind: ReceiptKind::ReplayVerification,
        packet_id,
        semantics_id,
        substrate_id: None,
        witness_id: Some(witness_id),
        verifier_id,
        status,
        claims,
        checks,
        artifacts: Vec::new(),
        canonical_payload: payload.canonical_value(),
    };
    Ok(envelope)
}

/// Compute the `ReceiptId` of a built replay receipt envelope.
pub fn replay_receipt_id(envelope: &ReceiptEnvelope) -> Result<ReceiptId, CanonicalError> {
    let bytes = envelope.canonical_bytes()?;
    Ok(ReceiptId::from_canonical_bytes(&bytes))
}
