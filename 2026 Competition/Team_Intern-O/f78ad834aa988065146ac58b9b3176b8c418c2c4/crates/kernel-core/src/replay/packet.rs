//! `ReplayablePacket` trait and the `Bound` runtime view.
//!
//! Per `docs/implementation/phase1.md` §1E and the locked decisions for
//! `Bound`. The trait is the single per-domain authoring surface for
//! Phase 1: a domain implements it once, and the kernel's `ReplayEngine`
//! (§1G) takes any conforming packet and any `ActionStreamWitness<Step>`
//! and produces a deterministic `ReplayVerificationPayload`.
//!
//! The trait is intentionally narrow:
//!
//! - **No `actions(state)` enumeration.** Replay-mode kernels consume a
//!   witness; they do not generate candidates. Forcing per-state action
//!   enumeration on the trait would make MAPF/LoRR's joint-action shape
//!   impossible (per CLAUDE.md §3 phase-1 exit gate).
//! - **No solver hooks.** Closure algebra (Phase 2), local forcing
//!   (Phase 3), and optimization (Phase 4) sit *outside* the trait.

use crate::packet::BoundManifest;
use crate::semantics::{BoolExpr, PrimitiveEvaluator, PrimitiveRegistry, ScoreExpr};

use super::codecs::{CanonicalAction, CanonicalState};
use crate::hash::{PacketId, SemanticsId};

// ---------------------------------------------------------------------------
// Bound
// ---------------------------------------------------------------------------

/// Runtime bound view derived from a `BoundManifest`.
///
/// Per the Phase 1 locked decision: `max_steps` is the *number of
/// transitions* the witness may execute. A trace of states may have
/// `max_steps + 1` elements (initial state plus one per step). Zero is
/// a valid `max_steps`: the witness has zero steps and only the initial
/// state is evaluated.
///
/// `sources` records which `BoundManifest` fields contributed to the
/// effective `max_steps` (via `min`); `window_start` and `disclosure_limit`
/// are preserved as metadata for downstream adapters (Phase 4 MAPF/LoRR
/// needs explicit access to window framing and pool reveal limits, and
/// must not silently re-derive them from a single integer).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Bound {
    pub max_steps: u64,
    pub sources: Vec<BoundSource>,
    pub window_start: Option<u64>,
    pub disclosure_limit: Option<u64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoundSource {
    Horizon,
    MaxSteps,
    WindowLen,
    DisclosureLimit,
}

impl Bound {
    /// Treat all step-like manifest fields (`horizon`, `max_steps`,
    /// `window_len`, `disclosure_limit`) as conservative upper bounds and
    /// take the tightest one. `window_start` is metadata only.
    pub fn from_manifest(m: &BoundManifest) -> Self {
        let mut sources = Vec::new();
        let mut effective: Option<u64> = None;
        let mut consider = |value: Option<u64>, src: BoundSource| {
            if let Some(v) = value {
                sources.push(src);
                effective = Some(match effective {
                    Some(prev) => prev.min(v),
                    None => v,
                });
            }
        };
        consider(m.horizon, BoundSource::Horizon);
        consider(m.max_steps, BoundSource::MaxSteps);
        consider(m.window_len, BoundSource::WindowLen);
        consider(m.disclosure_limit, BoundSource::DisclosureLimit);

        Self {
            max_steps: effective.unwrap_or(u64::MAX),
            sources,
            window_start: m.window_start,
            disclosure_limit: m.disclosure_limit,
        }
    }
}

// ---------------------------------------------------------------------------
// TransitionError
// ---------------------------------------------------------------------------

/// Domain-supplied error for a `transition` call. Phase 1 stores `code` as
/// a stable string (no host paths, no random IDs) that the engine surfaces
/// in `ReplayFailure::TransitionError`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TransitionError {
    pub code: String,
    pub detail: String,
}

impl TransitionError {
    pub fn new(code: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            detail: detail.into(),
        }
    }
}

impl std::fmt::Display for TransitionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "transition error [{}]: {}", self.code, self.detail)
    }
}

impl std::error::Error for TransitionError {}

// ---------------------------------------------------------------------------
// ReplayablePacket
// ---------------------------------------------------------------------------

/// The single per-domain authoring surface for Phase 1.
///
/// Per `docs/implementation/phase1.md` §1E + CLAUDE.md §3 phase-1 exit gate:
/// **the trait does NOT include `actions(state)`**. Replay consumes a
/// witness; it does not generate candidates.
pub trait ReplayablePacket {
    type State: CanonicalState + Clone;
    type Step: CanonicalAction + Clone;
    type Trace;

    fn packet_id(&self) -> PacketId;
    fn semantics_id(&self) -> SemanticsId;
    fn primitive_registry(&self) -> &PrimitiveRegistry;

    fn initial_state(&self) -> Self::State;
    fn bound(&self) -> Bound;

    fn legal(&self, state: &Self::State, step: &Self::Step, t: u64) -> bool;
    fn transition(
        &self,
        state: &Self::State,
        step: &Self::Step,
        t: u64,
    ) -> Result<Self::State, TransitionError>;

    fn goal_expr(&self) -> &BoolExpr;
    fn score_expr(&self) -> &ScoreExpr;
    fn primitive_evaluator(
        &self,
    ) -> &dyn PrimitiveEvaluator<State = Self::State, Trace = Self::Trace>;

    fn empty_trace(&self, initial: &Self::State) -> Self::Trace;
    fn append_trace(
        &self,
        trace: Self::Trace,
        step: &Self::Step,
        next_state: &Self::State,
    ) -> Self::Trace;
}
