//! `ResidualProvider` trait + `AnswerSupport` / `ScoreBounds` /
//! `ChildResidual` value types.
//!
//! Per `docs/anchors/02_engg_anchor.md` §7 + §10.4
//! and `docs/implementation/phase3.md` §3, §4, §5.
//!
//! A `ResidualProvider` is the per-domain adapter that knows how to read
//! out `R_π`, `A(π)`, `L_π`, `U_π` from the packet's closure substrate.
//! For finite toy packets (CounterWorld) the provider may enumerate
//! reachable quotient states. For MAPF/LoRR (Phase 4+) the provider will
//! read residuals as resource/constraint subsets without explicit state
//! enumeration.
//!
//! The trait is intentionally minimal: it returns its own associated
//! `Residual` type, lets the universal classifier in `forcing::classify`
//! drive the algorithm, and is allowed to fail with `ResidualError` if
//! the substrate does not carry the needed evidence (which the
//! classifier maps to a `Verdict::IncompleteSubstrate` outcome — never to
//! a heuristic fallback).

use crate::canonical::CValue;
use crate::closure::ClosureSubstrate;
use crate::hash::{Hash256, PredicateId};
use crate::semantics::ScoreValue;

use super::errors::ResidualError;
use super::prefix::{BranchChoice, Prefix};

// ---------------------------------------------------------------------------
// AnswerSupport
// ---------------------------------------------------------------------------

/// The set of possible answer values across `R_π`.
///
/// Per `docs/implementation/phase3.md` §4. The classifier consumes this
/// to decide:
///
/// - `Empty` ⇒ `Verdict::Dead`
/// - `Bool { possible_true: true, possible_false: false }` (or its mirror)
///   ⇒ `Verdict::Fixed(CValue::Bool(_))`
/// - `FiniteValues { values: [v] }` ⇒ `Verdict::Fixed(v)`
/// - `ScoreInterval { lower == upper }` ⇒ `Verdict::Fixed` if score is
///   the answer (otherwise classifier consults `ScoreBounds`).
#[derive(Debug, Clone, PartialEq, Eq)]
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

// ---------------------------------------------------------------------------
// ScoreBounds
// ---------------------------------------------------------------------------

/// Certified lower / upper bounds on the score over `R_π`.
///
/// Per `docs/implementation/phase3.md` §5. Phase 3 forbids heuristic /
/// probabilistic / learned bounds — every bound must be either exact
/// (exhaustive enumeration over the toy's finite residual) or carry an
/// explicit certificate kind.
///
/// The `objective_sense` field records whether the score is being
/// maximized / minimized so the classifier can apply the right
/// dominance test in `Verdict::Forced` selection.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScoreBounds {
    pub lower: Option<ScoreValue>,
    pub upper: Option<ScoreValue>,
    pub objective_sense: ObjectiveSense,
    pub certificate_kind: BoundCertificateKind,
    pub exact: bool,
}

/// Local re-export of `crate::packet::ObjectiveSense` so callers don't
/// have to pull both modules. The semantics are identical.
pub type ObjectiveSense = crate::packet::ObjectiveSense;

/// What kind of evidence underwrites a `ScoreBounds`.
///
/// Per `docs/implementation/phase3.md` §5. `None` means the provider
/// declined to certify a bound; the classifier must not use a non-
/// certified bound for `Forced(b)` strict-dominance reasoning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoundCertificateKind {
    /// Lower / upper computed by exhaustive enumeration of `R_π` (toys).
    ExhaustiveFinite,
    /// Lower / upper derived from substrate-internal closure inferences
    /// (e.g. monotone score components).
    ClosureDerived,
    /// Lower / upper provided by a domain-specific certificate (e.g. an
    /// LP relaxation in Phase 4+).
    DomainCertificate,
    /// No certificate; the bound is informational only and must not be
    /// used by the classifier for `Forced(b)` dominance reasoning.
    None,
}

impl BoundCertificateKind {
    pub fn is_certified(self) -> bool {
        !matches!(self, Self::None)
    }
}

// ---------------------------------------------------------------------------
// ChildResidual
// ---------------------------------------------------------------------------

/// Residual + its identifying choice for one branch of the prefix tree.
///
/// Per `docs/implementation/phase3.md` §3.
#[derive(Debug, Clone)]
pub struct ChildResidual<R> {
    pub choice: BranchChoice,
    pub residual: R,
    pub residual_hash: Hash256,
}

// ---------------------------------------------------------------------------
// ResidualProvider
// ---------------------------------------------------------------------------

/// Per-domain adapter that exposes residuals, answer supports, and
/// certified bounds derived from the closure substrate.
///
/// Per `docs/anchors/02_engg_anchor.md` §10.4 and
/// `docs/implementation/phase3.md` §3. Implementors must:
///
/// - never fabricate a heuristic answer;
/// - return `ResidualError::IncompleteSubstrate` when the closure
///   substrate lacks the predicates / dependency edges / relation pairs
///   needed to answer;
/// - report which substrate predicates were touched so the classifier
///   can attach `ForcingEvidence` to its `ForcingOutput`.
pub trait ResidualProvider {
    /// Domain-specific residual representation. For toy enumerable
    /// providers this is typically a `Vec<State>`; for Phase 4 MAPF it
    /// will be a resource/constraint subset.
    type Residual;

    /// Compute the residual at the prefix root (`π = ∅`).
    fn root_residual(&self, substrate: &ClosureSubstrate) -> Result<Self::Residual, ResidualError>;

    /// Compute the residual after committing every choice in `prefix`.
    fn residual_for_prefix(
        &self,
        substrate: &ClosureSubstrate,
        prefix: &Prefix,
    ) -> Result<Self::Residual, ResidualError>;

    /// Enumerate child residuals reachable from the current `residual`
    /// by committing one more `BranchChoice`. Empty result ⇒ `Dead`
    /// at this prefix (the residual has no continuations).
    fn children(
        &self,
        substrate: &ClosureSubstrate,
        prefix: &Prefix,
        residual: &Self::Residual,
    ) -> Result<Vec<ChildResidual<Self::Residual>>, ResidualError>;

    /// Read the answer support `A(π)` for `residual`.
    fn answer_support(
        &self,
        substrate: &ClosureSubstrate,
        residual: &Self::Residual,
    ) -> Result<AnswerSupport, ResidualError>;

    /// Read the certified score bounds `(L_π, U_π)` for `residual`.
    fn score_bounds(
        &self,
        substrate: &ClosureSubstrate,
        residual: &Self::Residual,
    ) -> Result<ScoreBounds, ResidualError>;

    /// Content hash of the residual; used by the classifier to populate
    /// `ForcingOutput.residual_hash`.
    fn residual_hash(&self, residual: &Self::Residual) -> Hash256;

    /// Predicate ids the provider read from the substrate while
    /// answering the queries above. The classifier copies these into
    /// `ForcingEvidence.predicates_used`. Returning an empty list is
    /// allowed only when the provider is operating purely over the
    /// dependency graph or substrate hashes.
    fn predicates_used(&self) -> Vec<PredicateId> {
        Vec::new()
    }
}
