//! `LocalForcing` — universal classifier that decodes
//! `K_{Π,G}(π) ∈ {Dead, Fixed(v), Forced(b), Live}` from the closure
//! substrate.
//!
//! Per `docs/anchors/02_engg_anchor.md` §7 and
//! `docs/implementation/phase3.md` §6, §7, §9.
//!
//! The classifier is *universal*: it knows nothing about MAPF, ARC,
//! warehouses, robots, or tasks. It evaluates the verdict by reading
//! `R_π`, `A(π)`, and certified `(L_π, U_π)` through a generic
//! `ResidualProvider`. Per CLAUDE.md §4 + §8: we **decode** the
//! classification from the substrate; we never **search** for it.
//!
//! ## Algorithm (per phase3.md §9)
//!
//! 1. Validate that `prefix.packet_id` and `prefix.substrate_id` match
//!    the substrate's own ids; reject otherwise.
//! 2. Verify the substrate body hash; reject on tamper.
//! 3. Verify the prefix hash; reject on tamper.
//! 4. Compute `R_π` via the provider.
//! 5. Compute `A(π)`. If `Empty` ⇒ `Verdict::Dead`.
//! 6. Compute `(L_π, U_π)`.
//! 7. If `A(π)` is singleton ⇒ `Verdict::Fixed(value)`.
//! 8. Compute child residuals `R_{πb}`, their answer supports, and
//!    their certified bounds.
//! 9. If exactly one child has a non-empty residual ⇒ `Verdict::Forced`.
//! 10. Else if one child's certified `L_{πb}` strictly dominates every
//!     other child's certified `U_{πb'}` (under `objective_sense`) ⇒
//!     `Verdict::Forced`.
//! 11. Else ⇒ `Verdict::Live`.
//!
//! Equality of bounds never forces a branch (per phase3.md §6 + §18) —
//! the substrate must carry an explicit tie-break certificate to
//! convert equal bounds into a `Forced` verdict, and Phase 3 does not
//! ship that machinery.

use crate::canonical::{CValue, CanonicalEncode};
use crate::closure::ClosureSubstrate;
use crate::hash::Hash256;
use crate::semantics::ScoreValue;

use super::errors::{ForcingError, ResidualError};
use super::evidence::ForcingEvidence;
use super::prefix::{BranchChoice, Prefix};
use super::provider::{
    AnswerSupport, BoundCertificateKind, ChildResidual, ObjectiveSense, ResidualProvider,
    ScoreBounds,
};

// ---------------------------------------------------------------------------
// Verdict
// ---------------------------------------------------------------------------

/// The four classifications of `K_{Π,G}(π)` per `02_engg_anchor.md` §7,
/// plus `IncompleteSubstrate` (per `phase3.md` §6) for the case where
/// the provider must defer because the substrate lacks the necessary
/// evidence.
///
/// Names mirror the engg anchor wording verbatim:
///
/// | Anchor      | Variant                |
/// |-------------|------------------------|
/// | `dead`      | `Verdict::Dead`        |
/// | `fixed(v)`  | `Verdict::Fixed(v)`    |
/// | `forced(b)` | `Verdict::Forced(b)`   |
/// | `live`      | `Verdict::Live`        |
///
/// `Fixed`'s payload is a `CValue` so it carries any answer kind the
/// provider can express (Bool, Int, Enum, …) without a per-domain
/// payload type. `Forced`'s payload is the chosen `BranchChoice` so the
/// caller can commit it directly via `Prefix::extend`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Verdict {
    Dead,
    Fixed(CValue),
    Forced(BranchChoice),
    Live,
    /// The provider returned `ResidualError::IncompleteSubstrate` while
    /// answering one of the residual / answer-support / score-bound
    /// queries — the substrate does not carry the predicate or relation
    /// the provider needs. Per phase3.md §3 + §8 this is *not* a
    /// `Live` verdict; it is a deferred verdict that the caller must
    /// resolve by strengthening `Σ_Π` (not by adding a heuristic).
    IncompleteSubstrate(String),
}

impl Verdict {
    pub fn kind_str(&self) -> &'static str {
        match self {
            Self::Dead => "dead",
            Self::Fixed(_) => "fixed",
            Self::Forced(_) => "forced",
            Self::Live => "live",
            Self::IncompleteSubstrate(_) => "incomplete_substrate",
        }
    }

    pub fn is_dead(&self) -> bool {
        matches!(self, Self::Dead)
    }

    pub fn is_fixed(&self) -> bool {
        matches!(self, Self::Fixed(_))
    }

    pub fn is_forced(&self) -> bool {
        matches!(self, Self::Forced(_))
    }

    pub fn is_live(&self) -> bool {
        matches!(self, Self::Live)
    }
}

impl CanonicalEncode for Verdict {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Dead => CValue::Struct {
                type_name: "Verdict".into(),
                fields: vec![("kind".into(), CValue::Text("dead".into()))],
            },
            Self::Fixed(v) => CValue::Struct {
                type_name: "Verdict".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("fixed".into())),
                    ("value".into(), v.clone()),
                ],
            },
            Self::Forced(c) => CValue::Struct {
                type_name: "Verdict".into(),
                fields: vec![
                    ("choice".into(), c.canonical_value()),
                    ("kind".into(), CValue::Text("forced".into())),
                ],
            },
            Self::Live => CValue::Struct {
                type_name: "Verdict".into(),
                fields: vec![("kind".into(), CValue::Text("live".into()))],
            },
            Self::IncompleteSubstrate(detail) => CValue::Struct {
                type_name: "Verdict".into(),
                fields: vec![
                    ("detail".into(), CValue::Text(detail.clone())),
                    ("kind".into(), CValue::Text("incomplete_substrate".into())),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// ChildSummary
// ---------------------------------------------------------------------------

/// Per-child diagnostic data produced during classification.
///
/// Per `docs/implementation/phase3.md` §7. Used by the classifier when
/// considering `Forced(b)`, and surfaced on `ForcingOutput` so a verifier
/// can re-derive the `Forced` decision deterministically.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChildSummary {
    pub choice: BranchChoice,
    pub residual_hash: Hash256,
    pub answer_support: AnswerSupport,
    pub score_bounds: ScoreBounds,
    pub residual_empty: bool,
}

impl CanonicalEncode for ChildSummary {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ChildSummary".into(),
            fields: vec![
                (
                    "answer_support".into(),
                    encode_answer_support(&self.answer_support),
                ),
                ("choice".into(), self.choice.canonical_value()),
                ("residual_empty".into(), CValue::Bool(self.residual_empty)),
                ("residual_hash".into(), self.residual_hash.canonical_value()),
                (
                    "score_bounds".into(),
                    encode_score_bounds(&self.score_bounds),
                ),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// ForcingOutput
// ---------------------------------------------------------------------------

/// Output of `LocalForcing::classify` — the verdict plus everything a
/// verifier needs to re-derive it.
///
/// Per `docs/anchors/02_engg_anchor.md` §7 and
/// `docs/implementation/phase3.md` §7 + §10.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForcingOutput {
    pub prefix_hash: Hash256,
    pub residual_hash: Hash256,
    pub verdict: Verdict,
    pub answer_support: AnswerSupport,
    pub score_bounds: ScoreBounds,
    pub child_summaries: Vec<ChildSummary>,
    pub evidence: ForcingEvidence,
}

impl CanonicalEncode for ForcingOutput {
    fn canonical_value(&self) -> CValue {
        let mut summaries: Vec<&ChildSummary> = self.child_summaries.iter().collect();
        // Sort by canonical bytes (lexicographic) so the canonical
        // encoding of `child_summaries` is independent of the order in
        // which the provider returned children.
        summaries.sort_by_cached_key(|s| {
            crate::canonical::encode_cvalue(&s.choice.canonical_value())
                .expect("BranchChoice always canonically encodable")
        });
        let summaries_v: Vec<CValue> = summaries.iter().map(|s| s.canonical_value()).collect();
        CValue::Struct {
            type_name: "ForcingOutput".into(),
            fields: vec![
                (
                    "answer_support".into(),
                    encode_answer_support(&self.answer_support),
                ),
                ("child_summaries".into(), CValue::List(summaries_v)),
                ("evidence".into(), self.evidence.canonical_value()),
                ("prefix_hash".into(), self.prefix_hash.canonical_value()),
                ("residual_hash".into(), self.residual_hash.canonical_value()),
                (
                    "score_bounds".into(),
                    encode_score_bounds(&self.score_bounds),
                ),
                ("verdict".into(), self.verdict.canonical_value()),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// LocalForcing
// ---------------------------------------------------------------------------

/// Universal classifier for `K_{Π,G}(π)`.
///
/// Per `docs/anchors/02_engg_anchor.md` §7. The struct is unit-shaped
/// today; it exists to give the API a stable handle
/// (`LocalForcing::new` + `classify`) so future commits can attach
/// configuration knobs (e.g., a maximum child enumeration count)
/// without breaking call sites.
#[derive(Debug, Default, Clone, Copy)]
pub struct LocalForcing;

impl LocalForcing {
    pub fn new() -> Self {
        Self
    }

    /// Decode `K_{Π,G}(π)` for `prefix` against `substrate`, using
    /// `provider` for the per-domain residual reads.
    ///
    /// Per `docs/anchors/02_engg_anchor.md` §7,
    /// `docs/implementation/phase3.md` §9, and
    /// `docs/lorr/05_audit_register.md` A1.
    pub fn classify<P: ResidualProvider>(
        &self,
        substrate: &ClosureSubstrate,
        provider: &P,
        prefix: &Prefix,
    ) -> Result<ForcingOutput, ForcingError> {
        // Step 1 + 2 + 3 — preconditions.
        if prefix.packet_id != substrate.packet_id {
            return Err(ForcingError::PacketIdMismatch {
                prefix: prefix.packet_id,
                substrate: substrate.packet_id,
            });
        }
        if prefix.substrate_id != substrate.substrate_hash {
            return Err(ForcingError::SubstrateIdMismatch {
                prefix: prefix.substrate_id,
                substrate: substrate.substrate_hash,
            });
        }
        if !substrate.verify_substrate_hash() {
            return Err(ForcingError::SubstrateBodyTampered);
        }
        // Prefix tamper check: re-derives prefix_hash from body and
        // compares. We do not raise an error here (a malformed prefix
        // is the caller's bug) but skipping the check would let a
        // tampered prefix produce a valid-looking ForcingOutput. We
        // surface the failure as `IncompleteSubstrate` to keep all
        // verdict paths flowing through the same return shape.
        if !prefix.verify_prefix_hash() {
            return Ok(self.early_verdict(
                substrate,
                prefix,
                Hash256::new([0u8; 32]),
                Verdict::IncompleteSubstrate("prefix hash does not re-derive".into()),
            ));
        }

        // Build evidence with substrate identity already pinned.
        let info_view_hash = substrate.finite_info_view.as_ref().map(|v| {
            use crate::hash::sha256;
            let bytes = crate::canonical::encode_cvalue(&v.canonical_value())
                .expect("FiniteInfoMatrixView encodes");
            Hash256::new(sha256(&bytes))
        });
        let mut evidence = ForcingEvidence::new(substrate.substrate_hash, info_view_hash);
        for pid in provider.predicates_used() {
            evidence.cite_predicate(pid);
        }

        // Step 4 — residual.
        let residual = match provider.residual_for_prefix(substrate, prefix) {
            Ok(r) => r,
            Err(ResidualError::IncompleteSubstrate { detail }) => {
                return Ok(self.early_verdict(
                    substrate,
                    prefix,
                    Hash256::new([0u8; 32]),
                    Verdict::IncompleteSubstrate(detail),
                ));
            }
            Err(e) => return Err(ForcingError::Residual(e)),
        };
        let residual_hash = provider.residual_hash(&residual);

        // Step 5 — answer support.
        let answer_support = match provider.answer_support(substrate, &residual) {
            Ok(a) => a,
            Err(ResidualError::IncompleteSubstrate { detail }) => {
                return Ok(self.early_verdict(
                    substrate,
                    prefix,
                    residual_hash,
                    Verdict::IncompleteSubstrate(detail),
                ));
            }
            Err(e) => return Err(ForcingError::Residual(e)),
        };

        if matches!(answer_support, AnswerSupport::Empty) {
            return Ok(ForcingOutput {
                prefix_hash: prefix.prefix_hash,
                residual_hash,
                verdict: Verdict::Dead,
                answer_support,
                score_bounds: empty_bounds(default_objective_sense()),
                child_summaries: Vec::new(),
                evidence,
            });
        }

        // Step 6 — score bounds.
        let score_bounds = match provider.score_bounds(substrate, &residual) {
            Ok(b) => b,
            Err(ResidualError::IncompleteSubstrate { detail }) => {
                return Ok(self.early_verdict(
                    substrate,
                    prefix,
                    residual_hash,
                    Verdict::IncompleteSubstrate(detail),
                ));
            }
            Err(e) => return Err(ForcingError::Residual(e)),
        };

        // Step 7 — Fixed if singleton answer support.
        if let Some(value) = singleton_answer(&answer_support) {
            return Ok(ForcingOutput {
                prefix_hash: prefix.prefix_hash,
                residual_hash,
                verdict: Verdict::Fixed(value),
                answer_support,
                score_bounds,
                child_summaries: Vec::new(),
                evidence,
            });
        }

        // Step 8 — child residuals + per-child answer / bounds.
        let raw_children = match provider.children(substrate, prefix, &residual) {
            Ok(cs) => cs,
            Err(ResidualError::IncompleteSubstrate { detail }) => {
                return Ok(self.early_verdict(
                    substrate,
                    prefix,
                    residual_hash,
                    Verdict::IncompleteSubstrate(detail),
                ));
            }
            Err(e) => return Err(ForcingError::Residual(e)),
        };

        let mut child_summaries: Vec<ChildSummary> = Vec::with_capacity(raw_children.len());
        for ChildResidual {
            choice,
            residual: child_residual,
            residual_hash: child_residual_hash,
        } in raw_children
        {
            let child_answer = match provider.answer_support(substrate, &child_residual) {
                Ok(a) => a,
                Err(ResidualError::IncompleteSubstrate { detail }) => {
                    return Ok(self.early_verdict(
                        substrate,
                        prefix,
                        residual_hash,
                        Verdict::IncompleteSubstrate(detail),
                    ));
                }
                Err(e) => return Err(ForcingError::Residual(e)),
            };
            let child_bounds = match provider.score_bounds(substrate, &child_residual) {
                Ok(b) => b,
                Err(ResidualError::IncompleteSubstrate { detail }) => {
                    return Ok(self.early_verdict(
                        substrate,
                        prefix,
                        residual_hash,
                        Verdict::IncompleteSubstrate(detail),
                    ));
                }
                Err(e) => return Err(ForcingError::Residual(e)),
            };
            let residual_empty = matches!(child_answer, AnswerSupport::Empty);
            child_summaries.push(ChildSummary {
                choice,
                residual_hash: child_residual_hash,
                answer_support: child_answer,
                score_bounds: child_bounds,
                residual_empty,
            });
        }

        // No surviving children at all ⇒ the prefix is dead by
        // child-enumeration as well as by `R_π`. We've already returned
        // Dead above when `A(π) = ∅`; here the parent residual was
        // non-empty but no continuation exists ⇒ also Dead.
        if child_summaries.is_empty() {
            return Ok(ForcingOutput {
                prefix_hash: prefix.prefix_hash,
                residual_hash,
                verdict: Verdict::Dead,
                answer_support,
                score_bounds,
                child_summaries,
                evidence,
            });
        }

        // Step 9 — exactly one non-dead child ⇒ Forced(child).
        let live_children: Vec<&ChildSummary> = child_summaries
            .iter()
            .filter(|c| !c.residual_empty)
            .collect();
        if live_children.len() == 1 {
            let chosen = live_children[0].choice.clone();
            return Ok(ForcingOutput {
                prefix_hash: prefix.prefix_hash,
                residual_hash,
                verdict: Verdict::Forced(chosen),
                answer_support,
                score_bounds,
                child_summaries,
                evidence,
            });
        }

        // Step 10 — strict dominance under certified bounds.
        if let Some(forced_choice) = strict_dominance_winner(&child_summaries) {
            return Ok(ForcingOutput {
                prefix_hash: prefix.prefix_hash,
                residual_hash,
                verdict: Verdict::Forced(forced_choice),
                answer_support,
                score_bounds,
                child_summaries,
                evidence,
            });
        }

        // Step 11 — Live (multiple branches remain feasible and no
        // dominance certificate applies). Per phase3.md §6 + §18,
        // equality of bounds never forces a branch.
        Ok(ForcingOutput {
            prefix_hash: prefix.prefix_hash,
            residual_hash,
            verdict: Verdict::Live,
            answer_support,
            score_bounds,
            child_summaries,
            evidence,
        })
    }

    /// Build a deferred-verdict ForcingOutput when an early stage of the
    /// pipeline cannot proceed. Used by the `IncompleteSubstrate` /
    /// tamper-detected paths so callers always receive a well-formed
    /// `ForcingOutput`.
    fn early_verdict(
        &self,
        substrate: &ClosureSubstrate,
        prefix: &Prefix,
        residual_hash: Hash256,
        verdict: Verdict,
    ) -> ForcingOutput {
        let info_view_hash = substrate.finite_info_view.as_ref().map(|v| {
            use crate::hash::sha256;
            let bytes = crate::canonical::encode_cvalue(&v.canonical_value())
                .expect("FiniteInfoMatrixView encodes");
            Hash256::new(sha256(&bytes))
        });
        let evidence = ForcingEvidence::new(substrate.substrate_hash, info_view_hash);
        ForcingOutput {
            prefix_hash: prefix.prefix_hash,
            residual_hash,
            verdict,
            answer_support: AnswerSupport::Empty,
            score_bounds: empty_bounds(default_objective_sense()),
            child_summaries: Vec::new(),
            evidence,
        }
    }
}

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

fn default_objective_sense() -> ObjectiveSense {
    ObjectiveSense::Maximize
}

fn empty_bounds(sense: ObjectiveSense) -> ScoreBounds {
    ScoreBounds {
        lower: None,
        upper: None,
        objective_sense: sense,
        certificate_kind: BoundCertificateKind::None,
        exact: false,
    }
}

/// Extract the singleton answer value from `support`, or `None` if it is
/// not a singleton.
///
/// Per `docs/implementation/phase3.md` §4. `ScoreInterval { l == u }`
/// counts as a singleton when the score is the answer.
fn singleton_answer(support: &AnswerSupport) -> Option<CValue> {
    match support {
        AnswerSupport::Empty => None,
        AnswerSupport::Bool {
            possible_false,
            possible_true,
        } => match (possible_false, possible_true) {
            (true, false) => Some(CValue::Bool(false)),
            (false, true) => Some(CValue::Bool(true)),
            _ => None,
        },
        AnswerSupport::FiniteValues { values } => {
            if values.len() == 1 {
                Some(values[0].clone())
            } else {
                None
            }
        }
        AnswerSupport::ScoreInterval { lower, upper } => {
            if lower == upper {
                Some(score_value_to_cvalue(lower))
            } else {
                None
            }
        }
    }
}

fn score_value_to_cvalue(s: &ScoreValue) -> CValue {
    s.canonical_value()
}

/// Choose the unique child whose certified `lower` strictly dominates
/// every other child's certified `upper`, or `None` if no such child
/// exists.
///
/// Per `docs/anchors/02_engg_anchor.md` §7 (the `forced(b)` rule) and
/// `docs/implementation/phase3.md` §6. Equality never forces — see the
/// `not_forced_on_equal_bounds_*` test in the acceptance gate.
///
/// The dominance test uses `objective_sense`. For `Maximize` we need
/// `L_b > U_{b'}` for every other `b'`. For `Minimize` we need
/// `U_b < L_{b'}`. Lexicographic senses are deferred — they fall
/// through to `Live` until a Phase 4 lex-aware certificate is added.
fn strict_dominance_winner(children: &[ChildSummary]) -> Option<BranchChoice> {
    // Only consider non-dead children.
    let live: Vec<&ChildSummary> = children.iter().filter(|c| !c.residual_empty).collect();
    if live.len() < 2 {
        // 1-live case is already handled before this is called; 0-live
        // returns Dead. Defensive.
        return live.first().map(|c| c.choice.clone());
    }

    // Every certified-bound test requires every child to carry a
    // certified bound; mixing certified + uncertified bounds is unsafe.
    if !live
        .iter()
        .all(|c| c.score_bounds.certificate_kind.is_certified())
    {
        return None;
    }

    let sense = live[0].score_bounds.objective_sense;
    if !matches!(sense, ObjectiveSense::Maximize | ObjectiveSense::Minimize) {
        // Lex senses: defer to Live (§7 forbids tie-breaks without an
        // explicit certificate).
        return None;
    }

    for (i, candidate) in live.iter().enumerate() {
        let dominates = live.iter().enumerate().all(|(j, other)| {
            if i == j {
                return true;
            }
            match sense {
                ObjectiveSense::Maximize => {
                    match (&candidate.score_bounds.lower, &other.score_bounds.upper) {
                        (Some(l), Some(u)) => score_strictly_greater(l, u),
                        _ => false,
                    }
                }
                ObjectiveSense::Minimize => {
                    match (&candidate.score_bounds.upper, &other.score_bounds.lower) {
                        (Some(u), Some(l)) => score_strictly_greater(l, u),
                        _ => false,
                    }
                }
                _ => false,
            }
        });
        if dominates {
            return Some(candidate.choice.clone());
        }
    }
    None
}

/// `a > b` for `ScoreValue` in scalar form. Lex shapes are not yet
/// supported by Phase 3's strict-dominance test (returns false).
fn score_strictly_greater(a: &ScoreValue, b: &ScoreValue) -> bool {
    match (a, b) {
        (ScoreValue::Scalar(x), ScoreValue::Scalar(y)) => x > y,
        _ => false,
    }
}

// ---------------------------------------------------------------------------
// Internal canonical-encoding helpers shared by ForcingOutput / ChildSummary.
// ---------------------------------------------------------------------------

fn encode_answer_support(s: &AnswerSupport) -> CValue {
    match s {
        AnswerSupport::Empty => CValue::Struct {
            type_name: "AnswerSupport".into(),
            fields: vec![("kind".into(), CValue::Text("empty".into()))],
        },
        AnswerSupport::Bool {
            possible_false,
            possible_true,
        } => CValue::Struct {
            type_name: "AnswerSupport".into(),
            fields: vec![
                ("kind".into(), CValue::Text("bool".into())),
                ("possible_false".into(), CValue::Bool(*possible_false)),
                ("possible_true".into(), CValue::Bool(*possible_true)),
            ],
        },
        AnswerSupport::FiniteValues { values } => CValue::Struct {
            type_name: "AnswerSupport".into(),
            fields: vec![
                ("kind".into(), CValue::Text("finite_values".into())),
                ("values".into(), CValue::List(values.clone())),
            ],
        },
        AnswerSupport::ScoreInterval { lower, upper } => CValue::Struct {
            type_name: "AnswerSupport".into(),
            fields: vec![
                ("kind".into(), CValue::Text("score_interval".into())),
                ("lower".into(), lower.canonical_value()),
                ("upper".into(), upper.canonical_value()),
            ],
        },
    }
}

fn encode_score_bounds(b: &ScoreBounds) -> CValue {
    CValue::Struct {
        type_name: "ScoreBounds".into(),
        fields: vec![
            (
                "certificate_kind".into(),
                CValue::Text(
                    match b.certificate_kind {
                        BoundCertificateKind::ExhaustiveFinite => "exhaustive_finite",
                        BoundCertificateKind::ClosureDerived => "closure_derived",
                        BoundCertificateKind::DomainCertificate => "domain_certificate",
                        BoundCertificateKind::None => "none",
                    }
                    .into(),
                ),
            ),
            ("exact".into(), CValue::Bool(b.exact)),
            (
                "lower".into(),
                match &b.lower {
                    Some(v) => v.canonical_value(),
                    None => CValue::Null,
                },
            ),
            (
                "objective_sense".into(),
                CValue::Text(b.objective_sense.as_str().into()),
            ),
            (
                "upper".into(),
                match &b.upper {
                    Some(v) => v.canonical_value(),
                    None => CValue::Null,
                },
            ),
        ],
    }
}

// ---------------------------------------------------------------------------
// Tests — pure helpers
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn singleton_bool_true() {
        let s = AnswerSupport::Bool {
            possible_false: false,
            possible_true: true,
        };
        assert_eq!(singleton_answer(&s), Some(CValue::Bool(true)));
    }

    #[test]
    fn singleton_bool_false() {
        let s = AnswerSupport::Bool {
            possible_false: true,
            possible_true: false,
        };
        assert_eq!(singleton_answer(&s), Some(CValue::Bool(false)));
    }

    #[test]
    fn bool_with_both_possible_is_not_singleton() {
        let s = AnswerSupport::Bool {
            possible_false: true,
            possible_true: true,
        };
        assert_eq!(singleton_answer(&s), None);
    }

    #[test]
    fn singleton_finite_values_one() {
        let s = AnswerSupport::FiniteValues {
            values: vec![CValue::I64(7)],
        };
        assert_eq!(singleton_answer(&s), Some(CValue::I64(7)));
    }

    #[test]
    fn singleton_score_interval_collapsed() {
        let s = AnswerSupport::ScoreInterval {
            lower: ScoreValue::Scalar(3),
            upper: ScoreValue::Scalar(3),
        };
        assert_eq!(
            singleton_answer(&s),
            Some(ScoreValue::Scalar(3).canonical_value())
        );
    }

    #[test]
    fn empty_answer_has_no_singleton() {
        assert_eq!(singleton_answer(&AnswerSupport::Empty), None);
    }

    fn cs(
        choice: BranchChoice,
        l: Option<i64>,
        u: Option<i64>,
        cert: BoundCertificateKind,
    ) -> ChildSummary {
        ChildSummary {
            choice,
            residual_hash: Hash256::new([0u8; 32]),
            answer_support: AnswerSupport::Bool {
                possible_false: false,
                possible_true: true,
            },
            score_bounds: ScoreBounds {
                lower: l.map(ScoreValue::Scalar),
                upper: u.map(ScoreValue::Scalar),
                objective_sense: ObjectiveSense::Maximize,
                certificate_kind: cert,
                exact: matches!(cert, BoundCertificateKind::ExhaustiveFinite),
            },
            residual_empty: false,
        }
    }

    #[test]
    fn strict_dominance_picks_clear_winner() {
        // Maximize. Child A: L=10, U=10. Child B: L=0, U=5. A strictly
        // dominates B (10 > 5).
        let kids = vec![
            cs(
                BranchChoice::Symbol("A".into()),
                Some(10),
                Some(10),
                BoundCertificateKind::ExhaustiveFinite,
            ),
            cs(
                BranchChoice::Symbol("B".into()),
                Some(0),
                Some(5),
                BoundCertificateKind::ExhaustiveFinite,
            ),
        ];
        let winner = strict_dominance_winner(&kids).unwrap();
        assert_eq!(winner, BranchChoice::Symbol("A".into()));
    }

    #[test]
    fn equal_bounds_do_not_force() {
        // Per phase3.md §18: equality must NOT force.
        let kids = vec![
            cs(
                BranchChoice::Symbol("A".into()),
                Some(5),
                Some(5),
                BoundCertificateKind::ExhaustiveFinite,
            ),
            cs(
                BranchChoice::Symbol("B".into()),
                Some(5),
                Some(5),
                BoundCertificateKind::ExhaustiveFinite,
            ),
        ];
        assert!(strict_dominance_winner(&kids).is_none());
    }

    #[test]
    fn uncertified_bound_blocks_dominance() {
        let kids = vec![
            cs(
                BranchChoice::Symbol("A".into()),
                Some(10),
                Some(10),
                BoundCertificateKind::None,
            ),
            cs(
                BranchChoice::Symbol("B".into()),
                Some(0),
                Some(5),
                BoundCertificateKind::ExhaustiveFinite,
            ),
        ];
        // A is the obvious winner numerically, but its bound carries no
        // certificate, so we refuse to force.
        assert!(strict_dominance_winner(&kids).is_none());
    }

    #[test]
    fn lex_sense_defers_to_live() {
        let mut kids = vec![
            cs(
                BranchChoice::Symbol("A".into()),
                Some(10),
                Some(10),
                BoundCertificateKind::ExhaustiveFinite,
            ),
            cs(
                BranchChoice::Symbol("B".into()),
                Some(0),
                Some(5),
                BoundCertificateKind::ExhaustiveFinite,
            ),
        ];
        for k in &mut kids {
            k.score_bounds.objective_sense = ObjectiveSense::LexicographicMaximize;
        }
        assert!(strict_dominance_winner(&kids).is_none());
    }
}
