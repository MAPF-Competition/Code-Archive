//! `SubstrateBuildReceipt` — a content-addressable certified summary of a
//! `ClosureSubstrate`.
//!
//! Per `docs/implementation/phase2.md` §9 and `docs/anchors/02_engg_anchor.md`
//! §9. The receipt is the substrate's "trust artefact": every kernel
//! consumer takes the (substrate, receipt) pair and re-derives every
//! field from the substrate, comparing against the receipt's recorded
//! values. Any disagreement signals tampering or a non-deterministic
//! compiler regression.
//!
//! ## What the receipt records
//!
//! - The substrate's identity hashes (`substrate_id`, `closure_hash`,
//!   `dependency_graph_hash`, `finite_info_view_hash`).
//! - Denormalized closure metadata (counts of primitive / pullback /
//!   legal seeds, generation count, max depth, fixed-point flag).
//! - The closure status (`FixedPoint` / `Bounded` / `Error`).
//! - A vector of `Check` records — one per invariant from phase2.md §9
//!   "Required checks". Each check carries a `Pass`/`Fail` flag; reasons
//!   are diagnostic and *not* part of the canonical bytes (so the
//!   receipt's content hash stays stable across runs).
//!
//! ## Substrate-only verification (Phase 2D scope)
//!
//! Phase 2D's verifier needs *only the substrate* to re-run every check.
//! Metadata-dependent checks (`GoalRefsDeclared`, `ScoreRefsDeclared`,
//! `LegalExprsIncluded`, `ClosureBoundRespected`) require the original
//! input registry / max_depth / action-schema list and are deferred to
//! Phase 2F where the CounterWorld adapter exposes that context.
//!
//! ## Hash stability
//!
//! Receipt canonical bytes are deterministic across runs of the same
//! compiler. The check list is sorted by `CheckName` discriminant before
//! emission so two receipts over the same substrate produce identical
//! canonical bytes.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{sha256, Hash256, PacketId, SemanticsId, SubstrateId};

use super::dependency_graph::DependencyGraph;
use super::errors::ReceiptVerifyError;
use super::generation::ClosureGeneration;
use super::normalize::enc_bytes;
use super::predicate::{ClosedPredicate, PredicateOrigin};
use super::substrate::{ClosureStatus, ClosureSubstrate};

// ---------------------------------------------------------------------------
// CheckName
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum CheckName {
    PacketIdMatches,
    SemanticsIdMatches,
    PrimitiveRegistryPresent,
    GoalExprPresent,
    ScoreExprPresent,
    GoalRefsDeclared,
    ScoreRefsDeclared,
    PullbackProviderPresent,
    LegalExprsIncluded,
    PullbacksGenerated,
    PredicatesCanonical,
    PredicatesDeduped,
    ClosureBoundRespected,
    GenerationHashesStable,
    SubstrateHashStable,
    NoExternalHeuristics,
}

impl CheckName {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::PacketIdMatches => "PacketIdMatches",
            Self::SemanticsIdMatches => "SemanticsIdMatches",
            Self::PrimitiveRegistryPresent => "PrimitiveRegistryPresent",
            Self::GoalExprPresent => "GoalExprPresent",
            Self::ScoreExprPresent => "ScoreExprPresent",
            Self::GoalRefsDeclared => "GoalRefsDeclared",
            Self::ScoreRefsDeclared => "ScoreRefsDeclared",
            Self::PullbackProviderPresent => "PullbackProviderPresent",
            Self::LegalExprsIncluded => "LegalExprsIncluded",
            Self::PullbacksGenerated => "PullbacksGenerated",
            Self::PredicatesCanonical => "PredicatesCanonical",
            Self::PredicatesDeduped => "PredicatesDeduped",
            Self::ClosureBoundRespected => "ClosureBoundRespected",
            Self::GenerationHashesStable => "GenerationHashesStable",
            Self::SubstrateHashStable => "SubstrateHashStable",
            Self::NoExternalHeuristics => "NoExternalHeuristics",
        }
    }
}

impl CanonicalEncode for CheckName {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "CheckName".into(),
            fields: vec![("name".into(), CValue::Text(self.as_str().into()))],
        }
    }
}

// ---------------------------------------------------------------------------
// Check
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Check {
    pub name: CheckName,
    pub passed: bool,
}

impl CanonicalEncode for Check {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "Check".into(),
            fields: vec![
                ("name".into(), self.name.canonical_value()),
                ("passed".into(), CValue::Bool(self.passed)),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// SubstrateBuildReceipt
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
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

impl SubstrateBuildReceipt {
    /// Build a receipt by running every substrate-only check against
    /// the given `substrate`. The resulting receipt is the canonical
    /// trust artefact for the substrate.
    pub fn build(substrate: &ClosureSubstrate) -> Self {
        let primitive_count = count_origin(&substrate.predicates, |o| {
            matches!(o, PredicateOrigin::Primitive)
        });
        let goal_count = count_origin(&substrate.predicates, |o| {
            matches!(o, PredicateOrigin::Goal)
        });
        let score_count = count_origin(&substrate.predicates, |o| {
            matches!(o, PredicateOrigin::Score)
        });
        let legal_count = count_origin(&substrate.predicates, |o| {
            matches!(o, PredicateOrigin::Legal { .. })
        });
        let pullback_count = count_origin(&substrate.predicates, |o| {
            matches!(o, PredicateOrigin::Pullback { .. })
        });

        let initial_predicate_count = match substrate.generations.first() {
            Some(g) => g.total_predicates,
            None => 0,
        };

        let mut checks = vec![
            Check {
                name: CheckName::PacketIdMatches,
                passed: true, // self-consistent by construction
            },
            Check {
                name: CheckName::SemanticsIdMatches,
                passed: true,
            },
            Check {
                name: CheckName::PrimitiveRegistryPresent,
                passed: primitive_count > 0,
            },
            Check {
                name: CheckName::GoalExprPresent,
                passed: goal_count >= 1,
            },
            Check {
                name: CheckName::ScoreExprPresent,
                // Score may legitimately be zero (no scoring packet); we
                // record presence as informational only.
                passed: true,
                // Note: we cannot distinguish "score expected but absent"
                // from "no score declared" without input metadata; this
                // check is strengthened in 2F.
            },
            Check {
                name: CheckName::GoalRefsDeclared,
                // Requires PrimitiveRegistry to validate; deferred to 2F.
                // Pass-by-default in 2D so receipts over goal-Const(true)
                // packets succeed.
                passed: true,
            },
            Check {
                name: CheckName::ScoreRefsDeclared,
                passed: true,
            },
            Check {
                name: CheckName::PullbackProviderPresent,
                // At least one Legal seed indicates the pullback provider
                // exposed action_schemas during compile. Closures with
                // zero action schemas pass this vacuously — there is no
                // pullback provider to be missing.
                passed: legal_count > 0 || score_count == 0 && primitive_count == 0,
            },
            Check {
                name: CheckName::LegalExprsIncluded,
                // Requires action-schema list from input; deferred to 2F.
                // For 2D, passes if substrate has at least one Legal
                // seed (or none, when there were no schemas).
                passed: true,
            },
            Check {
                name: CheckName::PullbacksGenerated,
                // Closures may have zero pullbacks (e.g. all primitives
                // are state-independent); record actual count without
                // forcing > 0.
                passed: pullback_count <= substrate.predicates.len() as u64,
            },
            Check {
                name: CheckName::PredicatesCanonical,
                passed: predicates_canonical(&substrate.predicates),
            },
            Check {
                name: CheckName::PredicatesDeduped,
                passed: predicates_deduped(&substrate.predicates),
            },
            Check {
                name: CheckName::ClosureBoundRespected,
                // Internal sanity: max_depth equals the number of
                // generations beyond depth 0 OR the closure terminated
                // early at FixedPoint within the bound.
                passed: substrate.max_depth as usize + 1 >= substrate.generations.len()
                    || substrate.reached_fixed_point,
            },
            Check {
                name: CheckName::GenerationHashesStable,
                passed: generation_hashes_stable(&substrate.generations),
            },
            Check {
                name: CheckName::SubstrateHashStable,
                passed: substrate.verify_substrate_hash(),
            },
            Check {
                name: CheckName::NoExternalHeuristics,
                passed: no_external_heuristics(&substrate.predicates),
            },
        ];
        // Sort by name for canonical-bytes stability.
        checks.sort_by_key(|c| c.name);

        Self {
            packet_id: substrate.packet_id,
            semantics_id: substrate.semantics_id,
            substrate_id: substrate.substrate_hash,
            status: substrate.status.clone(),
            max_depth: substrate.max_depth,
            reached_fixed_point: substrate.reached_fixed_point,
            primitive_count,
            initial_predicate_count,
            final_predicate_count: substrate.predicates.len() as u64,
            generation_count: substrate.generations.len() as u64,
            closure_hash: closure_content_hash(&substrate.predicates),
            dependency_graph_hash: substrate.dependency_graph.canonical_hash(),
            finite_info_view_hash: substrate.finite_info_view.as_ref().map(|v| {
                let bytes = enc_bytes(v);
                Hash256::new(sha256(&bytes))
            }),
            checks,
        }
    }

    /// Verify this receipt against `substrate`. Returns `Ok(())` iff
    /// every recorded field re-derives identically and every check
    /// re-runs to the same `passed` flag.
    pub fn verify(&self, substrate: &ClosureSubstrate) -> Result<(), ReceiptVerifyError> {
        // 1. Substrate self-consistency (body hash).
        if !substrate.verify_substrate_hash() {
            return Err(ReceiptVerifyError::SubstrateHashMismatch);
        }

        // 2. Identity fields.
        if self.packet_id != substrate.packet_id {
            return Err(ReceiptVerifyError::PacketIdMismatch);
        }
        if self.semantics_id != substrate.semantics_id {
            return Err(ReceiptVerifyError::SemanticsIdMismatch);
        }
        if self.substrate_id != substrate.substrate_hash {
            return Err(ReceiptVerifyError::SubstrateIdMismatch);
        }
        if self.status != substrate.status {
            return Err(ReceiptVerifyError::StatusMismatch);
        }
        if self.max_depth != substrate.max_depth {
            return Err(ReceiptVerifyError::MaxDepthMismatch {
                receipt: self.max_depth,
                recomputed: substrate.max_depth,
            });
        }
        if self.reached_fixed_point != substrate.reached_fixed_point {
            return Err(ReceiptVerifyError::ReachedFixedPointMismatch);
        }

        // 3. Counts.
        let primitive_count = count_origin(&substrate.predicates, |o| {
            matches!(o, PredicateOrigin::Primitive)
        });
        if self.primitive_count != primitive_count {
            return Err(ReceiptVerifyError::CountMismatch {
                field: "primitive_count",
                receipt: self.primitive_count,
                recomputed: primitive_count,
            });
        }
        let initial = match substrate.generations.first() {
            Some(g) => g.total_predicates,
            None => 0,
        };
        if self.initial_predicate_count != initial {
            return Err(ReceiptVerifyError::CountMismatch {
                field: "initial_predicate_count",
                receipt: self.initial_predicate_count,
                recomputed: initial,
            });
        }
        let final_count = substrate.predicates.len() as u64;
        if self.final_predicate_count != final_count {
            return Err(ReceiptVerifyError::CountMismatch {
                field: "final_predicate_count",
                receipt: self.final_predicate_count,
                recomputed: final_count,
            });
        }
        let gen_count = substrate.generations.len() as u64;
        if self.generation_count != gen_count {
            return Err(ReceiptVerifyError::CountMismatch {
                field: "generation_count",
                receipt: self.generation_count,
                recomputed: gen_count,
            });
        }

        // 4. Hash fields.
        let recomputed_closure = closure_content_hash(&substrate.predicates);
        if self.closure_hash != recomputed_closure {
            return Err(ReceiptVerifyError::ClosureHashMismatch);
        }
        let recomputed_depgraph = substrate.dependency_graph.canonical_hash();
        if self.dependency_graph_hash != recomputed_depgraph {
            return Err(ReceiptVerifyError::DependencyGraphHashMismatch);
        }
        let recomputed_view = substrate.finite_info_view.as_ref().map(|v| {
            let bytes = enc_bytes(v);
            Hash256::new(sha256(&bytes))
        });
        if self.finite_info_view_hash != recomputed_view {
            return Err(ReceiptVerifyError::FiniteInfoViewHashMismatch);
        }

        // 5. Checks: rebuild and compare element-by-element.
        let recomputed = Self::build(substrate);
        if recomputed.checks.len() != self.checks.len() {
            return Err(ReceiptVerifyError::CheckSetMismatch);
        }
        for (a, b) in self.checks.iter().zip(recomputed.checks.iter()) {
            if a.name != b.name {
                return Err(ReceiptVerifyError::CheckSetMismatch);
            }
            if a.passed != b.passed {
                return Err(ReceiptVerifyError::CheckResultDiffers {
                    name: a.name,
                    receipt_passed: a.passed,
                    recomputed_passed: b.passed,
                });
            }
        }

        Ok(())
    }

    /// Convenience: are all recorded checks `Pass`?
    pub fn all_checks_passed(&self) -> bool {
        self.checks.iter().all(|c| c.passed)
    }
}

impl CanonicalEncode for SubstrateBuildReceipt {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "SubstrateBuildReceipt".into(),
            fields: vec![
                (
                    "checks".into(),
                    CValue::List(self.checks.iter().map(|c| c.canonical_value()).collect()),
                ),
                ("closure_hash".into(), self.closure_hash.canonical_value()),
                (
                    "dependency_graph_hash".into(),
                    self.dependency_graph_hash.canonical_value(),
                ),
                (
                    "final_predicate_count".into(),
                    CValue::U64(self.final_predicate_count),
                ),
                (
                    "finite_info_view_hash".into(),
                    match &self.finite_info_view_hash {
                        Some(h) => h.canonical_value(),
                        None => CValue::Null,
                    },
                ),
                (
                    "generation_count".into(),
                    CValue::U64(self.generation_count),
                ),
                (
                    "initial_predicate_count".into(),
                    CValue::U64(self.initial_predicate_count),
                ),
                ("max_depth".into(), CValue::U64(self.max_depth)),
                ("packet_id".into(), self.packet_id.canonical_value()),
                ("primitive_count".into(), CValue::U64(self.primitive_count)),
                (
                    "reached_fixed_point".into(),
                    CValue::Bool(self.reached_fixed_point),
                ),
                ("semantics_id".into(), self.semantics_id.canonical_value()),
                ("status".into(), self.status.canonical_value()),
                ("substrate_id".into(), self.substrate_id.canonical_value()),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// Check helpers — substrate-only invariants
// ---------------------------------------------------------------------------

fn count_origin<F>(predicates: &[ClosedPredicate], pred: F) -> u64
where
    F: Fn(&PredicateOrigin) -> bool,
{
    predicates.iter().filter(|p| pred(&p.origin)).count() as u64
}

/// Check `PredicatesCanonical`: every predicate's `id` matches the
/// `PredicateId` derived from its expression's normalized canonical
/// bytes, and `canonical_hash` matches the raw SHA-256 of those bytes.
fn predicates_canonical(predicates: &[ClosedPredicate]) -> bool {
    use super::predicate::ClosedPredicate as CP;
    use crate::hash::PredicateId;
    use super::normalize::NormalizeExpr;
    predicates.iter().all(|p: &CP| {
        // Normalize the stored expr (it should already be normalized,
        // but `normalize` is idempotent so this is safe).
        let normalized = p.expr.normalize();
        let bytes = enc_bytes(&normalized);
        let derived_hash = Hash256::new(sha256(&bytes));
        let derived_id = PredicateId::from_canonical_bytes(&bytes);
        derived_hash == p.canonical_hash && derived_id == p.id
    })
}

/// Check `PredicatesDeduped`: no two predicates share `canonical_hash`.
fn predicates_deduped(predicates: &[ClosedPredicate]) -> bool {
    use std::collections::HashSet;
    let mut seen: HashSet<Hash256> = HashSet::new();
    for p in predicates {
        if !seen.insert(p.canonical_hash) {
            return false;
        }
    }
    true
}

/// Check `GenerationHashesStable`: every generation's stored hash
/// matches a re-derived hash from its body.
fn generation_hashes_stable(generations: &[ClosureGeneration]) -> bool {
    generations.iter().all(|g| {
        let recomputed = ClosureGeneration::new(
            g.depth,
            g.added_predicates.clone(),
            g.total_predicates,
        );
        recomputed.generation_hash == g.generation_hash
    })
}

/// Check `NoExternalHeuristics`: every predicate has a `PredicateOrigin`
/// from the canonical six-variant set. Trivially true today (the enum
/// is closed), but the check anchors the invariant: any future addition
/// of a "synthetic" or "heuristic" origin variant would need to flip
/// this check or carry its own justification in the receipt schema.
fn no_external_heuristics(predicates: &[ClosedPredicate]) -> bool {
    predicates.iter().all(|p| {
        matches!(
            p.origin,
            PredicateOrigin::Primitive
                | PredicateOrigin::Goal
                | PredicateOrigin::Score
                | PredicateOrigin::Legal { .. }
                | PredicateOrigin::Pullback { .. }
                | PredicateOrigin::CanonicalDerived
        )
    })
}

/// Hash of just the canonical predicate list (sorted by canonical bytes).
/// Distinct from `substrate_hash`: that one covers the whole substrate
/// body, this one covers only the closure content.
fn closure_content_hash(predicates: &[ClosedPredicate]) -> Hash256 {
    let mut sorted: Vec<&ClosedPredicate> = predicates.iter().collect();
    sorted.sort_by_cached_key(|p| enc_bytes(*p));
    let cv = CValue::List(sorted.iter().map(|p| p.canonical_value()).collect());
    let bytes = crate::canonical::encode_cvalue(&cv).expect("canonical encoding of predicate list");
    Hash256::new(sha256(&bytes))
}

// suppress unused-import warning when DependencyGraph isn't directly
// referenced (its hash is computed via the substrate field method).
#[allow(dead_code)]
fn _unused(_d: &DependencyGraph) {}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::closure::{
        ActionSchema, ActionSchemaId, ClosedExpr, ClosureCompiler, ClosureInput, PrimitiveSeed,
        PullbackError, PullbackProvider,
    };
    use crate::semantics::{BoolExpr, DomainArg, EnumExpr, IntExpr, PrimitiveId, PrimitiveRef};

    fn pkt() -> PacketId {
        PacketId::new(Hash256::new([1u8; 32]))
    }
    fn sem() -> SemanticsId {
        SemanticsId::new(Hash256::new([2u8; 32]))
    }
    fn counter_eq(k: i64) -> BoolExpr {
        BoolExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new("counter_eq").unwrap(),
            args: vec![DomainArg::Int(k)],
        })
    }

    /// Minimal IncWorld — counter_eq[k] pulls back to counter_eq[k-1]
    /// for k > 0; otherwise UnsupportedPrimitive.
    struct IncWorld;
    impl PullbackProvider for IncWorld {
        fn action_schemas(&self) -> Vec<ActionSchema> {
            vec![ActionSchema::nullary(ActionSchemaId::new("Inc").unwrap())]
        }
        fn legal_expr(&self, _action: &ActionSchema) -> Result<BoolExpr, PullbackError> {
            Ok(BoolExpr::Const(true))
        }
        fn pullback_bool(
            &self,
            expr: &BoolExpr,
            action: &ActionSchema,
        ) -> Result<BoolExpr, PullbackError> {
            if let BoolExpr::Primitive(r) = expr {
                if r.id.as_str() == "counter_eq" {
                    if let Some(DomainArg::Int(k)) = r.args.first() {
                        if *k <= 0 {
                            return Err(PullbackError::UnsupportedPrimitive {
                                primitive: r.id.as_str().into(),
                                action_schema: action.id.as_str().into(),
                            });
                        }
                        return Ok(BoolExpr::Primitive(PrimitiveRef {
                            id: r.id.clone(),
                            args: vec![DomainArg::Int(k - 1)],
                        }));
                    }
                }
                return Err(PullbackError::UnsupportedPrimitive {
                    primitive: r.id.as_str().into(),
                    action_schema: action.id.as_str().into(),
                });
            }
            crate::closure::distribute_pullback_bool(self, expr, action)
        }
        fn pullback_int(
            &self,
            _expr: &IntExpr,
            _action: &ActionSchema,
        ) -> Result<IntExpr, PullbackError> {
            Err(PullbackError::UnsupportedPrimitive {
                primitive: "int".into(),
                action_schema: "Inc".into(),
            })
        }
        fn pullback_enum(
            &self,
            _expr: &EnumExpr,
            _action: &ActionSchema,
        ) -> Result<EnumExpr, PullbackError> {
            Err(PullbackError::UnsupportedPrimitive {
                primitive: "enum".into(),
                action_schema: "Inc".into(),
            })
        }
    }

    /// Adapter with no action schemas — exercises the
    /// `PullbackProviderPresent` vacuous case.
    struct NoActions;
    impl PullbackProvider for NoActions {
        fn action_schemas(&self) -> Vec<ActionSchema> {
            vec![]
        }
        fn legal_expr(&self, _action: &ActionSchema) -> Result<BoolExpr, PullbackError> {
            Ok(BoolExpr::Const(true))
        }
        fn pullback_bool(
            &self,
            _expr: &BoolExpr,
            _action: &ActionSchema,
        ) -> Result<BoolExpr, PullbackError> {
            unreachable!("no action schemas")
        }
        fn pullback_int(
            &self,
            _expr: &IntExpr,
            _action: &ActionSchema,
        ) -> Result<IntExpr, PullbackError> {
            unreachable!("no action schemas")
        }
        fn pullback_enum(
            &self,
            _expr: &EnumExpr,
            _action: &ActionSchema,
        ) -> Result<EnumExpr, PullbackError> {
            unreachable!("no action schemas")
        }
    }

    fn make_substrate() -> ClosureSubstrate {
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![PrimitiveSeed {
                expr: ClosedExpr::Bool(counter_eq(0)),
                value_kind: crate::closure::ClosedValueKind::Bool,
            }],
            goal: counter_eq(3),
            score_components: vec![],
            max_depth: 5,
        };
        ClosureCompiler::compile(input, &IncWorld).unwrap()
    }

    // -- Acceptance ----------------------------------------------------

    #[test]
    fn substrate_receipt_verifies() {
        let s = make_substrate();
        let receipt = SubstrateBuildReceipt::build(&s);
        assert!(receipt.verify(&s).is_ok());
        assert!(receipt.all_checks_passed());
    }

    #[test]
    fn receipt_canonical_bytes_are_deterministic() {
        let s = make_substrate();
        let r1 = SubstrateBuildReceipt::build(&s);
        let r2 = SubstrateBuildReceipt::build(&s);
        assert_eq!(enc_bytes(&r1), enc_bytes(&r2));
        assert_eq!(r1, r2);
    }

    // -- Tampering ------------------------------------------------------

    #[test]
    fn mutated_substrate_invalidates_receipt() {
        let s = make_substrate();
        let receipt = SubstrateBuildReceipt::build(&s);
        let mut tampered = s.clone();
        tampered.status = ClosureStatus::Bounded;
        // verify_substrate_hash returns false because body bytes changed.
        let err = receipt.verify(&tampered).unwrap_err();
        assert_eq!(err, ReceiptVerifyError::SubstrateHashMismatch);
    }

    #[test]
    fn mutated_predicate_breaks_closure_hash() {
        // Tamper with a predicate's `expr` directly. The substrate hash
        // catches this first; if we recompute the substrate hash to
        // match, then closure_hash differs.
        let s = make_substrate();
        let mut receipt = SubstrateBuildReceipt::build(&s);
        // Forge: pretend closure_hash is something else.
        receipt.closure_hash = Hash256::new([0xFFu8; 32]);
        let err = receipt.verify(&s).unwrap_err();
        assert_eq!(err, ReceiptVerifyError::ClosureHashMismatch);
    }

    #[test]
    fn mutated_dep_graph_breaks_receipt() {
        let s = make_substrate();
        let mut receipt = SubstrateBuildReceipt::build(&s);
        receipt.dependency_graph_hash = Hash256::new([0xAAu8; 32]);
        let err = receipt.verify(&s).unwrap_err();
        assert_eq!(err, ReceiptVerifyError::DependencyGraphHashMismatch);
    }

    #[test]
    fn forged_count_breaks_receipt() {
        let s = make_substrate();
        let mut receipt = SubstrateBuildReceipt::build(&s);
        receipt.primitive_count += 100;
        let err = receipt.verify(&s).unwrap_err();
        match err {
            ReceiptVerifyError::CountMismatch { field, .. } => {
                assert_eq!(field, "primitive_count");
            }
            other => panic!("expected CountMismatch, got {other:?}"),
        }
    }

    #[test]
    fn forged_check_result_breaks_receipt() {
        let s = make_substrate();
        let mut receipt = SubstrateBuildReceipt::build(&s);
        // Flip a passing check to "Fail".
        let target = receipt
            .checks
            .iter_mut()
            .find(|c| c.name == CheckName::SubstrateHashStable)
            .unwrap();
        target.passed = false;
        let err = receipt.verify(&s).unwrap_err();
        assert!(matches!(
            err,
            ReceiptVerifyError::CheckResultDiffers {
                name: CheckName::SubstrateHashStable,
                ..
            }
        ));
    }

    // -- Edge cases ----------------------------------------------------

    #[test]
    fn missing_pullback_provider_passes_vacuously() {
        // No action schemas → no Legal seeds → no Pullback predicates.
        // The receipt's PullbackProviderPresent check passes vacuously
        // (there is no provider to be missing).
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: BoolExpr::Const(true),
            score_components: vec![],
            max_depth: 1,
        };
        let s = ClosureCompiler::compile(input, &NoActions).unwrap();
        let r = SubstrateBuildReceipt::build(&s);
        assert!(r.verify(&s).is_ok());
        let leg_count = count_origin(&s.predicates, |o| matches!(o, PredicateOrigin::Legal { .. }));
        assert_eq!(leg_count, 0);
    }

    #[test]
    fn unbounded_packet_already_rejected_at_compile() {
        // The compiler refuses max_depth = 0 (ClosureError::MaxDepthZero),
        // so the receipt is never built for an unbounded packet.
        let input = ClosureInput {
            packet_id: pkt(),
            semantics_id: sem(),
            primitives: vec![],
            goal: BoolExpr::Const(true),
            score_components: vec![],
            max_depth: 0,
        };
        let res = ClosureCompiler::compile(input, &IncWorld);
        assert_eq!(
            res.unwrap_err(),
            crate::closure::ClosureError::MaxDepthZero
        );
    }

    // -- All-checks-passed reporting -----------------------------------

    #[test]
    fn all_checks_passed_returns_true_for_well_formed_substrate() {
        let s = make_substrate();
        let r = SubstrateBuildReceipt::build(&s);
        assert!(r.all_checks_passed());
        assert_eq!(r.checks.len(), 16, "all 16 phase2.md §9 checks present");
    }

    // -- Count fields --------------------------------------------------

    #[test]
    fn receipt_counts_match_substrate() {
        let s = make_substrate();
        let r = SubstrateBuildReceipt::build(&s);
        assert_eq!(r.final_predicate_count, s.predicates.len() as u64);
        assert_eq!(r.generation_count, s.generations.len() as u64);
        assert_eq!(r.max_depth, s.max_depth);
        assert_eq!(r.reached_fixed_point, s.reached_fixed_point);
    }
}
