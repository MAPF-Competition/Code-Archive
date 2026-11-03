//! `ClosureStatus` and `ClosureSubstrate` — engineering form of `Σ_Π = μT_G`.
//!
//! Per `docs/implementation/phase2.md` §3 and `docs/anchors/02_engg_anchor.md`
//! §3. The substrate carries the closed predicate set (`predicates`),
//! per-generation audit trail (`generations`), the predicate dependency
//! graph (`dependency_graph`), the sparse finite information-matrix view
//! (`finite_info_view`, populated in Phase 2E), and a content hash
//! (`substrate_hash`) that pins the substrate against tampering.
//!
//! `substrate_hash` is computed over the canonical bytes of every other
//! field — the hash is *self-attested* (it appears in the canonical
//! encoding alongside the other fields), so verifiers re-derive the body
//! hash and compare with `substrate_hash` to detect mutation.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{PacketId, SemanticsId, SubstrateId};
use crate::info_matrix::FiniteInfoMatrixView;

use super::dependency_graph::DependencyGraph;
use super::generation::ClosureGeneration;
use super::normalize::enc_bytes;
use super::predicate::ClosedPredicate;

/// Substrate-version identifier embedded in canonical bytes. Bumping this
/// invalidates older substrate hashes — protect against the case where
/// substrate semantics change (e.g., new fields) without explicit field-
/// presence checks.
pub const SUBSTRATE_VERSION_V0: &str = "OPOCH-CLOSURE-V0";

// ---------------------------------------------------------------------------
// ClosureStatus
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClosureStatus {
    /// `B_k = B_{k+1}` reached — no new predicates added on the last
    /// iteration. The substrate is the *true* `μT_G` for the input
    /// (within the bounds of adapter pullback support).
    FixedPoint,
    /// `max_depth` reached but new predicates were still appearing on
    /// the last iteration. The substrate is *correct up to depth
    /// `max_depth`* — adapters that need stronger guarantees must raise
    /// the bound (or accept that lifelong-style closures are bounded by
    /// nature, per `docs/lorr/02_mapf_notes_anchor_faithful.md`).
    Bounded,
    /// Closure aborted on a non-recoverable adapter error. The substrate
    /// is incomplete; the verifier should reject any receipt over it.
    Error,
}

impl ClosureStatus {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::FixedPoint => "fixed_point",
            Self::Bounded => "bounded",
            Self::Error => "error",
        }
    }
}

impl CanonicalEncode for ClosureStatus {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ClosureStatus".into(),
            fields: vec![("kind".into(), CValue::Text(self.as_str().into()))],
        }
    }
}

// ---------------------------------------------------------------------------
// ClosureSubstrate
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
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

impl ClosureSubstrate {
    /// Compute the body bytes of the substrate (every field *except*
    /// `substrate_hash`). Used to derive `substrate_hash` itself and to
    /// verify the substrate against tampering.
    pub fn canonical_body_value(&self) -> CValue {
        // Sort predicates by canonical bytes for hash stability across
        // compiler iteration orders. Storage Vec retains insertion order.
        let mut pred_refs: Vec<&ClosedPredicate> = self.predicates.iter().collect();
        pred_refs.sort_by_cached_key(|p| enc_bytes(*p));

        CValue::Struct {
            type_name: "ClosureSubstrateBody".into(),
            fields: vec![
                ("dependency_graph".into(), self.dependency_graph.canonical_value()),
                (
                    "finite_info_view".into(),
                    match &self.finite_info_view {
                        Some(v) => v.canonical_value(),
                        None => CValue::Null,
                    },
                ),
                (
                    "generations".into(),
                    CValue::List(
                        self.generations
                            .iter()
                            .map(|g| g.canonical_value())
                            .collect(),
                    ),
                ),
                ("max_depth".into(), CValue::U64(self.max_depth)),
                ("packet_id".into(), self.packet_id.canonical_value()),
                (
                    "predicates".into(),
                    CValue::List(pred_refs.iter().map(|p| p.canonical_value()).collect()),
                ),
                (
                    "reached_fixed_point".into(),
                    CValue::Bool(self.reached_fixed_point),
                ),
                ("semantics_id".into(), self.semantics_id.canonical_value()),
                ("status".into(), self.status.canonical_value()),
                (
                    "substrate_version".into(),
                    CValue::Text(self.substrate_version.clone()),
                ),
            ],
        }
    }

    /// Re-derive the substrate hash from the body. Returns `true` iff the
    /// stored `substrate_hash` matches the canonical-bytes hash. The
    /// `SubstrateBuildReceipt::SubstrateHashStable` check (Phase 2D) calls
    /// this to detect tampering.
    pub fn verify_substrate_hash(&self) -> bool {
        let body_bytes = enc_bytes(&CanonicalBodyView(self));
        let derived = SubstrateId::from_canonical_bytes(&body_bytes);
        derived == self.substrate_hash
    }
}

/// Adapter that exposes only the body (no `substrate_hash` field) for
/// canonical encoding when computing or verifying the hash.
struct CanonicalBodyView<'a>(&'a ClosureSubstrate);

impl CanonicalEncode for CanonicalBodyView<'_> {
    fn canonical_value(&self) -> CValue {
        self.0.canonical_body_value()
    }
}

impl CanonicalEncode for ClosureSubstrate {
    fn canonical_value(&self) -> CValue {
        // Full canonical view — body fields + the (self-attested)
        // substrate_hash.
        let body = self.canonical_body_value();
        let mut fields = match body {
            CValue::Struct { fields, .. } => fields,
            _ => unreachable!("canonical_body_value always returns a Struct"),
        };
        fields.push(("substrate_hash".into(), self.substrate_hash.canonical_value()));
        // The body fields were already in alphabetical order; substrate_hash
        // is `s` which sorts after every existing field name. Re-sort to
        // be safe under future renames.
        fields.sort_by(|a, b| a.0.cmp(&b.0));
        CValue::Struct {
            type_name: "ClosureSubstrate".into(),
            fields,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hash::{Hash256, PacketId, PredicateId, SemanticsId, SubstrateId};

    fn dummy_packet_id() -> PacketId {
        PacketId::new(Hash256::new([1u8; 32]))
    }

    fn dummy_semantics_id() -> SemanticsId {
        SemanticsId::new(Hash256::new([2u8; 32]))
    }

    fn make_empty_substrate(hash: SubstrateId) -> ClosureSubstrate {
        ClosureSubstrate {
            packet_id: dummy_packet_id(),
            semantics_id: dummy_semantics_id(),
            substrate_version: SUBSTRATE_VERSION_V0.into(),
            status: ClosureStatus::FixedPoint,
            max_depth: 0,
            reached_fixed_point: true,
            predicates: vec![],
            generations: vec![],
            dependency_graph: DependencyGraph::new(),
            finite_info_view: None,
            substrate_hash: hash,
        }
    }

    #[test]
    fn body_view_excludes_substrate_hash() {
        // Body bytes must not depend on the stored substrate_hash; that
        // is what makes self-attestation possible.
        let mut a = make_empty_substrate(SubstrateId::new(Hash256::new([0u8; 32])));
        let body_a = enc_bytes(&CanonicalBodyView(&a));
        a.substrate_hash = SubstrateId::new(Hash256::new([0xFFu8; 32]));
        let body_b = enc_bytes(&CanonicalBodyView(&a));
        assert_eq!(body_a, body_b);
    }

    #[test]
    fn verify_substrate_hash_passes_for_self_consistent() {
        let body = enc_bytes(&CanonicalBodyView(&make_empty_substrate(
            SubstrateId::new(Hash256::new([0u8; 32])),
        )));
        let derived = SubstrateId::from_canonical_bytes(&body);
        let s = make_empty_substrate(derived);
        assert!(s.verify_substrate_hash());
    }

    #[test]
    fn verify_substrate_hash_fails_on_tamper() {
        let body = enc_bytes(&CanonicalBodyView(&make_empty_substrate(
            SubstrateId::new(Hash256::new([0u8; 32])),
        )));
        let derived = SubstrateId::from_canonical_bytes(&body);
        let mut s = make_empty_substrate(derived);
        // Tamper with status — body bytes change, derived hash differs.
        s.status = ClosureStatus::Bounded;
        assert!(!s.verify_substrate_hash());
    }

    #[test]
    fn closure_status_canonical_distinguishes_variants() {
        let fp = enc_bytes(&ClosureStatus::FixedPoint);
        let bd = enc_bytes(&ClosureStatus::Bounded);
        let er = enc_bytes(&ClosureStatus::Error);
        assert_ne!(fp, bd);
        assert_ne!(bd, er);
        assert_ne!(fp, er);
    }

    #[test]
    fn substrate_canonical_value_round_trip_stable() {
        let body = enc_bytes(&CanonicalBodyView(&make_empty_substrate(
            SubstrateId::new(Hash256::new([0u8; 32])),
        )));
        let derived = SubstrateId::from_canonical_bytes(&body);
        let s = make_empty_substrate(derived);
        let bytes_a = enc_bytes(&s);
        let bytes_b = enc_bytes(&s);
        assert_eq!(bytes_a, bytes_b);
    }

    #[test]
    fn predicates_canonical_view_is_sort_independent() {
        // Build two substrates with the same predicates inserted in
        // different orders; canonical_body_value must produce identical
        // bytes.
        use crate::closure::{ClosedExpr, ClosedPredicate, ClosedValueKind, PredicateOrigin};
        use crate::semantics::{BoolExpr, PrimitiveId, PrimitiveRef};

        let p_a = ClosedPredicate::build(
            ClosedExpr::Bool(BoolExpr::Primitive(PrimitiveRef {
                id: PrimitiveId::new("a").unwrap(),
                args: vec![],
            })),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .unwrap();
        let p_b = ClosedPredicate::build(
            ClosedExpr::Bool(BoolExpr::Primitive(PrimitiveRef {
                id: PrimitiveId::new("b").unwrap(),
                args: vec![],
            })),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .unwrap();

        let mut s_ab = make_empty_substrate(SubstrateId::new(Hash256::new([0u8; 32])));
        s_ab.predicates = vec![p_a.clone(), p_b.clone()];

        let mut s_ba = make_empty_substrate(SubstrateId::new(Hash256::new([0u8; 32])));
        s_ba.predicates = vec![p_b, p_a];

        let body_ab = enc_bytes(&CanonicalBodyView(&s_ab));
        let body_ba = enc_bytes(&CanonicalBodyView(&s_ba));
        assert_eq!(body_ab, body_ba);
    }

    fn _unused_predicate_id() -> PredicateId {
        PredicateId::from_canonical_bytes(&[42])
    }
}
