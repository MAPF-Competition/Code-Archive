//! `ForcingEvidence` — substrate-internality witness for a `Verdict`.
//!
//! Per `docs/anchors/02_engg_anchor.md` §7 + §15.4 / §15.10 (the
//! internality rule) and `docs/implementation/phase3.md` §8.
//!
//! Every classification produced by `LocalForcing::classify` must be
//! traceable back to the closure substrate `Σ_Π` — concretely, to the
//! predicates, dependency edges, mode-support entries, and relation
//! pairs the residual provider read while computing `R_π`, `A(π)`,
//! `L_π`, `U_π`. `ForcingEvidence` is the structured witness of that
//! provenance; it is canonical-encoded into the `ForcingOutput` so
//! verifiers can reject any classification whose evidence references
//! information outside the substrate.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{Hash256, PredicateId, SubstrateId};

/// Provenance of a forcing classification — the slice of the closure
/// substrate the provider consulted to issue the verdict.
///
/// Per `docs/implementation/phase3.md` §8.
///
/// `relation_pairs_used` indexes into the substrate's
/// `FiniteInfoMatrixView.closed_support` (Phase 2E). Empty in Phase 3
/// for CounterWorld (no relation-pair-driven reasoning yet); reserved
/// so Phase 4 + Phase 6 can populate it without bumping the receipt
/// schema.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForcingEvidence {
    pub substrate_hash: SubstrateId,
    pub finite_info_view_hash: Option<Hash256>,
    pub predicates_used: Vec<PredicateId>,
    pub relation_pairs_used: Vec<(usize, usize)>,
}

impl ForcingEvidence {
    /// Build evidence with substrate identity already pinned.
    pub fn new(substrate_hash: SubstrateId, finite_info_view_hash: Option<Hash256>) -> Self {
        Self {
            substrate_hash,
            finite_info_view_hash,
            predicates_used: Vec::new(),
            relation_pairs_used: Vec::new(),
        }
    }

    /// Append a predicate id to `predicates_used` (idempotent in spirit
    /// — duplicates are deduped at canonical-encoding time).
    pub fn cite_predicate(&mut self, pid: PredicateId) {
        if !self.predicates_used.contains(&pid) {
            self.predicates_used.push(pid);
        }
    }

    /// Append a relation pair `(i, j)` from the FiniteInfoMatrixView
    /// closed support. Idempotent at canonical-encoding time.
    pub fn cite_relation_pair(&mut self, pair: (usize, usize)) {
        if !self.relation_pairs_used.contains(&pair) {
            self.relation_pairs_used.push(pair);
        }
    }
}

impl CanonicalEncode for ForcingEvidence {
    fn canonical_value(&self) -> CValue {
        let mut preds: Vec<&PredicateId> = self.predicates_used.iter().collect();
        // Sort by canonical bytes so insertion order does not change the
        // canonical form of the evidence record.
        preds.sort_by_cached_key(|p| {
            crate::canonical::encode_cvalue(&p.canonical_value())
                .expect("PredicateId always canonically encodable")
        });

        let mut pairs: Vec<&(usize, usize)> = self.relation_pairs_used.iter().collect();
        pairs.sort_by_key(|p| (p.0, p.1));

        CValue::Struct {
            type_name: "ForcingEvidence".into(),
            fields: vec![
                (
                    "finite_info_view_hash".into(),
                    match &self.finite_info_view_hash {
                        Some(h) => h.canonical_value(),
                        None => CValue::Null,
                    },
                ),
                (
                    "predicates_used".into(),
                    CValue::List(preds.iter().map(|p| p.canonical_value()).collect()),
                ),
                (
                    "relation_pairs_used".into(),
                    CValue::List(
                        pairs
                            .iter()
                            .map(|(i, j)| CValue::Struct {
                                type_name: "RelationPair".into(),
                                fields: vec![
                                    ("i".into(), CValue::U64(*i as u64)),
                                    ("j".into(), CValue::U64(*j as u64)),
                                ],
                            })
                            .collect(),
                    ),
                ),
                (
                    "substrate_hash".into(),
                    self.substrate_hash.canonical_value(),
                ),
            ],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::canonical::CanonicalEncode;

    fn pid(seed: u8) -> PredicateId {
        PredicateId::from_canonical_bytes(&[seed])
    }

    #[test]
    fn cite_predicate_is_dedupe() {
        let mut e = ForcingEvidence::new(SubstrateId::new(Hash256::new([0; 32])), None);
        e.cite_predicate(pid(1));
        e.cite_predicate(pid(1));
        assert_eq!(e.predicates_used.len(), 1);
    }

    #[test]
    fn canonical_bytes_independent_of_insertion_order() {
        let mut a = ForcingEvidence::new(SubstrateId::new(Hash256::new([0; 32])), None);
        a.cite_predicate(pid(2));
        a.cite_predicate(pid(1));

        let mut b = ForcingEvidence::new(SubstrateId::new(Hash256::new([0; 32])), None);
        b.cite_predicate(pid(1));
        b.cite_predicate(pid(2));

        assert_eq!(a.canonical_bytes().unwrap(), b.canonical_bytes().unwrap());
    }

    #[test]
    fn distinct_substrate_hashes_distinguish_evidence() {
        let a = ForcingEvidence::new(SubstrateId::new(Hash256::new([0xAA; 32])), None);
        let b = ForcingEvidence::new(SubstrateId::new(Hash256::new([0xBB; 32])), None);
        assert_ne!(a.canonical_bytes().unwrap(), b.canonical_bytes().unwrap());
    }
}
