//! Closure-iteration generations.
//!
//! Per `docs/implementation/phase2.md` §3. Each pass `B_k → B_{k+1}` of the
//! goal-closed transition algebra produces one `ClosureGeneration` record:
//! the predicates that were newly added, the running total predicate count,
//! and a content hash that pins the generation against tampering.
//!
//! The generation hash includes both the depth and the *ordered* added
//! predicate IDs (PredicateIds carry their own canonical bytes), so two
//! identical packets compiled on different machines produce byte-identical
//! generation hashes — which the substrate receipt then carries as a
//! `GenerationHashesStable` check (Phase 2D).

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{sha256, Hash256, PredicateId};

use super::normalize::enc_bytes;

/// Private hash-input view of a `ClosureGeneration`. Used purely for the
/// `generation_hash` computation; identical to `ClosureGeneration` minus
/// the stored hash itself, so the hash is over the body, not over itself.
struct ClosureGenerationBody {
    depth: u64,
    added_predicates: Vec<PredicateId>,
    total_predicates: u64,
}

impl CanonicalEncode for ClosureGenerationBody {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ClosureGenerationBody".into(),
            fields: vec![
                (
                    "added_predicates".into(),
                    CValue::List(
                        self.added_predicates
                            .iter()
                            .map(|p| p.canonical_value())
                            .collect(),
                    ),
                ),
                ("depth".into(), CValue::U64(self.depth)),
                ("total_predicates".into(), CValue::U64(self.total_predicates)),
            ],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClosureGeneration {
    pub depth: u64,
    pub added_predicates: Vec<PredicateId>,
    pub total_predicates: u64,
    pub generation_hash: Hash256,
}

impl ClosureGeneration {
    /// Build a generation with a deterministic content hash over its body.
    ///
    /// `added_predicates` is preserved in the order the closure compiler
    /// added them; the hash includes that order, so re-ordering would
    /// invalidate the generation hash.
    pub fn new(
        depth: u64,
        added_predicates: Vec<PredicateId>,
        total_predicates: u64,
    ) -> Self {
        let body = ClosureGenerationBody {
            depth,
            added_predicates: added_predicates.clone(),
            total_predicates,
        };
        let bytes = enc_bytes(&body);
        let generation_hash = Hash256::new(sha256(&bytes));
        Self {
            depth,
            added_predicates,
            total_predicates,
            generation_hash,
        }
    }
}

impl CanonicalEncode for ClosureGeneration {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ClosureGeneration".into(),
            fields: vec![
                (
                    "added_predicates".into(),
                    CValue::List(
                        self.added_predicates
                            .iter()
                            .map(|p| p.canonical_value())
                            .collect(),
                    ),
                ),
                ("depth".into(), CValue::U64(self.depth)),
                ("generation_hash".into(), self.generation_hash.canonical_value()),
                ("total_predicates".into(), CValue::U64(self.total_predicates)),
            ],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pid(seed: u8) -> PredicateId {
        PredicateId::from_canonical_bytes(&[seed])
    }

    #[test]
    fn generation_hash_is_deterministic() {
        let a = ClosureGeneration::new(0, vec![pid(1), pid(2)], 2);
        let b = ClosureGeneration::new(0, vec![pid(1), pid(2)], 2);
        assert_eq!(a.generation_hash, b.generation_hash);
    }

    #[test]
    fn generation_hash_changes_on_content() {
        let a = ClosureGeneration::new(0, vec![pid(1), pid(2)], 2);
        let b = ClosureGeneration::new(1, vec![pid(1), pid(2)], 2);
        assert_ne!(a.generation_hash, b.generation_hash);

        let c = ClosureGeneration::new(0, vec![pid(1), pid(3)], 2);
        assert_ne!(a.generation_hash, c.generation_hash);

        let d = ClosureGeneration::new(0, vec![pid(1), pid(2)], 3);
        assert_ne!(a.generation_hash, d.generation_hash);
    }

    #[test]
    fn generation_hash_is_order_sensitive() {
        // The closure compiler preserves the order in which predicates were
        // added inside a generation — re-ordering changes identity.
        let a = ClosureGeneration::new(0, vec![pid(1), pid(2)], 2);
        let b = ClosureGeneration::new(0, vec![pid(2), pid(1)], 2);
        assert_ne!(a.generation_hash, b.generation_hash);
    }
}
