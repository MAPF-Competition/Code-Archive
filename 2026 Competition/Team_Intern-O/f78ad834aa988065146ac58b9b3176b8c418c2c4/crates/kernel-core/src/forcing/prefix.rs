//! `Prefix` and `BranchChoice` — the partial commitment that
//! `K_{Π,G}(π)` classifies.
//!
//! Per `docs/anchors/02_engg_anchor.md` §7 and
//! `docs/implementation/phase3.md` §2.
//!
//! A prefix is a sequence of canonical `BranchChoice`s, each one tagging
//! either:
//!
//! - a Boolean refinement (`Bit(true|false)`),
//! - a symbolic action / step (`Symbol`),
//! - a finite-domain variable assignment (`Assign { variable_id, value }`).
//!
//! The prefix carries its `packet_id` and `substrate_id` so a verifier
//! can prove the prefix was authored against the same substrate the
//! classifier later evaluates. It also caches the canonical bytes hash
//! of the choice list (`prefix_hash`) so `ForcingOutput` can record a
//! stable identity without re-encoding.
//!
//! Every comparison of prefixes is done via canonical bytes — never via
//! field-by-field equality on Rust values — so reorderings or alternate
//! encodings cannot make two byte-distinct prefixes appear equal.

use crate::canonical::{CValue, CanonicalEncode, CanonicalError};
use crate::hash::{sha256, Hash256, PacketId, SubstrateId};

// ---------------------------------------------------------------------------
// BranchChoice
// ---------------------------------------------------------------------------

/// A single committed branch in the prefix.
///
/// Per `docs/implementation/phase3.md` §2. Three shapes today:
///
/// - `Bit(b)` — a Boolean refinement (the most common shape for the
///   forcing operator's `Forced(b)` verdict).
/// - `Symbol(s)` — a symbolic step name (e.g. CounterWorld's `"Inc"`).
///   The symbol is a `String` so the prefix is universal across domains
///   that don't yet expose a parameterised action schema.
/// - `Assign { variable_id, value }` — a finite-domain variable
///   assignment for optimisation-substrate prefixes (Phase 4+).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BranchChoice {
    Bit(bool),
    Symbol(String),
    Assign { variable_id: String, value: CValue },
}

impl BranchChoice {
    /// Stable string discriminator used by the canonical encoding.
    pub fn kind_str(&self) -> &'static str {
        match self {
            Self::Bit(_) => "bit",
            Self::Symbol(_) => "symbol",
            Self::Assign { .. } => "assign",
        }
    }
}

impl CanonicalEncode for BranchChoice {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Bit(b) => CValue::Struct {
                type_name: "BranchChoice".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("bit".into())),
                    ("value".into(), CValue::Bool(*b)),
                ],
            },
            Self::Symbol(s) => CValue::Struct {
                type_name: "BranchChoice".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("symbol".into())),
                    ("value".into(), CValue::Text(s.clone())),
                ],
            },
            Self::Assign { variable_id, value } => CValue::Struct {
                type_name: "BranchChoice".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("assign".into())),
                    ("value".into(), value.clone()),
                    ("variable_id".into(), CValue::Text(variable_id.clone())),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Prefix
// ---------------------------------------------------------------------------

/// A partial commitment `π` to be classified by the local forcing operator.
///
/// Per `docs/anchors/02_engg_anchor.md` §7 and
/// `docs/implementation/phase3.md` §2.
///
/// `prefix_hash` is the SHA-256 of the canonical bytes of `choices`,
/// `packet_id`, and `substrate_id` — it pins this prefix to the exact
/// substrate it was authored against. Two prefixes with identical
/// `choices` but different `(packet_id, substrate_id)` therefore have
/// distinct `prefix_hash` values, which is the right contract: a prefix
/// only makes sense relative to a specific substrate.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Prefix {
    pub packet_id: PacketId,
    pub substrate_id: SubstrateId,
    pub choices: Vec<BranchChoice>,
    pub prefix_hash: Hash256,
}

impl Prefix {
    /// Construct a prefix and compute its content hash.
    ///
    /// Per `docs/implementation/phase3.md` §2 + §9 step 2.
    pub fn build(
        packet_id: PacketId,
        substrate_id: SubstrateId,
        choices: Vec<BranchChoice>,
    ) -> Result<Self, CanonicalError> {
        let body = body_value(&packet_id, &substrate_id, &choices);
        let bytes = crate::canonical::encode_cvalue(&body)?;
        let prefix_hash = Hash256::new(sha256(&bytes));
        Ok(Self {
            packet_id,
            substrate_id,
            choices,
            prefix_hash,
        })
    }

    /// Build the empty (root) prefix for `(packet_id, substrate_id)`.
    pub fn root(packet_id: PacketId, substrate_id: SubstrateId) -> Result<Self, CanonicalError> {
        Self::build(packet_id, substrate_id, vec![])
    }

    /// Number of committed choices.
    pub fn len(&self) -> usize {
        self.choices.len()
    }

    /// True iff no choice has been committed.
    pub fn is_empty(&self) -> bool {
        self.choices.is_empty()
    }

    /// Re-derive the canonical hash from the body fields and compare with
    /// the cached `prefix_hash`. Returns true iff the prefix has not been
    /// tampered with.
    pub fn verify_prefix_hash(&self) -> bool {
        let body = body_value(&self.packet_id, &self.substrate_id, &self.choices);
        match crate::canonical::encode_cvalue(&body) {
            Ok(bytes) => Hash256::new(sha256(&bytes)) == self.prefix_hash,
            Err(_) => false,
        }
    }

    /// Return a new prefix with `choice` appended.
    pub fn extend(&self, choice: BranchChoice) -> Result<Self, CanonicalError> {
        let mut next = self.choices.clone();
        next.push(choice);
        Self::build(self.packet_id, self.substrate_id, next)
    }
}

impl CanonicalEncode for Prefix {
    fn canonical_value(&self) -> CValue {
        let mut body = match body_value(&self.packet_id, &self.substrate_id, &self.choices) {
            CValue::Struct { fields, .. } => fields,
            _ => unreachable!("body_value always returns a Struct"),
        };
        body.push(("prefix_hash".into(), self.prefix_hash.canonical_value()));
        body.sort_by(|a, b| a.0.cmp(&b.0));
        CValue::Struct {
            type_name: "Prefix".into(),
            fields: body,
        }
    }
}

fn body_value(
    packet_id: &PacketId,
    substrate_id: &SubstrateId,
    choices: &[BranchChoice],
) -> CValue {
    CValue::Struct {
        type_name: "PrefixBody".into(),
        fields: vec![
            (
                "choices".into(),
                CValue::List(choices.iter().map(|c| c.canonical_value()).collect()),
            ),
            ("packet_id".into(), packet_id.canonical_value()),
            ("substrate_id".into(), substrate_id.canonical_value()),
        ],
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn pkt() -> PacketId {
        PacketId::new(Hash256::new([0x11; 32]))
    }

    fn sub() -> SubstrateId {
        SubstrateId::new(Hash256::new([0x22; 32]))
    }

    #[test]
    fn root_prefix_is_empty() {
        let p = Prefix::root(pkt(), sub()).unwrap();
        assert!(p.is_empty());
        assert_eq!(p.len(), 0);
    }

    #[test]
    fn prefix_hash_is_stable_across_builds() {
        let a = Prefix::build(
            pkt(),
            sub(),
            vec![BranchChoice::Symbol("Inc".into()), BranchChoice::Bit(true)],
        )
        .unwrap();
        let b = Prefix::build(
            pkt(),
            sub(),
            vec![BranchChoice::Symbol("Inc".into()), BranchChoice::Bit(true)],
        )
        .unwrap();
        assert_eq!(a.prefix_hash, b.prefix_hash);
    }

    #[test]
    fn distinct_choice_orders_have_distinct_hashes() {
        let ab = Prefix::build(
            pkt(),
            sub(),
            vec![BranchChoice::Bit(true), BranchChoice::Bit(false)],
        )
        .unwrap();
        let ba = Prefix::build(
            pkt(),
            sub(),
            vec![BranchChoice::Bit(false), BranchChoice::Bit(true)],
        )
        .unwrap();
        assert_ne!(ab.prefix_hash, ba.prefix_hash);
    }

    #[test]
    fn distinct_substrate_ids_distinguish_otherwise_equal_prefixes() {
        let s1 = SubstrateId::new(Hash256::new([0x33; 32]));
        let s2 = SubstrateId::new(Hash256::new([0x44; 32]));
        let a = Prefix::build(pkt(), s1, vec![BranchChoice::Bit(true)]).unwrap();
        let b = Prefix::build(pkt(), s2, vec![BranchChoice::Bit(true)]).unwrap();
        assert_ne!(a.prefix_hash, b.prefix_hash);
    }

    #[test]
    fn verify_prefix_hash_passes_for_self_consistent_prefix() {
        let p = Prefix::build(pkt(), sub(), vec![BranchChoice::Symbol("Stay".into())]).unwrap();
        assert!(p.verify_prefix_hash());
    }

    #[test]
    fn verify_prefix_hash_fails_after_tamper() {
        let mut p = Prefix::build(pkt(), sub(), vec![BranchChoice::Bit(false)]).unwrap();
        p.choices.push(BranchChoice::Bit(true));
        assert!(!p.verify_prefix_hash());
    }

    #[test]
    fn extend_preserves_packet_and_substrate_ids() {
        let p = Prefix::root(pkt(), sub()).unwrap();
        let q = p.extend(BranchChoice::Bit(true)).unwrap();
        assert_eq!(q.packet_id, pkt());
        assert_eq!(q.substrate_id, sub());
        assert_eq!(q.choices.len(), 1);
        assert!(q.verify_prefix_hash());
    }
}
