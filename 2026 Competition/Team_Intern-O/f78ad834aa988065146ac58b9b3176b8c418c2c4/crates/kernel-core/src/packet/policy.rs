//! Canonicalization policy.
//!
//! Per `docs/implementation/phase0.md` §0D. The policy makes every gauge
//! choice **explicit** in the canonical bytes — sort orders, ID schemes,
//! tie-break rules, and variable orderings. Phase 0 records the policy
//! verbatim; later phases enforce it operationally.

use crate::canonical::{CValue, CanonicalEncode};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CanonicalizationPolicy {
    pub sort_policy: String,
    pub id_policy: String,
    pub tie_break_policy: TieBreakPolicy,
    pub map_order_policy: String,
    pub action_order_policy: String,
    pub variable_order_policy: String,
}

impl CanonicalizationPolicy {
    /// Default policy from phase0.md §0D "Suggested defaults".
    pub fn defaults() -> Self {
        Self {
            sort_policy: "canonical_bytes_lexicographic".into(),
            id_policy: "stable_semantic_ids".into(),
            tie_break_policy: TieBreakPolicy::lex_min(),
            map_order_policy: "canonical_bytes_lexicographic".into(),
            action_order_policy: "domain_declared_then_canonical".into(),
            variable_order_policy: "lexicographic_by_semantic_tuple".into(),
        }
    }
}

impl CanonicalEncode for CanonicalizationPolicy {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "CanonicalizationPolicy".into(),
            fields: vec![
                (
                    "action_order_policy".into(),
                    CValue::Text(self.action_order_policy.clone()),
                ),
                ("id_policy".into(), CValue::Text(self.id_policy.clone())),
                (
                    "map_order_policy".into(),
                    CValue::Text(self.map_order_policy.clone()),
                ),
                ("sort_policy".into(), CValue::Text(self.sort_policy.clone())),
                (
                    "tie_break_policy".into(),
                    self.tie_break_policy.canonical_value(),
                ),
                (
                    "variable_order_policy".into(),
                    CValue::Text(self.variable_order_policy.clone()),
                ),
            ],
        }
    }
}

/// Tie-break policy. Stored as a free-form string per §0D so domain-specific
/// tie-breaks can be declared without extending the enum surface.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TieBreakPolicy(pub String);

impl TieBreakPolicy {
    pub fn lex_min() -> Self {
        Self("lexicographic_min".into())
    }
    pub fn lex_max() -> Self {
        Self("lexicographic_max".into())
    }
    pub fn custom(name: impl Into<String>) -> Self {
        Self(name.into())
    }
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl CanonicalEncode for TieBreakPolicy {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.0.clone())
    }
}
