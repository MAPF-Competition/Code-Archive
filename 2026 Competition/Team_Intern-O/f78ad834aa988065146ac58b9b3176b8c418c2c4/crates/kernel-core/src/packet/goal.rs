//! Goal manifest.
//!
//! Per `docs/implementation/phase0.md` §0C "GoalManifest". The goal MUST be
//! expressible in the same primitive language as the packet (engg anchor §2
//! central rule). `validate_packet` rejects any goal whose `primitive_refs`
//! are not all declared in the `PrimitiveManifest`.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::Hash256;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GoalManifest {
    pub goal_id: String,
    /// IDs of primitives the goal expression depends on. MUST be a subset
    /// of `PrimitiveManifest.primitives.iter().map(|p| &p.id)`.
    pub primitive_refs: Vec<String>,
    /// Hash of the code-ready goal expression (over `primitive_refs`).
    pub expression_hash: Hash256,
}

impl CanonicalEncode for GoalManifest {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "GoalManifest".into(),
            fields: vec![
                (
                    "expression_hash".into(),
                    self.expression_hash.canonical_value(),
                ),
                ("goal_id".into(), CValue::Text(self.goal_id.clone())),
                (
                    "primitive_refs".into(),
                    CValue::List(
                        self.primitive_refs
                            .iter()
                            .map(|s| CValue::Text(s.clone()))
                            .collect(),
                    ),
                ),
            ],
        }
    }
}
