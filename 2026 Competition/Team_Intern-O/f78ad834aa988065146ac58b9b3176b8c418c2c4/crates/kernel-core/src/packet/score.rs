//! Score manifest.
//!
//! Per `docs/implementation/phase0.md` §0C "ScoreManifest". The score MUST be
//! expressible in the same primitive language as the packet — same rule as
//! the goal (engg anchor §2). `validate_packet` rejects any score whose
//! `primitive_refs` are not all declared in the `PrimitiveManifest`.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::Hash256;

use super::policy::TieBreakPolicy;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScoreManifest {
    pub score_id: String,
    pub primitive_refs: Vec<String>,
    pub objective_sense: ObjectiveSense,
    /// Hash of the code-ready score expression (over `primitive_refs`).
    pub expression_hash: Hash256,
    pub tie_break_policy: TieBreakPolicy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ObjectiveSense {
    Maximize,
    Minimize,
    LexicographicMaximize,
    LexicographicMinimize,
}

impl ObjectiveSense {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Maximize => "maximize",
            Self::Minimize => "minimize",
            Self::LexicographicMaximize => "lexicographic_maximize",
            Self::LexicographicMinimize => "lexicographic_minimize",
        }
    }
}

impl CanonicalEncode for ObjectiveSense {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.as_str().to_string())
    }
}

impl CanonicalEncode for ScoreManifest {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ScoreManifest".into(),
            fields: vec![
                (
                    "expression_hash".into(),
                    self.expression_hash.canonical_value(),
                ),
                (
                    "objective_sense".into(),
                    self.objective_sense.canonical_value(),
                ),
                (
                    "primitive_refs".into(),
                    CValue::List(
                        self.primitive_refs
                            .iter()
                            .map(|s| CValue::Text(s.clone()))
                            .collect(),
                    ),
                ),
                ("score_id".into(), CValue::Text(self.score_id.clone())),
                (
                    "tie_break_policy".into(),
                    self.tie_break_policy.canonical_value(),
                ),
            ],
        }
    }
}
