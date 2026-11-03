//! Assignment witness (optimization-substrate mode).
//!
//! Per `docs/implementation/phase0.md` §0H. A finite-domain assignment of
//! values to declared variables. Used for SAT, ILP, and finite-domain
//! solver outputs.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::Hash256;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AssignmentWitness {
    pub variables_schema_hash: Hash256,
    /// Variable assignments. Must be sorted by canonical variable ID and
    /// have unique IDs (validated at encode time via canonical Map rules).
    pub assignments: Vec<(String, CValue)>,
}

impl CanonicalEncode for AssignmentWitness {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "AssignmentWitness".into(),
            fields: vec![
                (
                    "assignments".into(),
                    CValue::Map(
                        self.assignments
                            .iter()
                            .map(|(k, v)| (CValue::Text(k.clone()), v.clone()))
                            .collect(),
                    ),
                ),
                (
                    "variables_schema_hash".into(),
                    self.variables_schema_hash.canonical_value(),
                ),
            ],
        }
    }
}
