//! Action-stream witness (replay-and-isolation mode).
//!
//! Per `docs/implementation/phase0.md` §0H. An ordered sequence of action
//! symbols replayable against a packet's transition law.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::Hash256;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionStreamWitness {
    pub action_symbols: Vec<String>,
    pub encoded_bits: Vec<u8>,
    pub action_schema_hash: Hash256,
}

impl CanonicalEncode for ActionStreamWitness {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ActionStreamWitness".into(),
            fields: vec![
                (
                    "action_schema_hash".into(),
                    self.action_schema_hash.canonical_value(),
                ),
                (
                    "action_symbols".into(),
                    CValue::List(
                        self.action_symbols
                            .iter()
                            .map(|s| CValue::Text(s.clone()))
                            .collect(),
                    ),
                ),
                (
                    "encoded_bits".into(),
                    CValue::Bytes(self.encoded_bits.clone()),
                ),
            ],
        }
    }
}
