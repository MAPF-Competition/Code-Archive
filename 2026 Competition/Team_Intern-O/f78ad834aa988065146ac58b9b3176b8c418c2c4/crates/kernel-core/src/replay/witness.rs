//! Executable action-stream witness.
//!
//! Per `docs/implementation/phase1.md` §1F. Phase 0's `witness::ActionStreamWitness`
//! is the schema-form (action symbols + opaque bytes); Phase 1 adds an
//! *executable* form parameterised over the domain's `Step` type. The
//! engine consumes Phase 1 witnesses; receipts can canonicalise either.
//!
//! Canonical bytes of a Phase 1 witness are:
//!
//! ```text
//! Struct {
//!   action_schema_id: Hash256,
//!   steps: List<canonical_action_value(step) for step in steps>,
//! }
//! ```
//!
//! The schema id pins which step type the witness was built for; the
//! engine cross-checks it against `packet.transition`'s expected action
//! schema in §1G.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{Hash256, WitnessId};

use super::codecs::CanonicalAction;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionStreamWitness<Step: CanonicalAction> {
    pub action_schema_id: Hash256,
    pub steps: Vec<Step>,
}

impl<Step: CanonicalAction> ActionStreamWitness<Step> {
    pub fn new(action_schema_id: Hash256, steps: Vec<Step>) -> Self {
        Self {
            action_schema_id,
            steps,
        }
    }

    pub fn len(&self) -> usize {
        self.steps.len()
    }

    pub fn is_empty(&self) -> bool {
        self.steps.is_empty()
    }

    pub fn witness_id(&self) -> Result<WitnessId, crate::canonical::CanonicalError> {
        let bytes = self.canonical_bytes()?;
        Ok(WitnessId::from_canonical_bytes(&bytes))
    }
}

impl<Step: CanonicalAction> CanonicalEncode for ActionStreamWitness<Step> {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ActionStreamWitness".into(),
            fields: vec![
                (
                    "action_schema_id".into(),
                    self.action_schema_id.canonical_value(),
                ),
                (
                    "steps".into(),
                    CValue::List(
                        self.steps
                            .iter()
                            .map(|s| s.canonical_action_value())
                            .collect(),
                    ),
                ),
            ],
        }
    }
}
