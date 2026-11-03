//! State / action canonical codecs.
//!
//! Per `docs/implementation/phase1.md` §1C. Domain types implement
//! `CanonicalState` and `CanonicalAction` to declare *how* their values
//! become canonical bytes — the same single-source-of-truth encoding the
//! replay engine uses to compute `StateId` / `ActionId`.
//!
//! The traits intentionally separate two identities:
//!
//! - `state_schema_id()` — the *type* identity. A `Counter` and a
//!   `WarehouseState` should declare different schema ids even if their
//!   canonical values happen to look similar.
//! - `state_id()` — the *value* identity. Two equivalent canonical states
//!   produce equal `StateId`s.
//!
//! Per Phase 1 §1C and the locked decision: no pointer addresses, no enum
//! memory layout, no hashmap iteration order, and no debug formatting may
//! influence either identity.

use crate::canonical::{encode_cvalue, CValue, CanonicalError};
use crate::hash::{ActionId, Hash256, StateId};

/// Domain types that can serve as the state of a `ReplayablePacket`.
///
/// Implementers supply (a) a stable `state_schema_id` identifying the state
/// *type* (typically a constant per Rust type), and (b) a
/// `canonical_state_value` describing the current state's *value* in the
/// canonical model. The trait composes those into `state_id`.
pub trait CanonicalState {
    /// Identifier of the state schema (the *type*, not a particular value).
    /// Constant per implementer.
    fn state_schema_id(&self) -> Hash256;

    /// Canonical value of the current state.
    fn canonical_state_value(&self) -> CValue;

    /// Canonical bytes of the current state (the value alone).
    fn canonical_state_bytes(&self) -> Result<Vec<u8>, CanonicalError> {
        encode_cvalue(&self.canonical_state_value())
    }

    /// Content-addressable identity of the current state's value, computed
    /// under the `OPOCH:state:v0\0` domain prefix.
    fn state_id(&self) -> Result<StateId, CanonicalError> {
        Ok(StateId::from_canonical_bytes(
            &self.canonical_state_bytes()?,
        ))
    }
}

/// Domain types that can serve as the action / step of a `ReplayablePacket`.
///
/// Symmetric to `CanonicalState`. Replay-time identity composes
/// `action_schema_id` (type) with `action_id` (value).
pub trait CanonicalAction {
    fn action_schema_id(&self) -> Hash256;

    fn canonical_action_value(&self) -> CValue;

    fn canonical_action_bytes(&self) -> Result<Vec<u8>, CanonicalError> {
        encode_cvalue(&self.canonical_action_value())
    }

    fn action_id(&self) -> Result<ActionId, CanonicalError> {
        Ok(ActionId::from_canonical_bytes(
            &self.canonical_action_bytes()?,
        ))
    }
}
