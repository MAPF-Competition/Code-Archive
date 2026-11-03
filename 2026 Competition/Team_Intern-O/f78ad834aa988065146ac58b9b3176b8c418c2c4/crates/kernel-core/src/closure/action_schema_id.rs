//! Action-schema identifier.
//!
//! Per `docs/implementation/phase2.md` §4 and §6. An `ActionSchemaId` is the
//! semantic name of an action template — `"Inc"`, `"Dec"`, `"Stay"` for
//! Phase 2's CounterWorld; `"Move"`, `"Wait"`, `"Pickup"`, `"Deliver"` for
//! the Phase 4 MAPF/LoRR adapter. It is referenced by
//! `PredicateOrigin::Legal` and `PredicateOrigin::Pullback` (§4) and by
//! `ActionSchema` / `DependencyEdge::kind` once Phase 2B lands the pullback
//! interface and dependency graph.
//!
//! The alphabet matches `PrimitiveId` (`[A-Za-z0-9_\-./:]+`, non-empty) so
//! canonical bytes remain host- and path-independent.

use std::fmt;

use crate::canonical::{CValue, CanonicalEncode};

use super::errors::ActionSchemaIdError;

#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ActionSchemaId(String);

impl ActionSchemaId {
    pub fn new(s: impl Into<String>) -> Result<Self, ActionSchemaIdError> {
        let s: String = s.into();
        if s.is_empty() {
            return Err(ActionSchemaIdError::Empty);
        }
        for (i, b) in s.bytes().enumerate() {
            let ok = matches!(
                b,
                b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'_' | b'-' | b'.' | b'/' | b':'
            );
            if !ok {
                return Err(ActionSchemaIdError::InvalidChar {
                    byte: b,
                    position: i,
                });
            }
        }
        Ok(Self(s))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl fmt::Display for ActionSchemaId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl CanonicalEncode for ActionSchemaId {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.0.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_canonical_alphabet() {
        assert!(ActionSchemaId::new("Inc").is_ok());
        assert!(ActionSchemaId::new("move/north").is_ok());
        assert!(ActionSchemaId::new("a-b_c.d:e").is_ok());
    }

    #[test]
    fn rejects_empty() {
        assert_eq!(ActionSchemaId::new(""), Err(ActionSchemaIdError::Empty));
    }

    #[test]
    fn rejects_whitespace() {
        match ActionSchemaId::new("Inc Dec") {
            Err(ActionSchemaIdError::InvalidChar { byte, position }) => {
                assert_eq!(byte, b' ');
                assert_eq!(position, 3);
            }
            other => panic!("expected InvalidChar, got {other:?}"),
        }
    }
}
