//! Bound manifest: explicit horizon / step / window / disclosure limits.
//!
//! Per `docs/implementation/phase0.md` §0C "BoundManifest" and §15.1 of the
//! engineering anchor: every Phase 0 packet must be finite or explicitly
//! bounded. `validate_packet` rejects fully-unbounded `BoundManifest`s with
//! `PacketError::UnboundedPacket`.
//!
//! `window_start` is metadata about when a window begins; it does *not* by
//! itself bound the packet — only `horizon`, `max_steps`, `window_len`, and
//! `disclosure_limit` actually constrain its size.

use crate::canonical::{CValue, CanonicalEncode};

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BoundManifest {
    pub horizon: Option<u64>,
    pub max_steps: Option<u64>,
    pub window_start: Option<u64>,
    pub window_len: Option<u64>,
    pub disclosure_limit: Option<u64>,
}

impl BoundManifest {
    /// True iff the manifest carries at least one size-limiting field.
    /// `window_start` alone is metadata and does not count as a bound.
    pub fn is_bounded(&self) -> bool {
        self.horizon.is_some()
            || self.max_steps.is_some()
            || self.window_len.is_some()
            || self.disclosure_limit.is_some()
    }

    pub fn is_unbounded(&self) -> bool {
        !self.is_bounded()
    }
}

impl CanonicalEncode for BoundManifest {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "BoundManifest".into(),
            fields: vec![
                ("disclosure_limit".into(), opt_u64(self.disclosure_limit)),
                ("horizon".into(), opt_u64(self.horizon)),
                ("max_steps".into(), opt_u64(self.max_steps)),
                ("window_len".into(), opt_u64(self.window_len)),
                ("window_start".into(), opt_u64(self.window_start)),
            ],
        }
    }
}

fn opt_u64(v: Option<u64>) -> CValue {
    match v {
        Some(n) => CValue::U64(n),
        None => CValue::Null,
    }
}
