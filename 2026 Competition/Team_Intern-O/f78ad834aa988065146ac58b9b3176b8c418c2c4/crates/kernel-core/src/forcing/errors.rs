//! Phase 3 forcing-layer error types.
//!
//! Per `docs/anchors/02_engg_anchor.md` §7 and
//! `docs/implementation/phase3.md` §3, §6, §8.
//!
//! `ResidualError` is what a `ResidualProvider` may raise when a query
//! cannot be answered from the substrate alone. `ForcingError` is what
//! the universal `LocalForcing` classifier may raise when its own
//! preconditions fail (mismatched substrate id, malformed prefix, etc.).

use std::fmt;

use crate::canonical::CanonicalError;
use crate::hash::{PacketId, SubstrateId};

/// Errors raised by a `ResidualProvider` when it cannot compute a residual,
/// answer support, or score bound from the substrate alone.
///
/// Per `docs/implementation/phase3.md` §3 + §8: providers must signal
/// missing substrate evidence via `IncompleteSubstrate` rather than
/// inventing a heuristic answer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ResidualError {
    /// The substrate does not contain a predicate, dependency edge,
    /// support entry, or relation pair the provider needed to answer
    /// the query. Forwarded to `Verdict::IncompleteSubstrate`-equivalent
    /// classification by the caller.
    IncompleteSubstrate { detail: String },
    /// The prefix references a `BranchChoice` the provider does not
    /// recognise (e.g. an unknown variable or an action schema not in
    /// the substrate's dependency graph).
    UnknownChoice { detail: String },
    /// The prefix's bound was already exceeded by the choice list.
    BoundExceeded { steps: u64, bound: u64 },
    /// Provider-internal error that should never escape; included so
    /// future providers can surface domain-specific issues without
    /// extending this enum's variant set.
    Provider(String),
}

impl fmt::Display for ResidualError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::IncompleteSubstrate { detail } => {
                write!(f, "incomplete substrate: {detail}")
            }
            Self::UnknownChoice { detail } => write!(f, "unknown branch choice: {detail}"),
            Self::BoundExceeded { steps, bound } => {
                write!(f, "prefix length {steps} exceeds bound {bound}")
            }
            Self::Provider(s) => write!(f, "residual provider error: {s}"),
        }
    }
}

impl std::error::Error for ResidualError {}

/// Errors raised by `LocalForcing::classify`.
///
/// Per `docs/implementation/phase3.md` §7. These represent *kernel-level*
/// preconditions on the substrate / prefix pair, distinct from
/// `ResidualError` (which is the provider's responsibility).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ForcingError {
    /// The prefix's declared `packet_id` does not match the substrate's.
    PacketIdMismatch {
        prefix: PacketId,
        substrate: PacketId,
    },
    /// The prefix's declared `substrate_id` does not match the substrate's
    /// content hash.
    SubstrateIdMismatch {
        prefix: SubstrateId,
        substrate: SubstrateId,
    },
    /// The substrate's `verify_substrate_hash()` returned false — caller
    /// supplied a tampered substrate.
    SubstrateBodyTampered,
    /// Bubbled-up provider failure other than `IncompleteSubstrate`.
    Residual(ResidualError),
    /// Canonical encoding failure when computing a content hash.
    Canonical(CanonicalError),
}

impl fmt::Display for ForcingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::PacketIdMismatch { prefix, substrate } => write!(
                f,
                "prefix.packet_id={:?} but substrate.packet_id={:?}",
                prefix, substrate
            ),
            Self::SubstrateIdMismatch { prefix, substrate } => write!(
                f,
                "prefix.substrate_id={:?} but substrate.substrate_hash={:?}",
                prefix, substrate
            ),
            Self::SubstrateBodyTampered => {
                write!(f, "substrate body hash does not re-derive (tampered)")
            }
            Self::Residual(e) => write!(f, "residual provider failure: {e}"),
            Self::Canonical(e) => write!(f, "canonical encoding error: {e}"),
        }
    }
}

impl std::error::Error for ForcingError {}

impl From<ResidualError> for ForcingError {
    fn from(e: ResidualError) -> Self {
        Self::Residual(e)
    }
}

impl From<CanonicalError> for ForcingError {
    fn from(e: CanonicalError) -> Self {
        Self::Canonical(e)
    }
}
