//! Closure-substrate layer error types.
//!
//! Per `docs/implementation/phase2.md`. Phase 2A adds `ActionSchemaIdError`
//! (validation of action-schema names) and a sketch `ClosureError` umbrella;
//! `NormalizeError` is reserved for future domain-aware normalizers — the
//! Phase 2A normalizer is total and cannot fail. Phases 2B–2F populate
//! `ClosureError` with pullback / receipt failure variants.

use std::fmt;

/// Errors raised when constructing an `ActionSchemaId` from a string.
///
/// Per `docs/implementation/phase2.md` §6: action-schema names share the
/// `[A-Za-z0-9_\-./:]+` alphabet with `PrimitiveId` so canonical bytes stay
/// host- and path-independent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ActionSchemaIdError {
    Empty,
    InvalidChar { byte: u8, position: usize },
}

impl fmt::Display for ActionSchemaIdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => write!(f, "action-schema id may not be empty"),
            Self::InvalidChar { byte, position } => write!(
                f,
                "action-schema id contains invalid byte 0x{byte:02X} at position {position}; \
                 allowed alphabet: A-Z a-z 0-9 _ - . / :"
            ),
        }
    }
}

impl std::error::Error for ActionSchemaIdError {}

/// Reserved for future normalizer extensions.
///
/// Phase 2A's normalizer is total over `BoolExpr` / `IntExpr` / `EnumExpr` /
/// `ScoreExpr` / `ClosedExpr`. Domain-aware normalizers in later phases may
/// reject inputs they cannot rewrite (e.g. an SMT-backed simplifier disabled
/// by configuration).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NormalizeError {
    Unsupported(String),
}

impl fmt::Display for NormalizeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unsupported(s) => write!(f, "unsupported normalization: {s}"),
        }
    }
}

impl std::error::Error for NormalizeError {}

/// Errors raised when verifying a `SubstrateBuildReceipt` against a
/// claimed `ClosureSubstrate`.
///
/// Per `docs/implementation/phase2.md` §9. Verification has three failure
/// modes: (i) the substrate's content hash disagrees with the receipt's
/// `substrate_id` (substrate was tampered), (ii) a denormalized field on
/// the receipt disagrees with what the substrate actually carries, and
/// (iii) a recorded check result disagrees with the recomputed check
/// outcome.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReceiptVerifyError {
    /// `substrate.verify_substrate_hash()` failed — the substrate body
    /// was modified after the receipt was issued.
    SubstrateHashMismatch,
    PacketIdMismatch,
    SemanticsIdMismatch,
    SubstrateIdMismatch,
    StatusMismatch,
    MaxDepthMismatch {
        receipt: u64,
        recomputed: u64,
    },
    ReachedFixedPointMismatch,
    CountMismatch {
        field: &'static str,
        receipt: u64,
        recomputed: u64,
    },
    ClosureHashMismatch,
    DependencyGraphHashMismatch,
    FiniteInfoViewHashMismatch,
    /// A check was recorded on the receipt but not present in the
    /// recomputed list (or vice versa).
    CheckSetMismatch,
    /// A check's `passed` flag disagrees between receipt and recompute.
    CheckResultDiffers {
        name: super::receipt::CheckName,
        receipt_passed: bool,
        recomputed_passed: bool,
    },
}

impl fmt::Display for ReceiptVerifyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SubstrateHashMismatch => write!(
                f,
                "substrate body hash does not re-derive to the receipt's substrate_id"
            ),
            Self::PacketIdMismatch => write!(f, "receipt.packet_id != substrate.packet_id"),
            Self::SemanticsIdMismatch => {
                write!(f, "receipt.semantics_id != substrate.semantics_id")
            }
            Self::SubstrateIdMismatch => {
                write!(f, "receipt.substrate_id != substrate.substrate_hash")
            }
            Self::StatusMismatch => write!(f, "receipt.status != substrate.status"),
            Self::MaxDepthMismatch { receipt, recomputed } => write!(
                f,
                "receipt.max_depth = {receipt}, substrate.max_depth = {recomputed}"
            ),
            Self::ReachedFixedPointMismatch => write!(
                f,
                "receipt.reached_fixed_point != substrate.reached_fixed_point"
            ),
            Self::CountMismatch {
                field,
                receipt,
                recomputed,
            } => write!(
                f,
                "receipt.{field} = {receipt}, recomputed = {recomputed}"
            ),
            Self::ClosureHashMismatch => {
                write!(f, "receipt.closure_hash does not re-derive from substrate")
            }
            Self::DependencyGraphHashMismatch => {
                write!(f, "receipt.dependency_graph_hash does not re-derive")
            }
            Self::FiniteInfoViewHashMismatch => {
                write!(f, "receipt.finite_info_view_hash does not re-derive")
            }
            Self::CheckSetMismatch => write!(
                f,
                "receipt's check set does not match the recomputed set"
            ),
            Self::CheckResultDiffers {
                name,
                receipt_passed,
                recomputed_passed,
            } => write!(
                f,
                "check `{}` recorded passed={receipt_passed} but recompute says passed={recomputed_passed}",
                name.as_str()
            ),
        }
    }
}

impl std::error::Error for ReceiptVerifyError {}

/// Closure-substrate umbrella error.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClosureError {
    /// `ClosedExpr` variant disagrees with the declared `ClosedValueKind`.
    ValueKindMismatch {
        expected: &'static str,
        found: &'static str,
    },
    /// Adapter `PullbackProvider` returned a non-recoverable error during
    /// closure iteration. `UnsupportedPrimitive` is recovered by the
    /// compiler (skip that edge); every other `PullbackError` propagates
    /// here.
    PullbackFailed(super::pullback::PullbackError),
    /// A `ClosureInput` seed declared an `origin` that the compiler does
    /// not accept — `Legal { .. }` and `Pullback { .. }` are auto-generated
    /// during iteration and must not appear in user-supplied seeds.
    InvalidSeedOrigin { detail: String },
    /// `ClosureInput.max_depth` was 0 — closure iteration would never run,
    /// so any non-trivial pullback work would be lost. Adapters should
    /// pass an explicit horizon (e.g. the packet's bounded-disclosure
    /// limit) or `1` for "compute B_0 and one pullback layer".
    MaxDepthZero,
}

impl fmt::Display for ClosureError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ValueKindMismatch { expected, found } => write!(
                f,
                "ClosedExpr is `{found}` but declared ClosedValueKind expects `{expected}`"
            ),
            Self::PullbackFailed(e) => write!(f, "pullback failed during closure: {e}"),
            Self::InvalidSeedOrigin { detail } => write!(f, "invalid seed origin: {detail}"),
            Self::MaxDepthZero => write!(
                f,
                "closure max_depth must be >= 1 (would skip every pullback layer at 0)"
            ),
        }
    }
}

impl std::error::Error for ClosureError {}
