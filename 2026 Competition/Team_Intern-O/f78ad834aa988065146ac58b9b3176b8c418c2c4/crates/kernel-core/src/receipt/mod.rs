//! Receipt envelope, claim/check vocabulary, and per-kind receipt schemas.
//!
//! Per `docs/implementation/phase0.md` §0E–§0J, §0L. Every kernel output
//! produces a receipt: a deterministic, content-addressable claim that
//! some packet, witness, or substrate has the asserted property. Phase 0
//! commit 4 ships the schemas and builders for the four core receipt
//! kinds plus the verifier identity:
//!
//! - `PacketCanonicalization` (§0F) — wraps `validate_packet` from
//!   `crate::packet::validate`.
//! - `SemanticsManifest` (§0G) — pins the identity of the code-ready
//!   semantics.
//! - `ReplayVerification` (§0I, §1H) — populated by
//!   `crate::replay::ReplayEngine` (Phase 1 commit 4); the
//!   `ReceiptKind::ReplayVerification` envelope's `canonical_payload`
//!   carries a `ReplayVerificationPayload`.
//! - `OptimalityVerification` (§0J) — schema only; optimization solve
//!   lands later.
//! - `WalshVerification` (§0K) — Phase 0 commit 5.

mod envelope;
mod optimality_receipt;
mod packet_receipt;
mod semantics_receipt;
mod verifier;
mod walsh_receipt;

pub use envelope::{
    ArtifactRef, Check, Claim, ClaimType, ReceiptEnvelope, ReceiptKind, ReceiptStatus,
};
pub use optimality_receipt::{CertificateKind, OptimalityReceipt};
pub use packet_receipt::build_packet_receipt;
pub use semantics_receipt::build_semantics_receipt;
pub use verifier::VerifierManifest;
pub use walsh_receipt::{build_walsh_receipt, WalshReceipt};
