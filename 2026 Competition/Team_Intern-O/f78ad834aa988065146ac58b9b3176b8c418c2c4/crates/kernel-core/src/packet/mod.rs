//! Packet envelope, manifests, and canonicalization policy.
//!
//! Per `docs/implementation/phase0.md` §0C, §0D, §0F. The packet envelope is
//! the domain-neutral outer structure all domain packets fit into. Every
//! sub-manifest declares the *identity* of one piece of the code-ready packet
//! (sources, semantics, primitive vocabulary, goal, score, bounds, gauge
//! policy) so that future receipts (commit 4) can certify exactly which
//! object they are talking about.
//!
//! Phase 0 commit 3 ships the envelope, the sub-manifests, the
//! canonicalization policy, and the `validate_packet` pre-flight that runs
//! the §0F checks. Receipt emission and verification arrive in commit 4.

mod bound;
mod envelope;
mod goal;
mod manifest;
mod policy;
mod score;
mod validate;

pub use bound::BoundManifest;
pub use envelope::PacketEnvelope;
pub use goal::GoalManifest;
pub use manifest::{SemanticsManifest, SourceBlob, SourceFile, SourceManifest};
pub use policy::{CanonicalizationPolicy, TieBreakPolicy};
pub use score::{ObjectiveSense, ScoreManifest};
pub use validate::{validate_packet, PacketError};
