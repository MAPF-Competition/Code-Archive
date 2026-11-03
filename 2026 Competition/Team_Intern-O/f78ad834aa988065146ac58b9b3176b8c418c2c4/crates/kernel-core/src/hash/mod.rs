//! Domain-separated hashes and typed IDs.
//!
//! Per `docs/implementation/phase0.md` §0B. Every kernel artifact has a stable
//! identity computed by SHA-256 over a domain-separated byte stream:
//!
//! ```text
//! id = sha256(domain_prefix || canonical_bytes)
//! ```
//!
//! The `domain_prefix` ensures that the same canonical bytes used for two
//! different artifact kinds (e.g. a packet vs. a receipt) produce distinct
//! IDs. Domains are pinned per `docs/implementation/phase0.md` §0B and must
//! never be reused.
//!
//! Phase 0 §0L pins `VerifierId` to the *semantics* domain (a verifier is a
//! kind of code-ready semantics), so `VerifierId` and `SemanticsId` share a
//! domain prefix by design.
//!
//! Phase 1 §1C adds three more domains for the replay layer:
//! `OPOCH:state:v0\0`, `OPOCH:action:v0\0`, `OPOCH:trace:v0\0` — and their
//! typed IDs `StateId`, `ActionId`, `TraceId`.

mod ids;
mod sha256;

pub use ids::{
    hash_action, hash_packet, hash_predicate, hash_receipt, hash_semantics, hash_state,
    hash_substrate, hash_trace, hash_witness, ActionId, Hash256, HashError, PacketId, PredicateId,
    ReceiptId, SemanticsId, StateId, SubstrateId, TraceId, VerifierId, WitnessId,
};
pub use sha256::{sha256, sha256_with_domain};
