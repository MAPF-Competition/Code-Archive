//! OPOCH kernel core.
//!
//! Per `docs/anchors/02_engg_anchor.md` §0, this crate hosts the deterministic
//! substrate of the kernel: canonical bytes, domain-separated hashes, packet
//! envelope, receipt schemas, witness types, and verifier identity. It contains
//! no domain-specific solver logic; warehouse MAPF/LoRR lives in a separate
//! adapter crate landed in Phase 4.
//!
//! Phase 0 commits 1–2 of `docs/implementation/phase0.md` ship the canonical
//! self-delimiting byte format (§0A) and domain-separated hashes + typed IDs
//! (§0B). Packet envelope, witness types, and receipts arrive in later
//! commits.

pub mod canonical;
pub mod closure;
pub mod forcing;
pub mod hash;
pub mod info_matrix;
pub mod packet;
pub mod receipt;
pub mod replay;
pub mod semantics;
pub mod toy;
pub mod walsh;
pub mod witness;

pub use canonical::{
    assert_canonical, decode_cvalue, encode_cvalue, CValue, CanonicalEncode, CanonicalError,
};
pub use hash::{
    hash_action, hash_packet, hash_predicate, hash_receipt, hash_semantics, hash_state,
    hash_substrate, hash_trace, hash_witness, ActionId, Hash256, HashError, PacketId, PredicateId,
    ReceiptId, SemanticsId, StateId, SubstrateId, TraceId, VerifierId, WitnessId,
};
