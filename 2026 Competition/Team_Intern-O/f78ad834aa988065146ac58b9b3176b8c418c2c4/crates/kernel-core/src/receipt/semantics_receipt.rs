//! Semantics manifest receipt builder.
//!
//! Per `docs/implementation/phase0.md` §0G. Pins the identity of the
//! code-ready semantics so any later receipt referencing this
//! `SemanticsId` is talking about *exactly these* hashes.

use crate::canonical::{CValue, CanonicalEncode, CanonicalError};
use crate::hash::{PacketId, SemanticsId, VerifierId};
use crate::packet::SemanticsManifest;

use super::envelope::{Claim, ClaimType, ReceiptEnvelope, ReceiptKind, ReceiptStatus};

const RECEIPT_VERSION: &str = "0.1.0";

/// Build a semantics-manifest receipt that asserts the manifest is
/// well-formed and content-addressable. Phase 0 does not yet assert
/// anything about the semantic *correctness* of the hashed code — the
/// claim is purely "these are the hashes we pin to".
pub fn build_semantics_receipt(
    sem: &SemanticsManifest,
    packet_id: PacketId,
    verifier_id: VerifierId,
) -> Result<ReceiptEnvelope, CanonicalError> {
    let bytes = sem.canonical_bytes()?;
    let semantics_id = SemanticsId::from_canonical_bytes(&bytes);

    let support = vec![*semantics_id.as_hash()];

    let claims = vec![
        Claim {
            claim_type: ClaimType::SemanticsManifestComplete,
            value: CValue::Bool(true),
            support: support.clone(),
        },
        Claim {
            claim_type: ClaimType::TransitionSemanticsHashed,
            value: sem.transition_semantics_hash.canonical_value(),
            support: support.clone(),
        },
        Claim {
            claim_type: ClaimType::LegalitySemanticsHashed,
            value: sem.legality_semantics_hash.canonical_value(),
            support: support.clone(),
        },
        Claim {
            claim_type: ClaimType::GoalSemanticsHashed,
            value: sem.goal_semantics_hash.canonical_value(),
            support: support.clone(),
        },
        Claim {
            claim_type: ClaimType::ScoreSemanticsHashed,
            value: sem.score_semantics_hash.canonical_value(),
            support: support.clone(),
        },
        Claim {
            claim_type: ClaimType::ReplaySemanticsHashed,
            value: sem.replay_semantics_hash.canonical_value(),
            support,
        },
    ];

    Ok(ReceiptEnvelope {
        receipt_version: RECEIPT_VERSION.into(),
        receipt_kind: ReceiptKind::SemanticsManifest,
        packet_id,
        semantics_id,
        substrate_id: None,
        witness_id: None,
        verifier_id,
        status: ReceiptStatus::Pass,
        claims,
        checks: Vec::new(),
        artifacts: Vec::new(),
        canonical_payload: CValue::Null,
    })
}
