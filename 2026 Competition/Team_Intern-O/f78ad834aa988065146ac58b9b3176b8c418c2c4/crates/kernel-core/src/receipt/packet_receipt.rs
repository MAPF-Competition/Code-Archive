//! Packet canonicalization receipt builder.
//!
//! Per `docs/implementation/phase0.md` §0F. Wraps the §0F validation logic
//! from `crate::packet::validate` into a full `ReceiptEnvelope`.
//!
//! On success: status = Pass, claims include PacketCanonical,
//! GoalInPrimitiveLanguage, ScoreInPrimitiveLanguage, BoundedPacket,
//! NoNondeterministicMetadata. On failure: status = Fail, every accumulated
//! `PacketError` is converted into a `Check` with status = Fail.
//!
//! `NoNondeterministicMetadata` is a *structural* claim by the canonical
//! type system: `CValue` has no float / wallclock / hostname variants, so
//! the absence of those fields is enforced by construction (phase0.md
//! §0Q). The receipt asserts this as a Pass claim.

use crate::canonical::{CanonicalEncode, CanonicalError};
use crate::hash::{PacketId, SemanticsId, VerifierId};
use crate::packet::{validate_packet, PacketEnvelope, PacketError};

use super::envelope::{Check, Claim, ClaimType, ReceiptEnvelope, ReceiptKind, ReceiptStatus};

const RECEIPT_VERSION: &str = "0.1.0";

#[derive(Debug)]
pub enum BuildError {
    Encoding(CanonicalError),
}

impl From<CanonicalError> for BuildError {
    fn from(e: CanonicalError) -> Self {
        Self::Encoding(e)
    }
}

impl std::fmt::Display for BuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Encoding(e) => write!(f, "canonical encoding failed: {e}"),
        }
    }
}

impl std::error::Error for BuildError {}

/// Build a packet canonicalization receipt for `env` per phase0.md §0F.
pub fn build_packet_receipt(
    env: &PacketEnvelope,
    verifier_id: VerifierId,
) -> Result<ReceiptEnvelope, BuildError> {
    let packet_bytes = env.canonical_bytes()?;
    let packet_id = PacketId::from_canonical_bytes(&packet_bytes);
    let semantics_bytes = env.semantics_manifest.canonical_bytes()?;
    let semantics_id = SemanticsId::from_canonical_bytes(&semantics_bytes);

    let validation = validate_packet(env);

    let mut claims: Vec<Claim> = Vec::new();
    let mut checks: Vec<Check> = Vec::new();
    let status: ReceiptStatus;

    match &validation {
        Ok(()) => {
            status = ReceiptStatus::Pass;
            // All five §0F success claims:
            for ct in [
                ClaimType::PacketCanonical,
                ClaimType::GoalInPrimitiveLanguage,
                ClaimType::ScoreInPrimitiveLanguage,
                ClaimType::BoundedPacket,
                ClaimType::NoNondeterministicMetadata,
            ] {
                claims.push(Claim {
                    claim_type: ct,
                    value: crate::canonical::CValue::Bool(true),
                    support: vec![*packet_id.as_hash()],
                });
            }
        }
        Err(errors) => {
            status = ReceiptStatus::Fail;
            for err in errors {
                checks.push(packet_error_to_check(err));
            }
        }
    }

    Ok(ReceiptEnvelope {
        receipt_version: RECEIPT_VERSION.into(),
        receipt_kind: ReceiptKind::PacketCanonicalization,
        packet_id,
        semantics_id,
        substrate_id: None,
        witness_id: None,
        verifier_id,
        status,
        claims,
        checks,
        artifacts: Vec::new(),
        canonical_payload: crate::canonical::CValue::Null,
    })
}

fn packet_error_to_check(err: &PacketError) -> Check {
    let name = match err {
        PacketError::EncodingFailed(_) => "EncodingFailed",
        PacketError::NonCanonicalEncoding(_) => "NonCanonicalBytes",
        PacketError::UnboundedPacket => "UnboundedPacket",
        PacketError::DuplicatePrimitiveId(_) => "DuplicatePrimitiveId",
        PacketError::UnknownGoalPrimitiveRef(_) => "UnknownGoalPrimitiveRef",
        PacketError::UnknownScorePrimitiveRef(_) => "UnknownScorePrimitiveRef",
        PacketError::UnsortedSourceManifest { .. } => "UnsortedSourceManifest",
        PacketError::DuplicateSourceManifestPath { .. } => "DuplicateSourceManifestPath",
    };
    Check {
        name: name.into(),
        status: ReceiptStatus::Fail,
        expected: None,
        observed: Some(crate::canonical::CValue::Text(err.to_string())),
        evidence_hash: None,
    }
}
