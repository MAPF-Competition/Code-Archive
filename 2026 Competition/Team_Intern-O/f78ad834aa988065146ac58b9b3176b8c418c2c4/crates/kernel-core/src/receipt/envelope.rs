//! Receipt envelope and shared claim/check vocabulary.
//!
//! Per `docs/implementation/phase0.md` §0E.
//!
//! The receipt envelope is the deterministic, hashable claim an externally
//! reproducible verifier can rebuild. **No wall-clock timestamps**, **no
//! machine names**, **no absolute paths** appear in canonical bytes per
//! §0Q. Optional display metadata is *not* encoded into `canonical_value`.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{Hash256, PacketId, ReceiptId, SemanticsId, SubstrateId, VerifierId, WitnessId};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReceiptEnvelope {
    pub receipt_version: String,
    pub receipt_kind: ReceiptKind,

    pub packet_id: PacketId,
    pub semantics_id: SemanticsId,
    pub substrate_id: Option<SubstrateId>,
    pub witness_id: Option<WitnessId>,
    pub verifier_id: VerifierId,

    pub status: ReceiptStatus,
    pub claims: Vec<Claim>,
    pub checks: Vec<Check>,
    pub artifacts: Vec<ArtifactRef>,

    pub canonical_payload: CValue,
}

impl ReceiptEnvelope {
    /// Compute the `ReceiptId` from this envelope's canonical bytes.
    pub fn receipt_id(&self) -> Result<ReceiptId, crate::canonical::CanonicalError> {
        let bytes = self.canonical_bytes()?;
        Ok(ReceiptId::from_canonical_bytes(&bytes))
    }
}

impl CanonicalEncode for ReceiptEnvelope {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ReceiptEnvelope".into(),
            fields: vec![
                (
                    "artifacts".into(),
                    CValue::List(self.artifacts.iter().map(|a| a.canonical_value()).collect()),
                ),
                ("canonical_payload".into(), self.canonical_payload.clone()),
                (
                    "checks".into(),
                    CValue::List(self.checks.iter().map(|c| c.canonical_value()).collect()),
                ),
                (
                    "claims".into(),
                    CValue::List(self.claims.iter().map(|c| c.canonical_value()).collect()),
                ),
                ("packet_id".into(), self.packet_id.canonical_value()),
                ("receipt_kind".into(), self.receipt_kind.canonical_value()),
                (
                    "receipt_version".into(),
                    CValue::Text(self.receipt_version.clone()),
                ),
                ("semantics_id".into(), self.semantics_id.canonical_value()),
                ("status".into(), self.status.canonical_value()),
                (
                    "substrate_id".into(),
                    opt_id(self.substrate_id.as_ref().map(|s| s.canonical_value())),
                ),
                ("verifier_id".into(), self.verifier_id.canonical_value()),
                (
                    "witness_id".into(),
                    opt_id(self.witness_id.as_ref().map(|w| w.canonical_value())),
                ),
            ],
        }
    }
}

fn opt_id(v: Option<CValue>) -> CValue {
    v.unwrap_or(CValue::Null)
}

// ---------------------------------------------------------------------------
// ReceiptKind
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReceiptKind {
    PacketCanonicalization,
    SemanticsManifest,
    SubstrateBuild,
    ReplayVerification,
    OptimalityVerification,
    WalshVerification,
    KernelRun,
}

impl ReceiptKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::PacketCanonicalization => "packet_canonicalization",
            Self::SemanticsManifest => "semantics_manifest",
            Self::SubstrateBuild => "substrate_build",
            Self::ReplayVerification => "replay_verification",
            Self::OptimalityVerification => "optimality_verification",
            Self::WalshVerification => "walsh_verification",
            Self::KernelRun => "kernel_run",
        }
    }
}

impl CanonicalEncode for ReceiptKind {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.as_str().to_string())
    }
}

// ---------------------------------------------------------------------------
// ReceiptStatus
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReceiptStatus {
    Pass,
    Fail,
    Error,
    Incomplete,
}

impl ReceiptStatus {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Fail => "fail",
            Self::Error => "error",
            Self::Incomplete => "incomplete",
        }
    }
}

impl CanonicalEncode for ReceiptStatus {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.as_str().to_string())
    }
}

// ---------------------------------------------------------------------------
// Claim + ClaimType
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Claim {
    pub claim_type: ClaimType,
    pub value: CValue,
    pub support: Vec<Hash256>,
}

impl CanonicalEncode for Claim {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "Claim".into(),
            fields: vec![
                ("claim_type".into(), self.claim_type.canonical_value()),
                (
                    "support".into(),
                    CValue::List(self.support.iter().map(|h| h.canonical_value()).collect()),
                ),
                ("value".into(), self.value.clone()),
            ],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClaimType {
    PacketCanonical,
    GoalInPrimitiveLanguage,
    ScoreInPrimitiveLanguage,
    BoundedPacket,
    NoNondeterministicMetadata,
    SemanticsManifestComplete,
    TransitionSemanticsHashed,
    LegalitySemanticsHashed,
    GoalSemanticsHashed,
    ScoreSemanticsHashed,
    ReplaySemanticsHashed,
    ReplayPass,
    DualPass,
    OptimalityPass,
    HadamardResidualZero,
    Custom(String),
}

impl ClaimType {
    pub fn as_str(&self) -> &str {
        match self {
            Self::PacketCanonical => "packet_canonical",
            Self::GoalInPrimitiveLanguage => "goal_in_primitive_language",
            Self::ScoreInPrimitiveLanguage => "score_in_primitive_language",
            Self::BoundedPacket => "bounded_packet",
            Self::NoNondeterministicMetadata => "no_nondeterministic_metadata",
            Self::SemanticsManifestComplete => "semantics_manifest_complete",
            Self::TransitionSemanticsHashed => "transition_semantics_hashed",
            Self::LegalitySemanticsHashed => "legality_semantics_hashed",
            Self::GoalSemanticsHashed => "goal_semantics_hashed",
            Self::ScoreSemanticsHashed => "score_semantics_hashed",
            Self::ReplaySemanticsHashed => "replay_semantics_hashed",
            Self::ReplayPass => "replay_pass",
            Self::DualPass => "dual_pass",
            Self::OptimalityPass => "optimality_pass",
            Self::HadamardResidualZero => "hadamard_residual_zero",
            Self::Custom(s) => s.as_str(),
        }
    }
}

impl CanonicalEncode for ClaimType {
    fn canonical_value(&self) -> CValue {
        CValue::Text(self.as_str().to_string())
    }
}

// ---------------------------------------------------------------------------
// Check
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Check {
    pub name: String,
    pub status: ReceiptStatus,
    pub expected: Option<CValue>,
    pub observed: Option<CValue>,
    pub evidence_hash: Option<Hash256>,
}

impl CanonicalEncode for Check {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "Check".into(),
            fields: vec![
                (
                    "evidence_hash".into(),
                    self.evidence_hash
                        .as_ref()
                        .map(|h| h.canonical_value())
                        .unwrap_or(CValue::Null),
                ),
                (
                    "expected".into(),
                    self.expected.clone().unwrap_or(CValue::Null),
                ),
                ("name".into(), CValue::Text(self.name.clone())),
                (
                    "observed".into(),
                    self.observed.clone().unwrap_or(CValue::Null),
                ),
                ("status".into(), self.status.canonical_value()),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// ArtifactRef
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ArtifactRef {
    pub name: String,
    pub kind: String,
    pub hash: Hash256,
}

impl CanonicalEncode for ArtifactRef {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ArtifactRef".into(),
            fields: vec![
                ("hash".into(), self.hash.canonical_value()),
                ("kind".into(), CValue::Text(self.kind.clone())),
                ("name".into(), CValue::Text(self.name.clone())),
            ],
        }
    }
}
