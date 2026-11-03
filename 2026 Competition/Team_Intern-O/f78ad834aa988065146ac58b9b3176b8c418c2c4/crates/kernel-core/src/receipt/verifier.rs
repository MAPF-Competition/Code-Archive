//! Verifier identity and versioning.
//!
//! Per `docs/implementation/phase0.md` §0L.
//!
//! `VerifierId = hash_semantics(canonical(VerifierManifest))` — a verifier
//! is a kind of code-ready semantics, so it shares the semantics domain
//! prefix (commit 2 / phase0.md §0B). Wall-clock build time, hostname, and
//! absolute build path are deliberately excluded from canonical bytes.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{Hash256, VerifierId};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifierManifest {
    pub verifier_name: String,
    pub verifier_version: String,
    /// Optional. Display metadata only — does NOT make canonical bytes
    /// machine-dependent. If included it must be a deterministic git
    /// commit hash, not a generated build identifier.
    pub git_commit: Option<String>,
    pub build_profile: String,
    /// Hash of the verifier source manifest (a `SourceManifest`-shaped
    /// content hash list). Identifies *what* the verifier is built from.
    pub source_hash: Hash256,
    pub supported_receipt_versions: Vec<String>,
}

impl VerifierManifest {
    pub fn id(&self) -> Result<VerifierId, crate::canonical::CanonicalError> {
        let bytes = self.canonical_bytes()?;
        Ok(VerifierId::from_canonical_bytes(&bytes))
    }
}

impl CanonicalEncode for VerifierManifest {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "VerifierManifest".into(),
            fields: vec![
                (
                    "build_profile".into(),
                    CValue::Text(self.build_profile.clone()),
                ),
                (
                    "git_commit".into(),
                    self.git_commit
                        .as_ref()
                        .map(|s| CValue::Text(s.clone()))
                        .unwrap_or(CValue::Null),
                ),
                ("source_hash".into(), self.source_hash.canonical_value()),
                (
                    "supported_receipt_versions".into(),
                    CValue::List(
                        self.supported_receipt_versions
                            .iter()
                            .map(|v| CValue::Text(v.clone()))
                            .collect(),
                    ),
                ),
                (
                    "verifier_name".into(),
                    CValue::Text(self.verifier_name.clone()),
                ),
                (
                    "verifier_version".into(),
                    CValue::Text(self.verifier_version.clone()),
                ),
            ],
        }
    }
}
