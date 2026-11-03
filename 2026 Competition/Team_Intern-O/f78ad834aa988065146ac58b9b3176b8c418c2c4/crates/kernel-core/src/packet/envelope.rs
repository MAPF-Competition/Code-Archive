//! Domain-neutral packet envelope.
//!
//! Per `docs/implementation/phase0.md` §0C. Every domain packet (warehouse
//! MAPF/LoRR, ARC, …) fits into this outer structure. Domain-specific data
//! lives in `domain_payload` as a `CValue`; the rest of the envelope is
//! shared across all domains.

use crate::canonical::{CValue, CanonicalEncode};
use crate::semantics::PrimitiveRegistry;

use super::bound::BoundManifest;
use super::goal::GoalManifest;
use super::manifest::{SemanticsManifest, SourceManifest};
use super::policy::CanonicalizationPolicy;
use super::score::ScoreManifest;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PacketEnvelope {
    pub schema_version: String,
    pub domain: String,
    pub instance_id: String,

    pub source_manifest: SourceManifest,
    pub semantics_manifest: SemanticsManifest,
    /// Field name preserved across the Phase 0 → Phase 1 schema migration
    /// per the locked decision; the type is now `PrimitiveRegistry` (the
    /// Phase 1 §1A name) but the wire/canonical field name remains
    /// `primitive_manifest`.
    pub primitive_manifest: PrimitiveRegistry,
    pub goal_manifest: GoalManifest,
    pub score_manifest: ScoreManifest,
    pub bound_manifest: BoundManifest,

    pub domain_payload: CValue,
    pub canonicalization_policy: CanonicalizationPolicy,
}

impl CanonicalEncode for PacketEnvelope {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "PacketEnvelope".into(),
            fields: vec![
                (
                    "bound_manifest".into(),
                    self.bound_manifest.canonical_value(),
                ),
                (
                    "canonicalization_policy".into(),
                    self.canonicalization_policy.canonical_value(),
                ),
                ("domain".into(), CValue::Text(self.domain.clone())),
                ("domain_payload".into(), self.domain_payload.clone()),
                ("goal_manifest".into(), self.goal_manifest.canonical_value()),
                ("instance_id".into(), CValue::Text(self.instance_id.clone())),
                (
                    "primitive_manifest".into(),
                    self.primitive_manifest.canonical_value(),
                ),
                (
                    "schema_version".into(),
                    CValue::Text(self.schema_version.clone()),
                ),
                (
                    "score_manifest".into(),
                    self.score_manifest.canonical_value(),
                ),
                (
                    "semantics_manifest".into(),
                    self.semantics_manifest.canonical_value(),
                ),
                (
                    "source_manifest".into(),
                    self.source_manifest.canonical_value(),
                ),
            ],
        }
    }
}
