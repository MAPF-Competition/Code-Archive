//! Source and semantics manifests.
//!
//! Per `docs/implementation/phase0.md` §0C. The source manifest pins the
//! exact bytes of every input (map files, agent files, task files, …) by
//! content hash, **without** including absolute local paths, modification
//! times, or other host-specific metadata. The semantics manifest pins the
//! identity of the code-ready semantics: the schemas, transition rule,
//! legality predicate, goal expression, score expression, and replay
//! verifier. Together they let a future receipt say *exactly which inputs*
//! and *exactly which semantics* it ran against.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::Hash256;

// ---------------------------------------------------------------------------
// SourceManifest
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SourceManifest {
    /// On-disk source files. Must be sorted by `logical_path` and have
    /// unique paths (validated by `validate_packet`).
    pub files: Vec<SourceFile>,
    /// Inline blobs. Same sort + unique invariants apply.
    pub inline_blobs: Vec<SourceBlob>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SourceFile {
    pub logical_path: String,
    pub content_hash: Hash256,
    pub byte_len: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SourceBlob {
    pub logical_path: String,
    pub content_hash: Hash256,
    pub byte_len: u64,
}

impl CanonicalEncode for SourceManifest {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "SourceManifest".into(),
            fields: vec![
                (
                    "files".into(),
                    CValue::List(self.files.iter().map(|f| f.canonical_value()).collect()),
                ),
                (
                    "inline_blobs".into(),
                    CValue::List(
                        self.inline_blobs
                            .iter()
                            .map(|b| b.canonical_value())
                            .collect(),
                    ),
                ),
            ],
        }
    }
}

impl CanonicalEncode for SourceFile {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "SourceFile".into(),
            fields: vec![
                ("byte_len".into(), CValue::U64(self.byte_len)),
                ("content_hash".into(), self.content_hash.canonical_value()),
                (
                    "logical_path".into(),
                    CValue::Text(self.logical_path.clone()),
                ),
            ],
        }
    }
}

impl CanonicalEncode for SourceBlob {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "SourceBlob".into(),
            fields: vec![
                ("byte_len".into(), CValue::U64(self.byte_len)),
                ("content_hash".into(), self.content_hash.canonical_value()),
                (
                    "logical_path".into(),
                    CValue::Text(self.logical_path.clone()),
                ),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// SemanticsManifest
// ---------------------------------------------------------------------------

/// Pinned identity of every code-ready semantic surface (schemas, transition,
/// legality, goal, score, replay). For future receipts to claim a property
/// of *the* semantics, they reference these hashes — any change to the
/// semantics produces a different `SemanticsId` and invalidates old
/// receipts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SemanticsManifest {
    pub state_schema_hash: Hash256,
    pub action_schema_hash: Hash256,
    pub transition_semantics_hash: Hash256,
    pub legality_semantics_hash: Hash256,
    pub goal_semantics_hash: Hash256,
    pub score_semantics_hash: Hash256,
    pub replay_semantics_hash: Hash256,
}

impl CanonicalEncode for SemanticsManifest {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "SemanticsManifest".into(),
            fields: vec![
                (
                    "action_schema_hash".into(),
                    self.action_schema_hash.canonical_value(),
                ),
                (
                    "goal_semantics_hash".into(),
                    self.goal_semantics_hash.canonical_value(),
                ),
                (
                    "legality_semantics_hash".into(),
                    self.legality_semantics_hash.canonical_value(),
                ),
                (
                    "replay_semantics_hash".into(),
                    self.replay_semantics_hash.canonical_value(),
                ),
                (
                    "score_semantics_hash".into(),
                    self.score_semantics_hash.canonical_value(),
                ),
                (
                    "state_schema_hash".into(),
                    self.state_schema_hash.canonical_value(),
                ),
                (
                    "transition_semantics_hash".into(),
                    self.transition_semantics_hash.canonical_value(),
                ),
            ],
        }
    }
}
