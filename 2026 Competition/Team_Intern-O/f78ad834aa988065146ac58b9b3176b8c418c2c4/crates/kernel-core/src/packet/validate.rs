//! Packet validation pre-flight (`docs/implementation/phase0.md` §0F).
//!
//! Runs the §0F checks that a packet canonicalization receipt would assert.
//! Phase 0 commit 3 ships the validation logic only; commit 4 wraps the
//! results into a full `ReceiptEnvelope`.
//!
//! Checks:
//!
//! 1. **NonCanonicalEncoding** — packet must round-trip through canonical
//!    encode/decode/encode.
//! 2. **UnboundedPacket** — `BoundManifest` must declare at least one size
//!    bound (engg anchor §15.1).
//! 3. **DuplicatePrimitiveId** — primitive IDs must be unique.
//! 4. **UnknownGoalPrimitiveRef** — `GoalManifest.primitive_refs` ⊆
//!    `PrimitiveRegistry.primitives.id`.
//! 5. **UnknownScorePrimitiveRef** — same for `ScoreManifest.primitive_refs`.
//! 6. **UnsortedSourceManifest** — `SourceManifest.files` and `inline_blobs`
//!    must be sorted by `logical_path` and have unique paths.
//!
//! All errors are collected and returned together so the caller sees the
//! full picture in one pass.

use std::collections::{HashMap, HashSet};

use crate::canonical::{assert_canonical, CanonicalEncode, CanonicalError};

use super::envelope::PacketEnvelope;
use super::manifest::SourceManifest;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PacketError {
    /// Encoding the canonical value of the envelope failed (e.g. a sub-field
    /// produced an unsorted `Map` or duplicate struct field).
    EncodingFailed(CanonicalError),
    /// Encoded bytes did not pass `assert_canonical` round-trip.
    NonCanonicalEncoding(CanonicalError),
    /// `BoundManifest` had no size-limiting field set.
    UnboundedPacket,
    /// Two `PrimitiveDecl`s shared the same `id`.
    DuplicatePrimitiveId(String),
    /// `GoalManifest.primitive_refs` named an ID not declared in the
    /// `PrimitiveRegistry`.
    UnknownGoalPrimitiveRef(String),
    /// `ScoreManifest.primitive_refs` named an ID not declared in the
    /// `PrimitiveRegistry`.
    UnknownScorePrimitiveRef(String),
    /// Source files / inline blobs were not sorted by `logical_path`, or two
    /// entries shared the same path.
    UnsortedSourceManifest {
        section: SourceManifestSection,
        offending_path: String,
    },
    DuplicateSourceManifestPath {
        section: SourceManifestSection,
        path: String,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SourceManifestSection {
    Files,
    InlineBlobs,
}

impl std::fmt::Display for PacketError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EncodingFailed(e) => write!(f, "canonical encoding failed: {e}"),
            Self::NonCanonicalEncoding(e) => {
                write!(f, "non-canonical packet bytes: {e}")
            }
            Self::UnboundedPacket => write!(
                f,
                "packet has no size bound (horizon, max_steps, window_len, or disclosure_limit must be set)"
            ),
            Self::DuplicatePrimitiveId(id) => {
                write!(f, "duplicate primitive id `{id}`")
            }
            Self::UnknownGoalPrimitiveRef(id) => write!(
                f,
                "goal references primitive `{id}` which is not declared in the primitive manifest"
            ),
            Self::UnknownScorePrimitiveRef(id) => write!(
                f,
                "score references primitive `{id}` which is not declared in the primitive manifest"
            ),
            Self::UnsortedSourceManifest {
                section,
                offending_path,
            } => write!(
                f,
                "source manifest {section:?} not sorted by logical_path; offender: `{offending_path}`"
            ),
            Self::DuplicateSourceManifestPath { section, path } => write!(
                f,
                "source manifest {section:?} contains duplicate logical_path `{path}`"
            ),
        }
    }
}

impl std::error::Error for PacketError {}

/// Run all `§0F` packet-canonicalization checks on `env`. Returns
/// `Ok(())` if every check passes; otherwise returns every accumulated
/// error so the caller sees them in one pass.
pub fn validate_packet(env: &PacketEnvelope) -> Result<(), Vec<PacketError>> {
    let mut errs = Vec::new();

    // 1. Canonical encoding round-trip.
    match env.canonical_bytes() {
        Ok(bytes) => {
            if let Err(e) = assert_canonical(&bytes) {
                errs.push(PacketError::NonCanonicalEncoding(e));
            }
        }
        Err(e) => errs.push(PacketError::EncodingFailed(e)),
    }

    // 2. Bounded packet.
    if env.bound_manifest.is_unbounded() {
        errs.push(PacketError::UnboundedPacket);
    }

    // 3. Unique primitive IDs (and build the lookup set used by 4 and 5).
    let mut seen: HashMap<&str, ()> = HashMap::new();
    let mut duplicates_seen: HashSet<&str> = HashSet::new();
    for p in &env.primitive_manifest.primitives {
        if seen.insert(p.id.as_str(), ()).is_some() && duplicates_seen.insert(p.id.as_str()) {
            errs.push(PacketError::DuplicatePrimitiveId(p.id.as_str().to_string()));
        }
    }
    let primitives: HashSet<&str> = seen.keys().copied().collect();

    // 4. Goal refs ⊆ primitive ids.
    for r in &env.goal_manifest.primitive_refs {
        if !primitives.contains(r.as_str()) {
            errs.push(PacketError::UnknownGoalPrimitiveRef(r.clone()));
        }
    }

    // 5. Score refs ⊆ primitive ids.
    for r in &env.score_manifest.primitive_refs {
        if !primitives.contains(r.as_str()) {
            errs.push(PacketError::UnknownScorePrimitiveRef(r.clone()));
        }
    }

    // 6. Source manifest sorted + unique.
    check_source_manifest(&env.source_manifest, &mut errs);

    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

fn check_source_manifest(sm: &SourceManifest, errs: &mut Vec<PacketError>) {
    // Files
    let files_paths: Vec<&str> = sm.files.iter().map(|f| f.logical_path.as_str()).collect();
    check_sorted_unique_paths(&files_paths, SourceManifestSection::Files, errs);
    // Inline blobs
    let blob_paths: Vec<&str> = sm
        .inline_blobs
        .iter()
        .map(|b| b.logical_path.as_str())
        .collect();
    check_sorted_unique_paths(&blob_paths, SourceManifestSection::InlineBlobs, errs);
}

fn check_sorted_unique_paths(
    paths: &[&str],
    section: SourceManifestSection,
    errs: &mut Vec<PacketError>,
) {
    for window in paths.windows(2) {
        match window[0].cmp(window[1]) {
            std::cmp::Ordering::Less => {}
            std::cmp::Ordering::Equal => {
                errs.push(PacketError::DuplicateSourceManifestPath {
                    section,
                    path: window[1].to_string(),
                });
            }
            std::cmp::Ordering::Greater => {
                errs.push(PacketError::UnsortedSourceManifest {
                    section,
                    offending_path: window[1].to_string(),
                });
            }
        }
    }
}
