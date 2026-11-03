//! Thin SHA-256 wrappers.

use sha2::{Digest, Sha256};

/// Raw SHA-256 of a byte slice.
///
/// Use only for low-level needs (e.g. testing against published SHA-256 test
/// vectors). For content-addressable IDs, prefer the domain-separated
/// `hash_*` helpers in [`super::ids`].
pub fn sha256(bytes: &[u8]) -> [u8; 32] {
    let mut hasher = Sha256::new();
    hasher.update(bytes);
    hasher.finalize().into()
}

/// SHA-256 over `domain || bytes`.
///
/// The domain prefix prevents accidental collisions between hashes of
/// different artifact kinds. See `docs/implementation/phase0.md` §0B.
pub fn sha256_with_domain(domain: &[u8], bytes: &[u8]) -> [u8; 32] {
    let mut hasher = Sha256::new();
    hasher.update(domain);
    hasher.update(bytes);
    hasher.finalize().into()
}
