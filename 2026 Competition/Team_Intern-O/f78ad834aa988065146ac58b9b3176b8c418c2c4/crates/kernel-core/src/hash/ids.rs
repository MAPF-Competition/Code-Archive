//! Hash256, typed IDs, and domain-separated hash helpers.

use std::fmt;

use crate::canonical::{CValue, CanonicalEncode};

use super::sha256::sha256_with_domain;

// ---------------------------------------------------------------------------
// Domains. NEVER reuse across kinds — see phase0.md §0B.
// ---------------------------------------------------------------------------

const DOMAIN_PACKET: &[u8] = b"OPOCH:packet:v0\0";
const DOMAIN_SEMANTICS: &[u8] = b"OPOCH:semantics:v0\0";
const DOMAIN_SUBSTRATE: &[u8] = b"OPOCH:substrate:v0\0";
const DOMAIN_WITNESS: &[u8] = b"OPOCH:witness:v0\0";
const DOMAIN_RECEIPT: &[u8] = b"OPOCH:receipt:v0\0";
// Phase 1 §1C additions: state / action / trace identities.
const DOMAIN_STATE: &[u8] = b"OPOCH:state:v0\0";
const DOMAIN_ACTION: &[u8] = b"OPOCH:action:v0\0";
const DOMAIN_TRACE: &[u8] = b"OPOCH:trace:v0\0";
// Phase 2 §2A: closure-substrate predicate identity.
const DOMAIN_PREDICATE: &[u8] = b"OPOCH:predicate:v0\0";

// ---------------------------------------------------------------------------
// HashError
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HashError {
    /// Input hex string had an odd number of characters.
    OddHexLength,
    /// Input hex string contained a non-hex byte.
    InvalidHexChar(u8),
    /// Input hex string had the wrong length for a `Hash256` (must be 64).
    WrongHexLength { expected: usize, got: usize },
}

impl fmt::Display for HashError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OddHexLength => write!(f, "hex string has odd length"),
            Self::InvalidHexChar(b) => write!(f, "invalid hex character 0x{b:02X}"),
            Self::WrongHexLength { expected, got } => {
                write!(f, "hex decodes to {got} bytes, expected {expected}")
            }
        }
    }
}

impl std::error::Error for HashError {}

// ---------------------------------------------------------------------------
// Hash256
// ---------------------------------------------------------------------------

/// 32-byte content-addressable identifier.
#[derive(Copy, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Hash256([u8; 32]);

impl Hash256 {
    pub const fn new(bytes: [u8; 32]) -> Self {
        Self(bytes)
    }

    pub fn as_bytes(&self) -> &[u8; 32] {
        &self.0
    }

    pub fn into_bytes(self) -> [u8; 32] {
        self.0
    }

    pub fn to_hex(&self) -> String {
        let mut s = String::with_capacity(64);
        for b in &self.0 {
            s.push(nibble_to_hex(b >> 4));
            s.push(nibble_to_hex(b & 0xF));
        }
        s
    }

    pub fn from_hex(hex: &str) -> Result<Self, HashError> {
        let bytes = hex.as_bytes();
        if bytes.len() % 2 != 0 {
            return Err(HashError::OddHexLength);
        }
        if bytes.len() != 64 {
            return Err(HashError::WrongHexLength {
                expected: 64,
                got: bytes.len(),
            });
        }
        let mut out = [0u8; 32];
        for (i, chunk) in bytes.chunks(2).enumerate() {
            let high = hex_digit(chunk[0])?;
            let low = hex_digit(chunk[1])?;
            out[i] = (high << 4) | low;
        }
        Ok(Self(out))
    }
}

impl fmt::Debug for Hash256 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Hash256({})", self.to_hex())
    }
}

impl fmt::Display for Hash256 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_hex())
    }
}

impl CanonicalEncode for Hash256 {
    fn canonical_value(&self) -> CValue {
        CValue::Bytes(self.0.to_vec())
    }
}

fn nibble_to_hex(n: u8) -> char {
    match n {
        0..=9 => (b'0' + n) as char,
        10..=15 => (b'a' + n - 10) as char,
        _ => unreachable!("nibble_to_hex fed value > 15"),
    }
}

fn hex_digit(b: u8) -> Result<u8, HashError> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        _ => Err(HashError::InvalidHexChar(b)),
    }
}

// ---------------------------------------------------------------------------
// Domain-separated hash helpers
// ---------------------------------------------------------------------------

pub fn hash_packet(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_PACKET, bytes))
}

pub fn hash_semantics(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_SEMANTICS, bytes))
}

pub fn hash_substrate(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_SUBSTRATE, bytes))
}

pub fn hash_witness(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_WITNESS, bytes))
}

pub fn hash_receipt(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_RECEIPT, bytes))
}

pub fn hash_state(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_STATE, bytes))
}

pub fn hash_action(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_ACTION, bytes))
}

pub fn hash_trace(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_TRACE, bytes))
}

pub fn hash_predicate(bytes: &[u8]) -> Hash256 {
    Hash256(sha256_with_domain(DOMAIN_PREDICATE, bytes))
}

// ---------------------------------------------------------------------------
// Typed IDs
// ---------------------------------------------------------------------------

macro_rules! typed_id {
    ($(#[$meta:meta])* $name:ident, $domain:expr) => {
        $(#[$meta])*
        #[derive(Copy, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub Hash256);

        impl $name {
            pub const fn new(hash: Hash256) -> Self {
                Self(hash)
            }

            /// Compute the ID by hashing canonical bytes under this kind's
            /// domain prefix.
            pub fn from_canonical_bytes(bytes: &[u8]) -> Self {
                Self(Hash256(sha256_with_domain($domain, bytes)))
            }

            pub fn as_hash(&self) -> &Hash256 {
                &self.0
            }
        }

        impl fmt::Debug for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(f, "{}({})", stringify!($name), self.0.to_hex())
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                fmt::Display::fmt(&self.0, f)
            }
        }

        impl CanonicalEncode for $name {
            fn canonical_value(&self) -> CValue {
                self.0.canonical_value()
            }
        }
    };
}

typed_id!(
    /// Identity of a canonical packet envelope (phase0.md §0B).
    PacketId,
    DOMAIN_PACKET
);
typed_id!(
    /// Identity of a code-ready semantics manifest (phase0.md §0B).
    SemanticsId,
    DOMAIN_SEMANTICS
);
typed_id!(
    /// Identity of a compiled closure substrate (phase0.md §0B).
    SubstrateId,
    DOMAIN_SUBSTRATE
);
typed_id!(
    /// Identity of a witness (action stream, assignment, schedule, or mode
    /// coefficients) (phase0.md §0B).
    WitnessId,
    DOMAIN_WITNESS
);
typed_id!(
    /// Identity of a receipt envelope (phase0.md §0B).
    ReceiptId,
    DOMAIN_RECEIPT
);
typed_id!(
    /// Identity of a domain state at one tick. Phase 1 §1C.
    StateId,
    DOMAIN_STATE
);
typed_id!(
    /// Identity of one action / step. Phase 1 §1C.
    ActionId,
    DOMAIN_ACTION
);
typed_id!(
    /// Identity of an executed trace (initial state + ordered steps).
    /// Phase 1 §1C / §1G.
    TraceId,
    DOMAIN_TRACE
);
typed_id!(
    /// Identity of a verifier program. Per phase0.md §0L,
    /// `VerifierId = hash_semantics(canonical(VerifierManifest))`, so this
    /// shares the semantics domain with `SemanticsId` by design.
    VerifierId,
    DOMAIN_SEMANTICS
);
typed_id!(
    /// Identity of a closed predicate inside a closure substrate.
    /// Per `docs/implementation/phase2.md` §4: the canonical hash of a
    /// normalized `ClosedExpr`, lifted under the predicate domain so it
    /// cannot collide with substrate / packet / receipt IDs.
    PredicateId,
    DOMAIN_PREDICATE
);
