//! Canonical encode / decode rejection cases.
//!
//! Per `docs/implementation/phase0.md` §0A "Rejection cases".

use std::fmt;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CanonicalError {
    /// Input bytes ended before a value finished parsing.
    UnexpectedEof,
    /// Input bytes did not start with `OPOCH-KERNEL-CANONICAL-V0\0`.
    UnknownPrefix,
    /// Type tag byte does not correspond to a known `CValue` variant.
    UnknownTag(u8),
    /// ULEB128 had leading zero bytes that could be omitted.
    NonMinimalVarint,
    /// ULEB128 exceeded the 64-bit width.
    LengthOverflow,
    /// `Text`, `Struct.type_name`, or struct field name was not valid UTF-8.
    InvalidUtf8,
    /// Two `Map` entries had identical canonical key bytes.
    DuplicateMapKey,
    /// `Map` entries were not sorted by canonical key bytes.
    UnsortedMap,
    /// Two `Struct` field names were equal.
    DuplicateStructField,
    /// `Struct` fields were not sorted by name.
    UnsortedStructFields,
    /// Successful decode left bytes unread.
    TrailingBytes,
    /// `assert_canonical` re-encode produced different bytes than the input.
    NotCanonical,
}

impl fmt::Display for CanonicalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnexpectedEof => write!(f, "unexpected end of canonical bytes"),
            Self::UnknownPrefix => write!(f, "missing or unknown canonical document prefix"),
            Self::UnknownTag(t) => write!(f, "unknown canonical type tag 0x{t:02X}"),
            Self::NonMinimalVarint => write!(f, "non-minimal ULEB128 varint encoding"),
            Self::LengthOverflow => write!(f, "ULEB128 varint exceeded 64-bit width"),
            Self::InvalidUtf8 => write!(f, "invalid UTF-8 in canonical text"),
            Self::DuplicateMapKey => write!(f, "duplicate canonical map key"),
            Self::UnsortedMap => write!(f, "canonical map keys are not sorted"),
            Self::DuplicateStructField => write!(f, "duplicate canonical struct field name"),
            Self::UnsortedStructFields => write!(f, "canonical struct fields are not sorted"),
            Self::TrailingBytes => write!(f, "canonical decode left trailing bytes unread"),
            Self::NotCanonical => write!(f, "input bytes are not canonical (re-encode mismatch)"),
        }
    }
}

impl std::error::Error for CanonicalError {}
