//! Canonical self-delimiting byte format.
//!
//! Per `docs/implementation/phase0.md` §0A, this module implements the
//! engineering meaning of the universal compiler's `SD` step
//! (`docs/anchors/00_math_anchor.md` §11; `docs/anchors/02_engg_anchor.md` §5).
//! Every later artifact (packet envelope, witness, receipt) round-trips
//! through this format to obtain a stable identity that is byte-for-byte
//! reproducible across machines, runs, and compilers.
//!
//! Wire shape:
//!
//! ```text
//! OPOCH-KERNEL-CANONICAL-V0\0 || <tagged value>
//! ```
//!
//! Type tags, varint encoding (minimal ULEB128, ZigZag for signed), and
//! sorting / uniqueness rules for `Map` and `Struct` follow §0A verbatim.
//!
//! Floats are forbidden by construction (no variant in `CValue`). Platform
//! integers are forbidden (only fixed-width `U64` / `I64`). Map and struct
//! entries are validated at encode time; non-canonical bytes are rejected at
//! decode time.

mod cvalue;
mod decode;
mod encode;
mod errors;

pub use cvalue::CValue;
pub use decode::{assert_canonical, decode_cvalue};
pub use encode::{encode_cvalue, CanonicalEncode};
pub use errors::CanonicalError;

/// Document prefix prepended to all canonical bytes.
///
/// Prevents accidental hash collisions across incompatible canonical
/// formats (per `docs/implementation/phase0.md` §0A).
pub(crate) const DOCUMENT_PREFIX: &[u8] = b"OPOCH-KERNEL-CANONICAL-V0\0";

pub(crate) mod tags {
    pub const NULL: u8 = 0x00;
    pub const BOOL_FALSE: u8 = 0x01;
    pub const BOOL_TRUE: u8 = 0x02;
    pub const U64: u8 = 0x10;
    pub const I64: u8 = 0x11;
    pub const BYTES: u8 = 0x20;
    pub const TEXT: u8 = 0x21;
    pub const LIST: u8 = 0x30;
    pub const MAP: u8 = 0x31;
    pub const STRUCT: u8 = 0x40;
}
