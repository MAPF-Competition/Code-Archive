//! Canonical encoding.
//!
//! Per `docs/implementation/phase0.md` §0A. Encoder validates the canonical
//! invariants (sorted/unique map keys, sorted/unique struct fields) and
//! errors on violations rather than auto-sorting; auto-sorting would mask
//! bugs in caller code.

use super::cvalue::CValue;
use super::errors::CanonicalError;
use super::tags;
use super::DOCUMENT_PREFIX;

/// Implementations produce a `CValue` whose canonical bytes serve as the
/// stable identity of `self`.
///
/// Per `docs/anchors/02_engg_anchor.md` §10.1 (`Packet::canonical_serialize`).
/// `canonical_bytes` returns `Result` so that buggy implementations of
/// `canonical_value` (e.g. yielding an unsorted `Map`) surface as errors at
/// the call site rather than panics.
pub trait CanonicalEncode {
    fn canonical_value(&self) -> CValue;

    fn canonical_bytes(&self) -> Result<Vec<u8>, CanonicalError> {
        encode_cvalue(&self.canonical_value())
    }
}

/// Encode a `CValue` into canonical bytes (document prefix + tagged payload).
///
/// Errors on invalid inputs (unsorted/duplicate map keys, unsorted/duplicate
/// struct field names). Callers are responsible for constructing canonical
/// `CValue`s; this function does not auto-sort.
pub fn encode_cvalue(value: &CValue) -> Result<Vec<u8>, CanonicalError> {
    let mut out = Vec::with_capacity(DOCUMENT_PREFIX.len() + 16);
    out.extend_from_slice(DOCUMENT_PREFIX);
    encode_value(value, &mut out)?;
    Ok(out)
}

pub(crate) fn encode_value(value: &CValue, out: &mut Vec<u8>) -> Result<(), CanonicalError> {
    match value {
        CValue::Null => out.push(tags::NULL),
        CValue::Bool(false) => out.push(tags::BOOL_FALSE),
        CValue::Bool(true) => out.push(tags::BOOL_TRUE),
        CValue::U64(n) => {
            out.push(tags::U64);
            encode_uleb128(*n, out);
        }
        CValue::I64(n) => {
            out.push(tags::I64);
            encode_uleb128(zigzag_encode(*n), out);
        }
        CValue::Bytes(b) => {
            out.push(tags::BYTES);
            encode_uleb128(b.len() as u64, out);
            out.extend_from_slice(b);
        }
        CValue::Text(s) => {
            out.push(tags::TEXT);
            let bytes = s.as_bytes();
            encode_uleb128(bytes.len() as u64, out);
            out.extend_from_slice(bytes);
        }
        CValue::List(items) => {
            out.push(tags::LIST);
            encode_uleb128(items.len() as u64, out);
            for item in items {
                encode_value(item, out)?;
            }
        }
        CValue::Map(entries) => {
            out.push(tags::MAP);
            validate_map(entries)?;
            encode_uleb128(entries.len() as u64, out);
            for (k, v) in entries {
                encode_value(k, out)?;
                encode_value(v, out)?;
            }
        }
        CValue::Struct { type_name, fields } => {
            out.push(tags::STRUCT);
            let tn = type_name.as_bytes();
            encode_uleb128(tn.len() as u64, out);
            out.extend_from_slice(tn);
            validate_struct_fields(fields)?;
            encode_uleb128(fields.len() as u64, out);
            for (name, val) in fields {
                let nb = name.as_bytes();
                encode_uleb128(nb.len() as u64, out);
                out.extend_from_slice(nb);
                encode_value(val, out)?;
            }
        }
    }
    Ok(())
}

fn validate_map(entries: &[(CValue, CValue)]) -> Result<(), CanonicalError> {
    let mut prev: Option<Vec<u8>> = None;
    for (k, _) in entries {
        let mut kb = Vec::new();
        encode_value(k, &mut kb)?;
        if let Some(p) = &prev {
            match p.as_slice().cmp(kb.as_slice()) {
                std::cmp::Ordering::Less => {}
                std::cmp::Ordering::Equal => return Err(CanonicalError::DuplicateMapKey),
                std::cmp::Ordering::Greater => return Err(CanonicalError::UnsortedMap),
            }
        }
        prev = Some(kb);
    }
    Ok(())
}

fn validate_struct_fields(fields: &[(String, CValue)]) -> Result<(), CanonicalError> {
    let mut prev: Option<&str> = None;
    for (name, _) in fields {
        if let Some(p) = prev {
            match p.cmp(name.as_str()) {
                std::cmp::Ordering::Less => {}
                std::cmp::Ordering::Equal => return Err(CanonicalError::DuplicateStructField),
                std::cmp::Ordering::Greater => return Err(CanonicalError::UnsortedStructFields),
            }
        }
        prev = Some(name);
    }
    Ok(())
}

pub(crate) fn encode_uleb128(mut value: u64, out: &mut Vec<u8>) {
    loop {
        let byte = (value & 0x7F) as u8;
        value >>= 7;
        if value == 0 {
            out.push(byte);
            return;
        }
        out.push(byte | 0x80);
    }
}

pub(crate) fn zigzag_encode(value: i64) -> u64 {
    (value as u64).wrapping_shl(1) ^ ((value >> 63) as u64)
}
