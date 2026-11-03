//! Canonical decoding.
//!
//! Per `docs/implementation/phase0.md` §0A. The decoder is strict: it rejects
//! non-minimal varints, unsorted/duplicate map keys, unsorted/duplicate
//! struct field names, invalid UTF-8, truncated input, and trailing bytes.
//! `assert_canonical` provides a stronger guarantee by re-encoding and
//! comparing byte-for-byte.

use super::cvalue::CValue;
use super::encode::encode_cvalue;
use super::errors::CanonicalError;
use super::tags;
use super::DOCUMENT_PREFIX;

/// Decode canonical bytes into a `CValue`.
///
/// Verifies the document prefix, rejects non-minimal varints, unsorted /
/// duplicate map keys, unsorted / duplicate struct fields, truncated input,
/// and trailing bytes.
pub fn decode_cvalue(bytes: &[u8]) -> Result<CValue, CanonicalError> {
    if !bytes.starts_with(DOCUMENT_PREFIX) {
        return Err(CanonicalError::UnknownPrefix);
    }
    let body = &bytes[DOCUMENT_PREFIX.len()..];
    let (value, consumed) = decode_value(body)?;
    if consumed != body.len() {
        return Err(CanonicalError::TrailingBytes);
    }
    Ok(value)
}

/// Verify that input bytes are canonical: decode succeeds and re-encoding
/// produces the identical byte sequence.
pub fn assert_canonical(bytes: &[u8]) -> Result<(), CanonicalError> {
    let value = decode_cvalue(bytes)?;
    let re = encode_cvalue(&value)?;
    if re.as_slice() != bytes {
        return Err(CanonicalError::NotCanonical);
    }
    Ok(())
}

fn decode_value(bytes: &[u8]) -> Result<(CValue, usize), CanonicalError> {
    if bytes.is_empty() {
        return Err(CanonicalError::UnexpectedEof);
    }
    let tag = bytes[0];
    let mut pos: usize = 1;
    let value = match tag {
        tags::NULL => CValue::Null,
        tags::BOOL_FALSE => CValue::Bool(false),
        tags::BOOL_TRUE => CValue::Bool(true),
        tags::U64 => {
            let (n, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            CValue::U64(n)
        }
        tags::I64 => {
            let (raw, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            CValue::I64(zigzag_decode(raw))
        }
        tags::BYTES => {
            let (len, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            let len = len as usize;
            let end = pos.checked_add(len).ok_or(CanonicalError::LengthOverflow)?;
            if end > bytes.len() {
                return Err(CanonicalError::UnexpectedEof);
            }
            let b = bytes[pos..end].to_vec();
            pos = end;
            CValue::Bytes(b)
        }
        tags::TEXT => {
            let (len, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            let len = len as usize;
            let end = pos.checked_add(len).ok_or(CanonicalError::LengthOverflow)?;
            if end > bytes.len() {
                return Err(CanonicalError::UnexpectedEof);
            }
            let s = std::str::from_utf8(&bytes[pos..end])
                .map_err(|_| CanonicalError::InvalidUtf8)?
                .to_string();
            pos = end;
            CValue::Text(s)
        }
        tags::LIST => {
            let (len, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            let mut items = Vec::with_capacity(len.min(1024) as usize);
            for _ in 0..len {
                let (v, used) = decode_value(&bytes[pos..])?;
                pos += used;
                items.push(v);
            }
            CValue::List(items)
        }
        tags::MAP => {
            let (len, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            let mut entries = Vec::with_capacity(len.min(1024) as usize);
            let mut prev_key_bytes: Option<Vec<u8>> = None;
            for _ in 0..len {
                let key_start = pos;
                let (k, used) = decode_value(&bytes[pos..])?;
                pos += used;
                let key_bytes = bytes[key_start..pos].to_vec();
                if let Some(prev) = &prev_key_bytes {
                    match prev.as_slice().cmp(key_bytes.as_slice()) {
                        std::cmp::Ordering::Less => {}
                        std::cmp::Ordering::Equal => return Err(CanonicalError::DuplicateMapKey),
                        std::cmp::Ordering::Greater => return Err(CanonicalError::UnsortedMap),
                    }
                }
                prev_key_bytes = Some(key_bytes);
                let (v, used) = decode_value(&bytes[pos..])?;
                pos += used;
                entries.push((k, v));
            }
            CValue::Map(entries)
        }
        tags::STRUCT => {
            let (tn_len, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            let tn_len = tn_len as usize;
            let tn_end = pos
                .checked_add(tn_len)
                .ok_or(CanonicalError::LengthOverflow)?;
            if tn_end > bytes.len() {
                return Err(CanonicalError::UnexpectedEof);
            }
            let type_name = std::str::from_utf8(&bytes[pos..tn_end])
                .map_err(|_| CanonicalError::InvalidUtf8)?
                .to_string();
            pos = tn_end;
            let (fc, used) = decode_uleb128(&bytes[pos..])?;
            pos += used;
            let mut fields = Vec::with_capacity(fc.min(1024) as usize);
            let mut prev_name: Option<String> = None;
            for _ in 0..fc {
                let (n_len, used) = decode_uleb128(&bytes[pos..])?;
                pos += used;
                let n_len = n_len as usize;
                let n_end = pos
                    .checked_add(n_len)
                    .ok_or(CanonicalError::LengthOverflow)?;
                if n_end > bytes.len() {
                    return Err(CanonicalError::UnexpectedEof);
                }
                let name = std::str::from_utf8(&bytes[pos..n_end])
                    .map_err(|_| CanonicalError::InvalidUtf8)?
                    .to_string();
                pos = n_end;
                if let Some(prev) = &prev_name {
                    match prev.as_str().cmp(name.as_str()) {
                        std::cmp::Ordering::Less => {}
                        std::cmp::Ordering::Equal => {
                            return Err(CanonicalError::DuplicateStructField)
                        }
                        std::cmp::Ordering::Greater => {
                            return Err(CanonicalError::UnsortedStructFields)
                        }
                    }
                }
                prev_name = Some(name.clone());
                let (val, used) = decode_value(&bytes[pos..])?;
                pos += used;
                fields.push((name, val));
            }
            CValue::Struct { type_name, fields }
        }
        t => return Err(CanonicalError::UnknownTag(t)),
    };
    Ok((value, pos))
}

fn decode_uleb128(bytes: &[u8]) -> Result<(u64, usize), CanonicalError> {
    let mut result: u64 = 0;
    let mut shift: u32 = 0;
    for (i, &byte) in bytes.iter().enumerate() {
        if i >= 10 {
            return Err(CanonicalError::LengthOverflow);
        }
        let value_bits = (byte & 0x7F) as u64;
        if i == 9 && value_bits > 1 {
            // The 10th byte of a u64 ULEB128 may contribute at most 1 bit.
            return Err(CanonicalError::LengthOverflow);
        }
        result |= value_bits << shift;
        if byte & 0x80 == 0 {
            if i > 0 && value_bits == 0 {
                return Err(CanonicalError::NonMinimalVarint);
            }
            return Ok((result, i + 1));
        }
        shift += 7;
    }
    Err(CanonicalError::UnexpectedEof)
}

fn zigzag_decode(value: u64) -> i64 {
    let shifted = (value >> 1) as i64;
    let sign = -((value & 1) as i64);
    shifted ^ sign
}
