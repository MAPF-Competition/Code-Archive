//! Canonical-bytes integration tests.
//!
//! Mirrors the §0O "Canonical bytes tests" of `docs/implementation/phase0.md`.

use kernel_core::canonical::{
    assert_canonical, decode_cvalue, encode_cvalue, CValue, CanonicalError,
};

const PREFIX: &[u8] = b"OPOCH-KERNEL-CANONICAL-V0\0";

fn roundtrip(v: &CValue) {
    let bytes = encode_cvalue(v).expect("encode");
    let decoded = decode_cvalue(&bytes).expect("decode");
    assert_eq!(&decoded, v, "round-trip mismatch");
    assert_canonical(&bytes).expect("canonical");
}

#[test]
fn round_trip_null() {
    roundtrip(&CValue::Null);
}

#[test]
fn round_trip_bool() {
    roundtrip(&CValue::Bool(true));
    roundtrip(&CValue::Bool(false));
}

#[test]
fn round_trip_u64() {
    for n in [0u64, 1, 127, 128, 16_383, 16_384, 1_000_000, u64::MAX] {
        roundtrip(&CValue::U64(n));
    }
}

#[test]
fn round_trip_i64() {
    for n in [
        0i64,
        1,
        -1,
        100,
        -100,
        i64::MAX - 1,
        i64::MAX,
        i64::MIN + 1,
        i64::MIN,
    ] {
        roundtrip(&CValue::I64(n));
    }
}

#[test]
fn round_trip_bytes() {
    roundtrip(&CValue::Bytes(vec![]));
    roundtrip(&CValue::Bytes(vec![0u8]));
    roundtrip(&CValue::Bytes(vec![0xFF; 100]));
    roundtrip(&CValue::Bytes((0u8..=255).collect()));
}

#[test]
fn round_trip_text() {
    for s in ["", "hello", "héllo wörld", "🦀 emoji 🎯", "tab\tnewline\n"] {
        roundtrip(&CValue::Text(s.to_string()));
    }
}

#[test]
fn round_trip_list_nested() {
    let v = CValue::List(vec![
        CValue::U64(1),
        CValue::Text("two".into()),
        CValue::Bool(true),
        CValue::List(vec![CValue::Null, CValue::I64(-5)]),
    ]);
    roundtrip(&v);
}

#[test]
fn round_trip_map_sorted() {
    let v = CValue::Map(vec![
        (CValue::Text("a".into()), CValue::U64(1)),
        (CValue::Text("b".into()), CValue::U64(2)),
        (CValue::Text("c".into()), CValue::U64(3)),
    ]);
    roundtrip(&v);
}

#[test]
fn round_trip_struct_sorted() {
    let v = CValue::Struct {
        type_name: "Foo".into(),
        fields: vec![
            ("alpha".into(), CValue::U64(1)),
            ("beta".into(), CValue::Text("hi".into())),
            ("gamma".into(), CValue::Bool(true)),
        ],
    };
    roundtrip(&v);
}

#[test]
fn round_trip_empty_collections() {
    roundtrip(&CValue::Bytes(vec![]));
    roundtrip(&CValue::Text(String::new()));
    roundtrip(&CValue::List(vec![]));
    roundtrip(&CValue::Map(vec![]));
    roundtrip(&CValue::Struct {
        type_name: "Empty".into(),
        fields: vec![],
    });
}

#[test]
fn encode_rejects_unsorted_map() {
    let v = CValue::Map(vec![
        (CValue::Text("b".into()), CValue::U64(1)),
        (CValue::Text("a".into()), CValue::U64(2)),
    ]);
    assert_eq!(encode_cvalue(&v), Err(CanonicalError::UnsortedMap));
}

#[test]
fn encode_rejects_duplicate_map_keys() {
    let v = CValue::Map(vec![
        (CValue::Text("a".into()), CValue::U64(1)),
        (CValue::Text("a".into()), CValue::U64(2)),
    ]);
    assert_eq!(encode_cvalue(&v), Err(CanonicalError::DuplicateMapKey));
}

#[test]
fn encode_rejects_unsorted_struct_fields() {
    let v = CValue::Struct {
        type_name: "Foo".into(),
        fields: vec![("b".into(), CValue::U64(1)), ("a".into(), CValue::U64(2))],
    };
    assert_eq!(encode_cvalue(&v), Err(CanonicalError::UnsortedStructFields));
}

#[test]
fn encode_rejects_duplicate_struct_field_names() {
    let v = CValue::Struct {
        type_name: "Foo".into(),
        fields: vec![("a".into(), CValue::U64(1)), ("a".into(), CValue::U64(2))],
    };
    assert_eq!(encode_cvalue(&v), Err(CanonicalError::DuplicateStructField));
}

#[test]
fn decode_rejects_missing_prefix() {
    assert_eq!(decode_cvalue(&[0x00]), Err(CanonicalError::UnknownPrefix));
    assert_eq!(decode_cvalue(&[]), Err(CanonicalError::UnknownPrefix));
}

#[test]
fn decode_rejects_unknown_tag() {
    let mut bytes = PREFIX.to_vec();
    bytes.push(0xFE);
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::UnknownTag(0xFE)));
}

#[test]
fn decode_rejects_non_minimal_varint() {
    // U64 = 0 encoded as 2 bytes (0x80 0x00) is non-minimal.
    let mut bytes = PREFIX.to_vec();
    bytes.push(0x10); // TAG_U64
    bytes.push(0x80); // continuation, value=0
    bytes.push(0x00); // end, value=0
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::NonMinimalVarint));
}

#[test]
fn decode_rejects_invalid_utf8_in_text() {
    let mut bytes = PREFIX.to_vec();
    bytes.push(0x21); // TAG_TEXT
    bytes.push(0x02); // len = 2
    bytes.push(0xFF);
    bytes.push(0xFF);
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::InvalidUtf8));
}

#[test]
fn decode_rejects_invalid_utf8_in_struct_type_name() {
    let mut bytes = PREFIX.to_vec();
    bytes.push(0x40); // TAG_STRUCT
    bytes.push(0x01); // type_name len
    bytes.push(0xFF); // bad utf8
    bytes.push(0x00); // 0 fields
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::InvalidUtf8));
}

#[test]
fn decode_rejects_truncated_bytes() {
    let mut bytes = PREFIX.to_vec();
    bytes.push(0x20); // TAG_BYTES
    bytes.push(0x05); // len = 5
    bytes.extend_from_slice(&[0x01, 0x02]); // only 2 bytes follow
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::UnexpectedEof));
}

#[test]
fn decode_rejects_trailing_bytes() {
    let mut bytes = encode_cvalue(&CValue::Null).unwrap();
    bytes.push(0xAA);
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::TrailingBytes));
}

#[test]
fn decode_rejects_unsorted_map_in_canonical_bytes() {
    // Manually construct unsorted map bytes (encoder would refuse to produce these).
    let mut bytes = PREFIX.to_vec();
    bytes.push(0x31); // TAG_MAP
    bytes.push(0x02); // 2 entries
                      // entry 1: key="b", value=1
    bytes.push(0x21);
    bytes.push(0x01);
    bytes.push(b'b');
    bytes.push(0x10);
    bytes.push(0x01);
    // entry 2: key="a" (out of order), value=2
    bytes.push(0x21);
    bytes.push(0x01);
    bytes.push(b'a');
    bytes.push(0x10);
    bytes.push(0x02);
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::UnsortedMap));
}

#[test]
fn decode_rejects_duplicate_map_keys_in_canonical_bytes() {
    let mut bytes = PREFIX.to_vec();
    bytes.push(0x31);
    bytes.push(0x02);
    // entry 1
    bytes.push(0x21);
    bytes.push(0x01);
    bytes.push(b'a');
    bytes.push(0x10);
    bytes.push(0x01);
    // entry 2 with same key
    bytes.push(0x21);
    bytes.push(0x01);
    bytes.push(b'a');
    bytes.push(0x10);
    bytes.push(0x02);
    assert_eq!(decode_cvalue(&bytes), Err(CanonicalError::DuplicateMapKey));
}

#[test]
fn assert_canonical_on_valid() {
    let v = CValue::Struct {
        type_name: "X".into(),
        fields: vec![("a".into(), CValue::U64(1)), ("b".into(), CValue::I64(-2))],
    };
    let bytes = encode_cvalue(&v).unwrap();
    assert_canonical(&bytes).unwrap();
}

#[test]
fn assert_canonical_rejects_corrupted_length() {
    let v = CValue::Text("hello".into());
    let mut bytes = encode_cvalue(&v).unwrap();
    let len_pos = PREFIX.len() + 1;
    bytes[len_pos] = 0x06; // claim len=6 but only 5 bytes follow
    let result = decode_cvalue(&bytes);
    assert!(
        matches!(
            result,
            Err(CanonicalError::UnexpectedEof) | Err(CanonicalError::TrailingBytes)
        ),
        "expected EOF or trailing bytes error, got {result:?}"
    );
}

#[test]
fn determinism_same_value_same_bytes() {
    let v = CValue::Struct {
        type_name: "Foo".into(),
        fields: vec![
            ("x".into(), CValue::U64(42)),
            ("y".into(), CValue::Text("hello".into())),
            (
                "z".into(),
                CValue::List(vec![CValue::I64(-1), CValue::I64(1)]),
            ),
        ],
    };
    let b1 = encode_cvalue(&v).unwrap();
    let b2 = encode_cvalue(&v).unwrap();
    let b3 = encode_cvalue(&v).unwrap();
    assert_eq!(b1, b2);
    assert_eq!(b2, b3);
}

#[test]
fn zigzag_round_trip_extremes() {
    for n in [i64::MIN, i64::MIN + 1, -1, 0, 1, i64::MAX - 1, i64::MAX] {
        let v = CValue::I64(n);
        let bytes = encode_cvalue(&v).unwrap();
        let decoded = decode_cvalue(&bytes).unwrap();
        assert_eq!(decoded, v, "zigzag round-trip failed for {n}");
    }
}

#[test]
fn nested_map_in_struct_in_list() {
    let v = CValue::List(vec![
        CValue::Struct {
            type_name: "Pair".into(),
            fields: vec![
                ("k".into(), CValue::Text("apple".into())),
                ("v".into(), CValue::U64(1)),
            ],
        },
        CValue::Map(vec![
            (CValue::U64(0), CValue::Text("zero".into())),
            (CValue::U64(1), CValue::Text("one".into())),
        ]),
    ]);
    roundtrip(&v);
}

#[test]
fn document_prefix_is_present_in_encoded_bytes() {
    let bytes = encode_cvalue(&CValue::Null).unwrap();
    assert!(bytes.starts_with(PREFIX));
}
