//! Hash + typed-ID integration tests.
//!
//! Mirrors the hash-related expectations of `docs/implementation/phase0.md`
//! §0B + §0O.

use kernel_core::canonical::{decode_cvalue, CValue, CanonicalEncode};
use kernel_core::hash::{
    hash_action, hash_packet, hash_receipt, hash_semantics, hash_state, hash_substrate, hash_trace,
    hash_witness, sha256, ActionId, Hash256, HashError, PacketId, ReceiptId, SemanticsId, StateId,
    SubstrateId, TraceId, VerifierId, WitnessId,
};

// ---------------------------------------------------------------------------
// Raw SHA-256 against published test vectors (NIST FIPS 180-4 examples).
// ---------------------------------------------------------------------------

#[test]
fn sha256_empty_string_known_value() {
    let h = sha256(b"");
    let h256 = Hash256::new(h);
    assert_eq!(
        h256.to_hex(),
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
    );
}

#[test]
fn sha256_abc_known_value() {
    let h = sha256(b"abc");
    let h256 = Hash256::new(h);
    assert_eq!(
        h256.to_hex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
}

// ---------------------------------------------------------------------------
// Determinism + domain separation
// ---------------------------------------------------------------------------

#[test]
fn determinism_same_input_same_hash() {
    let bytes = b"some packet bytes";
    assert_eq!(hash_packet(bytes), hash_packet(bytes));
    assert_eq!(hash_semantics(bytes), hash_semantics(bytes));
}

#[test]
fn eight_kind_domains_are_pairwise_distinct() {
    let bytes = b"identical input";
    let hashes = [
        hash_packet(bytes),
        hash_semantics(bytes),
        hash_substrate(bytes),
        hash_witness(bytes),
        hash_receipt(bytes),
        hash_state(bytes),
        hash_action(bytes),
        hash_trace(bytes),
    ];
    for i in 0..hashes.len() {
        for j in (i + 1)..hashes.len() {
            assert_ne!(
                hashes[i], hashes[j],
                "domain hashes {i} and {j} collided on identical input"
            );
        }
    }
}

#[test]
fn empty_input_still_domain_separated() {
    let kinds = [
        hash_packet(b""),
        hash_semantics(b""),
        hash_substrate(b""),
        hash_witness(b""),
        hash_receipt(b""),
        hash_state(b""),
        hash_action(b""),
        hash_trace(b""),
    ];
    for i in 0..kinds.len() {
        for j in (i + 1)..kinds.len() {
            assert_ne!(kinds[i], kinds[j]);
        }
    }
}

#[test]
fn input_difference_changes_hash() {
    let h1 = hash_packet(b"x");
    let h2 = hash_packet(b"y");
    assert_ne!(h1, h2);
}

// ---------------------------------------------------------------------------
// Hex round-trip
// ---------------------------------------------------------------------------

#[test]
fn hex_round_trip_uniform() {
    let h = Hash256::new([0x12; 32]);
    let hex = h.to_hex();
    assert_eq!(hex.len(), 64);
    assert_eq!(Hash256::from_hex(&hex).unwrap(), h);
}

#[test]
fn hex_round_trip_pattern() {
    let mut bytes = [0u8; 32];
    for (i, b) in bytes.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(31).wrapping_add(7);
    }
    let h = Hash256::new(bytes);
    assert_eq!(Hash256::from_hex(&h.to_hex()).unwrap(), h);
}

#[test]
fn hex_uppercase_and_lowercase_both_accepted() {
    let h = Hash256::new([0xAB; 32]);
    let hex_upper = "AB".repeat(32);
    let hex_lower = "ab".repeat(32);
    assert_eq!(Hash256::from_hex(&hex_upper).unwrap(), h);
    assert_eq!(Hash256::from_hex(&hex_lower).unwrap(), h);
}

#[test]
fn from_hex_rejects_odd_length() {
    let hex = "12345"; // 5 chars
    assert_eq!(Hash256::from_hex(hex), Err(HashError::OddHexLength));
}

#[test]
fn from_hex_rejects_wrong_length() {
    let short = "12".repeat(31); // 62 chars = 31 bytes
    assert!(matches!(
        Hash256::from_hex(&short),
        Err(HashError::WrongHexLength {
            expected: 64,
            got: 62
        })
    ));

    let long = "12".repeat(33); // 66 chars
    assert!(matches!(
        Hash256::from_hex(&long),
        Err(HashError::WrongHexLength {
            expected: 64,
            got: 66
        })
    ));
}

#[test]
fn from_hex_rejects_invalid_chars() {
    let mut hex = "0".repeat(63);
    hex.push('z');
    assert!(matches!(
        Hash256::from_hex(&hex),
        Err(HashError::InvalidHexChar(b'z'))
    ));
}

// ---------------------------------------------------------------------------
// Typed IDs
// ---------------------------------------------------------------------------

#[test]
fn typed_ids_construct_from_canonical_bytes() {
    let bytes = b"some canonical bytes";
    let pid = PacketId::from_canonical_bytes(bytes);
    let sid = SemanticsId::from_canonical_bytes(bytes);
    let subid = SubstrateId::from_canonical_bytes(bytes);
    let wid = WitnessId::from_canonical_bytes(bytes);
    let rid = ReceiptId::from_canonical_bytes(bytes);
    let stid = StateId::from_canonical_bytes(bytes);
    let aid = ActionId::from_canonical_bytes(bytes);
    let tid = TraceId::from_canonical_bytes(bytes);

    // Eight distinct domains, eight distinct hashes for the same input.
    let hashes = [
        *pid.as_hash(),
        *sid.as_hash(),
        *subid.as_hash(),
        *wid.as_hash(),
        *rid.as_hash(),
        *stid.as_hash(),
        *aid.as_hash(),
        *tid.as_hash(),
    ];
    for i in 0..hashes.len() {
        for j in (i + 1)..hashes.len() {
            assert_ne!(hashes[i], hashes[j]);
        }
    }
}

#[test]
fn state_action_trace_typed_ids_construct_correctly() {
    let bytes = b"replay-layer input";
    let stid_a = StateId::from_canonical_bytes(bytes);
    let stid_b = StateId::from_canonical_bytes(bytes);
    assert_eq!(stid_a, stid_b);

    let aid_a = ActionId::from_canonical_bytes(bytes);
    let aid_b = ActionId::from_canonical_bytes(bytes);
    assert_eq!(aid_a, aid_b);

    let tid_a = TraceId::from_canonical_bytes(bytes);
    let tid_b = TraceId::from_canonical_bytes(bytes);
    assert_eq!(tid_a, tid_b);

    // The hash functions and the typed-ID constructors agree.
    assert_eq!(stid_a.as_hash(), &hash_state(bytes));
    assert_eq!(aid_a.as_hash(), &hash_action(bytes));
    assert_eq!(tid_a.as_hash(), &hash_trace(bytes));
}

#[test]
fn verifier_id_shares_semantics_domain() {
    // Per phase0.md §0L: VerifierId uses hash_semantics, by design — a
    // verifier program is a kind of code-ready semantics.
    let bytes = b"verifier manifest";
    let vid = VerifierId::from_canonical_bytes(bytes);
    let sid = SemanticsId::from_canonical_bytes(bytes);
    assert_eq!(vid.as_hash(), sid.as_hash());
}

#[test]
fn typed_id_equality_and_construction() {
    let h = Hash256::new([0xAA; 32]);
    assert_eq!(PacketId::new(h), PacketId::new(h));
    assert_eq!(*PacketId::new(h).as_hash(), h);
}

#[test]
fn typed_ids_are_not_interchangeable_by_type_but_compare_as_hashes() {
    // PacketId and SemanticsId are *distinct types* in Rust (compile-time
    // enforced — see phase0.md §0B "No untyped String hashes"). At the hash
    // level they coincide if their underlying Hash256s are equal.
    let h = Hash256::new([0x55; 32]);
    let p = PacketId::new(h);
    let s = SemanticsId::new(h);
    assert_eq!(p.as_hash(), s.as_hash());
    // p == s would fail to compile — different newtypes. Test left implicit.
}

// ---------------------------------------------------------------------------
// CanonicalEncode interop
// ---------------------------------------------------------------------------

#[test]
fn hash256_canonical_encodes_as_bytes() {
    let h = Hash256::new([0xCC; 32]);
    let bytes = h.canonical_bytes().expect("encode");
    match decode_cvalue(&bytes).expect("decode") {
        CValue::Bytes(b) => {
            assert_eq!(b.len(), 32);
            assert!(b.iter().all(|x| *x == 0xCC));
        }
        other => panic!("expected Bytes, got {other:?}"),
    }
}

#[test]
fn typed_id_canonical_encoding_matches_underlying_hash() {
    let h = Hash256::new([0x01; 32]);
    let p = PacketId::new(h);
    assert_eq!(
        p.canonical_bytes().unwrap(),
        h.canonical_bytes().unwrap(),
        "typed-id encoding diverged from Hash256 encoding"
    );
}

// ---------------------------------------------------------------------------
// Display / Debug
// ---------------------------------------------------------------------------

#[test]
fn debug_format_includes_hex() {
    let h = Hash256::new([0xDE; 32]);
    let dbg = format!("{:?}", h);
    assert!(dbg.starts_with("Hash256("));
    assert!(dbg.contains("dede"));
}

#[test]
fn typed_id_debug_includes_type_name_and_hex() {
    let h = Hash256::new([0x42; 32]);
    let p = PacketId::new(h);
    let dbg = format!("{:?}", p);
    assert!(dbg.starts_with("PacketId("));
    assert!(dbg.contains("4242"));
}

#[test]
fn display_is_bare_hex() {
    let h = Hash256::new([0xAB; 32]);
    let s = format!("{}", h);
    assert_eq!(s, "ab".repeat(32));
}
