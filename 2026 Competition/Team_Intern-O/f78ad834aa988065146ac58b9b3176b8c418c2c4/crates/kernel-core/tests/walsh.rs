//! Walsh integration tests (phase0.md §0K + §0O "Walsh tests").

use kernel_core::canonical::{decode_cvalue, CanonicalEncode};
use kernel_core::receipt::{build_walsh_receipt, WalshReceipt};
use kernel_core::walsh::{
    hadamard_apply, hadamard_residual, verify_finite_walsh, walsh_forward, walsh_inverse,
    WalshError, MAX_PHASE0_DEPTH,
};

// ---------------------------------------------------------------------------
// Hadamard cross-check: fast butterfly vs slow direct
// ---------------------------------------------------------------------------

#[allow(clippy::needless_range_loop)]
fn slow_hadamard_apply(depth: u32, v: &[i64]) -> Vec<i64> {
    let n = 1usize << depth;
    let mut out = vec![0i64; n];
    for r in 0..n {
        for c in 0..n {
            let sign = if ((r & c) as u32).count_ones() % 2 == 0 {
                1
            } else {
                -1
            };
            out[r] += sign * v[c];
        }
    }
    out
}

#[test]
fn fast_butterfly_matches_slow_direct() {
    for depth in 0..=4u32 {
        let n = 1usize << depth;
        let v: Vec<i64> = (0..n).map(|i| i as i64 - 3).collect();
        let fast = hadamard_apply(depth, &v);
        let slow = slow_hadamard_apply(depth, &v);
        assert_eq!(fast, slow, "depth={depth}");
    }
}

// ---------------------------------------------------------------------------
// Round-trip H_n H_n^T = 2^n I
// ---------------------------------------------------------------------------

#[test]
fn round_trip_constant_one() {
    for depth in 0..=MAX_PHASE0_DEPTH {
        let n = 1usize << depth;
        let v = vec![1i64; n];
        let report = verify_finite_walsh(depth, &v).expect("residual zero");
        assert_eq!(report.reconstruction, v);
    }
}

#[test]
fn round_trip_random_integer_vector() {
    for depth in 0..=4u32 {
        let n = 1usize << depth;
        // deterministic pseudo-random values
        let v: Vec<i64> = (0..n)
            .map(|i| ((i as i64).wrapping_mul(2654435761) >> 16) % 17)
            .collect();
        let report = verify_finite_walsh(depth, &v).expect("residual zero");
        assert_eq!(report.reconstruction, v);
    }
}

#[test]
fn residual_zero_at_max_phase0_depth() {
    let depth = MAX_PHASE0_DEPTH;
    let n = 1usize << depth;
    let v: Vec<i64> = (0..n).map(|i| if i % 2 == 0 { 1 } else { -1 }).collect();
    let r = hadamard_residual(depth, &v);
    assert!(r.iter().all(|x| *x == 0));
}

// ---------------------------------------------------------------------------
// XOR4 fixture (the §0O canonical Walsh fixture)
// ---------------------------------------------------------------------------

/// XOR over n bits as an integer-valued sign function over `{-1, +1}^n`.
/// Returns `v[r] = product of bits of r interpreted as ±1`.
fn xor_n(depth: u32) -> Vec<i64> {
    let n = 1usize << depth;
    (0..n)
        .map(|r| {
            // bit i of r decides sign: bit set => -1, clear => +1.
            let mut sign: i64 = 1;
            for i in 0..depth {
                if (r >> i) & 1 == 1 {
                    sign = -sign;
                }
            }
            sign
        })
        .collect()
}

#[test]
fn xor4_round_trip_with_zero_residual() {
    let v = xor_n(4);
    let report = verify_finite_walsh(4, &v).expect("residual zero");
    assert_eq!(report.reconstruction, v);
}

#[test]
fn xor4_walsh_coefficients_concentrate_at_full_set() {
    // For F = χ_{0,1,2,3}: f̂[A] = δ_{A = {0,1,2,3}}; numerator = 2^4 × δ.
    let v = xor_n(4);
    let f_num = walsh_forward(4, &v);
    let full_set_index = (1usize << 4) - 1; // 0b1111 = 15
    for (idx, &c) in f_num.iter().enumerate() {
        if idx == full_set_index {
            assert_eq!(c, 16, "expected 2^4 at full-set index");
        } else {
            assert_eq!(c, 0, "non-full-set coefficient {idx} should be 0");
        }
    }
}

// ---------------------------------------------------------------------------
// Standard observables: constant and single-bit
// ---------------------------------------------------------------------------

#[test]
fn constant_observable_concentrates_at_empty_support() {
    // F = +1 (constant) ⇒ f̂[∅] = 1; numerator at index 0 = 2^n.
    for depth in 1..=4u32 {
        let n = 1usize << depth;
        let v = vec![1i64; n];
        let f_num = walsh_forward(depth, &v);
        assert_eq!(f_num[0], 1i64 << depth);
        for c in f_num.iter().skip(1) {
            assert_eq!(*c, 0);
        }
    }
}

#[test]
fn single_bit_observable_concentrates_at_singleton_zero() {
    // F = ε_0 ⇒ f̂[{0}] = 1, all others 0. numerator at index 1 = 2^n.
    let depth = 3u32;
    let n = 1usize << depth;
    let v: Vec<i64> = (0..n).map(|r| if r & 1 == 1 { -1 } else { 1 }).collect();
    let f_num = walsh_forward(depth, &v);
    assert_eq!(f_num[1], 1i64 << depth);
    for (idx, c) in f_num.iter().enumerate() {
        if idx != 1 {
            assert_eq!(*c, 0, "non-singleton coefficient {idx} should be 0");
        }
    }
}

// ---------------------------------------------------------------------------
// Inverse transform sanity
// ---------------------------------------------------------------------------

#[test]
fn walsh_inverse_recovers_known_v() {
    // v = +1 vector ⇒ numerator = (2^n, 0, ..., 0) ⇒ inverse recovers v.
    for depth in 0..=4u32 {
        let n = 1usize << depth;
        let v = vec![1i64; n];
        let f_num = walsh_forward(depth, &v);
        let v_recon = walsh_inverse(depth, &f_num);
        assert_eq!(v_recon, v);
    }
}

// ---------------------------------------------------------------------------
// Error paths
// ---------------------------------------------------------------------------

#[test]
fn rejects_depth_exceeding_phase0_limit() {
    let v = vec![1i64; 1024];
    let err = verify_finite_walsh(MAX_PHASE0_DEPTH + 1, &v).unwrap_err();
    assert!(matches!(err, WalshError::DepthExceedsLimit { .. }));
}

#[test]
fn rejects_wrong_value_vector_length() {
    let v = vec![1i64; 7]; // expected 8 for depth=3
    let err = verify_finite_walsh(3, &v).unwrap_err();
    assert!(matches!(
        err,
        WalshError::WrongValueVectorLength {
            expected: 8,
            got: 7
        }
    ));
}

#[test]
fn nonzero_residual_is_impossible_on_integer_input() {
    // Any integer input has zero residual by Hadamard identity. This
    // test documents the invariant; no construction can violate it.
    for depth in 0..=4u32 {
        let n = 1usize << depth;
        let v: Vec<i64> = (0..n).map(|i| i as i64 * 7 - 3).collect();
        verify_finite_walsh(depth, &v).expect("integer input always residual zero");
    }
}

// ---------------------------------------------------------------------------
// WalshReceipt
// ---------------------------------------------------------------------------

#[test]
fn walsh_receipt_xor4_passes() {
    let v = xor_n(4);
    let r = build_walsh_receipt(4, &v).expect("XOR4 walsh receipt");
    assert_eq!(r.finite_depth, 4);
    assert_eq!(r.residual_norm.numerator, 0);
    assert_eq!(r.checks.len(), 1);
    assert_eq!(r.checks[0].name, "HadamardResidualZero");
}

#[test]
fn walsh_receipt_canonical_round_trips() {
    let v = xor_n(3);
    let r: WalshReceipt = build_walsh_receipt(3, &v).unwrap();
    let bytes = r.canonical_bytes().unwrap();
    let decoded = decode_cvalue(&bytes).unwrap();
    assert_eq!(decoded, r.canonical_value());
}

#[test]
fn walsh_receipt_value_and_coefficient_hashes_differ() {
    // For XOR4, v is the parity pattern over {-1,+1}^16 and the coefficient
    // numerator is [0,...,0,16]. Different vectors ⇒ different hashes.
    let v = xor_n(4);
    let r = build_walsh_receipt(4, &v).unwrap();
    assert_ne!(r.value_vector_hash, r.coefficient_hash);
    // Note: value_vector_hash == reconstruction_hash by the §12 identity
    // (v == v_recon); see `walsh_receipt_value_hash_equals_reconstruction_hash`.
    assert_ne!(r.coefficient_hash, r.reconstruction_hash);
}

#[test]
fn walsh_receipt_value_hash_equals_reconstruction_hash() {
    // Round-trip identity: v == v_recon ⇒ hash(v) == hash(v_recon).
    let v = xor_n(4);
    let r = build_walsh_receipt(4, &v).unwrap();
    assert_eq!(
        r.value_vector_hash, r.reconstruction_hash,
        "value vector hash must equal reconstruction hash by Hadamard identity"
    );
}
