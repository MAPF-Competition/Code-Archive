//! Walsh–Hadamard transform.
//!
//! `H_n` is the Sylvester Hadamard matrix:
//!
//! ```text
//! H_0 = [1]
//! H_{n+1} = [[H_n,  H_n], [H_n, -H_n]]
//! ```
//!
//! Equivalently, `H_n[r, c] = (-1)^{popcount(r AND c)}`. The fast
//! Walsh-Hadamard transform (in-place butterfly) computes `H_n v` in
//! `O(N log N)`.

/// Compute `H_n × v` in place using the iterative butterfly.
///
/// `v.len()` must equal `2^depth`.
pub fn hadamard_apply(depth: u32, v: &[i64]) -> Vec<i64> {
    let n = 1usize << depth;
    debug_assert_eq!(v.len(), n);
    let mut result = v.to_vec();
    let mut h: usize = 1;
    while h < n {
        let mut i = 0;
        while i < n {
            for j in 0..h {
                let x = result[i + j];
                let y = result[i + j + h];
                result[i + j] = x + y;
                result[i + j + h] = x - y;
            }
            i += h * 2;
        }
        h *= 2;
    }
    result
}

/// Forward Walsh transform numerator.
///
/// Returns `2^n × f̂` as integers. The actual coefficients `f̂[A]` are
/// `numerator[A] / 2^n` (dyadic rationals).
pub fn walsh_forward(depth: u32, v: &[i64]) -> Vec<i64> {
    hadamard_apply(depth, v)
}

/// Inverse Walsh transform.
///
/// Given the numerator vector `f_num` (coefficient × 2^n), reconstruct
/// `v = H_n × f̂ = H_n × f_num / 2^n`. The result is exact when `f_num`
/// came from `walsh_forward` of an integer-valued `v`.
pub fn walsh_inverse(depth: u32, f_num: &[i64]) -> Vec<i64> {
    let raw = hadamard_apply(depth, f_num);
    let denom: i64 = 1 << depth;
    raw.iter().map(|x| x / denom).collect()
}

/// `v - (H_n / 2^n) × H_n × v` per math anchor §12 verification identity.
///
/// Returns the per-entry residual; the receipt-level claim is that this
/// vector is identically zero.
pub fn hadamard_residual(depth: u32, v: &[i64]) -> Vec<i64> {
    let f_num = walsh_forward(depth, v);
    let v_recon = walsh_inverse(depth, &f_num);
    v.iter().zip(&v_recon).map(|(a, b)| a - b).collect()
}
