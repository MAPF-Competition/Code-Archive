//! Tiny information-matrix fixtures (n ≤ 4).
//!
//! Per `docs/implementation/phase2.md` §13 and
//! `docs/anchors/04_information_matrix_examples.md`. These fixtures
//! materialize the full Hadamard / information-matrix algebra at toy
//! scale to *de-risk* Phase 6 receipts. Real packets never run through
//! these helpers; the matrices they build are `2^n × 2^n` for `n ≤ 4`
//! (max 16 × 16).
//!
//! The four fixtures cover:
//!
//! 1. **Single-bit predicate** — `p = b_0`. Closed support `{∅, {0}}`,
//!    relation check `{0} △ {0} = ∅`.
//! 2. **XOR2** — `F = b_0 ⊕ b_1`. Walsh form `½ - ½ χ_{0,1}`. Closed
//!    support `{∅, {0,1}}` (and the relation entry `{0,1} △ {0,1} = ∅`).
//! 3. **XOR4** — `F = b_0 ⊕ b_1 ⊕ b_2 ⊕ b_3`. Walsh form
//!    `½ - ½ χ_{0,1,2,3}`.
//! 4. **Rank-one projector idempotence** — for any sign row
//!    `s_n ∈ {±1}^{2^n}`, `M = s_n s_n^⊤` satisfies `M² = 2^n M`,
//!    so the normalized projector `Π_n^∗ = 2^{-n} M` is idempotent.
//!
//! All four are verified by integer arithmetic; no floats anywhere.

use crate::walsh::walsh_forward;
use crate::witness::DyadicRational;

use super::errors::InfoMatrixError;
use super::finite_view::FiniteInfoMatrixView;
use super::mode_support::ModeSupport;

// ---------------------------------------------------------------------------
// Walsh extraction helper for tiny fixtures
// ---------------------------------------------------------------------------

/// Compute the Walsh expansion of an integer-valued observable
/// `v: {±1}^n → ℤ`. Returns `(2^n × f̂)` as integers (the dyadic
/// numerator per math anchor §4) plus the corresponding subsets `A`
/// in 0-indexed bit order.
///
/// `v` must have length `2^n` exactly. Use only for tiny `n`
/// (the helper materializes the full `2^n` vector).
pub fn tiny_walsh(v: &[i64], depth: u32) -> (Vec<u32>, Vec<i64>) {
    debug_assert_eq!(v.len(), 1usize << depth);
    let f_num = walsh_forward(depth, v);
    let modes_per_index: Vec<u32> = (0..f_num.len() as u32).collect();
    (modes_per_index, f_num)
}

/// Decode a Walsh column index into its bit-set Walsh subset.
///
/// Used by tests to verify that fixed Walsh subsets correspond to the
/// expected bit-set indices.
#[cfg(test)]
fn subset_of_index(idx: u32, depth: u32) -> Vec<u32> {
    let mut out = Vec::new();
    for bit in 0..depth {
        if (idx >> bit) & 1 == 1 {
            out.push(bit);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Fixture 1: single-bit predicate
// ---------------------------------------------------------------------------

/// Build a `FiniteInfoMatrixView` for `p = b_0`. Two closed-support
/// modes (`∅, {0}`); actuality character `s_∗` chosen as the trivial
/// (all +1) character — the simplest character that satisfies the
/// relation law on this support.
///
/// Verified: `s({0}) · s({0}) = +1 = s(∅)`, i.e. the relation closure
/// `{0} △ {0} = ∅` checks out under the trivial character.
pub fn single_bit_view() -> Result<FiniteInfoMatrixView, InfoMatrixError> {
    // p = b_0. v_p = [(1-ε_0)/2 over ε_0 ∈ {+1, -1}]
    //       = [0, 1] over (ε_0=+1, ε_0=-1).
    // 2 * f̂ = walsh_forward(1, [0,1]) = [1, -1]; f̂ = [1/2, -1/2].
    let v = vec![0i64, 1];
    let (_, f_num) = tiny_walsh(&v, 1);
    debug_assert_eq!(f_num, vec![1, -1]);

    let modes = vec![
        ModeSupport::exact_tiny(vec![]).unwrap(),
        ModeSupport::exact_tiny(vec![0]).unwrap(),
    ];
    let actuality = vec![1i8, 1];

    let mut view = FiniteInfoMatrixView::build(modes, actuality)?;
    view.add_coefficient(
        0,
        DyadicRational {
            numerator: 1,
            denom_log2: 1,
        },
    )?;
    view.add_coefficient(
        1,
        DyadicRational {
            numerator: -1,
            denom_log2: 1,
        },
    )?;
    // Self-relation: {0} △ {0} = ∅.
    view.relation_pairs_to_check.push((1, 1));
    Ok(view)
}

// ---------------------------------------------------------------------------
// Fixture 2: XOR2
// ---------------------------------------------------------------------------

/// Build a `FiniteInfoMatrixView` for `F = b_0 ⊕ b_1`. Closed support:
/// `{∅, {0,1}}` (the only non-zero Walsh modes). Relation check:
/// `s({0,1}) · s({0,1}) = +1 = s(∅)`.
pub fn xor2_view() -> Result<FiniteInfoMatrixView, InfoMatrixError> {
    // F over (ε_0, ε_1):
    //   (++) → b=00 → F=0
    //   (-+) → b=10 → F=1
    //   (+-) → b=01 → F=1
    //   (--) → b=11 → F=0
    // v = [0, 1, 1, 0] indexed as r = (1-ε_0)/2 + 2*(1-ε_1)/2.
    let v = vec![0i64, 1, 1, 0];
    let (_, f_num) = tiny_walsh(&v, 2);
    // 2² · f̂ = [2, 0, 0, -2], so f̂ = [1/2, 0, 0, -1/2].
    debug_assert_eq!(f_num, vec![2, 0, 0, -2]);

    // Non-zero modes: index 0 (∅) and index 3 ({0,1}).
    let modes = vec![
        ModeSupport::exact_tiny(vec![]).unwrap(),
        ModeSupport::exact_tiny(vec![0, 1]).unwrap(),
    ];
    let actuality = vec![1i8, 1];

    let mut view = FiniteInfoMatrixView::build(modes, actuality)?;
    view.add_coefficient(
        0,
        DyadicRational {
            numerator: 1,
            denom_log2: 1,
        },
    )?;
    view.add_coefficient(
        1,
        DyadicRational {
            numerator: -1,
            denom_log2: 1,
        },
    )?;
    view.relation_pairs_to_check.push((1, 1));
    Ok(view)
}

// ---------------------------------------------------------------------------
// Fixture 3: XOR4
// ---------------------------------------------------------------------------

/// Build a `FiniteInfoMatrixView` for `F = b_0 ⊕ b_1 ⊕ b_2 ⊕ b_3`.
/// Walsh form: `1/2 - 1/2 χ_{0,1,2,3}`. Closed support `{∅, {0,1,2,3}}`.
pub fn xor4_view() -> Result<FiniteInfoMatrixView, InfoMatrixError> {
    let depth = 4u32;
    let n = 1usize << depth;
    let mut v = vec![0i64; n];
    for (r, slot) in v.iter_mut().enumerate() {
        // r encodes ε bits as (1-ε_i)/2 = bit_i(r) → b_i.
        // F = popcount(b) mod 2 = popcount(r) mod 2 (since b = r as bits).
        *slot = r.count_ones() as i64 % 2;
    }
    let (_, f_num) = tiny_walsh(&v, depth);
    // For 4-bit XOR over 16 inputs, walsh_forward should give 8 at
    // index 0 (∅) and -8 at index 15 ({0,1,2,3}); zeros elsewhere.
    debug_assert_eq!(f_num[0], 8);
    debug_assert_eq!(f_num[(1 << depth) - 1], -8);
    // f̂ = f_num / 2^4 = [1/2, 0, …, 0, -1/2].

    let modes = vec![
        ModeSupport::exact_tiny(vec![]).unwrap(),
        ModeSupport::exact_tiny(vec![0, 1, 2, 3]).unwrap(),
    ];
    let actuality = vec![1i8, 1];

    let mut view = FiniteInfoMatrixView::build(modes, actuality)?;
    view.add_coefficient(
        0,
        DyadicRational {
            numerator: 1,
            denom_log2: 1,
        },
    )?;
    view.add_coefficient(
        1,
        DyadicRational {
            numerator: -1,
            denom_log2: 1,
        },
    )?;
    view.relation_pairs_to_check.push((1, 1));
    Ok(view)
}

// ---------------------------------------------------------------------------
// Fixture 4: rank-one projector idempotence
// ---------------------------------------------------------------------------

/// Verify `M² = N · M` for `M = s_n s_n^⊤` over a sign row
/// `s_n ∈ {±1}^N` with `N = 2^n` for some `n`. Equivalently:
/// `Π_n^∗ = M / N` is idempotent (`(Π_n^∗)² = Π_n^∗`).
///
/// Returns `Ok(N)` on success, with `N` being the verified
/// `s_n^⊤ s_n = N` and the implied projector dimension.
pub fn verify_projector_idempotence(s_n: &[i8]) -> Result<usize, InfoMatrixError> {
    let n = s_n.len();
    if n == 0 || (n & (n - 1)) != 0 {
        return Err(InfoMatrixError::NotPowerOfTwoLength(n));
    }
    for (i, v) in s_n.iter().enumerate() {
        if *v != 1 && *v != -1 {
            return Err(InfoMatrixError::NonSignEntry {
                index: i,
                value: *v,
            });
        }
    }
    // s_n^⊤ s_n = sum of s_i^2 = N (each squared entry is 1).
    // Sanity check first: this is the value the math says we should see.
    let dot: i64 = s_n.iter().map(|x| (*x as i64).pow(2)).sum();
    debug_assert_eq!(dot as usize, n);

    // M[i][j] = s_n[i] * s_n[j] ∈ {±1}.
    // M² [i][j] = sum_k s_i s_k s_k s_j = (sum_k s_k²) · s_i s_j = N · s_i s_j = N · M[i][j].
    // Verify entry-by-entry.
    for i in 0..n {
        for j in 0..n {
            let m_ij = (s_n[i] as i64) * (s_n[j] as i64);
            // Compute (M²)[i][j] = sum_k M[i][k] · M[k][j]
            //                    = sum_k s_i s_k * s_k s_j
            //                    = s_i s_j sum_k s_k²
            //                    = s_i s_j · N.
            let mut sq_ij: i64 = 0;
            for k in 0..n {
                sq_ij += (s_n[i] as i64) * (s_n[k] as i64) * (s_n[k] as i64) * (s_n[j] as i64);
            }
            assert_eq!(sq_ij, (n as i64) * m_ij, "M² entry mismatch at ({i},{j})");
        }
    }
    Ok(n)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::canonical::CanonicalEncode;
    use crate::info_matrix::relation::ensure_relation_pair;

    #[test]
    fn single_bit_support_fixture_pass() {
        let view = single_bit_view().unwrap();
        // Two modes: ∅, {0}.
        assert_eq!(view.closed_support.len(), 2);
        assert_eq!(view.closed_support[0].walsh_subset, Vec::<u32>::new());
        assert_eq!(view.closed_support[1].walsh_subset, vec![0]);
        // Coefficients: f̂(∅) = 1/2, f̂({0}) = -1/2.
        assert_eq!(view.coefficients.len(), 2);
        assert_eq!(
            view.coefficients,
            vec![
                (
                    0,
                    DyadicRational {
                        numerator: 1,
                        denom_log2: 1
                    }
                ),
                (
                    1,
                    DyadicRational {
                        numerator: -1,
                        denom_log2: 1
                    }
                ),
            ]
        );
        // Relation check passes.
        view.verify_relation_consistency().unwrap();
    }

    #[test]
    fn xor2_walsh_fixture_pass() {
        let view = xor2_view().unwrap();
        assert_eq!(view.closed_support.len(), 2);
        assert_eq!(view.closed_support[1].walsh_subset, vec![0, 1]);
        // Coefficients on ∅ and {0,1}: 1/2 and -1/2.
        let by_idx: std::collections::BTreeMap<usize, DyadicRational> =
            view.coefficients.iter().copied().collect();
        assert_eq!(
            by_idx[&0],
            DyadicRational {
                numerator: 1,
                denom_log2: 1
            }
        );
        assert_eq!(
            by_idx[&1],
            DyadicRational {
                numerator: -1,
                denom_log2: 1
            }
        );
        view.verify_relation_consistency().unwrap();
    }

    #[test]
    fn xor4_walsh_fixture_pass() {
        let view = xor4_view().unwrap();
        assert_eq!(view.closed_support.len(), 2);
        assert_eq!(view.closed_support[1].walsh_subset, vec![0, 1, 2, 3]);
        view.verify_relation_consistency().unwrap();
    }

    #[test]
    fn relation_pair_xor_pass() {
        // Build a tiny view, register a {0} × {1} pair, and verify the
        // relation closure inserts the ∅ third entry and the
        // consistency check passes under the trivial character.
        let mut view = FiniteInfoMatrixView::default();
        let a = ModeSupport::exact_tiny(vec![0]).unwrap();
        let b = ModeSupport::exact_tiny(vec![1]).unwrap();
        let rel = ensure_relation_pair(&mut view, a, b).unwrap();
        // Three modes: {0}, {1}, {0,1}.
        assert_eq!(view.closed_support.len(), 3);
        // Hand-set the actuality row to the trivial (+1, +1, +1)
        // character.
        view.actuality_row = vec![1, 1, 1];
        view.rehash();
        // {0} △ {1} = {0, 1} → rel.xor points to the third entry.
        assert_eq!(rel.xor, 2);
        view.verify_relation_consistency().unwrap();
    }

    #[test]
    fn relation_pair_xor_pass_under_parity_character() {
        // Build {0}, {1}, then s({0})=-1, s({1})=-1, s({0,1})=+1
        // (parity character on n=2). Check that the relation law
        // s({0}) * s({1}) = (-1)(-1) = +1 = s({0,1}).
        let mut view = FiniteInfoMatrixView::default();
        let a = ModeSupport::exact_tiny(vec![0]).unwrap();
        let b = ModeSupport::exact_tiny(vec![1]).unwrap();
        ensure_relation_pair(&mut view, a, b).unwrap();
        view.actuality_row = vec![-1, -1, 1];
        view.rehash();
        view.verify_relation_consistency().unwrap();
    }

    #[test]
    fn rank_one_projector_idempotence_pass() {
        // n = 2 → N = 4. s_n = [+1, -1, +1, -1]. Verify M² = 4 M.
        verify_projector_idempotence(&[1, -1, 1, -1]).unwrap();
        // n = 1, the simplest case.
        verify_projector_idempotence(&[1, -1]).unwrap();
        // n = 3 → N = 8.
        verify_projector_idempotence(&[1, 1, -1, -1, 1, -1, -1, 1]).unwrap();
        // n = 4 → N = 16.
        verify_projector_idempotence(&[1; 16]).unwrap();
    }

    #[test]
    fn rank_one_projector_idempotence_rejects_non_power_of_two() {
        let err = verify_projector_idempotence(&[1, 1, 1]).unwrap_err();
        assert!(matches!(err, InfoMatrixError::NotPowerOfTwoLength(3)));
    }

    #[test]
    fn rank_one_projector_idempotence_rejects_non_sign() {
        let err = verify_projector_idempotence(&[1, 0, 1, -1]).unwrap_err();
        assert!(matches!(
            err,
            InfoMatrixError::NonSignEntry { value: 0, .. }
        ));
    }

    #[test]
    fn no_full_matrix_for_large_support() {
        // Sanity: the FiniteInfoMatrixView does not pre-compute any
        // 2^n × 2^n matrix structure even when the view is large.
        // Just check that a view with 100 closed_support entries
        // canonically encodes in linear time and the resulting bytes
        // are bounded (no quadratic blowup).
        let modes: Vec<ModeSupport> = (0..100)
            .map(|i| ModeSupport::exact_tiny(vec![i as u32]).unwrap())
            .collect();
        let row: Vec<i8> = vec![1; 100];
        let view = FiniteInfoMatrixView::build(modes, row).unwrap();
        let bytes = view.canonical_bytes().unwrap();
        // 100 modes + actuality row + zero coefficients + zero pairs.
        // Bytes should be linear in mode count. Per-mode encoding is
        // ~100 bytes (struct overhead + walsh_subset). Bound at 50k:
        // quadratic (10⁴ * ~100) would be > 1MB.
        assert!(bytes.len() < 50_000, "bytes = {}", bytes.len());
    }

    #[test]
    fn subset_of_index_decodes_walsh_columns() {
        assert_eq!(subset_of_index(0, 4), Vec::<u32>::new());
        assert_eq!(subset_of_index(1, 4), vec![0]);
        assert_eq!(subset_of_index(2, 4), vec![1]);
        assert_eq!(subset_of_index(3, 4), vec![0, 1]);
        assert_eq!(subset_of_index(15, 4), vec![0, 1, 2, 3]);
    }
}
