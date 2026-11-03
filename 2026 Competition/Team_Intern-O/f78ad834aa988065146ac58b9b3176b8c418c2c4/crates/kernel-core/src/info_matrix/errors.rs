//! Information-matrix layer error types.
//!
//! Per `docs/implementation/phase2.md` §11, §12, §13. The info-matrix
//! view is the engineering form of `I_n^∗ = s_n s_n^⊤` per
//! `docs/anchors/05_canonical_math_anchor.md` §6; this module surfaces
//! errors at the points where the math demands a structural invariant
//! the engineering form must satisfy.

use std::fmt;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum InfoMatrixError {
    /// `ensure_relation_pair` requires both modes to carry an exact
    /// Walsh subset (status `ExactWalshTiny` or `ExactWalshFull`).
    /// `DependencyOnly` modes lack the subset needed to compute
    /// `A △ B`; they participate in Phase 6 verification only after
    /// the actuality row and exact Walsh extraction land.
    RelationRequiresWalshSubset,
    /// A `ModeSupport`'s `walsh_subset` was non-empty but its
    /// `support_status` was `DependencyOnly` — these fields are
    /// inconsistent. The constructor enforces:
    ///   `walsh_subset.is_empty() iff support_status == DependencyOnly`.
    InconsistentSupportStatus,
    /// `actuality_row.len() != closed_support.len()` — every mode
    /// must have a corresponding `s_∗(A)` value.
    ActualityRowLengthMismatch {
        modes: usize,
        actuality_row: usize,
    },
    /// `actuality_row[i] ∉ {-1, +1}` — the actuality character takes
    /// values in `{±1}` per `05_canonical_math_anchor.md` §5.
    InvalidActualityValue {
        index: usize,
        value: i8,
    },
    /// `coefficients` carries an index outside `closed_support`.
    CoefficientIndexOutOfRange {
        coeff_idx: usize,
        modes: usize,
    },
    /// A relation-pair index pair `(i, j)` has `i` or `j` outside
    /// `closed_support`.
    RelationPairIndexOutOfRange {
        pair: (usize, usize),
        modes: usize,
    },
    /// `s_∗(A) · s_∗(B) ≠ s_∗(A △ B)` for some pair in
    /// `relation_pairs_to_check` — the actuality character is not
    /// closed under symmetric difference. Either the actuality row
    /// is not a true character, or the closed-support entry for
    /// `A △ B` is missing.
    RelationConsistencyViolated {
        a: usize,
        b: usize,
        c: usize,
        product: i8,
        expected: i8,
    },
    /// Sign vector for the rank-one projector check has a non-power-of-2
    /// length, so it cannot be the row of any `H_n` for finite `n`.
    NotPowerOfTwoLength(usize),
    /// `s_n[i] ∉ {-1, +1}` — sign rows must take values in `{±1}`.
    NonSignEntry {
        index: usize,
        value: i8,
    },
}

impl fmt::Display for InfoMatrixError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RelationRequiresWalshSubset => {
                write!(f, "ensure_relation_pair requires both modes to carry an exact walsh_subset")
            }
            Self::InconsistentSupportStatus => write!(
                f,
                "ModeSupport: walsh_subset and support_status disagree (DependencyOnly must have empty walsh_subset)"
            ),
            Self::ActualityRowLengthMismatch {
                modes,
                actuality_row,
            } => write!(
                f,
                "actuality_row has {actuality_row} entries but closed_support has {modes}"
            ),
            Self::InvalidActualityValue { index, value } => write!(
                f,
                "actuality_row[{index}] = {value}; expected ±1"
            ),
            Self::CoefficientIndexOutOfRange { coeff_idx, modes } => write!(
                f,
                "coefficient index {coeff_idx} is outside closed_support (size {modes})"
            ),
            Self::RelationPairIndexOutOfRange { pair, modes } => write!(
                f,
                "relation pair {pair:?} indexes outside closed_support (size {modes})"
            ),
            Self::RelationConsistencyViolated {
                a,
                b,
                c,
                product,
                expected,
            } => write!(
                f,
                "relation consistency: s({a})·s({b}) = {product}, but s({c}) = {expected} (a△b should equal c)"
            ),
            Self::NotPowerOfTwoLength(n) => {
                write!(f, "sign vector length {n} is not a power of 2")
            }
            Self::NonSignEntry { index, value } => {
                write!(f, "sign vector entry [{index}] = {value}; expected ±1")
            }
        }
    }
}

impl std::error::Error for InfoMatrixError {}
