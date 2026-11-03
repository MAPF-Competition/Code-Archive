//! `FiniteInfoMatrixView` — sparse engineering form of `I_n^∗`.
//!
//! Per `docs/anchors/05_canonical_math_anchor.md` §6 and
//! `docs/anchors/02_engg_anchor.md` §6.5. The math says: the actual
//! present at degree `n` is the rank-one outer product
//!
//! ```text
//! I_n^∗(A, B) = s_∗(A △ B) = s_n s_n^⊤
//! ```
//!
//! over `2^n × 2^n` mode pairs, normalized to a pure-state density-
//! matrix projector `Π_n^∗ = 2^{-n} s_n s_n^⊤` with `(Π_n^∗)² = Π_n^∗`.
//! Materializing the full matrix at MAPF/LoRR scale (n in the
//! tens-of-thousands) is unfeasible, so the engineering form stores:
//!
//! - `closed_support` — the active Walsh modes `A` (one entry per mode).
//! - `coefficients` — sparse Walsh coefficients `f̂(A)` on this support.
//! - `actuality_row` — `s_∗(A)` for each entry in the closed support
//!   (the *first row* of `I_n^∗` — and by rank-one factorisation the
//!   only row needed; every other row is the entry-wise product of
//!   this row with itself).
//! - `relation_pairs_to_check` — pairs `(i, j)` for which the
//!   relation-consistency law `s(A_i)·s(A_j) = s(A_i △ A_j)` must
//!   verify in Phase 2E (tiny fixtures) or Phase 6 (full receipts).
//! - `closed_support_hash` / `actuality_row_hash` — content hashes of
//!   the two heaviest-weight fields, pinning the support and the
//!   actuality row against tampering.
//!
//! Phase 2E adds full functionality and the four tiny fixtures
//! (single-bit, XOR2, XOR4, rank-1 projector idempotence). Phase 6
//! later adds full Walsh extraction over real packets.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{sha256, Hash256};
use crate::witness::DyadicRational;

use super::errors::InfoMatrixError;
use super::mode_support::{xor_walsh_subsets, ModeSupport, SupportStatus};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FiniteInfoMatrixView {
    pub closed_support: Vec<ModeSupport>,
    pub coefficients: Vec<(usize, DyadicRational)>,
    pub actuality_row: Vec<i8>,
    pub relation_pairs_to_check: Vec<(usize, usize)>,
    pub closed_support_hash: Hash256,
    pub actuality_row_hash: Hash256,
}

impl FiniteInfoMatrixView {
    pub fn new() -> Self {
        Self::default()
    }

    /// Build a finite view over a closed support and its actuality row,
    /// validating shape invariants. `coefficients` and
    /// `relation_pairs_to_check` start empty and may be extended via
    /// `add_coefficient` / `ensure_relation_pair`.
    pub fn build(
        closed_support: Vec<ModeSupport>,
        actuality_row: Vec<i8>,
    ) -> Result<Self, InfoMatrixError> {
        if closed_support.len() != actuality_row.len() {
            return Err(InfoMatrixError::ActualityRowLengthMismatch {
                modes: closed_support.len(),
                actuality_row: actuality_row.len(),
            });
        }
        for (i, v) in actuality_row.iter().enumerate() {
            if *v != 1 && *v != -1 {
                return Err(InfoMatrixError::InvalidActualityValue {
                    index: i,
                    value: *v,
                });
            }
        }
        let closed_support_hash = canonical_hash_of_support(&closed_support);
        let actuality_row_hash = canonical_hash_of_actuality(&actuality_row);
        Ok(Self {
            closed_support,
            coefficients: vec![],
            actuality_row,
            relation_pairs_to_check: vec![],
            closed_support_hash,
            actuality_row_hash,
        })
    }

    /// Add a Walsh coefficient on an existing mode index. Last write
    /// wins for the same index — the view does not enforce uniqueness
    /// here so adapters may overwrite during incremental extraction.
    pub fn add_coefficient(
        &mut self,
        mode_index: usize,
        coeff: DyadicRational,
    ) -> Result<(), InfoMatrixError> {
        if mode_index >= self.closed_support.len() {
            return Err(InfoMatrixError::CoefficientIndexOutOfRange {
                coeff_idx: mode_index,
                modes: self.closed_support.len(),
            });
        }
        // Replace if already present, else append.
        if let Some(slot) = self.coefficients.iter_mut().find(|(i, _)| *i == mode_index) {
            slot.1 = coeff;
        } else {
            self.coefficients.push((mode_index, coeff));
        }
        Ok(())
    }

    /// Find an existing mode in `closed_support` with identical
    /// `walsh_subset`, or insert a new one. Returns the index.
    pub fn find_or_insert_mode(&mut self, mode: ModeSupport) -> usize {
        if let Some((i, _)) = self
            .closed_support
            .iter()
            .enumerate()
            .find(|(_, m)| m.walsh_subset == mode.walsh_subset)
        {
            return i;
        }
        let idx = self.closed_support.len();
        self.closed_support.push(mode);
        // Recompute closed_support_hash since content changed.
        self.closed_support_hash = canonical_hash_of_support(&self.closed_support);
        idx
    }

    /// Re-derive the canonical hashes after mutating any heavy field.
    /// Callers that bypass `find_or_insert_mode` / `add_coefficient`
    /// may need this.
    pub fn rehash(&mut self) {
        self.closed_support_hash = canonical_hash_of_support(&self.closed_support);
        self.actuality_row_hash = canonical_hash_of_actuality(&self.actuality_row);
    }

    /// Verify every recorded relation pair `(i, j)`:
    ///   `s_∗(A_i) · s_∗(A_j) = s_∗(A_i △ A_j)`,
    /// where `A_k` is the Walsh subset at index `k` in
    /// `closed_support` and the third index is searched within the
    /// view. Returns `Ok(())` if every pair satisfies the law.
    pub fn verify_relation_consistency(&self) -> Result<(), InfoMatrixError> {
        for &(i, j) in &self.relation_pairs_to_check {
            if i >= self.closed_support.len() || j >= self.closed_support.len() {
                return Err(InfoMatrixError::RelationPairIndexOutOfRange {
                    pair: (i, j),
                    modes: self.closed_support.len(),
                });
            }
            let a = &self.closed_support[i];
            let b = &self.closed_support[j];
            // Only meaningful for modes with walsh_subset populated.
            if a.support_status == SupportStatus::DependencyOnly
                || b.support_status == SupportStatus::DependencyOnly
            {
                // Phase 6 will check; skip in Phase 2E.
                continue;
            }
            let xor_subset = xor_walsh_subsets(&a.walsh_subset, &b.walsh_subset);
            let c = self
                .closed_support
                .iter()
                .position(|m| m.walsh_subset == xor_subset);
            let Some(c) = c else {
                return Err(InfoMatrixError::RelationPairIndexOutOfRange {
                    pair: (i, j),
                    modes: self.closed_support.len(),
                });
            };
            let product = self.actuality_row[i] * self.actuality_row[j];
            let expected = self.actuality_row[c];
            if product != expected {
                return Err(InfoMatrixError::RelationConsistencyViolated {
                    a: i,
                    b: j,
                    c,
                    product,
                    expected,
                });
            }
        }
        Ok(())
    }
}

impl Default for FiniteInfoMatrixView {
    fn default() -> Self {
        Self {
            closed_support: vec![],
            coefficients: vec![],
            actuality_row: vec![],
            relation_pairs_to_check: vec![],
            closed_support_hash: Hash256::new(sha256(&[])),
            actuality_row_hash: Hash256::new(sha256(&[])),
        }
    }
}

impl CanonicalEncode for FiniteInfoMatrixView {
    fn canonical_value(&self) -> CValue {
        // For deterministic canonical bytes, sort relation pairs by
        // `(left, right)`. Coefficients are sorted by mode_index.
        let mut coeffs: Vec<&(usize, DyadicRational)> = self.coefficients.iter().collect();
        coeffs.sort_by_key(|(i, _)| *i);

        let mut pairs: Vec<&(usize, usize)> = self.relation_pairs_to_check.iter().collect();
        pairs.sort();

        CValue::Struct {
            type_name: "FiniteInfoMatrixView".into(),
            fields: vec![
                (
                    "actuality_row".into(),
                    CValue::List(
                        self.actuality_row
                            .iter()
                            .map(|v| CValue::I64(*v as i64))
                            .collect(),
                    ),
                ),
                (
                    "actuality_row_hash".into(),
                    self.actuality_row_hash.canonical_value(),
                ),
                (
                    "closed_support".into(),
                    CValue::List(
                        self.closed_support
                            .iter()
                            .map(|m| m.canonical_value())
                            .collect(),
                    ),
                ),
                (
                    "closed_support_hash".into(),
                    self.closed_support_hash.canonical_value(),
                ),
                (
                    "coefficients".into(),
                    CValue::List(
                        coeffs
                            .iter()
                            .map(|(i, c)| CValue::Struct {
                                type_name: "Coefficient".into(),
                                fields: vec![
                                    ("coeff".into(), c.canonical_value()),
                                    ("index".into(), CValue::U64(*i as u64)),
                                ],
                            })
                            .collect(),
                    ),
                ),
                (
                    "relation_pairs_to_check".into(),
                    CValue::List(
                        pairs
                            .iter()
                            .map(|(a, b)| CValue::Struct {
                                type_name: "RelationPair".into(),
                                fields: vec![
                                    ("left".into(), CValue::U64(*a as u64)),
                                    ("right".into(), CValue::U64(*b as u64)),
                                ],
                            })
                            .collect(),
                    ),
                ),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// Helpers — canonical hashes
// ---------------------------------------------------------------------------

fn canonical_hash_of_support(support: &[ModeSupport]) -> Hash256 {
    let cv = CValue::List(support.iter().map(|m| m.canonical_value()).collect());
    let bytes =
        crate::canonical::encode_cvalue(&cv).expect("canonical encoding of closed support");
    Hash256::new(sha256(&bytes))
}

fn canonical_hash_of_actuality(row: &[i8]) -> Hash256 {
    let cv = CValue::List(row.iter().map(|v| CValue::I64(*v as i64)).collect());
    let bytes = crate::canonical::encode_cvalue(&cv).expect("canonical encoding of actuality row");
    Hash256::new(sha256(&bytes))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn singleton_modes() -> Vec<ModeSupport> {
        vec![
            ModeSupport::exact_tiny(vec![]).unwrap(),
            ModeSupport::exact_tiny(vec![0]).unwrap(),
        ]
    }

    #[test]
    fn build_validates_lengths() {
        let modes = singleton_modes();
        let err = FiniteInfoMatrixView::build(modes.clone(), vec![1]).unwrap_err();
        assert!(matches!(
            err,
            InfoMatrixError::ActualityRowLengthMismatch { .. }
        ));
    }

    #[test]
    fn build_validates_actuality_values() {
        let modes = singleton_modes();
        let err = FiniteInfoMatrixView::build(modes, vec![1, 0]).unwrap_err();
        assert!(matches!(
            err,
            InfoMatrixError::InvalidActualityValue { value: 0, .. }
        ));
    }

    #[test]
    fn build_succeeds_on_valid_input() {
        let modes = singleton_modes();
        let v = FiniteInfoMatrixView::build(modes, vec![1, 1]).unwrap();
        assert_eq!(v.closed_support.len(), 2);
        assert_eq!(v.actuality_row, vec![1, 1]);
    }

    #[test]
    fn add_coefficient_out_of_range_rejected() {
        let mut v = FiniteInfoMatrixView::build(singleton_modes(), vec![1, 1]).unwrap();
        let err = v
            .add_coefficient(
                5,
                DyadicRational {
                    numerator: 1,
                    denom_log2: 1,
                },
            )
            .unwrap_err();
        assert!(matches!(
            err,
            InfoMatrixError::CoefficientIndexOutOfRange { .. }
        ));
    }

    #[test]
    fn find_or_insert_is_idempotent() {
        let mut v = FiniteInfoMatrixView::build(singleton_modes(), vec![1, 1]).unwrap();
        let i = v.find_or_insert_mode(ModeSupport::exact_tiny(vec![0]).unwrap());
        assert_eq!(i, 1);
        let j = v.find_or_insert_mode(ModeSupport::exact_tiny(vec![0]).unwrap());
        assert_eq!(j, 1);
        assert_eq!(v.closed_support.len(), 2);
    }

    #[test]
    fn relation_consistency_passes_on_trivial_character() {
        // s_∗(A) = +1 for every A — trivially a character.
        let modes = vec![
            ModeSupport::exact_tiny(vec![]).unwrap(),
            ModeSupport::exact_tiny(vec![0]).unwrap(),
            ModeSupport::exact_tiny(vec![1]).unwrap(),
            ModeSupport::exact_tiny(vec![0, 1]).unwrap(),
        ];
        let mut v = FiniteInfoMatrixView::build(modes, vec![1, 1, 1, 1]).unwrap();
        v.relation_pairs_to_check.push((1, 2));
        v.relation_pairs_to_check.push((1, 1));
        assert!(v.verify_relation_consistency().is_ok());
    }

    #[test]
    fn relation_consistency_passes_on_parity_character() {
        // s_∗(A) = (-1)^|A| — also a character (the parity character).
        // Modes: ∅, {0}, {1}, {0,1}; values [+1, -1, -1, +1].
        let modes = vec![
            ModeSupport::exact_tiny(vec![]).unwrap(),
            ModeSupport::exact_tiny(vec![0]).unwrap(),
            ModeSupport::exact_tiny(vec![1]).unwrap(),
            ModeSupport::exact_tiny(vec![0, 1]).unwrap(),
        ];
        let mut v = FiniteInfoMatrixView::build(modes, vec![1, -1, -1, 1]).unwrap();
        v.relation_pairs_to_check.push((1, 2));
        // s({0}) · s({1}) = (-1)(-1) = +1 = s({0,1}) ✓
        v.relation_pairs_to_check.push((1, 3));
        // s({0}) · s({0,1}) = (-1)(+1) = -1 = s({1}) ✓
        assert!(v.verify_relation_consistency().is_ok());
    }

    #[test]
    fn relation_consistency_detects_violation() {
        // Pick a non-character row: s(∅)=+1, s({0})=+1, s({1})=+1,
        // s({0,1})=-1. Check: s({0})·s({1}) = +1, but s({0,1}) = -1.
        let modes = vec![
            ModeSupport::exact_tiny(vec![]).unwrap(),
            ModeSupport::exact_tiny(vec![0]).unwrap(),
            ModeSupport::exact_tiny(vec![1]).unwrap(),
            ModeSupport::exact_tiny(vec![0, 1]).unwrap(),
        ];
        let mut v = FiniteInfoMatrixView::build(modes, vec![1, 1, 1, -1]).unwrap();
        v.relation_pairs_to_check.push((1, 2));
        let err = v.verify_relation_consistency().unwrap_err();
        match err {
            InfoMatrixError::RelationConsistencyViolated {
                product, expected, ..
            } => {
                assert_eq!(product, 1);
                assert_eq!(expected, -1);
            }
            other => panic!("expected RelationConsistencyViolated, got {other:?}"),
        }
    }

    #[test]
    fn canonical_value_is_deterministic() {
        let mut v = FiniteInfoMatrixView::build(singleton_modes(), vec![1, 1]).unwrap();
        v.add_coefficient(
            1,
            DyadicRational {
                numerator: 3,
                denom_log2: 2,
            },
        )
        .unwrap();
        v.relation_pairs_to_check.push((0, 1));
        let bytes_a = v.canonical_bytes().unwrap();
        let bytes_b = v.canonical_bytes().unwrap();
        assert_eq!(bytes_a, bytes_b);
    }

    #[test]
    fn relation_pair_order_independent_in_canonical_bytes() {
        // Two views with relation_pairs inserted in different orders
        // must canonicalize identically.
        let mut a = FiniteInfoMatrixView::build(singleton_modes(), vec![1, 1]).unwrap();
        let mut b = FiniteInfoMatrixView::build(singleton_modes(), vec![1, 1]).unwrap();
        a.relation_pairs_to_check.push((0, 1));
        a.relation_pairs_to_check.push((1, 1));
        b.relation_pairs_to_check.push((1, 1));
        b.relation_pairs_to_check.push((0, 1));
        assert_eq!(a.canonical_bytes().unwrap(), b.canonical_bytes().unwrap());
    }
}
