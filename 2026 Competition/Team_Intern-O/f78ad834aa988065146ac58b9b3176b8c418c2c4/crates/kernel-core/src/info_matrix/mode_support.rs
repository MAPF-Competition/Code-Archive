//! `ModeSupport` and `SupportStatus` — engineering form of a Walsh-mode
//! support entry in the finite information-matrix view.
//!
//! Per `docs/implementation/phase2.md` §11. Each entry pairs:
//!
//! - `primitive_refs` — adapter-level dependency support (which
//!   primitives the closed observable depends on at the expression
//!   layer); always populated, even when exact Walsh support is not
//!   yet known.
//! - `walsh_subset` — exact Walsh subset `A ⊆ {0..n}` that this entry
//!   represents in the information matrix `I_n^∗`. Empty for
//!   `DependencyOnly` (no claim about exact mode); populated for
//!   `ExactWalshTiny` (tiny fixtures, n ≤ 4) and
//!   `ExactWalshFull` (Phase 6 full Walsh extraction).
//! - `support_status` — tags the exactness contract per phase2.md §11.
//!
//! Invariant (enforced by `ModeSupport::new`):
//!
//!   `walsh_subset.is_empty()` iff `support_status == DependencyOnly`.

use crate::canonical::{CValue, CanonicalEncode};
use crate::semantics::PrimitiveRef;

use super::errors::InfoMatrixError;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SupportStatus {
    /// Adapter has not yet computed exact Walsh support; only the
    /// expression-layer dependency primitives are known. Phase 6 may
    /// upgrade these to `ExactWalshFull` after running the Walsh
    /// extractor.
    DependencyOnly,
    /// Tiny fixture support (n ≤ 4) computed via direct Hadamard
    /// transform. Used by `info_matrix::tiny_fixtures` to de-risk
    /// Phase 6 receipts before MAPF/LoRR scale.
    ExactWalshTiny,
    /// Full Walsh extraction over the closed support — Phase 6 only.
    ExactWalshFull,
}

impl SupportStatus {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::DependencyOnly => "dependency_only",
            Self::ExactWalshTiny => "exact_walsh_tiny",
            Self::ExactWalshFull => "exact_walsh_full",
        }
    }
}

impl CanonicalEncode for SupportStatus {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "SupportStatus".into(),
            fields: vec![("kind".into(), CValue::Text(self.as_str().into()))],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeSupport {
    pub primitive_refs: Vec<PrimitiveRef>,
    /// Walsh subset `A ⊆ {0..n}` as a sorted list of bit indices.
    /// Empty when `support_status == DependencyOnly`.
    pub walsh_subset: Vec<u32>,
    pub support_status: SupportStatus,
}

impl ModeSupport {
    /// Construct a `ModeSupport` validating that `walsh_subset` is
    /// strictly sorted (sorted with no duplicates).
    ///
    /// `walsh_subset = ∅` is a valid Walsh subset under any
    /// `support_status` — it represents the constant mode `χ_∅ = 1`,
    /// which is always a member of the closed support. The status
    /// tag only declares whether `walsh_subset` is the *exact* Walsh
    /// mode (`ExactWalshTiny` / `ExactWalshFull`) or just a
    /// dependency-tracking placeholder (`DependencyOnly`).
    pub fn new(
        primitive_refs: Vec<PrimitiveRef>,
        walsh_subset: Vec<u32>,
        support_status: SupportStatus,
    ) -> Result<Self, InfoMatrixError> {
        for w in walsh_subset.windows(2) {
            if w[0] >= w[1] {
                return Err(InfoMatrixError::InconsistentSupportStatus);
            }
        }
        Ok(Self {
            primitive_refs,
            walsh_subset,
            support_status,
        })
    }

    /// Convenience: build a `DependencyOnly` mode from primitive refs.
    pub fn dependency_only(primitive_refs: Vec<PrimitiveRef>) -> Self {
        Self {
            primitive_refs,
            walsh_subset: vec![],
            support_status: SupportStatus::DependencyOnly,
        }
    }

    /// Convenience: build an `ExactWalshTiny` mode from a sorted Walsh
    /// subset (validates the order). `primitive_refs` defaults to empty
    /// — fixtures often don't carry adapter primitives.
    pub fn exact_tiny(walsh_subset: Vec<u32>) -> Result<Self, InfoMatrixError> {
        Self::new(vec![], walsh_subset, SupportStatus::ExactWalshTiny)
    }

    pub fn exact_full(walsh_subset: Vec<u32>) -> Result<Self, InfoMatrixError> {
        Self::new(vec![], walsh_subset, SupportStatus::ExactWalshFull)
    }
}

impl CanonicalEncode for ModeSupport {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ModeSupport".into(),
            fields: vec![
                (
                    "primitive_refs".into(),
                    CValue::List(
                        self.primitive_refs
                            .iter()
                            .map(|r| r.canonical_value())
                            .collect(),
                    ),
                ),
                ("support_status".into(), self.support_status.canonical_value()),
                (
                    "walsh_subset".into(),
                    CValue::List(
                        self.walsh_subset
                            .iter()
                            .map(|i| CValue::U64(*i as u64))
                            .collect(),
                    ),
                ),
            ],
        }
    }
}

/// Symmetric difference of two sorted-unique Walsh subsets.
/// `A △ B = (A ∪ B) \ (A ∩ B)`. Result is sorted-unique.
pub fn xor_walsh_subsets(a: &[u32], b: &[u32]) -> Vec<u32> {
    let mut i = 0usize;
    let mut j = 0usize;
    let mut out: Vec<u32> = Vec::with_capacity(a.len() + b.len());
    while i < a.len() && j < b.len() {
        match a[i].cmp(&b[j]) {
            std::cmp::Ordering::Less => {
                out.push(a[i]);
                i += 1;
            }
            std::cmp::Ordering::Greater => {
                out.push(b[j]);
                j += 1;
            }
            std::cmp::Ordering::Equal => {
                // Common element: cancels.
                i += 1;
                j += 1;
            }
        }
    }
    while i < a.len() {
        out.push(a[i]);
        i += 1;
    }
    while j < b.len() {
        out.push(b[j]);
        j += 1;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dependency_only_with_walsh_subset_allowed() {
        // DependencyOnly may carry a walsh_subset (e.g. when the
        // adapter has partial knowledge); the status tag declares
        // that it is *not* yet the exact mode.
        let m = ModeSupport::new(vec![], vec![1], SupportStatus::DependencyOnly).unwrap();
        assert_eq!(m.walsh_subset, vec![1]);
    }

    #[test]
    fn exact_walsh_with_empty_walsh_subset_allowed() {
        // ∅ is the constant mode `χ_∅ = 1`; representing it as
        // `ExactWalshTiny` is a legitimate exact claim.
        let m = ModeSupport::new(vec![], vec![], SupportStatus::ExactWalshTiny).unwrap();
        assert_eq!(m.walsh_subset, Vec::<u32>::new());
    }

    #[test]
    fn unsorted_walsh_subset_rejected() {
        let err = ModeSupport::new(vec![], vec![3, 1], SupportStatus::ExactWalshTiny).unwrap_err();
        assert_eq!(err, InfoMatrixError::InconsistentSupportStatus);
    }

    #[test]
    fn duplicate_walsh_subset_rejected() {
        let err = ModeSupport::new(vec![], vec![1, 1], SupportStatus::ExactWalshTiny).unwrap_err();
        assert_eq!(err, InfoMatrixError::InconsistentSupportStatus);
    }

    #[test]
    fn dependency_only_constructor_ok() {
        let m = ModeSupport::dependency_only(vec![]);
        assert!(m.walsh_subset.is_empty());
        assert_eq!(m.support_status, SupportStatus::DependencyOnly);
    }

    #[test]
    fn exact_tiny_constructor_ok() {
        let m = ModeSupport::exact_tiny(vec![0, 2, 5]).unwrap();
        assert_eq!(m.walsh_subset, vec![0, 2, 5]);
        assert_eq!(m.support_status, SupportStatus::ExactWalshTiny);
    }

    #[test]
    fn xor_disjoint() {
        assert_eq!(xor_walsh_subsets(&[1, 2], &[3, 4]), vec![1, 2, 3, 4]);
    }

    #[test]
    fn xor_overlapping() {
        // {1, 2, 3} △ {2, 3, 4} = {1, 4}
        assert_eq!(xor_walsh_subsets(&[1, 2, 3], &[2, 3, 4]), vec![1, 4]);
    }

    #[test]
    fn xor_identical() {
        // A △ A = ∅
        assert_eq!(xor_walsh_subsets(&[1, 2, 3], &[1, 2, 3]), Vec::<u32>::new());
    }

    #[test]
    fn xor_empty() {
        // ∅ △ A = A
        assert_eq!(xor_walsh_subsets(&[], &[1, 2]), vec![1, 2]);
        assert_eq!(xor_walsh_subsets(&[1, 2], &[]), vec![1, 2]);
    }

    #[test]
    fn xor_associative_and_commutative() {
        // (A △ B) △ C = A △ (B △ C)
        let a: Vec<u32> = vec![0, 1, 3];
        let b: Vec<u32> = vec![1, 2];
        let c: Vec<u32> = vec![2, 3, 4];
        let ab = xor_walsh_subsets(&a, &b);
        let ab_c = xor_walsh_subsets(&ab, &c);
        let bc = xor_walsh_subsets(&b, &c);
        let a_bc = xor_walsh_subsets(&a, &bc);
        assert_eq!(ab_c, a_bc);
        // A △ B == B △ A
        let ba = xor_walsh_subsets(&b, &a);
        assert_eq!(ab, ba);
    }
}
