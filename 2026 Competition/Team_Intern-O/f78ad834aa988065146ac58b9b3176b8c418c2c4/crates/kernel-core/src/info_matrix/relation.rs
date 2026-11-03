//! `RelationSupport` and `ensure_relation_pair` — symmetric-difference
//! pair tracking for the relation-consistency check.
//!
//! Per `docs/implementation/phase2.md` §12 and
//! `docs/anchors/05_canonical_math_anchor.md` §12 (verification check
//! (ii)). The relation-consistency law
//!
//! ```text
//! s_∗(A) · s_∗(B) = s_∗(A △ B)
//! ```
//!
//! is the second of the three checks the math anchor demands of any
//! actuality character. Per phase2.md §12, the engineering form
//! tracks the law *lazily*: the closure compiler does not enumerate
//! all pairs `(A, B)` (that's `O(n²)`); instead, when an adapter
//! needs the law for a specific pair, it calls `ensure_relation_pair`
//! to register `(i, j)` and the implied third index `k` for
//! `A_i △ A_j` in the view. Phase 2E's tiny fixtures verify the law
//! on small enumerated supports; Phase 6 verifies it at receipt level
//! on real packets.

use super::errors::InfoMatrixError;
use super::finite_view::FiniteInfoMatrixView;
use super::mode_support::{xor_walsh_subsets, ModeSupport, SupportStatus};

/// Return record from `ensure_relation_pair`: the indices of the two
/// input modes plus the implied third index for `A_i △ A_j`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RelationSupport {
    pub left: usize,
    pub right: usize,
    pub xor: usize,
}

/// Ensure the view contains both `a` and `b` (inserting if absent),
/// computes the symmetric-difference mode `A_i △ A_j`, ensures it
/// is also present, records the `(left, right)` pair in
/// `relation_pairs_to_check`, and returns the three indices.
///
/// Both `a` and `b` must carry an exact Walsh subset
/// (`ExactWalshTiny` or `ExactWalshFull`). `DependencyOnly` modes
/// have no Walsh subset for the symmetric difference; they are
/// tracked separately by Phase 6's dependency-only relation
/// recorder (not in scope for Phase 2E).
pub fn ensure_relation_pair(
    view: &mut FiniteInfoMatrixView,
    a: ModeSupport,
    b: ModeSupport,
) -> Result<RelationSupport, InfoMatrixError> {
    if matches!(a.support_status, SupportStatus::DependencyOnly)
        || matches!(b.support_status, SupportStatus::DependencyOnly)
    {
        return Err(InfoMatrixError::RelationRequiresWalshSubset);
    }

    let xor_subset = xor_walsh_subsets(&a.walsh_subset, &b.walsh_subset);

    // Build the xor mode with the weaker of the two input statuses
    // (ExactWalshTiny dominates ExactWalshFull because it makes the
    // smaller claim). `xor_subset` may be empty (A △ A = ∅), which
    // is a perfectly valid Walsh subset under any status — see
    // `ModeSupport::new` docs.
    let xor_status = match (a.support_status, b.support_status) {
        (SupportStatus::ExactWalshFull, SupportStatus::ExactWalshFull) => {
            SupportStatus::ExactWalshFull
        }
        _ => SupportStatus::ExactWalshTiny,
    };
    let xor_mode = ModeSupport::new(vec![], xor_subset, xor_status)?;

    let i = view.find_or_insert_mode(a);
    let j = view.find_or_insert_mode(b);
    let k = view.find_or_insert_mode(xor_mode);

    if !view.relation_pairs_to_check.contains(&(i, j)) {
        view.relation_pairs_to_check.push((i, j));
    }

    Ok(RelationSupport {
        left: i,
        right: j,
        xor: k,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ensure_relation_pair_inserts_three_modes() {
        let mut v = FiniteInfoMatrixView::build(
            vec![ModeSupport::exact_tiny(vec![]).unwrap()],
            vec![1],
        )
        .unwrap();
        let a = ModeSupport::exact_tiny(vec![0]).unwrap();
        let b = ModeSupport::exact_tiny(vec![1]).unwrap();
        let rel = ensure_relation_pair(&mut v, a, b).unwrap();
        // Three modes: ∅ (existing), {0} (new), {1} (new), {0,1} (xor).
        assert_eq!(v.closed_support.len(), 4);
        assert_eq!(rel.left, 1);
        assert_eq!(rel.right, 2);
        assert_eq!(rel.xor, 3);
        assert_eq!(v.relation_pairs_to_check.len(), 1);
    }

    #[test]
    fn ensure_relation_pair_dedupes_on_repeat() {
        let mut v = FiniteInfoMatrixView::default();
        let a = || ModeSupport::exact_tiny(vec![0]).unwrap();
        let b = || ModeSupport::exact_tiny(vec![1]).unwrap();
        ensure_relation_pair(&mut v, a(), b()).unwrap();
        ensure_relation_pair(&mut v, a(), b()).unwrap();
        // Pair tracked once, not twice.
        assert_eq!(v.relation_pairs_to_check.len(), 1);
        // Modes deduped: {0}, {1}, {0,1} only.
        assert_eq!(v.closed_support.len(), 3);
    }

    #[test]
    fn ensure_relation_pair_rejects_dependency_only() {
        let mut v = FiniteInfoMatrixView::default();
        let a = ModeSupport::dependency_only(vec![]);
        let b = ModeSupport::exact_tiny(vec![0]).unwrap();
        let err = ensure_relation_pair(&mut v, a, b).unwrap_err();
        assert_eq!(err, InfoMatrixError::RelationRequiresWalshSubset);
    }

    #[test]
    fn ensure_relation_pair_self_xor_is_empty() {
        // A △ A = ∅. The xor index points to the empty-subset mode.
        let mut v = FiniteInfoMatrixView::default();
        let a = || ModeSupport::exact_tiny(vec![1, 2]).unwrap();
        let rel = ensure_relation_pair(&mut v, a(), a()).unwrap();
        // Modes: {1,2} (a, deduped), ∅ (xor).
        assert_eq!(v.closed_support.len(), 2);
        assert_eq!(rel.left, 0);
        assert_eq!(rel.right, 0);
        assert_eq!(rel.xor, 1);
        assert_eq!(v.closed_support[1].walsh_subset, Vec::<u32>::new());
    }
}
