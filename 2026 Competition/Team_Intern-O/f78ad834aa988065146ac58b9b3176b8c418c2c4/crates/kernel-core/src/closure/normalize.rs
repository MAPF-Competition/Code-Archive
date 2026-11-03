//! Predicate-expression normalizer.
//!
//! Per `docs/implementation/phase2.md` §5. The closure substrate dedupes
//! predicates by *canonical expression form*, not by pointer identity, so
//! syntactically distinct but logically equivalent expressions collapse to a
//! single closed predicate. Without this, the closure iteration would never
//! reach a fixed point — every pullback would produce a fresh syntax tree.
//!
//! The normalizer is deliberately *conservative*. It implements only those
//! rewrites that preserve syntax-level meaning without invoking a logical
//! reasoner:
//!
//! - flatten nested `And` / `Or` / `Add`,
//! - sort commutative children by canonical bytes,
//! - drop syntactically duplicate `And` / `Or` children (idempotence),
//! - collapse `Not(Const(b))` to `Const(!b)`,
//! - collapse `And([])` / `Or([])` / `Add([])` to their identity element
//!   (`true` / `false` / `0`),
//! - unwrap singleton `And([x])` / `Or([x])` / `Add([x])` to `x`,
//! - recurse into structural children (`Not`, `Sub`, `Ite`, `Lex`, …).
//!
//! It explicitly does **not**:
//!
//! - fold `And([Const(false), …])` to `Const(false)` (zero-element law),
//! - fold `Or([…, Const(true), …])` to `Const(true)` (one-element law),
//! - filter `Const(true)` from `And` or `Const(false)` from `Or`,
//! - rewrite `Eq(x, x)` to `Const(true)`,
//! - perform integer arithmetic constant folding,
//! - call any SMT solver or domain reasoner.
//!
//! These aggressive rewrites would erase syntactic distinctions that a later
//! adapter or pullback might need (per phase2.md §5: "the goal is
//! deterministic closure, not theorem proving").

use std::collections::HashSet;

use crate::canonical::CanonicalEncode;
use crate::hash::{sha256, Hash256};
use crate::semantics::{BoolExpr, EnumExpr, IntExpr, ScoreExpr};

/// Encode any internal closure-module type whose `CanonicalEncode` impl is
/// known to produce a sorted-fields `CValue`. Bugs in our impls would
/// surface here as a panic — preferable to silently corrupting hashes.
pub(super) fn enc_bytes<T: CanonicalEncode>(x: &T) -> Vec<u8> {
    x.canonical_bytes()
        .expect("canonical encoding of closure-internal type")
}

/// Canonicalize an expression and report a content-addressable hash that is
/// invariant under syntactically equivalent rewrites.
///
/// Implementations must be *idempotent*: `x.normalize().normalize()` must be
/// byte-identical to `x.normalize()` after canonical encoding. The default
/// `canonical_hash` impl normalizes first and then hashes the canonical
/// bytes (raw SHA-256, no domain prefix — that is the role of `PredicateId`,
/// see `crates/kernel-core/src/hash/ids.rs`).
pub trait NormalizeExpr: CanonicalEncode + Sized {
    fn normalize(&self) -> Self;

    fn canonical_hash(&self) -> Hash256 {
        let normalized = self.normalize();
        let bytes = enc_bytes(&normalized);
        Hash256::new(sha256(&bytes))
    }
}

// ---------------------------------------------------------------------------
// BoolExpr
// ---------------------------------------------------------------------------

impl NormalizeExpr for BoolExpr {
    fn normalize(&self) -> Self {
        match self {
            Self::Const(b) => Self::Const(*b),
            Self::Primitive(r) => Self::Primitive(r.clone()),
            Self::Not(inner) => {
                let inner = inner.normalize();
                if let Self::Const(c) = inner {
                    Self::Const(!c)
                } else {
                    Self::Not(Box::new(inner))
                }
            }
            Self::And(items) => normalize_bool_and(items),
            Self::Or(items) => normalize_bool_or(items),
            Self::EqInt(a, b) => Self::EqInt(a.normalize(), b.normalize()),
            Self::EqEnum(e, v) => Self::EqEnum(e.normalize(), v.clone()),
            Self::Le(a, b) => Self::Le(a.normalize(), b.normalize()),
            Self::Ge(a, b) => Self::Ge(a.normalize(), b.normalize()),
        }
    }
}

fn normalize_bool_and(raw: &[BoolExpr]) -> BoolExpr {
    let mut flat: Vec<BoolExpr> = Vec::with_capacity(raw.len());
    for c in raw {
        match c.normalize() {
            BoolExpr::And(grandchildren) => flat.extend(grandchildren),
            other => flat.push(other),
        }
    }
    let deduped = dedupe_and_sort(flat);
    match deduped.len() {
        0 => BoolExpr::Const(true),
        1 => deduped.into_iter().next().expect("len == 1"),
        _ => BoolExpr::And(deduped),
    }
}

fn normalize_bool_or(raw: &[BoolExpr]) -> BoolExpr {
    let mut flat: Vec<BoolExpr> = Vec::with_capacity(raw.len());
    for c in raw {
        match c.normalize() {
            BoolExpr::Or(grandchildren) => flat.extend(grandchildren),
            other => flat.push(other),
        }
    }
    let deduped = dedupe_and_sort(flat);
    match deduped.len() {
        0 => BoolExpr::Const(false),
        1 => deduped.into_iter().next().expect("len == 1"),
        _ => BoolExpr::Or(deduped),
    }
}

fn dedupe_and_sort(items: Vec<BoolExpr>) -> Vec<BoolExpr> {
    let mut seen: HashSet<Vec<u8>> = HashSet::new();
    let mut deduped: Vec<BoolExpr> = Vec::with_capacity(items.len());
    for c in items {
        let bytes = enc_bytes(&c);
        if seen.insert(bytes) {
            deduped.push(c);
        }
    }
    deduped.sort_by_cached_key(enc_bytes);
    deduped
}

// ---------------------------------------------------------------------------
// IntExpr
// ---------------------------------------------------------------------------

impl NormalizeExpr for IntExpr {
    fn normalize(&self) -> Self {
        match self {
            Self::Const(n) => Self::Const(*n),
            Self::PrimitiveInt(r) => Self::PrimitiveInt(r.clone()),
            Self::Ite {
                cond,
                then_v,
                else_v,
            } => Self::Ite {
                cond: Box::new(cond.normalize()),
                then_v: Box::new(then_v.normalize()),
                else_v: Box::new(else_v.normalize()),
            },
            Self::Add(items) => normalize_int_add(items),
            Self::Sub(a, b) => Self::Sub(Box::new(a.normalize()), Box::new(b.normalize())),
        }
    }
}

fn normalize_int_add(raw: &[IntExpr]) -> IntExpr {
    let mut flat: Vec<IntExpr> = Vec::with_capacity(raw.len());
    for c in raw {
        match c.normalize() {
            IntExpr::Add(grandchildren) => flat.extend(grandchildren),
            other => flat.push(other),
        }
    }
    // Sort commutatively by canonical bytes. Do NOT dedupe — `x + x ≠ x`
    // (unlike And which is idempotent). Multiplicities of identical
    // summands are semantically meaningful and must be preserved.
    flat.sort_by_cached_key(enc_bytes);
    match flat.len() {
        0 => IntExpr::Const(0),
        1 => flat.into_iter().next().expect("len == 1"),
        _ => IntExpr::Add(flat),
    }
}

// ---------------------------------------------------------------------------
// EnumExpr / ScoreExpr
// ---------------------------------------------------------------------------

impl NormalizeExpr for EnumExpr {
    fn normalize(&self) -> Self {
        match self {
            Self::Primitive(r) => Self::Primitive(r.clone()),
        }
    }
}

impl NormalizeExpr for ScoreExpr {
    fn normalize(&self) -> Self {
        match self {
            Self::Scalar(e) => Self::Scalar(e.normalize()),
            Self::Lex(es) => Self::Lex(es.iter().map(|e| e.normalize()).collect()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::semantics::{DomainArg, PrimitiveId, PrimitiveRef};

    fn p(name: &str) -> BoolExpr {
        BoolExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new(name).expect("valid id"),
            args: vec![],
        })
    }

    fn pi(name: &str) -> IntExpr {
        IntExpr::PrimitiveInt(PrimitiveRef {
            id: PrimitiveId::new(name).expect("valid id"),
            args: vec![],
        })
    }

    fn p_arg(name: &str, arg: i64) -> BoolExpr {
        BoolExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new(name).expect("valid id"),
            args: vec![DomainArg::Int(arg)],
        })
    }

    fn enc(e: &BoolExpr) -> Vec<u8> {
        enc_bytes(e)
    }

    fn enc_int(e: &IntExpr) -> Vec<u8> {
        enc_bytes(e)
    }

    // -- Sort -----------------------------------------------------------

    #[test]
    fn and_children_sorted() {
        let unsorted = BoolExpr::And(vec![p("z"), p("a"), p("m")]);
        let sorted = unsorted.normalize();
        let manual = BoolExpr::And(vec![p("a"), p("m"), p("z")]);
        assert_eq!(enc(&sorted), enc(&manual));
    }

    #[test]
    fn or_children_sorted() {
        let unsorted = BoolExpr::Or(vec![p("z"), p("a")]);
        let sorted = unsorted.normalize();
        let manual = BoolExpr::Or(vec![p("a"), p("z")]);
        assert_eq!(enc(&sorted), enc(&manual));
    }

    #[test]
    fn add_children_sorted() {
        let unsorted = IntExpr::Add(vec![pi("z"), pi("a"), pi("m")]);
        let sorted = unsorted.normalize();
        let manual = IntExpr::Add(vec![pi("a"), pi("m"), pi("z")]);
        assert_eq!(enc_int(&sorted), enc_int(&manual));
    }

    // -- Flatten --------------------------------------------------------

    #[test]
    fn nested_and_flattened() {
        let nested = BoolExpr::And(vec![
            p("a"),
            BoolExpr::And(vec![p("b"), p("c")]),
            BoolExpr::And(vec![BoolExpr::And(vec![p("d")]), p("e")]),
        ]);
        let flat = nested.normalize();
        let manual = BoolExpr::And(vec![p("a"), p("b"), p("c"), p("d"), p("e")]);
        assert_eq!(enc(&flat), enc(&manual));
    }

    #[test]
    fn nested_or_flattened() {
        let nested = BoolExpr::Or(vec![p("a"), BoolExpr::Or(vec![p("b"), p("c")])]);
        let flat = nested.normalize();
        let manual = BoolExpr::Or(vec![p("a"), p("b"), p("c")]);
        assert_eq!(enc(&flat), enc(&manual));
    }

    #[test]
    fn nested_add_flattened() {
        let nested = IntExpr::Add(vec![pi("a"), IntExpr::Add(vec![pi("b"), pi("c")])]);
        let flat = nested.normalize();
        let manual = IntExpr::Add(vec![pi("a"), pi("b"), pi("c")]);
        assert_eq!(enc_int(&flat), enc_int(&manual));
    }

    // -- Dedupe ---------------------------------------------------------

    #[test]
    fn duplicate_and_child_removed() {
        let dup = BoolExpr::And(vec![p("a"), p("b"), p("a"), p("a")]);
        let n = dup.normalize();
        let manual = BoolExpr::And(vec![p("a"), p("b")]);
        assert_eq!(enc(&n), enc(&manual));
    }

    #[test]
    fn duplicate_or_child_removed() {
        let dup = BoolExpr::Or(vec![p("a"), p("b"), p("a")]);
        let n = dup.normalize();
        let manual = BoolExpr::Or(vec![p("a"), p("b")]);
        assert_eq!(enc(&n), enc(&manual));
    }

    #[test]
    fn add_does_not_dedupe() {
        // x + x must remain x + x — multiplicities are semantic, unlike
        // boolean idempotence.
        let dup = IntExpr::Add(vec![pi("x"), pi("x")]);
        let n = dup.normalize();
        match n {
            IntExpr::Add(items) => assert_eq!(items.len(), 2),
            other => panic!("expected Add of 2, got {other:?}"),
        }
    }

    // -- Identity / unwrap ---------------------------------------------

    #[test]
    fn empty_and_is_const_true() {
        let e = BoolExpr::And(vec![]).normalize();
        assert_eq!(e, BoolExpr::Const(true));
    }

    #[test]
    fn empty_or_is_const_false() {
        let e = BoolExpr::Or(vec![]).normalize();
        assert_eq!(e, BoolExpr::Const(false));
    }

    #[test]
    fn empty_add_is_const_zero() {
        let e = IntExpr::Add(vec![]).normalize();
        assert_eq!(e, IntExpr::Const(0));
    }

    #[test]
    fn singleton_and_unwraps() {
        let e = BoolExpr::And(vec![p("a")]).normalize();
        assert_eq!(e, p("a"));
    }

    #[test]
    fn singleton_or_unwraps() {
        let e = BoolExpr::Or(vec![p("a")]).normalize();
        assert_eq!(e, p("a"));
    }

    #[test]
    fn singleton_add_unwraps() {
        let e = IntExpr::Add(vec![pi("a")]).normalize();
        assert_eq!(e, pi("a"));
    }

    // -- Not(Const) flip ------------------------------------------------

    #[test]
    fn not_const_collapses() {
        let e = BoolExpr::Not(Box::new(BoolExpr::Const(true))).normalize();
        assert_eq!(e, BoolExpr::Const(false));
        let e = BoolExpr::Not(Box::new(BoolExpr::Const(false))).normalize();
        assert_eq!(e, BoolExpr::Const(true));
    }

    // -- Conservative: do NOT aggressively fold -----------------------

    #[test]
    fn constant_not_folded() {
        // The conservative normalizer does NOT collapse And containing
        // Const(false) to Const(false), and does NOT filter Const(true)
        // out of And. Both children survive (after sort/dedupe). Same
        // discipline for Or with Const(true).
        let e = BoolExpr::And(vec![BoolExpr::Const(false), p("x")]).normalize();
        match &e {
            BoolExpr::And(items) => {
                assert_eq!(items.len(), 2);
                assert!(items.iter().any(|i| matches!(i, BoolExpr::Const(false))));
                assert!(items.iter().any(|i| i == &p("x")));
            }
            other => panic!("expected And, got {other:?}"),
        }

        let e = BoolExpr::And(vec![BoolExpr::Const(true), p("x")]).normalize();
        match &e {
            BoolExpr::And(items) => {
                assert_eq!(items.len(), 2);
                assert!(items.iter().any(|i| matches!(i, BoolExpr::Const(true))));
            }
            other => panic!("expected And, got {other:?}"),
        }
    }

    // -- Idempotence ----------------------------------------------------

    #[test]
    fn normalize_is_idempotent() {
        let e = BoolExpr::And(vec![
            BoolExpr::Or(vec![p("z"), p("a")]),
            BoolExpr::And(vec![p("b"), p("a")]),
            BoolExpr::Not(Box::new(BoolExpr::Const(true))),
        ]);
        let once = e.normalize();
        let twice = once.normalize();
        assert_eq!(enc(&once), enc(&twice));
    }

    // -- canonical_hash -------------------------------------------------

    #[test]
    fn same_expr_same_hash() {
        // Two syntactically distinct but canonically equivalent
        // expressions must produce the same canonical_hash.
        let a = BoolExpr::And(vec![p_arg("foo", 1), p_arg("bar", 0)]);
        let b = BoolExpr::And(vec![p_arg("bar", 0), p_arg("foo", 1)]);
        assert_eq!(a.canonical_hash(), b.canonical_hash());
    }

    #[test]
    fn different_expr_different_hash() {
        let a = BoolExpr::And(vec![p("x"), p("y")]);
        let b = BoolExpr::And(vec![p("x"), p("z")]);
        assert_ne!(a.canonical_hash(), b.canonical_hash());
    }

    #[test]
    fn deduped_same_as_pre_deduped() {
        let dup = BoolExpr::And(vec![p("a"), p("b"), p("a")]);
        let nodup = BoolExpr::And(vec![p("a"), p("b")]);
        assert_eq!(dup.canonical_hash(), nodup.canonical_hash());
    }

    #[test]
    fn enum_expr_recurses() {
        use crate::semantics::EnumExpr;
        let e = EnumExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new("phase").expect("valid id"),
            args: vec![],
        });
        let n = e.normalize();
        assert_eq!(e, n);
    }

    #[test]
    fn score_expr_normalizes_inner() {
        let s = ScoreExpr::Scalar(IntExpr::Add(vec![pi("z"), pi("a")]));
        let n = s.normalize();
        let expected = ScoreExpr::Scalar(IntExpr::Add(vec![pi("a"), pi("z")]));
        assert_eq!(enc_bytes(&n), enc_bytes(&expected));
    }
}
