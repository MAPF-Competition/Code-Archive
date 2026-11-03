//! Closure-substrate predicates: `ClosedExpr`, `ClosedValueKind`,
//! `PredicateOrigin`, and `ClosedPredicate`.
//!
//! Per `docs/implementation/phase2.md` §4. A `ClosedPredicate` is a closed
//! semantic observable in `Σ_Π = μT_G`: an expression over the packet's
//! primitive registry, paired with its origin (primitive seed, goal, score
//! component, legal predicate, or pullback through an action), depth in the
//! closure iteration, dependency back-pointers, and a cached canonical
//! content hash. `PredicateId` is computed by lifting the same canonical
//! bytes under the predicate domain prefix (see
//! `crates/kernel-core/src/hash/ids.rs`), so syntactically distinct but
//! canonically equivalent expressions collapse to a single `id`.
//!
//! `ClosedExpr` is a thin wrapper around the Phase 1 expression AST
//! (`BoolExpr` / `IntExpr` / `EnumExpr` / `ScoreExpr`). It is not a parallel
//! AST — every recursion lives in Phase 1 types, and this enum only
//! discriminates the four value kinds an observable can have.

use crate::canonical::{CValue, CanonicalEncode};
use crate::hash::{sha256, Hash256, PredicateId};
use crate::semantics::{BoolExpr, EnumExpr, IntExpr, ScoreExpr};

use super::action_schema_id::ActionSchemaId;
use super::errors::ClosureError;
use super::normalize::{enc_bytes, NormalizeExpr};

// ---------------------------------------------------------------------------
// ClosedExpr
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClosedExpr {
    Bool(BoolExpr),
    Int(IntExpr),
    Enum(EnumExpr),
    Score(ScoreExpr),
}

impl ClosedExpr {
    pub fn variant_name(&self) -> &'static str {
        match self {
            Self::Bool(_) => "bool",
            Self::Int(_) => "int",
            Self::Enum(_) => "enum",
            Self::Score(_) => "score",
        }
    }
}

impl CanonicalEncode for ClosedExpr {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Bool(e) => CValue::Struct {
                type_name: "ClosedExpr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("bool".into())),
                ],
            },
            Self::Int(e) => CValue::Struct {
                type_name: "ClosedExpr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("int".into())),
                ],
            },
            Self::Enum(e) => CValue::Struct {
                type_name: "ClosedExpr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("enum".into())),
                ],
            },
            Self::Score(e) => CValue::Struct {
                type_name: "ClosedExpr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("score".into())),
                ],
            },
        }
    }
}

impl NormalizeExpr for ClosedExpr {
    fn normalize(&self) -> Self {
        match self {
            Self::Bool(e) => Self::Bool(e.normalize()),
            Self::Int(e) => Self::Int(e.normalize()),
            Self::Enum(e) => Self::Enum(e.normalize()),
            Self::Score(e) => Self::Score(e.normalize()),
        }
    }
}

// ---------------------------------------------------------------------------
// ClosedValueKind
// ---------------------------------------------------------------------------

/// What value a closed predicate evaluates to.
///
/// Per phase2.md §4. `ScoreComponent` is *not* a value type — it is a
/// `Int`-shaped observable that has been tagged as a decomposed score
/// component (see phase2.md §8: "Score is an expression over primitives.
/// For closure, decompose score into components"). Components participate
/// in pullbacks the same way as `IntValue` observables but flow into the
/// substrate's score-bound machinery in Phase 3.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClosedValueKind {
    Bool,
    Int,
    Enum(Vec<String>),
    ScoreComponent,
}

impl ClosedValueKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Bool => "bool",
            Self::Int => "int",
            Self::Enum(_) => "enum",
            Self::ScoreComponent => "score_component",
        }
    }
}

impl CanonicalEncode for ClosedValueKind {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Bool => CValue::Struct {
                type_name: "ClosedValueKind".into(),
                fields: vec![("kind".into(), CValue::Text("bool".into()))],
            },
            Self::Int => CValue::Struct {
                type_name: "ClosedValueKind".into(),
                fields: vec![("kind".into(), CValue::Text("int".into()))],
            },
            Self::Enum(variants) => CValue::Struct {
                type_name: "ClosedValueKind".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("enum".into())),
                    (
                        "variants".into(),
                        CValue::List(variants.iter().map(|v| CValue::Text(v.clone())).collect()),
                    ),
                ],
            },
            Self::ScoreComponent => CValue::Struct {
                type_name: "ClosedValueKind".into(),
                fields: vec![("kind".into(), CValue::Text("score_component".into()))],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// PredicateOrigin
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PredicateOrigin {
    /// Seeded directly from the packet's primitive registry.
    Primitive,
    /// Seeded from the packet's goal predicate.
    Goal,
    /// Seeded from a decomposed score-expression component.
    Score,
    /// `Legal(·, action_schema)` — the legality predicate of an action
    /// schema, included in `B_0` per the engineering anchor §3.
    Legal { action_schema_id: ActionSchemaId },
    /// A backward pullback `f ∘ F_a` of a `source_predicate` through
    /// `action_schema_id`. `source_depth` records the depth at which
    /// `source_predicate` was already in the closure when this pullback
    /// was created.
    Pullback {
        source_predicate: PredicateId,
        action_schema_id: ActionSchemaId,
        source_depth: u64,
    },
    /// Reserved for canonicalizations that the closure compiler synthesizes
    /// from existing predicates (e.g. structural equalities). Phase 2A does
    /// not produce these; the variant is included so later commits can
    /// extend without bumping the receipt schema.
    CanonicalDerived,
}

impl CanonicalEncode for PredicateOrigin {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Primitive => CValue::Struct {
                type_name: "PredicateOrigin".into(),
                fields: vec![("kind".into(), CValue::Text("primitive".into()))],
            },
            Self::Goal => CValue::Struct {
                type_name: "PredicateOrigin".into(),
                fields: vec![("kind".into(), CValue::Text("goal".into()))],
            },
            Self::Score => CValue::Struct {
                type_name: "PredicateOrigin".into(),
                fields: vec![("kind".into(), CValue::Text("score".into()))],
            },
            Self::Legal { action_schema_id } => CValue::Struct {
                type_name: "PredicateOrigin".into(),
                fields: vec![
                    ("action_schema_id".into(), action_schema_id.canonical_value()),
                    ("kind".into(), CValue::Text("legal".into())),
                ],
            },
            Self::Pullback {
                source_predicate,
                action_schema_id,
                source_depth,
            } => CValue::Struct {
                type_name: "PredicateOrigin".into(),
                fields: vec![
                    ("action_schema_id".into(), action_schema_id.canonical_value()),
                    ("kind".into(), CValue::Text("pullback".into())),
                    ("source_depth".into(), CValue::U64(*source_depth)),
                    ("source_predicate".into(), source_predicate.canonical_value()),
                ],
            },
            Self::CanonicalDerived => CValue::Struct {
                type_name: "PredicateOrigin".into(),
                fields: vec![("kind".into(), CValue::Text("canonical_derived".into()))],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// ClosedPredicate
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClosedPredicate {
    pub id: PredicateId,
    pub expr: ClosedExpr,
    pub value_kind: ClosedValueKind,
    pub origin: PredicateOrigin,
    pub depth: u64,
    pub deps: Vec<PredicateId>,
    pub canonical_hash: Hash256,
}

impl ClosedPredicate {
    /// Construct a closed predicate from an expression + metadata.
    ///
    /// The `expr` is normalized via `NormalizeExpr` before its canonical
    /// hash and `PredicateId` are computed, so syntactically distinct but
    /// canonically equivalent expressions produce the same identity. The
    /// declared `value_kind` is checked against the variant of `ClosedExpr`;
    /// disagreements are rejected with `ClosureError::ValueKindMismatch`.
    pub fn build(
        expr: ClosedExpr,
        value_kind: ClosedValueKind,
        origin: PredicateOrigin,
        depth: u64,
        deps: Vec<PredicateId>,
    ) -> Result<Self, ClosureError> {
        check_value_kind(&expr, &value_kind)?;
        let normalized = expr.normalize();
        let bytes = enc_bytes(&normalized);
        let canonical_hash = Hash256::new(sha256(&bytes));
        let id = PredicateId::from_canonical_bytes(&bytes);
        Ok(Self {
            id,
            expr: normalized,
            value_kind,
            origin,
            depth,
            deps,
            canonical_hash,
        })
    }
}

impl CanonicalEncode for ClosedPredicate {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ClosedPredicate".into(),
            fields: vec![
                ("canonical_hash".into(), self.canonical_hash.canonical_value()),
                (
                    "deps".into(),
                    CValue::List(self.deps.iter().map(|d| d.canonical_value()).collect()),
                ),
                ("depth".into(), CValue::U64(self.depth)),
                ("expr".into(), self.expr.canonical_value()),
                ("id".into(), self.id.canonical_value()),
                ("origin".into(), self.origin.canonical_value()),
                ("value_kind".into(), self.value_kind.canonical_value()),
            ],
        }
    }
}

fn check_value_kind(expr: &ClosedExpr, kind: &ClosedValueKind) -> Result<(), ClosureError> {
    let ok = matches!(
        (expr, kind),
        (ClosedExpr::Bool(_), ClosedValueKind::Bool)
            | (ClosedExpr::Int(_), ClosedValueKind::Int)
            | (ClosedExpr::Int(_), ClosedValueKind::ScoreComponent)
            | (ClosedExpr::Enum(_), ClosedValueKind::Enum(_))
            | (ClosedExpr::Score(_), ClosedValueKind::ScoreComponent)
    );
    if ok {
        Ok(())
    } else {
        Err(ClosureError::ValueKindMismatch {
            expected: kind.as_str(),
            found: expr.variant_name(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::semantics::{BoolExpr, IntExpr, PrimitiveId, PrimitiveRef};

    fn bool_p(name: &str) -> BoolExpr {
        BoolExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new(name).expect("valid id"),
            args: vec![],
        })
    }

    fn int_p(name: &str) -> IntExpr {
        IntExpr::PrimitiveInt(PrimitiveRef {
            id: PrimitiveId::new(name).expect("valid id"),
            args: vec![],
        })
    }

    // -- value-kind agreement -----------------------------------------

    #[test]
    fn bool_expr_with_bool_kind_ok() {
        let p = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("at")),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        );
        assert!(p.is_ok());
    }

    #[test]
    fn int_expr_with_int_kind_ok() {
        let p = ClosedPredicate::build(
            ClosedExpr::Int(int_p("counter")),
            ClosedValueKind::Int,
            PredicateOrigin::Primitive,
            0,
            vec![],
        );
        assert!(p.is_ok());
    }

    #[test]
    fn int_expr_with_score_component_ok() {
        // Decomposed score components carry IntExpr + ScoreComponent kind.
        let p = ClosedPredicate::build(
            ClosedExpr::Int(int_p("counter")),
            ClosedValueKind::ScoreComponent,
            PredicateOrigin::Score,
            0,
            vec![],
        );
        assert!(p.is_ok());
    }

    #[test]
    fn bool_expr_with_int_kind_rejected() {
        let p = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("at")),
            ClosedValueKind::Int,
            PredicateOrigin::Primitive,
            0,
            vec![],
        );
        match p {
            Err(ClosureError::ValueKindMismatch { expected, found }) => {
                assert_eq!(expected, "int");
                assert_eq!(found, "bool");
            }
            other => panic!("expected ValueKindMismatch, got {other:?}"),
        }
    }

    // -- canonical identity -------------------------------------------

    #[test]
    fn equivalent_exprs_share_id() {
        let p1 = ClosedPredicate::build(
            ClosedExpr::Bool(BoolExpr::And(vec![bool_p("a"), bool_p("b")])),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        let p2 = ClosedPredicate::build(
            ClosedExpr::Bool(BoolExpr::And(vec![bool_p("b"), bool_p("a")])),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        assert_eq!(p1.id, p2.id);
        assert_eq!(p1.canonical_hash, p2.canonical_hash);
    }

    #[test]
    fn id_independent_of_origin_and_depth() {
        // Two predicates with the same canonical expression but different
        // origin / depth still share canonical_hash and id — origin and
        // depth are metadata, not identity.
        let p1 = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("a")),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        let p2 = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("a")),
            ClosedValueKind::Bool,
            PredicateOrigin::Goal,
            5,
            vec![],
        )
        .expect("ok");
        assert_eq!(p1.id, p2.id);
        assert_eq!(p1.canonical_hash, p2.canonical_hash);
    }

    #[test]
    fn distinct_exprs_have_distinct_ids() {
        let p1 = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("a")),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        let p2 = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("b")),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        assert_ne!(p1.id, p2.id);
    }

    #[test]
    fn predicate_canonical_hash_no_domain_prefix() {
        // canonical_hash is the *raw* sha256 of canonical bytes; the
        // PredicateId differs because it lifts the same bytes under the
        // predicate domain prefix. Both must be derivable but they are
        // distinct hash values.
        let p = ClosedPredicate::build(
            ClosedExpr::Bool(bool_p("a")),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        assert_ne!(p.canonical_hash, *p.id.as_hash());
    }

    #[test]
    fn build_normalizes_expr() {
        // After build(), the stored `expr` is the normalized form. Even
        // if we feed an unsorted And, the stored expression has sorted
        // children.
        let p = ClosedPredicate::build(
            ClosedExpr::Bool(BoolExpr::And(vec![bool_p("z"), bool_p("a")])),
            ClosedValueKind::Bool,
            PredicateOrigin::Primitive,
            0,
            vec![],
        )
        .expect("ok");
        let unsorted = ClosedExpr::Bool(BoolExpr::And(vec![bool_p("z"), bool_p("a")]));
        let bytes_unsorted = enc_bytes(&unsorted);
        let bytes_stored = enc_bytes(&p.expr);
        assert_ne!(bytes_unsorted, bytes_stored);
        let sorted = ClosedExpr::Bool(BoolExpr::And(vec![bool_p("a"), bool_p("z")]));
        let bytes_sorted = enc_bytes(&sorted);
        assert_eq!(bytes_stored, bytes_sorted);
    }
}
