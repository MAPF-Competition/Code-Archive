//! Expression AST + evaluator integration tests (`docs/implementation/
//! phase1.md` §1B + §1D + §1J).
//!
//! Covers:
//! - canonical round-trips for every Expr / BoolExpr / IntExpr / EnumExpr /
//!   ScoreExpr / PrimitiveRef variant,
//! - reference validation (unknown primitive, arity mismatch, kind /
//!   context mismatch, unknown enum variant),
//! - deterministic evaluation against a stub PrimitiveEvaluator for
//!   BoolExpr / IntExpr / EnumExpr / ScoreExpr,
//! - the §1J integration: an EqEnum check on q_phase[r,k,t] resolves
//!   correctly across all four declared variants.

use std::collections::HashMap;

use kernel_core::canonical::{decode_cvalue, CanonicalEncode};
use kernel_core::hash::Hash256;
use kernel_core::semantics::{
    validate_eq_enum_variants, BoolExpr, Codomain, DomainArg, DomainSort, EnumExpr, EvalError,
    Expr, ExprValidationError, ExprValue, IntExpr, PrimitiveDecl, PrimitiveEvaluator, PrimitiveId,
    PrimitiveKind, PrimitiveRef, PrimitiveRegistry, RefContext, ScoreExpr, ScoreValue,
};

fn h(byte: u8) -> Hash256 {
    Hash256::new([byte; 32])
}

// ---------------------------------------------------------------------------
// Canonical round-trips
// ---------------------------------------------------------------------------

fn rt<T: CanonicalEncode + std::fmt::Debug + PartialEq>(t: &T) {
    let bytes = t.canonical_bytes().expect("encode");
    let decoded = decode_cvalue(&bytes).expect("decode");
    assert_eq!(decoded, t.canonical_value());
}

fn pref(id: &str, args: Vec<DomainArg>) -> PrimitiveRef {
    PrimitiveRef {
        id: PrimitiveId::new(id).unwrap(),
        args,
    }
}

#[test]
fn primitive_ref_round_trips() {
    rt(&pref(
        "x",
        vec![
            DomainArg::Symbol("r0".into()),
            DomainArg::Int(2),
            DomainArg::Int(5),
        ],
    ));
    rt(&pref("score_total", vec![]));
}

#[test]
fn bool_expr_round_trips_all_variants() {
    rt(&BoolExpr::Const(true));
    rt(&BoolExpr::Const(false));
    rt(&BoolExpr::Primitive(pref("at", vec![DomainArg::Int(0)])));
    rt(&BoolExpr::Not(Box::new(BoolExpr::Const(true))));
    rt(&BoolExpr::And(vec![
        BoolExpr::Const(true),
        BoolExpr::Const(false),
    ]));
    rt(&BoolExpr::Or(vec![
        BoolExpr::Const(true),
        BoolExpr::Const(false),
    ]));
    rt(&BoolExpr::EqInt(IntExpr::Const(1), IntExpr::Const(2)));
    rt(&BoolExpr::EqEnum(
        EnumExpr::Primitive(pref("q_phase", vec![DomainArg::Int(0)])),
        "carrying".into(),
    ));
    rt(&BoolExpr::Le(IntExpr::Const(1), IntExpr::Const(2)));
    rt(&BoolExpr::Ge(IntExpr::Const(2), IntExpr::Const(1)));
}

#[test]
fn int_expr_round_trips_all_variants() {
    rt(&IntExpr::Const(0));
    rt(&IntExpr::Const(-1));
    rt(&IntExpr::PrimitiveInt(pref("count", vec![])));
    rt(&IntExpr::Add(vec![IntExpr::Const(1), IntExpr::Const(2)]));
    rt(&IntExpr::Sub(
        Box::new(IntExpr::Const(5)),
        Box::new(IntExpr::Const(2)),
    ));
    rt(&IntExpr::Ite {
        cond: Box::new(BoolExpr::Const(true)),
        then_v: Box::new(IntExpr::Const(1)),
        else_v: Box::new(IntExpr::Const(0)),
    });
}

#[test]
fn score_expr_round_trips() {
    rt(&ScoreExpr::Scalar(IntExpr::Const(42)));
    rt(&ScoreExpr::Lex(vec![
        IntExpr::Const(10),
        IntExpr::Const(20),
        IntExpr::Const(30),
    ]));
}

#[test]
fn expr_round_trips() {
    rt(&Expr::Bool(BoolExpr::Const(true)));
    rt(&Expr::Int(IntExpr::Const(7)));
    rt(&Expr::Score(ScoreExpr::Scalar(IntExpr::Const(7))));
}

// ---------------------------------------------------------------------------
// Validation against a registry
// ---------------------------------------------------------------------------

fn registry_with_q_phase() -> PrimitiveRegistry {
    let four = vec![
        "unassigned".to_string(),
        "assigned_reassignable".to_string(),
        "carrying".to_string(),
        "completed".to_string(),
    ];
    PrimitiveRegistry {
        primitives: vec![
            PrimitiveDecl {
                id: PrimitiveId::new("at").unwrap(),
                kind: PrimitiveKind::BoolPredicate,
                arity: 1,
                domain: vec![DomainSort::new("vertex_id")],
                codomain: Codomain::Bool,
                semantics_id: h(0x10),
            },
            PrimitiveDecl {
                id: PrimitiveId::new("count").unwrap(),
                kind: PrimitiveKind::IntValue,
                arity: 0,
                domain: vec![],
                codomain: Codomain::Int,
                semantics_id: h(0x20),
            },
            PrimitiveDecl {
                id: PrimitiveId::new("q_phase").unwrap(),
                kind: PrimitiveKind::EnumFamily {
                    variants: four.clone(),
                    exactly_one: true,
                },
                arity: 3,
                domain: vec![
                    DomainSort::new("robot_id"),
                    DomainSort::new("task_id"),
                    DomainSort::new("tick"),
                ],
                codomain: Codomain::Enum(four),
                semantics_id: h(0x30),
            },
        ],
    }
}

#[test]
fn validate_passes_on_well_formed_expr() {
    let r = registry_with_q_phase();
    let e = BoolExpr::And(vec![
        BoolExpr::Primitive(pref("at", vec![DomainArg::Int(5)])),
        BoolExpr::EqInt(
            IntExpr::PrimitiveInt(pref("count", vec![])),
            IntExpr::Const(10),
        ),
        BoolExpr::EqEnum(
            EnumExpr::Primitive(pref(
                "q_phase",
                vec![DomainArg::Int(0), DomainArg::Int(1), DomainArg::Int(2)],
            )),
            "carrying".into(),
        ),
    ]);
    e.validate(&r).expect("valid expression");
}

#[test]
fn validate_rejects_unknown_primitive() {
    let r = registry_with_q_phase();
    let e = BoolExpr::Primitive(pref("does_not_exist", vec![]));
    let errs = e.validate(&r).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, ExprValidationError::UnknownPrimitive(id) if id == "does_not_exist")));
}

#[test]
fn validate_rejects_arity_mismatch() {
    let r = registry_with_q_phase();
    // q_phase has arity 3; reference supplies only 1 arg.
    let e = BoolExpr::EqEnum(
        EnumExpr::Primitive(pref("q_phase", vec![DomainArg::Int(0)])),
        "carrying".into(),
    );
    let errs = e.validate(&r).unwrap_err();
    assert!(errs.iter().any(|err| matches!(
        err,
        ExprValidationError::ArityMismatch {
            declared: 3,
            actual: 1,
            ..
        }
    )));
}

#[test]
fn validate_rejects_kind_context_mismatch_bool_uses_int() {
    let r = registry_with_q_phase();
    // Use IntValue `count` in a BoolExpr::Primitive context.
    let e = BoolExpr::Primitive(pref("count", vec![]));
    let errs = e.validate(&r).unwrap_err();
    assert!(errs.iter().any(|err| matches!(
        err,
        ExprValidationError::KindContextMismatch {
            expected_context: RefContext::Bool,
            ..
        }
    )));
}

#[test]
fn validate_rejects_kind_context_mismatch_int_uses_bool() {
    let r = registry_with_q_phase();
    // Use BoolPredicate `at` in an IntExpr::PrimitiveInt context.
    let e = IntExpr::PrimitiveInt(pref("at", vec![DomainArg::Int(0)]));
    let errs = e.validate(&r).unwrap_err();
    assert!(errs.iter().any(|err| matches!(
        err,
        ExprValidationError::KindContextMismatch {
            expected_context: RefContext::Int,
            ..
        }
    )));
}

#[test]
fn validate_rejects_kind_context_mismatch_enum_uses_bool() {
    let r = registry_with_q_phase();
    // Use BoolPredicate `at` in an EnumExpr::Primitive context.
    let e = EnumExpr::Primitive(pref("at", vec![DomainArg::Int(0)]));
    let errs = e.validate(&r).unwrap_err();
    assert!(errs.iter().any(|err| matches!(
        err,
        ExprValidationError::KindContextMismatch {
            expected_context: RefContext::Enum,
            ..
        }
    )));
}

#[test]
fn validate_eq_enum_variants_accepts_declared_variant() {
    let r = registry_with_q_phase();
    let e = BoolExpr::EqEnum(
        EnumExpr::Primitive(pref(
            "q_phase",
            vec![DomainArg::Int(0), DomainArg::Int(1), DomainArg::Int(2)],
        )),
        "assigned_reassignable".into(),
    );
    validate_eq_enum_variants(&e, &r).expect("declared variant must pass");
}

#[test]
fn validate_eq_enum_variants_rejects_undeclared() {
    let r = registry_with_q_phase();
    let e = BoolExpr::EqEnum(
        EnumExpr::Primitive(pref(
            "q_phase",
            vec![DomainArg::Int(0), DomainArg::Int(1), DomainArg::Int(2)],
        )),
        "wandering".into(), // not in the four declared variants
    );
    let errs = validate_eq_enum_variants(&e, &r).unwrap_err();
    assert!(errs.iter().any(|err| matches!(
        err,
        ExprValidationError::UnknownEnumVariant { variant, .. } if variant == "wandering"
    )));
}

#[test]
fn validate_score_expr_walks_recursively() {
    let r = registry_with_q_phase();
    let s = ScoreExpr::Lex(vec![
        IntExpr::Add(vec![
            IntExpr::PrimitiveInt(pref("count", vec![])),
            IntExpr::Const(1),
        ]),
        IntExpr::PrimitiveInt(pref("missing", vec![])), // will error
    ]);
    let errs = s.validate(&r).unwrap_err();
    assert!(errs
        .iter()
        .any(|e| matches!(e, ExprValidationError::UnknownPrimitive(id) if id == "missing")));
}

// ---------------------------------------------------------------------------
// Stub evaluator + deterministic eval tests
// ---------------------------------------------------------------------------

#[derive(Default)]
struct StubState {
    bools: HashMap<String, bool>,
    ints: HashMap<String, i64>,
    enums: HashMap<String, String>,
}

struct StubEvaluator;

fn ref_key(r: &PrimitiveRef) -> String {
    let mut s = r.id.as_str().to_string();
    s.push('[');
    for (i, a) in r.args.iter().enumerate() {
        if i > 0 {
            s.push(',');
        }
        match a {
            DomainArg::Int(n) => s.push_str(&n.to_string()),
            DomainArg::Symbol(sym) => s.push_str(sym),
        }
    }
    s.push(']');
    s
}

impl PrimitiveEvaluator for StubEvaluator {
    type State = StubState;
    type Trace = ();

    fn eval_bool(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        _: &Self::Trace,
    ) -> Result<bool, EvalError> {
        state
            .bools
            .get(&ref_key(primitive))
            .copied()
            .ok_or_else(|| EvalError::UnknownPrimitive(ref_key(primitive)))
    }

    fn eval_int(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        _: &Self::Trace,
    ) -> Result<i64, EvalError> {
        state
            .ints
            .get(&ref_key(primitive))
            .copied()
            .ok_or_else(|| EvalError::UnknownPrimitive(ref_key(primitive)))
    }

    fn eval_enum(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        _: &Self::Trace,
    ) -> Result<String, EvalError> {
        state
            .enums
            .get(&ref_key(primitive))
            .cloned()
            .ok_or_else(|| EvalError::UnknownPrimitive(ref_key(primitive)))
    }
}

#[test]
fn bool_expr_eval_const_and_logical() {
    let s = StubState::default();
    let t = ();
    assert!(BoolExpr::Const(true).eval(&StubEvaluator, &s, &t).unwrap());
    assert!(!BoolExpr::Not(Box::new(BoolExpr::Const(true)))
        .eval(&StubEvaluator, &s, &t)
        .unwrap());
    assert!(
        BoolExpr::Or(vec![BoolExpr::Const(false), BoolExpr::Const(true)])
            .eval(&StubEvaluator, &s, &t)
            .unwrap()
    );
    assert!(
        !BoolExpr::And(vec![BoolExpr::Const(true), BoolExpr::Const(false)])
            .eval(&StubEvaluator, &s, &t)
            .unwrap()
    );
}

#[test]
fn bool_expr_short_circuits_and() {
    // If short-circuit fires correctly, an unknown primitive after a `false`
    // operand never gets evaluated.
    let s = StubState::default();
    let t = ();
    let e = BoolExpr::And(vec![
        BoolExpr::Const(false),
        BoolExpr::Primitive(pref("never_called", vec![])),
    ]);
    assert!(!e.eval(&StubEvaluator, &s, &t).unwrap());
}

#[test]
fn bool_expr_short_circuits_or() {
    let s = StubState::default();
    let t = ();
    let e = BoolExpr::Or(vec![
        BoolExpr::Const(true),
        BoolExpr::Primitive(pref("never_called", vec![])),
    ]);
    assert!(e.eval(&StubEvaluator, &s, &t).unwrap());
}

#[test]
fn int_expr_eval_arithmetic() {
    let s = StubState::default();
    let t = ();
    assert_eq!(IntExpr::Const(7).eval(&StubEvaluator, &s, &t).unwrap(), 7);
    assert_eq!(
        IntExpr::Add(vec![
            IntExpr::Const(2),
            IntExpr::Const(3),
            IntExpr::Const(4)
        ])
        .eval(&StubEvaluator, &s, &t)
        .unwrap(),
        9
    );
    assert_eq!(
        IntExpr::Sub(Box::new(IntExpr::Const(10)), Box::new(IntExpr::Const(3)))
            .eval(&StubEvaluator, &s, &t)
            .unwrap(),
        7
    );
}

#[test]
fn int_expr_overflow_surfaces_as_error() {
    let s = StubState::default();
    let t = ();
    let e = IntExpr::Add(vec![IntExpr::Const(i64::MAX), IntExpr::Const(1)]);
    assert!(matches!(
        e.eval(&StubEvaluator, &s, &t).unwrap_err(),
        EvalError::IntOverflow
    ));
}

#[test]
fn int_expr_ite_chooses_then_branch() {
    let s = StubState::default();
    let t = ();
    let e = IntExpr::Ite {
        cond: Box::new(BoolExpr::Const(true)),
        then_v: Box::new(IntExpr::Const(1)),
        else_v: Box::new(IntExpr::Const(0)),
    };
    assert_eq!(e.eval(&StubEvaluator, &s, &t).unwrap(), 1);
}

#[test]
fn int_expr_ite_chooses_else_branch() {
    let s = StubState::default();
    let t = ();
    let e = IntExpr::Ite {
        cond: Box::new(BoolExpr::Const(false)),
        then_v: Box::new(IntExpr::Const(1)),
        else_v: Box::new(IntExpr::Const(0)),
    };
    assert_eq!(e.eval(&StubEvaluator, &s, &t).unwrap(), 0);
}

#[test]
fn score_expr_scalar_eval() {
    let s = StubState::default();
    let t = ();
    let sc = ScoreExpr::Scalar(IntExpr::Add(vec![IntExpr::Const(5), IntExpr::Const(3)]));
    let v = sc.eval(&StubEvaluator, &s, &t).unwrap();
    assert_eq!(v, ScoreValue::Scalar(8));
}

#[test]
fn score_expr_lex_eval_preserves_order() {
    let s = StubState::default();
    let t = ();
    let sc = ScoreExpr::Lex(vec![
        IntExpr::Const(1),
        IntExpr::Const(2),
        IntExpr::Const(3),
    ]);
    let v = sc.eval(&StubEvaluator, &s, &t).unwrap();
    assert_eq!(v, ScoreValue::Lex(vec![1, 2, 3]));
}

#[test]
fn expr_top_level_eval_dispatches_correctly() {
    let s = StubState::default();
    let t = ();
    assert_eq!(
        Expr::Bool(BoolExpr::Const(true))
            .eval(&StubEvaluator, &s, &t)
            .unwrap(),
        ExprValue::Bool(true)
    );
    assert_eq!(
        Expr::Int(IntExpr::Const(42))
            .eval(&StubEvaluator, &s, &t)
            .unwrap(),
        ExprValue::Int(42)
    );
    assert_eq!(
        Expr::Score(ScoreExpr::Scalar(IntExpr::Const(9)))
            .eval(&StubEvaluator, &s, &t)
            .unwrap(),
        ExprValue::Score(ScoreValue::Scalar(9))
    );
}

// ---------------------------------------------------------------------------
// q_phase integration: EqEnum across all four declared variants resolves
// ---------------------------------------------------------------------------

#[test]
fn eq_enum_q_phase_resolves_all_four_declared_variants() {
    let s_state = |variant: &str| {
        let mut state = StubState::default();
        state
            .enums
            .insert("q_phase[r0,k0,5]".into(), variant.to_string());
        state
    };
    let t = ();
    let q_ref = pref(
        "q_phase",
        vec![
            DomainArg::Symbol("r0".into()),
            DomainArg::Symbol("k0".into()),
            DomainArg::Int(5),
        ],
    );
    for variant in [
        "unassigned",
        "assigned_reassignable",
        "carrying",
        "completed",
    ] {
        let expr = BoolExpr::EqEnum(EnumExpr::Primitive(q_ref.clone()), variant.into());
        let state = s_state(variant);
        assert!(
            expr.eval(&StubEvaluator, &state, &t).unwrap(),
            "expected EqEnum to fire for declared variant `{variant}`"
        );
        // And a non-matching variant returns false.
        let other = if variant == "carrying" {
            "unassigned"
        } else {
            "carrying"
        };
        let expr_other = BoolExpr::EqEnum(EnumExpr::Primitive(q_ref.clone()), other.into());
        assert!(
            !expr_other.eval(&StubEvaluator, &state, &t).unwrap(),
            "expected EqEnum to be false against `{other}` while state is `{variant}`"
        );
    }
}

// ---------------------------------------------------------------------------
// EvalError surfaces missing primitive
// ---------------------------------------------------------------------------

#[test]
fn missing_primitive_surfaces_eval_error() {
    let s = StubState::default();
    let t = ();
    let e = BoolExpr::Primitive(pref("never_registered", vec![]));
    assert!(matches!(
        e.eval(&StubEvaluator, &s, &t).unwrap_err(),
        EvalError::UnknownPrimitive(_)
    ));
}
