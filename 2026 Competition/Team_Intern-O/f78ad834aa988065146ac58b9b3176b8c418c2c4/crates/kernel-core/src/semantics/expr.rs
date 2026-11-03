//! Primitive-expression AST.
//!
//! Per `docs/implementation/phase1.md` §1B. The expression AST is the
//! *executable* form of goals and scores. Every reference inside an
//! expression must resolve to a `PrimitiveDecl` declared in the
//! `PrimitiveRegistry`, and the kind of expression (`BoolExpr` / `IntExpr` /
//! `EnumExpr`) must agree with the kind of the referenced primitive.
//!
//! This is the structural enforcement of the engineering anchor's central
//! rule (§2): **goal and score must be expressed in the same primitive
//! semantic language as the input packet.** Opaque callbacks have no place
//! in the `Expr` tree.

use crate::canonical::{CValue, CanonicalEncode};

use super::errors::ExprValidationError;
use super::primitive::{Codomain, DomainArg, PrimitiveId, PrimitiveKind, PrimitiveRegistry};

// ---------------------------------------------------------------------------
// PrimitiveRef
// ---------------------------------------------------------------------------

/// Reference to a registered primitive at an expression site, with concrete
/// index arguments.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PrimitiveRef {
    pub id: PrimitiveId,
    pub args: Vec<DomainArg>,
}

impl CanonicalEncode for PrimitiveRef {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "PrimitiveRef".into(),
            fields: vec![
                (
                    "args".into(),
                    CValue::List(self.args.iter().map(|a| a.canonical_value()).collect()),
                ),
                ("id".into(), self.id.canonical_value()),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// BoolExpr / IntExpr / EnumExpr / ScoreExpr / Expr
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BoolExpr {
    Const(bool),
    Primitive(PrimitiveRef),
    Not(Box<BoolExpr>),
    And(Vec<BoolExpr>),
    Or(Vec<BoolExpr>),
    EqInt(IntExpr, IntExpr),
    EqEnum(EnumExpr, String),
    Le(IntExpr, IntExpr),
    Ge(IntExpr, IntExpr),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EnumExpr {
    Primitive(PrimitiveRef),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IntExpr {
    Const(i64),
    PrimitiveInt(PrimitiveRef),
    Ite {
        cond: Box<BoolExpr>,
        then_v: Box<IntExpr>,
        else_v: Box<IntExpr>,
    },
    Add(Vec<IntExpr>),
    Sub(Box<IntExpr>, Box<IntExpr>),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ScoreExpr {
    Scalar(IntExpr),
    Lex(Vec<IntExpr>),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Expr {
    Bool(BoolExpr),
    Int(IntExpr),
    Score(ScoreExpr),
}

// ---------------------------------------------------------------------------
// Canonical encoding
// ---------------------------------------------------------------------------

impl CanonicalEncode for BoolExpr {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Const(b) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("const".into())),
                    ("value".into(), CValue::Bool(*b)),
                ],
            },
            Self::Primitive(r) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("primitive".into())),
                    ("ref".into(), r.canonical_value()),
                ],
            },
            Self::Not(b) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("not".into())),
                    ("operand".into(), b.canonical_value()),
                ],
            },
            Self::And(items) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("and".into())),
                    (
                        "operands".into(),
                        CValue::List(items.iter().map(|i| i.canonical_value()).collect()),
                    ),
                ],
            },
            Self::Or(items) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("or".into())),
                    (
                        "operands".into(),
                        CValue::List(items.iter().map(|i| i.canonical_value()).collect()),
                    ),
                ],
            },
            Self::EqInt(a, b) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("eq_int".into())),
                    ("lhs".into(), a.canonical_value()),
                    ("rhs".into(), b.canonical_value()),
                ],
            },
            Self::EqEnum(e, v) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("eq_enum".into())),
                    ("lhs".into(), e.canonical_value()),
                    ("variant".into(), CValue::Text(v.clone())),
                ],
            },
            Self::Le(a, b) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("le".into())),
                    ("lhs".into(), a.canonical_value()),
                    ("rhs".into(), b.canonical_value()),
                ],
            },
            Self::Ge(a, b) => CValue::Struct {
                type_name: "BoolExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("ge".into())),
                    ("lhs".into(), a.canonical_value()),
                    ("rhs".into(), b.canonical_value()),
                ],
            },
        }
    }
}

impl CanonicalEncode for EnumExpr {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Primitive(r) => CValue::Struct {
                type_name: "EnumExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("primitive".into())),
                    ("ref".into(), r.canonical_value()),
                ],
            },
        }
    }
}

impl CanonicalEncode for IntExpr {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Const(n) => CValue::Struct {
                type_name: "IntExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("const".into())),
                    ("value".into(), CValue::I64(*n)),
                ],
            },
            Self::PrimitiveInt(r) => CValue::Struct {
                type_name: "IntExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("primitive".into())),
                    ("ref".into(), r.canonical_value()),
                ],
            },
            Self::Ite {
                cond,
                then_v,
                else_v,
            } => CValue::Struct {
                type_name: "IntExpr".into(),
                fields: vec![
                    ("cond".into(), cond.canonical_value()),
                    ("else_v".into(), else_v.canonical_value()),
                    ("kind".into(), CValue::Text("ite".into())),
                    ("then_v".into(), then_v.canonical_value()),
                ],
            },
            Self::Add(items) => CValue::Struct {
                type_name: "IntExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("add".into())),
                    (
                        "operands".into(),
                        CValue::List(items.iter().map(|i| i.canonical_value()).collect()),
                    ),
                ],
            },
            Self::Sub(a, b) => CValue::Struct {
                type_name: "IntExpr".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("sub".into())),
                    ("lhs".into(), a.canonical_value()),
                    ("rhs".into(), b.canonical_value()),
                ],
            },
        }
    }
}

impl CanonicalEncode for ScoreExpr {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Scalar(e) => CValue::Struct {
                type_name: "ScoreExpr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("scalar".into())),
                ],
            },
            Self::Lex(es) => CValue::Struct {
                type_name: "ScoreExpr".into(),
                fields: vec![
                    (
                        "exprs".into(),
                        CValue::List(es.iter().map(|e| e.canonical_value()).collect()),
                    ),
                    ("kind".into(), CValue::Text("lex".into())),
                ],
            },
        }
    }
}

impl CanonicalEncode for Expr {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Bool(e) => CValue::Struct {
                type_name: "Expr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("bool".into())),
                ],
            },
            Self::Int(e) => CValue::Struct {
                type_name: "Expr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("int".into())),
                ],
            },
            Self::Score(e) => CValue::Struct {
                type_name: "Expr".into(),
                fields: vec![
                    ("expr".into(), e.canonical_value()),
                    ("kind".into(), CValue::Text("score".into())),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Reference collection
// ---------------------------------------------------------------------------

/// What kind of expression context contains a reference. Used to drive the
/// "kind agreement" check during validation: a `BoolExpr::Primitive` must
/// reference a `BoolPredicate`, an `IntExpr::PrimitiveInt` must reference an
/// `IntValue`, and an `EnumExpr::Primitive` must reference an `EnumFamily`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefContext {
    Bool,
    Int,
    Enum,
}

/// One occurrence of a `PrimitiveRef` in an expression tree, with the
/// context that determines which primitive kinds are admissible.
pub struct ExprRefSite<'a> {
    pub primitive_ref: &'a PrimitiveRef,
    pub context: RefContext,
}

impl BoolExpr {
    pub fn collect_refs<'a>(&'a self, out: &mut Vec<ExprRefSite<'a>>) {
        match self {
            Self::Const(_) => {}
            Self::Primitive(r) => out.push(ExprRefSite {
                primitive_ref: r,
                context: RefContext::Bool,
            }),
            Self::Not(b) => b.collect_refs(out),
            Self::And(items) | Self::Or(items) => {
                for it in items {
                    it.collect_refs(out);
                }
            }
            Self::EqInt(a, b) | Self::Le(a, b) | Self::Ge(a, b) => {
                a.collect_refs(out);
                b.collect_refs(out);
            }
            Self::EqEnum(e, _) => e.collect_refs(out),
        }
    }
}

impl EnumExpr {
    pub fn collect_refs<'a>(&'a self, out: &mut Vec<ExprRefSite<'a>>) {
        match self {
            Self::Primitive(r) => out.push(ExprRefSite {
                primitive_ref: r,
                context: RefContext::Enum,
            }),
        }
    }
}

impl IntExpr {
    pub fn collect_refs<'a>(&'a self, out: &mut Vec<ExprRefSite<'a>>) {
        match self {
            Self::Const(_) => {}
            Self::PrimitiveInt(r) => out.push(ExprRefSite {
                primitive_ref: r,
                context: RefContext::Int,
            }),
            Self::Ite {
                cond,
                then_v,
                else_v,
            } => {
                cond.collect_refs(out);
                then_v.collect_refs(out);
                else_v.collect_refs(out);
            }
            Self::Add(items) => {
                for it in items {
                    it.collect_refs(out);
                }
            }
            Self::Sub(a, b) => {
                a.collect_refs(out);
                b.collect_refs(out);
            }
        }
    }
}

impl ScoreExpr {
    pub fn collect_refs<'a>(&'a self, out: &mut Vec<ExprRefSite<'a>>) {
        match self {
            Self::Scalar(e) => e.collect_refs(out),
            Self::Lex(es) => {
                for e in es {
                    e.collect_refs(out);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Validation against a registry
// ---------------------------------------------------------------------------

impl BoolExpr {
    pub fn validate(&self, registry: &PrimitiveRegistry) -> Result<(), Vec<ExprValidationError>> {
        let mut sites = Vec::new();
        self.collect_refs(&mut sites);
        validate_ref_sites(&sites, registry)
    }
}

impl IntExpr {
    pub fn validate(&self, registry: &PrimitiveRegistry) -> Result<(), Vec<ExprValidationError>> {
        let mut sites = Vec::new();
        self.collect_refs(&mut sites);
        validate_ref_sites(&sites, registry)
    }
}

impl EnumExpr {
    pub fn validate(&self, registry: &PrimitiveRegistry) -> Result<(), Vec<ExprValidationError>> {
        let mut sites = Vec::new();
        self.collect_refs(&mut sites);
        validate_ref_sites(&sites, registry)
    }
}

impl ScoreExpr {
    pub fn validate(&self, registry: &PrimitiveRegistry) -> Result<(), Vec<ExprValidationError>> {
        let mut sites = Vec::new();
        self.collect_refs(&mut sites);
        validate_ref_sites(&sites, registry)
    }
}

fn validate_ref_sites(
    sites: &[ExprRefSite<'_>],
    registry: &PrimitiveRegistry,
) -> Result<(), Vec<ExprValidationError>> {
    let mut errs = Vec::new();
    for site in sites {
        let r = site.primitive_ref;
        let Some(decl) = registry.get(r.id.as_str()) else {
            errs.push(ExprValidationError::UnknownPrimitive(
                r.id.as_str().to_string(),
            ));
            continue;
        };
        if r.args.len() != decl.arity as usize {
            errs.push(ExprValidationError::ArityMismatch {
                primitive: r.id.as_str().to_string(),
                declared: decl.arity,
                actual: r.args.len(),
            });
        }
        let kind_ok = matches!(
            (site.context, &decl.kind),
            (RefContext::Bool, PrimitiveKind::BoolPredicate)
                | (RefContext::Int, PrimitiveKind::IntValue)
                | (RefContext::Enum, PrimitiveKind::EnumFamily { .. })
        );
        if !kind_ok {
            errs.push(ExprValidationError::KindContextMismatch {
                primitive: r.id.as_str().to_string(),
                expected_context: site.context,
                declared_kind: decl.kind.as_kind_str().to_string(),
            });
        }
    }
    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

/// Validate that an enum-variant string used in `BoolExpr::EqEnum` is a
/// declared variant of the referenced primitive. This is a stronger check
/// than `BoolExpr::validate` performs by default; call it explicitly when
/// you want full Phase 1 expression validation.
pub fn validate_eq_enum_variants(
    expr: &BoolExpr,
    registry: &PrimitiveRegistry,
) -> Result<(), Vec<ExprValidationError>> {
    let mut errs = Vec::new();
    walk_eq_enum(expr, registry, &mut errs);
    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

fn walk_eq_enum(
    expr: &BoolExpr,
    registry: &PrimitiveRegistry,
    errs: &mut Vec<ExprValidationError>,
) {
    match expr {
        BoolExpr::Const(_) | BoolExpr::Primitive(_) => {}
        BoolExpr::Not(b) => walk_eq_enum(b, registry, errs),
        BoolExpr::And(items) | BoolExpr::Or(items) => {
            for it in items {
                walk_eq_enum(it, registry, errs);
            }
        }
        BoolExpr::EqInt(_, _) | BoolExpr::Le(_, _) | BoolExpr::Ge(_, _) => {}
        BoolExpr::EqEnum(EnumExpr::Primitive(r), variant) => {
            if let Some(decl) = registry.get(r.id.as_str()) {
                if let Codomain::Enum(variants) = &decl.codomain {
                    if !variants.iter().any(|v| v == variant) {
                        errs.push(ExprValidationError::UnknownEnumVariant {
                            primitive: r.id.as_str().to_string(),
                            variant: variant.clone(),
                        });
                    }
                }
            }
        }
    }
}
