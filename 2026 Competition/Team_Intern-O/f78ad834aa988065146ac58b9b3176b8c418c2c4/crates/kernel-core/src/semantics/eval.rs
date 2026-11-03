//! Primitive evaluator trait and expression evaluation.
//!
//! Per `docs/implementation/phase1.md` §1D. The replay engine evaluates
//! expressions over `(state, trace)` by recursive descent, calling out to a
//! `PrimitiveEvaluator` whenever it hits a `PrimitiveRef`.
//!
//! The trait is intentionally narrow: three methods, one per
//! `PrimitiveKind`. No callbacks, no global state, no clocks, no randomness.
//! All expression-shape correctness comes from `Expr::validate` (Phase 1B);
//! all evaluation correctness comes from a deterministic `PrimitiveEvaluator`
//! impl supplied by the domain adapter (Phase 1I for `CounterWorld`,
//! Phase 4 for MAPF/LoRR).

use crate::canonical::{CValue, CanonicalEncode};

use super::errors::EvalError;
use super::expr::{BoolExpr, EnumExpr, Expr, IntExpr, PrimitiveRef, ScoreExpr};

// ---------------------------------------------------------------------------
// PrimitiveEvaluator trait
// ---------------------------------------------------------------------------

/// Domain-supplied evaluator for primitive references.
///
/// Implementations evaluate primitives against the *current state* and the
/// *trace so far*. The trait is the only point at which expression
/// evaluation reaches outside the AST — no other escape hatch exists.
pub trait PrimitiveEvaluator {
    type State;
    type Trace;

    fn eval_bool(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        trace: &Self::Trace,
    ) -> Result<bool, EvalError>;

    fn eval_int(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        trace: &Self::Trace,
    ) -> Result<i64, EvalError>;

    fn eval_enum(
        &self,
        primitive: &PrimitiveRef,
        state: &Self::State,
        trace: &Self::Trace,
    ) -> Result<String, EvalError>;
}

// ---------------------------------------------------------------------------
// ScoreValue
// ---------------------------------------------------------------------------

/// Result of evaluating a `ScoreExpr`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ScoreValue {
    Scalar(i64),
    Lex(Vec<i64>),
}

impl CanonicalEncode for ScoreValue {
    fn canonical_value(&self) -> CValue {
        match self {
            Self::Scalar(n) => CValue::Struct {
                type_name: "ScoreValue".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("scalar".into())),
                    ("value".into(), CValue::I64(*n)),
                ],
            },
            Self::Lex(values) => CValue::Struct {
                type_name: "ScoreValue".into(),
                fields: vec![
                    ("kind".into(), CValue::Text("lex".into())),
                    (
                        "values".into(),
                        CValue::List(values.iter().map(|n| CValue::I64(*n)).collect()),
                    ),
                ],
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Expression evaluation
// ---------------------------------------------------------------------------

impl BoolExpr {
    pub fn eval<E>(&self, e: &E, state: &E::State, trace: &E::Trace) -> Result<bool, EvalError>
    where
        E: PrimitiveEvaluator + ?Sized,
    {
        match self {
            Self::Const(b) => Ok(*b),
            Self::Primitive(r) => e.eval_bool(r, state, trace),
            Self::Not(b) => Ok(!b.eval(e, state, trace)?),
            Self::And(items) => {
                for it in items {
                    if !it.eval(e, state, trace)? {
                        return Ok(false);
                    }
                }
                Ok(true)
            }
            Self::Or(items) => {
                for it in items {
                    if it.eval(e, state, trace)? {
                        return Ok(true);
                    }
                }
                Ok(false)
            }
            Self::EqInt(a, b) => Ok(a.eval(e, state, trace)? == b.eval(e, state, trace)?),
            Self::EqEnum(en, v) => Ok(&en.eval(e, state, trace)? == v),
            Self::Le(a, b) => Ok(a.eval(e, state, trace)? <= b.eval(e, state, trace)?),
            Self::Ge(a, b) => Ok(a.eval(e, state, trace)? >= b.eval(e, state, trace)?),
        }
    }
}

impl EnumExpr {
    pub fn eval<E>(&self, e: &E, state: &E::State, trace: &E::Trace) -> Result<String, EvalError>
    where
        E: PrimitiveEvaluator + ?Sized,
    {
        match self {
            Self::Primitive(r) => e.eval_enum(r, state, trace),
        }
    }
}

impl IntExpr {
    pub fn eval<E>(&self, e: &E, state: &E::State, trace: &E::Trace) -> Result<i64, EvalError>
    where
        E: PrimitiveEvaluator + ?Sized,
    {
        match self {
            Self::Const(n) => Ok(*n),
            Self::PrimitiveInt(r) => e.eval_int(r, state, trace),
            Self::Ite {
                cond,
                then_v,
                else_v,
            } => {
                if cond.eval(e, state, trace)? {
                    then_v.eval(e, state, trace)
                } else {
                    else_v.eval(e, state, trace)
                }
            }
            Self::Add(items) => {
                let mut acc: i64 = 0;
                for it in items {
                    acc = acc
                        .checked_add(it.eval(e, state, trace)?)
                        .ok_or(EvalError::IntOverflow)?;
                }
                Ok(acc)
            }
            Self::Sub(a, b) => {
                let lhs = a.eval(e, state, trace)?;
                let rhs = b.eval(e, state, trace)?;
                lhs.checked_sub(rhs).ok_or(EvalError::IntOverflow)
            }
        }
    }
}

impl ScoreExpr {
    pub fn eval<E>(
        &self,
        e: &E,
        state: &E::State,
        trace: &E::Trace,
    ) -> Result<ScoreValue, EvalError>
    where
        E: PrimitiveEvaluator + ?Sized,
    {
        match self {
            Self::Scalar(ie) => Ok(ScoreValue::Scalar(ie.eval(e, state, trace)?)),
            Self::Lex(items) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(it.eval(e, state, trace)?);
                }
                Ok(ScoreValue::Lex(out))
            }
        }
    }
}

impl Expr {
    /// Evaluate an `Expr`. Returns the result wrapped in a tagged enum so
    /// callers can keep type information across the AST boundary.
    pub fn eval<E>(&self, e: &E, state: &E::State, trace: &E::Trace) -> Result<ExprValue, EvalError>
    where
        E: PrimitiveEvaluator + ?Sized,
    {
        match self {
            Self::Bool(b) => Ok(ExprValue::Bool(b.eval(e, state, trace)?)),
            Self::Int(i) => Ok(ExprValue::Int(i.eval(e, state, trace)?)),
            Self::Score(s) => Ok(ExprValue::Score(s.eval(e, state, trace)?)),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ExprValue {
    Bool(bool),
    Int(i64),
    Score(ScoreValue),
}
