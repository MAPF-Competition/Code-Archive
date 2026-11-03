//! Pullback interface: `ActionSchema`, `PullbackProvider`, `PullbackError`,
//! and structural distribution helpers.
//!
//! Per `docs/implementation/phase2.md` §6 and `docs/anchors/02_engg_anchor.md`
//! §3. The closure compiler builds `Σ_Π = μT_G` by pulling every observable
//! `f ∈ B_k` *backward* through each legal action schema:
//!
//! ```text
//! B_{k+1} = Alg(B_k ∪ { f ∘ F_a : f ∈ B_k, a ∈ A } ∪ { Legal(·, a) : a ∈ A })
//! ```
//!
//! "Pullback" here means: given a Boolean / integer / enum observable `f`
//! and an action schema `a`, produce a *symbolic* expression `g` such that
//! for every legal `(s, a)`:
//!
//! ```text
//! g(s) = f(transition(s, a))
//! ```
//!
//! Generic Rust code cannot infer symbolic preimages of arbitrary
//! transition functions (per phase2.md §6: "this avoids pretending the core
//! can introspect arbitrary Rust transition code"). The domain adapter
//! supplies primitive-level pullbacks; this module supplies the algebraic
//! distribution identities that compose them into expression-level
//! pullbacks.
//!
//! ## Soundness contract for adapters
//!
//! For every legal `(s, action)`:
//!
//! 1. `pullback_bool(f, schema(action))(s) = f(transition(s, action))` for
//!    every closed `BoolExpr` `f` over the packet's primitive registry.
//! 2. The same identity holds for `IntExpr` and `EnumExpr`.
//! 3. `legal_expr(schema(action))(s) = packet.legal(s, action)`.
//!
//! These identities are checked *per-primitive* by the adapter (typically
//! via unit tests); the generic core verifies only structural distribution.
//!
//! ## Combinator identities (math-correct, exploited by the helpers)
//!
//! Function composition distributes over pointwise Boolean and integer
//! operations:
//!
//! - `pullback(Const(c), a) = Const(c)` (constants are state-independent)
//! - `pullback(Not(f), a) = Not(pullback(f, a))`
//! - `pullback(And(fs), a) = And(map(pullback(·, a), fs))`
//! - `pullback(Or(fs), a) = Or(map(pullback(·, a), fs))`
//! - `pullback(Eq(x, y), a) = Eq(pullback(x, a), pullback(y, a))`
//! - `pullback(Le|Ge(x, y), a) = Le|Ge(pullback(x, a), pullback(y, a))`
//! - `pullback(Add(xs), a) = Add(map(pullback(·, a), xs))`
//! - `pullback(Sub(x, y), a) = Sub(pullback(x, a), pullback(y, a))`
//! - `pullback(Ite(c, t, e), a) = Ite(pullback(c, a), pullback(t, a), pullback(e, a))`
//! - `pullback(EqEnum(e, v), a) = EqEnum(pullback(e, a), v)` (variant
//!   string is a literal, not a state value)
//!
//! These identities follow from `(f₁ ⊕ f₂) ∘ g = (f₁ ∘ g) ⊕ (f₂ ∘ g)` —
//! function composition distributes over any pointwise operation. The
//! `distribute_pullback_*` helpers apply them by recursing on children.

use std::fmt;

use crate::canonical::{CValue, CanonicalEncode};
use crate::semantics::{BoolExpr, DomainSort, EnumExpr, IntExpr, PrimitiveRef};

use super::action_schema_id::ActionSchemaId;

// ---------------------------------------------------------------------------
// ActionSchema
// ---------------------------------------------------------------------------

/// A template of a packet action.
///
/// `id` is the canonical name (e.g. `"Inc"`, `"Move"`); `parameters` lists
/// the index sorts the schema is parameterized over (e.g. `["robot_id",
/// "vertex_id", "vertex_id", "tick"]` for MAPF `Move(r, u, v, t)`). For
/// Phase 2's CounterWorld the parameter list is empty.
///
/// Two `ActionSchema`s with the same `id` but different `parameters` are an
/// adapter error and would produce inconsistent pullbacks; the registry
/// validation in 2C enforces uniqueness on `id`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ActionSchema {
    pub id: ActionSchemaId,
    pub parameters: Vec<DomainSort>,
}

impl ActionSchema {
    pub fn new(id: ActionSchemaId, parameters: Vec<DomainSort>) -> Self {
        Self { id, parameters }
    }

    pub fn nullary(id: ActionSchemaId) -> Self {
        Self {
            id,
            parameters: Vec::new(),
        }
    }
}

impl CanonicalEncode for ActionSchema {
    fn canonical_value(&self) -> CValue {
        CValue::Struct {
            type_name: "ActionSchema".into(),
            fields: vec![
                ("id".into(), self.id.canonical_value()),
                (
                    "parameters".into(),
                    CValue::List(self.parameters.iter().map(|p| p.canonical_value()).collect()),
                ),
            ],
        }
    }
}

// ---------------------------------------------------------------------------
// PullbackError
// ---------------------------------------------------------------------------

/// Errors raised by adapter `PullbackProvider` impls.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PullbackError {
    /// The adapter cannot symbolically pull this primitive backward through
    /// this action schema. Either the action's effect on the primitive is
    /// unspecified, or the preimage requires constructs outside the
    /// expression language (e.g. a quantifier).
    UnsupportedPrimitive {
        primitive: String,
        action_schema: String,
    },
    /// The action's effect depends on parameters that aren't bound at the
    /// schema level — e.g., a target vertex unspecified by `Move(r, ?, ?, t)`.
    MissingParameter { detail: String },
    /// The action schema is not in `action_schemas()`.
    UnknownActionSchema { action_schema: String },
    /// Reserved for adapter-specific failures with a free-form message.
    Custom(String),
    /// A combinator helper was called on a `Primitive` variant — that case
    /// must be intercepted by the adapter before delegating to the
    /// helper, otherwise the trait's structural distribution would
    /// recurse forever. Surfacing this error makes the misuse loud.
    PrimitiveNotIntercepted,
}

impl fmt::Display for PullbackError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedPrimitive {
                primitive,
                action_schema,
            } => write!(
                f,
                "adapter cannot pull primitive `{primitive}` backward through action schema `{action_schema}`"
            ),
            Self::MissingParameter { detail } => {
                write!(f, "pullback missing parameter: {detail}")
            }
            Self::UnknownActionSchema { action_schema } => {
                write!(f, "unknown action schema `{action_schema}`")
            }
            Self::Custom(s) => write!(f, "{s}"),
            Self::PrimitiveNotIntercepted => write!(
                f,
                "structural pullback helper invoked on a Primitive variant; \
                 the adapter must intercept primitive cases before delegating"
            ),
        }
    }
}

impl std::error::Error for PullbackError {}

// ---------------------------------------------------------------------------
// PullbackProvider
// ---------------------------------------------------------------------------

/// Domain-adapter interface for pulling observables backward through legal
/// action schemas.
///
/// Per phase2.md §6, this trait is the *only* surface through which the
/// generic closure compiler can ask an adapter "what does observable `f`
/// look like one step before action `a` fires?". Adapters typically write
/// `pullback_bool` etc. as:
///
/// ```ignore
/// fn pullback_bool(&self, expr: &BoolExpr, action: &ActionSchema)
///     -> Result<BoolExpr, PullbackError>
/// {
///     match expr {
///         BoolExpr::Primitive(r) => self.primitive_bool_pullback(r, action),
///         _ => distribute_pullback_bool(self, expr, action),
///     }
/// }
/// ```
///
/// — adapter handles primitive cases, helper handles structural
/// distribution.
pub trait PullbackProvider {
    /// Every action schema the adapter exposes for closure iteration.
    fn action_schemas(&self) -> Vec<ActionSchema>;

    /// The legality predicate for an action schema, expressed in the
    /// packet's primitive language.
    fn legal_expr(&self, action: &ActionSchema) -> Result<BoolExpr, PullbackError>;

    /// Symbolic preimage of `expr` under `action`'s transition.
    fn pullback_bool(
        &self,
        expr: &BoolExpr,
        action: &ActionSchema,
    ) -> Result<BoolExpr, PullbackError>;

    fn pullback_int(
        &self,
        expr: &IntExpr,
        action: &ActionSchema,
    ) -> Result<IntExpr, PullbackError>;

    fn pullback_enum(
        &self,
        expr: &EnumExpr,
        action: &ActionSchema,
    ) -> Result<EnumExpr, PullbackError>;
}

// ---------------------------------------------------------------------------
// Structural distribution helpers
// ---------------------------------------------------------------------------

/// Distribute a Boolean pullback through structural operators.
///
/// The helper handles every `BoolExpr` *except* `Primitive` — primitive
/// cases require adapter knowledge and must be intercepted before
/// delegating here. If passed a `Primitive`, returns
/// `PullbackError::PrimitiveNotIntercepted` so the misuse is loud.
///
/// All combinator identities (`Not`, `And`, `Or`, `EqInt`, `EqEnum`, `Le`,
/// `Ge`) follow from `(f₁ ⊕ f₂) ∘ g = (f₁ ∘ g) ⊕ (f₂ ∘ g)`. See module-
/// level docs for the full list.
pub fn distribute_pullback_bool<P>(
    provider: &P,
    expr: &BoolExpr,
    action: &ActionSchema,
) -> Result<BoolExpr, PullbackError>
where
    P: PullbackProvider + ?Sized,
{
    match expr {
        BoolExpr::Const(b) => Ok(BoolExpr::Const(*b)),
        BoolExpr::Primitive(_) => Err(PullbackError::PrimitiveNotIntercepted),
        BoolExpr::Not(b) => Ok(BoolExpr::Not(Box::new(provider.pullback_bool(b, action)?))),
        BoolExpr::And(items) => {
            let pulled: Result<Vec<_>, _> =
                items.iter().map(|i| provider.pullback_bool(i, action)).collect();
            Ok(BoolExpr::And(pulled?))
        }
        BoolExpr::Or(items) => {
            let pulled: Result<Vec<_>, _> =
                items.iter().map(|i| provider.pullback_bool(i, action)).collect();
            Ok(BoolExpr::Or(pulled?))
        }
        BoolExpr::EqInt(a, b) => Ok(BoolExpr::EqInt(
            provider.pullback_int(a, action)?,
            provider.pullback_int(b, action)?,
        )),
        BoolExpr::EqEnum(e, v) => Ok(BoolExpr::EqEnum(
            provider.pullback_enum(e, action)?,
            v.clone(),
        )),
        BoolExpr::Le(a, b) => Ok(BoolExpr::Le(
            provider.pullback_int(a, action)?,
            provider.pullback_int(b, action)?,
        )),
        BoolExpr::Ge(a, b) => Ok(BoolExpr::Ge(
            provider.pullback_int(a, action)?,
            provider.pullback_int(b, action)?,
        )),
    }
}

/// Distribute an integer pullback through structural operators.
///
/// Handles every `IntExpr` *except* `PrimitiveInt` (see
/// `distribute_pullback_bool` for the contract).
pub fn distribute_pullback_int<P>(
    provider: &P,
    expr: &IntExpr,
    action: &ActionSchema,
) -> Result<IntExpr, PullbackError>
where
    P: PullbackProvider + ?Sized,
{
    match expr {
        IntExpr::Const(n) => Ok(IntExpr::Const(*n)),
        IntExpr::PrimitiveInt(_) => Err(PullbackError::PrimitiveNotIntercepted),
        IntExpr::Ite {
            cond,
            then_v,
            else_v,
        } => Ok(IntExpr::Ite {
            cond: Box::new(provider.pullback_bool(cond, action)?),
            then_v: Box::new(provider.pullback_int(then_v, action)?),
            else_v: Box::new(provider.pullback_int(else_v, action)?),
        }),
        IntExpr::Add(items) => {
            let pulled: Result<Vec<_>, _> =
                items.iter().map(|i| provider.pullback_int(i, action)).collect();
            Ok(IntExpr::Add(pulled?))
        }
        IntExpr::Sub(a, b) => Ok(IntExpr::Sub(
            Box::new(provider.pullback_int(a, action)?),
            Box::new(provider.pullback_int(b, action)?),
        )),
    }
}

/// Distribute an enum pullback through structural operators.
///
/// Currently `EnumExpr` only has a `Primitive` variant; this helper exists
/// for symmetry and forward-compatibility with future enum operators.
pub fn distribute_pullback_enum<P>(
    _provider: &P,
    expr: &EnumExpr,
    _action: &ActionSchema,
) -> Result<EnumExpr, PullbackError>
where
    P: PullbackProvider + ?Sized,
{
    match expr {
        EnumExpr::Primitive(_) => Err(PullbackError::PrimitiveNotIntercepted),
    }
}

/// Re-export for adapters: a primitive reference plus the dispatching action.
pub fn primitive_ref_of_bool(expr: &BoolExpr) -> Option<&PrimitiveRef> {
    match expr {
        BoolExpr::Primitive(r) => Some(r),
        _ => None,
    }
}

pub fn primitive_ref_of_int(expr: &IntExpr) -> Option<&PrimitiveRef> {
    match expr {
        IntExpr::PrimitiveInt(r) => Some(r),
        _ => None,
    }
}

pub fn primitive_ref_of_enum(expr: &EnumExpr) -> Option<&PrimitiveRef> {
    match expr {
        EnumExpr::Primitive(r) => Some(r),
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::semantics::{DomainArg, PrimitiveId};

    /// A toy provider for a "tick world": one Boolean primitive `at(t)`
    /// indexed by an integer tick. The single action schema `Tick` shifts
    /// every observable one tick backward:
    ///
    /// ```text
    /// pullback(at(t),  Tick) = at(t-1)
    /// pullback(ctr(t), Tick) = ctr(t-1)
    /// ```
    ///
    /// This is enough to exercise every combinator identity in
    /// `distribute_pullback_*` because adapter primitive pullback is
    /// total over the test inputs.
    struct TickWorld;

    fn tick_schema() -> ActionSchema {
        ActionSchema::nullary(ActionSchemaId::new("Tick").expect("valid id"))
    }

    fn shift_arg(args: &[DomainArg]) -> Result<Vec<DomainArg>, PullbackError> {
        // TickWorld defines `at(t)` only for `t >= 1` so pulling backward
        // through `Tick` from `t = 0` is an undefined preimage. Surface as
        // a `Custom` error so the propagation test has something to catch.
        args.iter()
            .map(|a| match a {
                DomainArg::Int(n) => {
                    if *n <= 0 {
                        Err(PullbackError::Custom("tick underflow".into()))
                    } else {
                        Ok(DomainArg::Int(n - 1))
                    }
                }
                DomainArg::Symbol(s) => Ok(DomainArg::Symbol(s.clone())),
            })
            .collect()
    }

    impl PullbackProvider for TickWorld {
        fn action_schemas(&self) -> Vec<ActionSchema> {
            vec![tick_schema()]
        }

        fn legal_expr(&self, _action: &ActionSchema) -> Result<BoolExpr, PullbackError> {
            Ok(BoolExpr::Const(true))
        }

        fn pullback_bool(
            &self,
            expr: &BoolExpr,
            action: &ActionSchema,
        ) -> Result<BoolExpr, PullbackError> {
            if let BoolExpr::Primitive(r) = expr {
                let shifted = shift_arg(&r.args)?;
                return Ok(BoolExpr::Primitive(PrimitiveRef {
                    id: r.id.clone(),
                    args: shifted,
                }));
            }
            distribute_pullback_bool(self, expr, action)
        }

        fn pullback_int(
            &self,
            expr: &IntExpr,
            action: &ActionSchema,
        ) -> Result<IntExpr, PullbackError> {
            if let IntExpr::PrimitiveInt(r) = expr {
                let shifted = shift_arg(&r.args)?;
                return Ok(IntExpr::PrimitiveInt(PrimitiveRef {
                    id: r.id.clone(),
                    args: shifted,
                }));
            }
            distribute_pullback_int(self, expr, action)
        }

        fn pullback_enum(
            &self,
            expr: &EnumExpr,
            _action: &ActionSchema,
        ) -> Result<EnumExpr, PullbackError> {
            // `EnumExpr` currently has only the `Primitive` variant; the
            // distribution helper exists for forward compatibility. Match
            // exhaustively so the compiler flags any future variant
            // addition that needs handling here.
            match expr {
                EnumExpr::Primitive(r) => {
                    let shifted = shift_arg(&r.args)?;
                    Ok(EnumExpr::Primitive(PrimitiveRef {
                        id: r.id.clone(),
                        args: shifted,
                    }))
                }
            }
        }
    }

    fn at(t: i64) -> BoolExpr {
        BoolExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new("at").expect("valid"),
            args: vec![DomainArg::Int(t)],
        })
    }

    fn ctr(t: i64) -> IntExpr {
        IntExpr::PrimitiveInt(PrimitiveRef {
            id: PrimitiveId::new("ctr").expect("valid"),
            args: vec![DomainArg::Int(t)],
        })
    }

    fn phase(t: i64) -> EnumExpr {
        EnumExpr::Primitive(PrimitiveRef {
            id: PrimitiveId::new("phase").expect("valid"),
            args: vec![DomainArg::Int(t)],
        })
    }

    // -- Combinator identities -----------------------------------------

    #[test]
    fn const_bool_pulled_unchanged() {
        let w = TickWorld;
        let s = tick_schema();
        assert_eq!(
            w.pullback_bool(&BoolExpr::Const(true), &s).unwrap(),
            BoolExpr::Const(true)
        );
        assert_eq!(
            w.pullback_bool(&BoolExpr::Const(false), &s).unwrap(),
            BoolExpr::Const(false)
        );
    }

    #[test]
    fn primitive_bool_dispatched_via_adapter() {
        let w = TickWorld;
        let s = tick_schema();
        assert_eq!(w.pullback_bool(&at(5), &s).unwrap(), at(4));
    }

    #[test]
    fn not_pullback_distributes() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w
            .pullback_bool(&BoolExpr::Not(Box::new(at(3))), &s)
            .unwrap();
        assert_eq!(pulled, BoolExpr::Not(Box::new(at(2))));
    }

    #[test]
    fn and_pullback_distributes_per_child() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w
            .pullback_bool(&BoolExpr::And(vec![at(2), at(5)]), &s)
            .unwrap();
        assert_eq!(pulled, BoolExpr::And(vec![at(1), at(4)]));
    }

    #[test]
    fn or_pullback_distributes_per_child() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w.pullback_bool(&BoolExpr::Or(vec![at(2), at(5)]), &s).unwrap();
        assert_eq!(pulled, BoolExpr::Or(vec![at(1), at(4)]));
    }

    #[test]
    fn eq_int_pullback_distributes_per_side() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w.pullback_bool(&BoolExpr::EqInt(ctr(3), ctr(5)), &s).unwrap();
        assert_eq!(pulled, BoolExpr::EqInt(ctr(2), ctr(4)));
    }

    #[test]
    fn eq_enum_pullback_keeps_variant_literal() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w
            .pullback_bool(&BoolExpr::EqEnum(phase(2), "carrying".into()), &s)
            .unwrap();
        assert_eq!(pulled, BoolExpr::EqEnum(phase(1), "carrying".into()));
    }

    #[test]
    fn le_ge_pullback_distributes() {
        let w = TickWorld;
        let s = tick_schema();
        let le = w.pullback_bool(&BoolExpr::Le(ctr(3), ctr(2)), &s).unwrap();
        assert_eq!(le, BoolExpr::Le(ctr(2), ctr(1)));
        let ge = w.pullback_bool(&BoolExpr::Ge(ctr(2), ctr(3)), &s).unwrap();
        assert_eq!(ge, BoolExpr::Ge(ctr(1), ctr(2)));
    }

    // -- Int distribution ----------------------------------------------

    #[test]
    fn const_int_pulled_unchanged() {
        let w = TickWorld;
        let s = tick_schema();
        assert_eq!(
            w.pullback_int(&IntExpr::Const(42), &s).unwrap(),
            IntExpr::Const(42)
        );
    }

    #[test]
    fn add_pullback_distributes() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w
            .pullback_int(&IntExpr::Add(vec![ctr(1), ctr(4), ctr(7)]), &s)
            .unwrap();
        assert_eq!(pulled, IntExpr::Add(vec![ctr(0), ctr(3), ctr(6)]));
    }

    #[test]
    fn sub_pullback_distributes() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w
            .pullback_int(&IntExpr::Sub(Box::new(ctr(5)), Box::new(ctr(2))), &s)
            .unwrap();
        assert_eq!(
            pulled,
            IntExpr::Sub(Box::new(ctr(4)), Box::new(ctr(1)))
        );
    }

    #[test]
    fn ite_pullback_distributes() {
        let w = TickWorld;
        let s = tick_schema();
        let pulled = w
            .pullback_int(
                &IntExpr::Ite {
                    cond: Box::new(at(3)),
                    then_v: Box::new(ctr(5)),
                    else_v: Box::new(ctr(7)),
                },
                &s,
            )
            .unwrap();
        assert_eq!(
            pulled,
            IntExpr::Ite {
                cond: Box::new(at(2)),
                then_v: Box::new(ctr(4)),
                else_v: Box::new(ctr(6)),
            }
        );
    }

    // -- Misuse guard --------------------------------------------------

    #[test]
    fn distribute_on_primitive_returns_loud_error() {
        let w = TickWorld;
        let s = tick_schema();
        // Calling distribute directly on a primitive (bypassing adapter
        // dispatch) is misuse — the helper surfaces it loudly rather than
        // recursing into the trait.
        let err = distribute_pullback_bool(&w, &at(5), &s).unwrap_err();
        assert_eq!(err, PullbackError::PrimitiveNotIntercepted);

        let err = distribute_pullback_int(&w, &ctr(5), &s).unwrap_err();
        assert_eq!(err, PullbackError::PrimitiveNotIntercepted);

        let err = distribute_pullback_enum(&w, &phase(5), &s).unwrap_err();
        assert_eq!(err, PullbackError::PrimitiveNotIntercepted);
    }

    // -- Adapter error propagation -------------------------------------

    #[test]
    fn adapter_error_propagates_through_combinators() {
        // TickWorld's primitive pullback errors on tick 0 (would underflow).
        // The combinator helper must propagate the error from any child.
        let w = TickWorld;
        let s = tick_schema();
        let err = w
            .pullback_bool(&BoolExpr::And(vec![at(2), at(0)]), &s)
            .unwrap_err();
        match err {
            PullbackError::Custom(msg) => assert!(msg.contains("underflow")),
            other => panic!("expected underflow Custom, got {other:?}"),
        }
    }

    // -- ActionSchema canonical encoding -------------------------------

    #[test]
    fn action_schema_canonical_bytes_stable() {
        let s = ActionSchema::new(
            ActionSchemaId::new("Move").expect("valid"),
            vec![DomainSort::new("robot_id"), DomainSort::new("vertex_id")],
        );
        let bytes_a = s.canonical_bytes().expect("encode");
        let bytes_b = s.canonical_bytes().expect("encode");
        assert_eq!(bytes_a, bytes_b);
    }

    #[test]
    fn action_schema_id_alone_distinguishes_schemas() {
        let a = ActionSchema::nullary(ActionSchemaId::new("Inc").expect("valid"));
        let b = ActionSchema::nullary(ActionSchemaId::new("Dec").expect("valid"));
        assert_ne!(
            a.canonical_bytes().expect("encode"),
            b.canonical_bytes().expect("encode")
        );
    }
}
