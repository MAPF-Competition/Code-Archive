//! Semantics layer error types.

use std::fmt;

/// Errors raised when constructing a `PrimitiveId` from a string.
///
/// Per `docs/implementation/phase1.md` §1A: primitive IDs must be canonical
/// ASCII (no whitespace, no host/path-dependent characters). The allowed
/// alphabet is `[A-Za-z0-9_\-./:]+` and IDs may not be empty.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PrimitiveIdError {
    Empty,
    InvalidChar { byte: u8, position: usize },
}

impl fmt::Display for PrimitiveIdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => write!(f, "primitive id may not be empty"),
            Self::InvalidChar { byte, position } => write!(
                f,
                "primitive id contains invalid byte 0x{byte:02X} at position {position}; \
                 allowed alphabet: A-Z a-z 0-9 _ - . / :"
            ),
        }
    }
}

impl std::error::Error for PrimitiveIdError {}

/// Errors raised when validating a `PrimitiveRegistry`.
///
/// Per `docs/implementation/phase1.md` §1A "Required validation" plus a
/// kind/codomain coherence check (BoolPredicate ⇒ Codomain::Bool, etc.) so
/// the registry cannot internally contradict itself.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PrimitiveRegistryError {
    DuplicateId(String),
    EmptyEnumVariants(String),
    DuplicateEnumVariant {
        primitive: String,
        variant: String,
    },
    /// Declared `kind` is inconsistent with declared `codomain` (or, for
    /// EnumFamily, the variant lists do not agree).
    KindCodomainMismatch {
        primitive: String,
        detail: String,
    },
    /// `arity` does not match the length of `domain`.
    ArityMismatch {
        primitive: String,
        declared: u32,
        actual: usize,
    },
}

impl fmt::Display for PrimitiveRegistryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DuplicateId(id) => write!(f, "duplicate primitive id `{id}`"),
            Self::EmptyEnumVariants(id) => {
                write!(
                    f,
                    "primitive `{id}` is declared as EnumFamily but has no variants"
                )
            }
            Self::DuplicateEnumVariant { primitive, variant } => write!(
                f,
                "primitive `{primitive}` declares duplicate enum variant `{variant}`"
            ),
            Self::KindCodomainMismatch { primitive, detail } => {
                write!(
                    f,
                    "primitive `{primitive}` has inconsistent kind/codomain: {detail}"
                )
            }
            Self::ArityMismatch {
                primitive,
                declared,
                actual,
            } => write!(
                f,
                "primitive `{primitive}` declares arity {declared} but domain has {actual} sorts"
            ),
        }
    }
}

impl std::error::Error for PrimitiveRegistryError {}

/// Errors raised when validating an expression against a registry.
///
/// Per `docs/implementation/phase1.md` §1B: every reference must resolve to
/// a declared primitive, the reference's args must match the primitive's
/// declared arity, and the kind of the expression context (Bool / Int /
/// Enum) must agree with the primitive's `PrimitiveKind`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ExprValidationError {
    UnknownPrimitive(String),
    ArityMismatch {
        primitive: String,
        declared: u32,
        actual: usize,
    },
    KindContextMismatch {
        primitive: String,
        expected_context: super::expr::RefContext,
        declared_kind: String,
    },
    UnknownEnumVariant {
        primitive: String,
        variant: String,
    },
}

impl fmt::Display for ExprValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownPrimitive(id) => write!(
                f,
                "expression references undeclared primitive `{id}`"
            ),
            Self::ArityMismatch {
                primitive,
                declared,
                actual,
            } => write!(
                f,
                "primitive `{primitive}` reference has {actual} args; declared arity is {declared}"
            ),
            Self::KindContextMismatch {
                primitive,
                expected_context,
                declared_kind,
            } => write!(
                f,
                "primitive `{primitive}` (declared as {declared_kind}) used in {expected_context:?} context"
            ),
            Self::UnknownEnumVariant { primitive, variant } => write!(
                f,
                "primitive `{primitive}` does not declare enum variant `{variant}`"
            ),
        }
    }
}

impl std::error::Error for ExprValidationError {}

/// Errors raised when evaluating an expression.
///
/// Per `docs/implementation/phase1.md` §1D. Domain-supplied
/// `PrimitiveEvaluator` impls produce these for primitives that cannot be
/// resolved at the current `(state, trace)`. Integer arithmetic overflow is
/// also surfaced here so evaluation is never silent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EvalError {
    UnknownPrimitive(String),
    KindMismatch {
        primitive: String,
        expected: &'static str,
    },
    InvalidArgument {
        primitive: String,
        detail: String,
    },
    StateOutOfRange {
        primitive: String,
        detail: String,
    },
    /// Integer arithmetic overflowed `i64`. No `wrapping_add` shortcuts —
    /// overflow surfaces as an error so deterministic replay never lies.
    IntOverflow,
    Custom(String),
}

impl fmt::Display for EvalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownPrimitive(id) => {
                write!(f, "evaluator does not know primitive `{id}`")
            }
            Self::KindMismatch {
                primitive,
                expected,
            } => write!(
                f,
                "primitive `{primitive}` evaluation requested as {expected}; kind disagrees"
            ),
            Self::InvalidArgument { primitive, detail } => write!(
                f,
                "primitive `{primitive}` reference has invalid argument: {detail}"
            ),
            Self::StateOutOfRange { primitive, detail } => write!(
                f,
                "primitive `{primitive}` not defined at this state: {detail}"
            ),
            Self::IntOverflow => write!(f, "integer arithmetic overflowed i64"),
            Self::Custom(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for EvalError {}
