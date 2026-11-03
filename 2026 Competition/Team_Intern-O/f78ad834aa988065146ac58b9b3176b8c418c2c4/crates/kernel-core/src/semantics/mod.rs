//! Semantic primitive registry, expression AST, and primitive evaluators.
//!
//! Per `docs/implementation/phase1.md` §1A, §1B, §1D. Phase 1 turns the
//! Phase 0 trust layer into an executable code-ready packet interface:
//! goal and score expressed in the same primitive language as the packet,
//! deterministic state/action codecs, and replay against a witness.
//!
//! Phase 1 commit 1 ships §1A — the primitive registry. Subsequent commits
//! add the expression AST (§1B), evaluator trait (§1D), state/action
//! codecs (§1C), and the deterministic replay engine (§1E–§1H).

mod errors;
mod eval;
mod expr;
mod primitive;

pub use errors::{EvalError, ExprValidationError, PrimitiveIdError, PrimitiveRegistryError};
pub use eval::{ExprValue, PrimitiveEvaluator, ScoreValue};
pub use expr::{
    validate_eq_enum_variants, BoolExpr, EnumExpr, Expr, ExprRefSite, IntExpr, PrimitiveRef,
    RefContext, ScoreExpr,
};
pub use primitive::{
    Codomain, DomainArg, DomainSort, PrimitiveDecl, PrimitiveId, PrimitiveKind, PrimitiveRegistry,
};
