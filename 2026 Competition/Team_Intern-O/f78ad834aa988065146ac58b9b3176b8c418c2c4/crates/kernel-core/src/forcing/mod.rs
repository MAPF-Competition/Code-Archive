//! Local forcing operator `K_{Π,G}` — Phase 3.
//!
//! Per `docs/anchors/02_engg_anchor.md` §7, `docs/implementation/phase3.md`,
//! and `docs/lorr/05_audit_register.md` item A1.
//!
//! The forcing operator classifies a prefix `π` (a partial commitment) into
//! one of four verdicts by reading the residual quotient set `R_π`,
//! the answer support `A(π)`, and certified score bounds `L_π / U_π` from
//! the closure substrate `Σ_Π = μT_G` produced in Phase 2:
//!
//! ```text
//! K_{Π,G}(π) ∈ {Dead, Fixed(v), Forced(b), Live}.
//! ```
//!
//! Concretely:
//!
//! - `Dead` — `R_π = ∅`, or every certified completion's upper bound
//!   falls strictly below the goal threshold.
//! - `Fixed(v)` — `A(π) = {v}` (the answer is locked).
//! - `Forced(b)` — exactly one branch has a non-empty residual, OR one
//!   branch's certified lower bound strictly dominates every other
//!   branch's certified upper bound.
//! - `Live` — more than one branch remains feasible and no fixed /
//!   forced certificate applies.
//!
//! The classifier is universal: it operates only over `ClosureSubstrate`,
//! a `ResidualProvider` adapter (which knows how to enumerate `R_π` for
//! its own domain), and the `Prefix` value. No MAPF, no warehouse, no
//! per-domain heuristics.
//!
//! ## Module layout
//!
//! - `prefix` — `Prefix`, `BranchChoice`, canonical bytes.
//! - `provider` — `ResidualProvider` trait + `ChildResidual` /
//!   `AnswerSupport` / `ScoreBounds` value types.
//! - `evidence` — `ForcingEvidence` (substrate-internality witness).
//! - `classify` — the `LocalForcing` classifier itself.
//! - `errors` — `ForcingError`, `ResidualError`.
//!
//! See `docs/implementation/phase3.md` §6, §7, §9 for the algorithm and
//! `docs/lorr/05_audit_register.md` A1 for the definition of done.

mod classify;
mod errors;
mod evidence;
mod prefix;
mod provider;

pub use classify::{ChildSummary, ForcingOutput, LocalForcing, Verdict};
pub use errors::{ForcingError, ResidualError};
pub use evidence::ForcingEvidence;
pub use prefix::{BranchChoice, Prefix};
pub use provider::{
    AnswerSupport, BoundCertificateKind, ChildResidual, ResidualProvider, ScoreBounds,
};
