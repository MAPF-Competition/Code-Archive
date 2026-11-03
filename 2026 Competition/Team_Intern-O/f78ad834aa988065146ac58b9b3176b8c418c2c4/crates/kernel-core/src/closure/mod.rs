//! Closure-substrate skeleton — the compiled form of `Σ_Π = μT_G`.
//!
//! Per `docs/anchors/02_engg_anchor.md` §3 and
//! `docs/implementation/phase2.md`. This module hosts the closure compiler,
//! its data model, predicate normalization, the pullback interface, the
//! dependency graph, the substrate-build receipt, and the sparse finite
//! information-matrix view (per `02_engg_anchor.md` §6.5 and
//! `05_canonical_math_anchor.md` §6).
//!
//! Phase 2A shipped the data model and normalization layer:
//! `ActionSchemaId`, `ClosedExpr` / `ClosedValueKind` / `PredicateOrigin` /
//! `ClosedPredicate`, `NormalizeExpr`, `ClosureGeneration`.
//!
//! Phase 2B (this commit) adds the pullback interface and dependency graph:
//!
//! - `ActionSchema` — template of a packet action (id + parameter sorts),
//! - `PullbackProvider` — adapter trait for symbolic backward pullback
//!   `f ∘ F_a` per `02_engg_anchor.md` §3,
//! - `distribute_pullback_*` — combinator helpers that distribute pullback
//!   structurally over `Not`, `And`, `Or`, `Add`, `Sub`, `Ite`, etc.,
//! - `DependencyGraph` / `DependencyEdge` / `DependencyKind` — append-only
//!   per phase2.md §10, content-hashable in an order-independent way.
//!
//! Subsequent commits add the compiler + `ClosureSubstrate` (2C),
//! `SubstrateBuildReceipt` (2D), the finite information-matrix view + tiny
//! fixtures (2E), and the CounterWorld closure adapter + CLI (2F).

mod action_schema_id;
mod compiler;
mod dependency_graph;
mod errors;
mod generation;
mod normalize;
mod predicate;
mod pullback;
pub mod receipt;
mod substrate;

pub use action_schema_id::ActionSchemaId;
pub use compiler::{ClosureCompiler, ClosureInput, PrimitiveSeed};
pub use dependency_graph::{DependencyEdge, DependencyGraph, DependencyKind};
pub use errors::{ActionSchemaIdError, ClosureError, NormalizeError, ReceiptVerifyError};
pub use generation::ClosureGeneration;
pub use normalize::NormalizeExpr;
pub use predicate::{ClosedExpr, ClosedPredicate, ClosedValueKind, PredicateOrigin};
pub use pullback::{
    distribute_pullback_bool, distribute_pullback_enum, distribute_pullback_int,
    primitive_ref_of_bool, primitive_ref_of_enum, primitive_ref_of_int, ActionSchema,
    PullbackError, PullbackProvider,
};
pub use receipt::{Check, CheckName, SubstrateBuildReceipt};
pub use substrate::{ClosureStatus, ClosureSubstrate, SUBSTRATE_VERSION_V0};
