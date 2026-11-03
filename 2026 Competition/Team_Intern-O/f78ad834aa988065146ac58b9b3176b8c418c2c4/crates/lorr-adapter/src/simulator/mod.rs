//! LoRR 2026 simulator port (Phase 4 / audit-register A2.1).
//!
//! per `docs/lorr/05_audit_register.md` A2.1 (revised plan: write fresh from
//! the vendored 2026 start-kit, NOT lifted from arc-agi3) and
//! `docs/anchors/02_engg_anchor.md` §10–§11 (per-domain authoring contract).
//!
//! This module mirrors the C++ start-kit semantics defined under
//! `inc/{States,Counter,Delay,Plan,Tasks}.h` and
//! `src/{ActionModel,Simulator,TaskManager,Grid}.cpp`, translated
//! to safe Rust. The geometric square-bubble collision predicate (per
//! `docs/lorr/06_geometric_collision_model.md`) lives in `collision.rs` and
//! must match `src/ActionModel.cpp` lines 188–208 byte-for-byte.
//!
//! Per `CLAUDE.md` §4 #3 + §8 #11: this is the adapter surface. The kernel
//! never sees a `State` or `Action` directly — only the `Packet` trait
//! contract from `02_engg_anchor.md` §10.1.
//!
//! The simulator decodes the 2026 tick semantics. It does not search.

pub mod collision;
pub mod engine;
pub mod parse;
pub mod types;

pub use collision::{bubble_overlap, bubble_overlap_swept, real_position, RealPosition};
pub use engine::{tick, ActionRollback, TickReport};
pub use parse::{
    parse_agents, parse_map, parse_problem_json, parse_tasks, ParseError, ProblemInstance,
};
pub use types::{
    Action, AgentSize, CellKind, Counter, Delay, ExecutionCommand, Grid, MaxCounter, Orientation,
    Plan, State, Task, TaskPhase,
};
