//! Deterministic replay layer.
//!
//! Per `docs/implementation/phase1.md` §1C–§1H. Phase 1's replay machinery
//! consumes a witness against a `ReplayablePacket` and emits a
//! `ReplayReceipt`. This module ships in two halves:
//!
//! - **Commit 3 (this commit, §1C)**: state / action canonical codecs
//!   (`CanonicalState` / `CanonicalAction` traits) and the typed IDs
//!   (`StateId`, `ActionId`, `TraceId` from `crate::hash`).
//! - **Commit 4 (next, §1E–§1H)**: `ReplayablePacket` trait,
//!   `ActionStreamWitness<Step>`, `ReplayEngine`, `ReplayOutput`, and the
//!   `ReplayVerificationPayload` slot inside `ReceiptEnvelope`.
//!
//! No planner, no closure algebra, no MAPF/LoRR logic lives here.

mod codecs;
mod engine;
mod packet;
mod witness;

pub use codecs::{CanonicalAction, CanonicalState};
pub use engine::{
    build_replay_receipt, replay_receipt_id, ReplayEngine, ReplayFailure, ReplayVerificationPayload,
};
pub use packet::{Bound, BoundSource, ReplayablePacket, TransitionError};
pub use witness::ActionStreamWitness;
