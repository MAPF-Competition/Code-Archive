//! OPOCH LoRR/MAPF substrate adapter (Phase 4 scaffold).
//!
//! Per `docs/anchors/02_engg_anchor.md` §10 (per-domain authoring contract:
//! one `Packet` impl per domain) and §11 (adapter contract — substrate
//! construction + ReplayPASS hook), and `docs/lorr/01_problem_formulation.md`
//! (the LoRR-specific packet formulation: state space, action set, transition,
//! legality, goal, score, bound).
//!
//! This crate is the adapter shell. **It contains no solver logic yet.**
//! Phase 4 (audit-register items A2.1 / A2.2 / A2.3) will fill in:
//!
//! - `LorrPacket` fields and the `ReplayablePacket` impl (the simulator port
//!   from arc-agi3 — `types.rs`, `parse.rs`, `engine.rs` + the toy-100 parity
//!   test, per `docs/lorr/03_porting_handover_from_arc_agi3.md` Appendix B);
//! - The MAPF substrate (cell-level Dantzig-Wolfe master + per-agent oriented
//!   pricing, per `docs/lorr/01_problem_formulation.md` §6.3);
//! - The Rust↔C++ FFI bridge body (per `docs/lorr/04_submission_pipeline_2026.md`
//!   §4 — direct cdylib FFI consumed from `src/MAPFPlanner.cpp`).
//!
//! Today this crate exists so the workspace compiles into a `cdylib` with the
//! C ABI symbols the start-kit will link against, without requiring further
//! `Cargo.toml` churn when Phase 4 lands. Every method body is a phase-4
//! `unimplemented!()` or a `NotImplemented` status return.
//!
//! **Forbidden surface (per `CLAUDE.md` §4):**
//! - No per-domain code in `kernel-core`. Adapter logic lives **here**.
//! - No sidecar heuristics. Every derived quantity must be a function of
//!   `Σ_Π` (the closure substrate built from the packet's primitive
//!   predicates). If you need a new feature, strengthen the substrate; do
//!   not add it externally.
//! - No opaque receipts. Every solve emits a ReplayPASS + DualPASS receipt.

use kernel_core::canonical::CValue;
use kernel_core::hash::{Hash256, PacketId, SemanticsId};
use kernel_core::replay::{
    Bound, CanonicalAction, CanonicalState, ReplayablePacket, TransitionError,
};
use kernel_core::semantics::{BoolExpr, PrimitiveEvaluator, PrimitiveRegistry, ScoreExpr};

pub mod closure_receipt;
pub mod ffi;
pub mod simulator;
pub mod strategies;

// ---------------------------------------------------------------------------
// LorrPacket — Phase 4 skeleton
// ---------------------------------------------------------------------------

/// The LoRR/MAPF packet `Π = (S, A, F, Legal, G, Score, B)`.
///
// per docs/lorr/01_problem_formulation.md §1
//
/// Fields TBD in Phase 4 (audit-register A2.1 + A2.2). The shape will hold
/// the parsed warehouse map, the agent roster, the task pool, the action
/// model parameters (`agentSize`, `agentCounter`), the delay-model strings,
/// and the bound (planning horizon / window length).
pub struct LorrPacket {/* fields TBD in Phase 4 */}

// ---------------------------------------------------------------------------
// LorrPacketState / LorrPacketStep / LorrPacketTrace placeholders
// ---------------------------------------------------------------------------

/// Per-tick world state placeholder — Phase 4 will define cell occupancies,
/// orientations, action-in-progress counters, carry slots, task phase bits.
#[derive(Clone)]
pub struct LorrPacketState {/* fields TBD in Phase 4 */}

/// Joint per-tick action placeholder — Phase 4 will define the per-agent
/// `{FW, CR, CCR, W}` vector with action commitment over the counter.
#[derive(Clone)]
pub struct LorrPacketStep {/* fields TBD in Phase 4 */}

// `LorrPacketTrace` is intentionally `()` for now; Phase 4 may strengthen
// to retain throughput counters / task-phase histories needed by the
// score expression's primitive evaluator.
pub type LorrPacketTrace = ();

impl CanonicalState for LorrPacketState {
    fn state_schema_id(&self) -> Hash256 {
        unimplemented!("Phase 4: stable per-type schema id for LorrPacketState")
    }

    fn canonical_state_value(&self) -> CValue {
        unimplemented!(
            "Phase 4: serialize LoRR world state per docs/lorr/01_problem_formulation.md §1"
        )
    }
}

impl CanonicalAction for LorrPacketStep {
    fn action_schema_id(&self) -> Hash256 {
        unimplemented!("Phase 4: stable per-type schema id for LorrPacketStep")
    }

    fn canonical_action_value(&self) -> CValue {
        unimplemented!("Phase 4: serialize joint action per docs/lorr/01_problem_formulation.md §1")
    }
}

// ---------------------------------------------------------------------------
// ReplayablePacket impl — every method `unimplemented!()` until Phase 4
// ---------------------------------------------------------------------------

impl ReplayablePacket for LorrPacket {
    type State = LorrPacketState;
    type Step = LorrPacketStep;
    type Trace = LorrPacketTrace;

    fn packet_id(&self) -> PacketId {
        unimplemented!(
            "Phase 4: hash canonical packet bytes per docs/lorr/01_problem_formulation.md"
        )
    }

    fn semantics_id(&self) -> SemanticsId {
        unimplemented!("Phase 4: hash semantics manifest")
    }

    fn primitive_registry(&self) -> &PrimitiveRegistry {
        unimplemented!("Phase 4: return MAPF primitive registry (occupancy, orientation, carry, phase predicates)")
    }

    fn initial_state(&self) -> Self::State {
        unimplemented!("Phase 4: build initial state from parsed .agents/.tasks/.map fixtures")
    }

    fn bound(&self) -> Bound {
        unimplemented!(
            "Phase 4: derive Bound from BoundManifest (planning horizon / window length)"
        )
    }

    fn legal(&self, _state: &Self::State, _step: &Self::Step, _t: u64) -> bool {
        unimplemented!(
            "Phase 4: check joint-action legality (action-commitment, geometric overlap per B1)"
        )
    }

    fn transition(
        &self,
        _state: &Self::State,
        _step: &Self::Step,
        _t: u64,
    ) -> Result<Self::State, TransitionError> {
        unimplemented!("Phase 4: apply engine::tick semantics (action-first, then update_tasks; per CLAUDE.md §5.3)")
    }

    fn goal_expr(&self) -> &BoolExpr {
        unimplemented!("Phase 4: throughput goal expression (all tasks completed within bound)")
    }

    fn score_expr(&self) -> &ScoreExpr {
        unimplemented!("Phase 4: throughput / makespan score expression")
    }

    fn primitive_evaluator(
        &self,
    ) -> &dyn PrimitiveEvaluator<State = Self::State, Trace = Self::Trace> {
        unimplemented!("Phase 4: evaluator for MAPF primitive predicates over (state, trace)")
    }

    fn empty_trace(&self, _initial: &Self::State) -> Self::Trace {
        unimplemented!("Phase 4: initial trace value")
    }

    fn append_trace(
        &self,
        _trace: Self::Trace,
        _step: &Self::Step,
        _next_state: &Self::State,
    ) -> Self::Trace {
        unimplemented!("Phase 4: extend trace with one tick")
    }
}
