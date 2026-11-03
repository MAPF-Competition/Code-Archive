//! Strategy trait and `MapKind` enum.
//!
//! per `docs/anchors/07_negation_action_anchor.md` §16 (each map is its own
//! information-matrix packet `Π_map`),
//! `docs/anchors/02_engg_anchor.md` §11 (per-domain authoring contract:
//! adapter chooses domain-specialized substrate construction),
//! `docs/lorr/05_audit_register.md` A6 (per-map receipt generalization)
//! and the future A6.X follow-ups for the stub strategies.
//!
//! The trait is intentionally small: the only mandatory method is
//! `build_receipt` (returns the same `MapClosureReceipt` for any
//! strategy). `top_k_hotspots()` and `scheduler_bias_weight()` are
//! tuning hooks the adapter / FFI can read when wiring the receipt
//! into the C++ scheduler bias loop.

use crate::closure_receipt::{MapClosureReceipt, ReceiptError};
use crate::simulator::types::{Grid, Task};

/// The set of LoRR map families OPOCH currently recognises. The unknown
/// fall-through is `Generic` — the registry routes that to the existing
/// dual-strategy `build_receipt_for_problem` path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapKind {
    /// E / S markers present (warehouse / fulfillment domain). The
    /// pigeon-hole `|E|` cut in `06_physics_information_matrix.md` §X.3
    /// applies verbatim here.
    Warehouse,
    /// Iron Harvest game terrain — very large (≈1800×1912), no E/S
    /// markers, 10K agents. Highest score-leverage in the leaderboard.
    IronHarvest,
    /// orz900d-class game terrain — medium-large (1491×656), no E/S
    /// markers. Stub for next session.
    GameOrz,
    /// Narrow-corridor maze (32×32). Pipeline structure is highly
    /// constrained — receipt is mostly redundant with PIBT.
    Maze,
    /// 16-room layout with regular doorways (64×64). Stub for next
    /// session — doorway cells are the natural betweenness chokepoints.
    Room,
    /// Uniformly random ≈10% obstacle density (64×64). Stub for next
    /// session.
    Random,
    /// City road-network (256×256, e.g. Boston_0_256). Stub for next
    /// session — long straights + crossroads suggest betweenness-biased
    /// hotspots.
    City,
    /// Unrecognised map — fall back to the generic dual-strategy
    /// `build_receipt_for_problem` path.
    Generic,
}

/// Per-map strategy. Implementations live in sibling modules
/// (`warehouse.rs`, `iron_harvest.rs`, …).
///
/// per `docs/anchors/02_engg_anchor.md` §10.1 (per-domain authoring
/// contract: the adapter declares its primitive predicates and the
/// substrate is built from them — strategies are the per-map specialisation
/// of that substrate construction).
pub trait Strategy {
    /// The `MapKind` this strategy targets. Used for assertion / logging
    /// at dispatch time.
    fn kind(&self) -> MapKind;

    /// Decode the closure receipt for `grid` (+ optional agents/tasks)
    /// using this strategy's tuning. Returns the same shape as the
    /// generic `build_receipt_for_problem` so the FFI can treat every
    /// receipt identically downstream.
    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError>;

    /// Top-K hotspot count tuning. Default `64` matches
    /// `closure_receipt::DEFAULT_TOP_K_HOTSPOTS`. Strategies that want
    /// "no clamp" (e.g. warehouse uses every E cell) override to
    /// `usize::MAX`; strategies that want a tighter cap (maze) override
    /// to a smaller number.
    fn top_k_hotspots(&self) -> usize {
        64
    }

    /// Scheduler-bias weight the C++ TaskScheduler should apply when
    /// preferring receipt-aligned task assignments. `1.0` is neutral;
    /// `>1.0` is "trust the receipt"; `<1.0` is "let PIBT win". The
    /// FFI does not currently surface this — the field is reserved for
    /// the next-session bias-weight wiring.
    fn scheduler_bias_weight(&self) -> f32 {
        1.0
    }
}
