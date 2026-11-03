//! MAPF map closure receipt — the constructive `Σ_Π` restriction to one-way
//! E → S pickup capacity.
//!
//! per `docs/lorr/05_audit_register.md` A2.2-receipt (the framework's
//! prescribed MAPF deliverable),
//! `docs/anchors/06_physics_information_matrix.md` §X.3 (throughput receipts:
//! the receipt is the constructive witness for the |E| upper-bound on
//! per-tick pickup throughput),
//! `docs/anchors/02_engg_anchor.md` §9 (receipt schema: answer + witness +
//! upper bound + replay), and
//! `docs/lorr/01_problem_formulation.md` §6.3 (cell-level master substrate —
//! this receipt operates at master level: cells, no orientation/counter).
//!
//! ## What the receipt decodes
//!
//! Given a warehouse `Grid`, this module decodes (does not search) the
//! constructive object the framework names: `|E|` mutually vertex-disjoint
//! E→S walks. The `|E|` count is the pigeon-hole upper bound on per-tick
//! pickup throughput (no more pickups can fire than there are emitter
//! cells). The witness is the explicit set of disjoint paths showing the
//! bound is achievable in a one-way-pipeline regime.
//!
//! ## Algorithm
//!
//! Edmonds–Karp BFS-augmenting-paths max-flow on a vertex-split unit-
//! capacity graph (per CLAUDE.md §4 #5: we *decode* the capacity bound, we
//! do not "search" for it — Edmonds–Karp evaluates the max-flow object,
//! which is closed-form once the graph is fixed). On the warehouse
//! `warehouse_long_corridor_large.map` with |E|=352 and |S|=28144 the
//! flow value equals 352, decoded in polynomial time.
//!
//! ## Forbidden surface (per CLAUDE.md §4)
//!
//! - This receipt is a function of `Σ_Π` (the cell-level closure substrate).
//!   No external heuristic biases the path selection.
//! - The upper-bound certificate (`PigeonHoleCut`) is checkable by any third
//!   party from the map bytes alone — no opaque solver state.
//! - Replay verification re-runs `simulator::engine::tick` from A2.1 over
//!   each path; the bit-exact agreement IS the ReplayPASS half.

use std::collections::{HashMap, HashSet, VecDeque};

use kernel_core::hash::sha256;

use crate::simulator::collision::bubble_overlap;
use crate::simulator::engine::result_state;
use crate::simulator::types::{Action, CellKind, Counter, Delay, Grid, Orientation, State, Task};

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

/// The pigeon-hole upper-bound certificate per
/// `docs/anchors/06_physics_information_matrix.md` §X.3: at any single tick,
/// at most `|E|` pickups can fire because there are only `|E|` emitter
/// cells, and each pickup must occur at exactly one emitter at the moment
/// the assigned agent reaches it. The certificate is content-addressed by
/// the SHA-256 of the `.map` file bytes so a third party can re-derive the
/// cut deterministically from the same input.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PigeonHoleCut {
    /// `|E|` — the upper bound on per-tick pickup throughput.
    pub e_count: usize,
    /// SHA-256 of the canonical `.map` file bytes (UTF-8) used to derive
    /// `e_count`. Receipt content addressing per CLAUDE.md §4 #6.
    pub map_hash: [u8; 32],
}

/// The constructive map closure receipt.
///
/// `paths`: each path is a sequence of linearised cell ids (`row*cols+col`)
/// starting at an `Emitter` cell and ending at a `ServicePoint` cell. The
/// paths are mutually vertex-disjoint (no shared interior cells).
///
/// `e_count`, `s_count`: emitter and service-point counts decoded from the
/// `Grid`. `paths.len() == min(e_count, s_count)` when the map admits a
/// full pipeline (the warehouse fixture does — flow = 352).
///
/// `makespan_bound`: the longest-path length in cells. Per
/// `docs/anchors/06_physics_information_matrix.md` §X.3, this is the
/// `T(F)` time-mode for the pipeline observable.
///
/// `upper_cut`: the pigeon-hole `|E|` certificate.
///
/// `strategy`: which endpoint-extraction strategy produced this receipt
/// (per audit A6). For `EmitterToService`, `e_count` / `s_count` are
/// the literal grid E / S counts; for `AgentToTaskHotspot`, they are the
/// number of unique agent-start cells (`e_count`) and the number of
/// task-hotspot sinks chosen (`s_count`). Replay uses the strategy to
/// know which cell kinds to accept at the path endpoints.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MapClosureReceipt {
    pub paths: Vec<Vec<u32>>,
    pub e_count: usize,
    pub s_count: usize,
    pub makespan_bound: u32,
    pub upper_cut: PigeonHoleCut,
    pub strategy: PipelineStrategy,
}

/// Errors surfaced by `build_receipt` / `replay_receipt`. Kept structural
/// (no IO/format strings) so callers can branch on the variant.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReceiptError {
    /// The grid contains zero emitter cells — no closure receipt is
    /// possible under the `EmitterToService` strategy.
    NoEmitters,
    /// The grid contains zero service points.
    NoServicePoints,
    /// Max-flow returned strictly fewer than `min(|E|, |S|)` augmenting
    /// paths. Signals a structural surprise (disconnected emitters,
    /// non-4-connected map, etc.). The caller should STOP per the
    /// orchestrator brief — the framework's |E| claim is not reproduced.
    FlowBelowMinEs { flow: usize, min_es: usize },
    /// A path failed bit-exact replay against `simulator::engine::tick`.
    ReplayMismatch {
        path_index: usize,
        reason: &'static str,
    },
    /// The receipt cannot be built from the given inputs because no
    /// strategy applies: the grid has no E/S markers AND the caller did
    /// not provide both `agents` and `tasks` slices.
    /// Per audit A6: this is the explicit, structural fall-through used
    /// by the FFI to signal "fall back to default scheduler". Per
    /// CLAUDE.md §4 #1 the receipt must be a function of `Σ_Π` — we
    /// refuse to invent endpoints.
    InsufficientEndpoints,
}

/// Pipeline-endpoint extraction strategy per audit A6.
///
/// per `docs/lorr/05_audit_register.md` A6 (per-map receipt
/// generalization), `docs/lorr/runs/per_map_analysis.md` (the dossier
/// that justifies the two-strategy split), and
/// `docs/anchors/02_engg_anchor.md` §11 (adapter contract: domain
/// substrate construction is allowed and recommended for scale).
///
/// `EmitterToService` is the existing warehouse path: when the grid has
/// E/S markers, those are the structural pipeline endpoints (per
/// `06_physics_information_matrix.md` §X.3 the framework's `|E|` cut
/// applies).
///
/// `AgentToTaskHotspot` covers every other LoRR fixture (city, game,
/// iron_harvest, maze, random, room): emitters are the unique
/// agent-start cells, sinks are the top-K most-frequent first-errand
/// cells across the task pool. This is the natural cell-level
/// substrate, evaluated from `Σ_Π`'s primitive predicates over
/// `is_agent_start(v)` and `is_first_errand(v)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PipelineStrategy {
    EmitterToService,
    AgentToTaskHotspot,
}

/// Default top-K cap used by `extract_pipeline_endpoints` when
/// `top_k_hotspots == 0`. Per audit A6 the brief specifies
/// `min(64, agents.len())`; we encode the 64 cap here and clamp to
/// `agents.len()` in the caller.
pub const DEFAULT_TOP_K_HOTSPOTS: usize = 64;

/// Per-path replay outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct PathReplay {
    pub path_index: usize,
    pub start: u32,
    pub end: u32,
    pub steps: u32,
    pub reached_service_point: bool,
}

/// The aggregated replay report for a `MapClosureReceipt`.
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayReport {
    pub per_path: Vec<PathReplay>,
    pub all_reached: bool,
}

// ---------------------------------------------------------------------------
// build_receipt — decode the closure substrate restricted to E→S capacity
// ---------------------------------------------------------------------------

/// Decode the constructive `MapClosureReceipt` for `grid` under the
/// `EmitterToService` strategy. This is the warehouse-only path retained
/// for backward compatibility with the existing acceptance suite — it
/// fails with `NoEmitters` / `NoServicePoints` on non-warehouse maps.
///
/// per `docs/lorr/05_audit_register.md` A2.2-receipt §"Definition of done"
/// items 1–3, A6 (existing tests must remain green).
pub fn build_receipt(grid: &Grid) -> Result<MapClosureReceipt, ReceiptError> {
    build_receipt_with_map_bytes(grid, b"")
}

/// Same as `build_receipt`, but additionally records the SHA-256 of the
/// underlying `.map` file bytes in the `PigeonHoleCut`. Warehouse-only
/// (E/S markers required). Use `build_receipt_for_problem` for the
/// generic A6 path.
pub fn build_receipt_with_map_bytes(
    grid: &Grid,
    map_bytes: &[u8],
) -> Result<MapClosureReceipt, ReceiptError> {
    // EmitterToService strategy only: existing warehouse semantics.
    let (sources, sinks, e_count, s_count) = enumerate_e_s_endpoints(grid)?;
    finalise_receipt(
        grid,
        map_bytes,
        &sources,
        &sinks,
        e_count,
        s_count,
        PipelineStrategy::EmitterToService,
    )
}

// ---------------------------------------------------------------------------
// Generic per-map receipt (A6) — strategy classifier + builder
// ---------------------------------------------------------------------------

/// Classify the grid + (optional) agents/tasks into a `PipelineStrategy`
/// and return the source/sink cell sets to flow between.
///
/// per `docs/lorr/05_audit_register.md` A6 §"Deliverables / 2.
/// Generalize closure_receipt.rs", `docs/anchors/02_engg_anchor.md` §11
/// (the adapter chooses domain-specialized substrate construction), and
/// `docs/anchors/06_physics_information_matrix.md` §X.3 (the |E|
/// pigeon-hole cut generalizes to "number of vertex-disjoint pipelines"
/// once endpoints are chosen — both strategies emit that same object).
///
/// Decision rules:
/// - `≥1 E` AND `≥1 S` → `EmitterToService` with E and S as endpoints.
/// - else if both `agents` and `tasks` are `Some` AND non-empty →
///   `AgentToTaskHotspot` with unique agent-start cells as sources and
///   the top-K most-frequent first-errand cells as sinks (`top_k_hotspots`,
///   defaulting to `min(DEFAULT_TOP_K_HOTSPOTS, |unique starts|)`).
/// - else → `Err(InsufficientEndpoints)` (the FFI maps this to NULL ctx
///   so the C++ scheduler falls back to default greedy).
///
/// Returns `(strategy, sources, sinks)` where every cell in `sources` and
/// `sinks` is traversable in `grid` (obstacles dropped). Sources and
/// sinks are de-duplicated within each set; cells appearing in both sets
/// are dropped from `sinks` (a cell cannot be its own pipeline target).
pub fn extract_pipeline_endpoints(
    grid: &Grid,
    agents: Option<&[u32]>,
    tasks: Option<&[Task]>,
    top_k_hotspots: usize,
) -> Result<(PipelineStrategy, Vec<u32>, Vec<u32>), ReceiptError> {
    // Strategy 1: warehouse E/S markers.
    let mut e_cells: Vec<u32> = Vec::new();
    let mut s_cells: Vec<u32> = Vec::new();
    for (idx, kind) in grid.cells.iter().enumerate() {
        match kind {
            CellKind::Emitter => e_cells.push(idx as u32),
            CellKind::ServicePoint => s_cells.push(idx as u32),
            _ => {}
        }
    }
    if !e_cells.is_empty() && !s_cells.is_empty() {
        return Ok((PipelineStrategy::EmitterToService, e_cells, s_cells));
    }

    // Strategy 2: agent-start + task-hotspot.
    let agents = match agents {
        Some(a) if !a.is_empty() => a,
        _ => return Err(ReceiptError::InsufficientEndpoints),
    };
    let tasks = match tasks {
        Some(t) if !t.is_empty() => t,
        _ => return Err(ReceiptError::InsufficientEndpoints),
    };

    // Sources: unique agent-start cells, filtered to traversable cells of
    // the grid (defensive — the .agents file always lists free cells in
    // a well-formed instance, but we drop any out-of-grid or obstacle
    // entry rather than poison the flow graph).
    let mut seen_src: HashSet<u32> = HashSet::new();
    let mut sources: Vec<u32> = Vec::new();
    for &loc in agents {
        if !is_traversable_cell(grid, loc) {
            continue;
        }
        if seen_src.insert(loc) {
            sources.push(loc);
        }
    }
    if sources.is_empty() {
        return Err(ReceiptError::InsufficientEndpoints);
    }

    // Sinks: rank cells by first-errand frequency across the task pool.
    let mut counts: HashMap<u32, u32> = HashMap::new();
    for task in tasks {
        let Some(&first) = task.locations.first() else {
            continue;
        };
        if first < 0 {
            continue;
        }
        let cell = first as u32;
        if !is_traversable_cell(grid, cell) {
            continue;
        }
        // Skip cells that are also agent-start cells (a cell cannot be
        // both its own pipeline source and sink).
        if seen_src.contains(&cell) {
            continue;
        }
        *counts.entry(cell).or_insert(0) += 1;
    }
    if counts.is_empty() {
        return Err(ReceiptError::InsufficientEndpoints);
    }

    // Top-K selection. Tie-break on cell id for deterministic receipts
    // (CLAUDE.md §4 #6: byte-stable receipts).
    let cap = if top_k_hotspots == 0 {
        DEFAULT_TOP_K_HOTSPOTS.min(sources.len())
    } else {
        top_k_hotspots.min(sources.len())
    };
    let mut ranked: Vec<(u32, u32)> = counts.into_iter().collect();
    ranked.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    ranked.truncate(cap);
    let sinks: Vec<u32> = ranked.into_iter().map(|(c, _)| c).collect();
    if sinks.is_empty() {
        return Err(ReceiptError::InsufficientEndpoints);
    }

    Ok((PipelineStrategy::AgentToTaskHotspot, sources, sinks))
}

/// Build the constructive map closure receipt for an arbitrary LoRR
/// problem instance. This is the A6 entry point used from the FFI.
///
/// per `docs/lorr/05_audit_register.md` A6 §"Deliverables / 2", and
/// `docs/anchors/02_engg_anchor.md` §11 (adapter contract).
///
/// On success returns the same `MapClosureReceipt` shape as the
/// warehouse path; the caller can dispatch on `receipt.strategy` if it
/// needs strategy-specific behaviour (the FFI does not — it treats
/// every receipt path identically as an agent-home pipeline).
pub fn build_receipt_for_problem(
    grid: &Grid,
    agents: Option<&[u32]>,
    tasks: Option<&[Task]>,
) -> Result<MapClosureReceipt, ReceiptError> {
    build_receipt_for_problem_with_map_bytes(grid, agents, tasks, b"")
}

/// `build_receipt_for_problem` + map-byte content addressing. The FFI
/// uses this so the C++ side can content-address the receipt against
/// the map file it loaded.
pub fn build_receipt_for_problem_with_map_bytes(
    grid: &Grid,
    agents: Option<&[u32]>,
    tasks: Option<&[Task]>,
    map_bytes: &[u8],
) -> Result<MapClosureReceipt, ReceiptError> {
    let top_k = agents
        .map(|a| DEFAULT_TOP_K_HOTSPOTS.min(a.len()))
        .unwrap_or(0);
    let (strategy, sources, sinks) = extract_pipeline_endpoints(grid, agents, tasks, top_k)?;
    let e_count = sources.len();
    let s_count = sinks.len();
    finalise_receipt(
        grid, map_bytes, &sources, &sinks, e_count, s_count, strategy,
    )
}

/// Run the max-flow decoding + acceptance check for a strategy that
/// supplies its own `(sources, sinks)` cell sets. Per-map strategies
/// (`crates/lorr-adapter/src/strategies/*.rs`) call this after picking
/// their endpoints so the flow / replay path stays single-implementation.
///
/// per `docs/anchors/02_engg_anchor.md` §11 (adapter contract: domain
/// substrate construction is allowed; the strategies module is the
/// place that gets to pick the substrate's source/sink sets).
pub fn finalise_receipt_with_endpoints(
    grid: &Grid,
    map_bytes: &[u8],
    sources: &[u32],
    sinks: &[u32],
    strategy: PipelineStrategy,
) -> Result<MapClosureReceipt, ReceiptError> {
    let e_count = sources.len();
    let s_count = sinks.len();
    finalise_receipt(grid, map_bytes, sources, sinks, e_count, s_count, strategy)
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

fn is_traversable_cell(grid: &Grid, loc: u32) -> bool {
    grid.cell_at(loc as i32)
        .map(|k| k.is_traversable())
        .unwrap_or(false)
}

fn enumerate_e_s_endpoints(
    grid: &Grid,
) -> Result<(Vec<u32>, Vec<u32>, usize, usize), ReceiptError> {
    let mut emitters: Vec<u32> = Vec::new();
    let mut service_points: Vec<u32> = Vec::new();
    for (idx, kind) in grid.cells.iter().enumerate() {
        match kind {
            CellKind::Emitter => emitters.push(idx as u32),
            CellKind::ServicePoint => service_points.push(idx as u32),
            _ => {}
        }
    }
    let e_count = emitters.len();
    let s_count = service_points.len();
    if e_count == 0 {
        return Err(ReceiptError::NoEmitters);
    }
    if s_count == 0 {
        return Err(ReceiptError::NoServicePoints);
    }
    Ok((emitters, service_points, e_count, s_count))
}

fn finalise_receipt(
    grid: &Grid,
    map_bytes: &[u8],
    sources: &[u32],
    sinks: &[u32],
    e_count: usize,
    s_count: usize,
    strategy: PipelineStrategy,
) -> Result<MapClosureReceipt, ReceiptError> {
    // Edmonds–Karp on the vertex-split unit-capacity graph. Same flow
    // routine for both strategies — only the endpoint sets differ.
    let paths = max_flow_disjoint_paths(grid, sources, sinks);

    // Acceptance check is strategy-specific. For the warehouse path we
    // require flow == min(|E|, |S|) (the framework's |E|=352 claim).
    // For the agent-to-hotspot path we accept any positive flow because
    // the hotspot set is heuristically chosen and may be unreachable
    // from some agent starts (no path through the cell graph). The
    // receipt is still useful: every successful path gives one
    // collision-free pipeline lane.
    let min_es = e_count.min(s_count);
    match strategy {
        PipelineStrategy::EmitterToService => {
            if paths.len() < min_es {
                return Err(ReceiptError::FlowBelowMinEs {
                    flow: paths.len(),
                    min_es,
                });
            }
        }
        PipelineStrategy::AgentToTaskHotspot => {
            if paths.is_empty() {
                return Err(ReceiptError::FlowBelowMinEs { flow: 0, min_es });
            }
        }
    }

    let makespan_bound = paths.iter().map(|p| p.len() as u32).max().unwrap_or(0);
    let upper_cut = PigeonHoleCut {
        // For both strategies, e_count is the cardinality of the source
        // set — that IS the pigeon-hole upper bound on the number of
        // simultaneously active pipelines. For the warehouse path this
        // is `|E|` per `06_physics_information_matrix.md` §X.3; for the
        // agent path it is `|unique agent starts|`.
        e_count,
        map_hash: sha256(map_bytes),
    };

    Ok(MapClosureReceipt {
        paths,
        e_count,
        s_count,
        makespan_bound,
        upper_cut,
        strategy,
    })
}

// ---------------------------------------------------------------------------
// replay_receipt — ReplayPASS half (per CLAUDE.md §7 invariant #5)
// ---------------------------------------------------------------------------

/// Replay each receipt path through `simulator::engine::result_state` (the
/// single-agent advance from A2.1) and check:
/// - every consecutive cell pair is a 4-connected step,
/// - one robot, one path: no inter-path collisions are checked here (the
///   paths are vertex-disjoint by construction; pairwise `bubble_overlap`
///   sanity is asserted as a final cross-check).
/// - the final cell is a `ServicePoint`.
///
/// per `docs/lorr/05_audit_register.md` A2.2-receipt §"Definition of done"
/// item 1 (replay verification through the A2.1 simulator port).
pub fn replay_receipt(
    receipt: &MapClosureReceipt,
    grid: &Grid,
) -> Result<ReplayReport, ReceiptError> {
    let mut per_path: Vec<PathReplay> = Vec::with_capacity(receipt.paths.len());
    let cols = grid.cols as i32;

    for (idx, path) in receipt.paths.iter().enumerate() {
        if path.len() < 2 {
            return Err(ReceiptError::ReplayMismatch {
                path_index: idx,
                reason: "path has fewer than 2 cells",
            });
        }

        let start = path[0];
        let end = *path.last().unwrap();

        // Start and end semantics. For `EmitterToService` we require
        // E → S endpoints (warehouse case). For `AgentToTaskHotspot`
        // we only require that both endpoints are traversable cells —
        // the hotspot extractor already restricts to traversable cells.
        match receipt.strategy {
            PipelineStrategy::EmitterToService => {
                if grid.cell_at(start as i32) != Some(CellKind::Emitter) {
                    return Err(ReceiptError::ReplayMismatch {
                        path_index: idx,
                        reason: "path does not start at an Emitter cell",
                    });
                }
                if grid.cell_at(end as i32) != Some(CellKind::ServicePoint) {
                    return Err(ReceiptError::ReplayMismatch {
                        path_index: idx,
                        reason: "path does not end at a ServicePoint cell",
                    });
                }
            }
            PipelineStrategy::AgentToTaskHotspot => {
                if !is_traversable_cell(grid, start) {
                    return Err(ReceiptError::ReplayMismatch {
                        path_index: idx,
                        reason: "path does not start at a traversable cell",
                    });
                }
                if !is_traversable_cell(grid, end) {
                    return Err(ReceiptError::ReplayMismatch {
                        path_index: idx,
                        reason: "path does not end at a traversable cell",
                    });
                }
            }
        }

        // Walk the path. We use `result_state` for the per-tick advance,
        // re-orienting the agent before each forward step so the rotation
        // counter stays 0-tick (interior of the receipt is at master /
        // cell level — the orient/counter substate lives in pricing per
        // 01 §6.3, not in the receipt).
        let mut cur_state = State {
            location: start as i32,
            timestep: 0,
            orientation: Orientation::East,
            counter: Counter::new(1), // d=1 so a single FW completes one cell
            delay: Delay::default(),
            current_action: Action::NA,
        };
        for w in path.windows(2) {
            let (from, to) = (w[0] as i32, w[1] as i32);
            let dr = (to / cols) - (from / cols);
            let dc = (to % cols) - (from % cols);
            // 4-connected step check.
            let l1 = dr.abs() + dc.abs();
            if l1 != 1 {
                return Err(ReceiptError::ReplayMismatch {
                    path_index: idx,
                    reason: "path step is not 4-connected",
                });
            }
            // No path may step onto an obstacle cell (E and S are
            // traversable; the parser already classifies them).
            let to_kind = grid.cell_at(to).ok_or(ReceiptError::ReplayMismatch {
                path_index: idx,
                reason: "path leaves the grid",
            })?;
            if matches!(to_kind, CellKind::Obstacle) {
                return Err(ReceiptError::ReplayMismatch {
                    path_index: idx,
                    reason: "path enters an obstacle cell",
                });
            }
            // Orient toward the target then advance one cell via FW.
            let target_orient = match (dc, dr) {
                (1, 0) => Orientation::East,
                (-1, 0) => Orientation::West,
                (0, 1) => Orientation::South,
                (0, -1) => Orientation::North,
                _ => {
                    return Err(ReceiptError::ReplayMismatch {
                        path_index: idx,
                        reason: "orientation derivation failed",
                    });
                }
            };
            cur_state.orientation = target_orient;
            cur_state.current_action = Action::NA;
            cur_state.counter = Counter::new(1);
            cur_state = result_state(&cur_state, Action::FW, grid);
            if cur_state.location != to {
                return Err(ReceiptError::ReplayMismatch {
                    path_index: idx,
                    reason: "engine::tick advanced to unexpected cell",
                });
            }
        }

        per_path.push(PathReplay {
            path_index: idx,
            start,
            end,
            steps: (path.len() - 1) as u32,
            reached_service_point: cur_state.location == end as i32,
        });
    }

    // Cross-check: paths are vertex-disjoint, so the trivial
    // `bubble_overlap` snapshot of any two stationary endpoints must be
    // false (uses the A2.1 collision predicate per CLAUDE.md §5.1).
    for (i, a_path) in receipt.paths.iter().enumerate() {
        for b_path in receipt.paths.iter().skip(i + 1) {
            let a_state = State {
                location: a_path[0] as i32,
                timestep: 0,
                orientation: Orientation::East,
                counter: Counter::new(1),
                delay: Delay::default(),
                current_action: Action::NA,
            };
            let b_state = State {
                location: b_path[0] as i32,
                timestep: 0,
                orientation: Orientation::East,
                counter: Counter::new(1),
                delay: Delay::default(),
                current_action: Action::NA,
            };
            // Different start cells (E cells are by definition distinct
            // when the parser treats each 'E' character separately), so
            // bubble_overlap with size 1.0 must be false.
            if bubble_overlap(&a_state, &b_state, grid, 1.0) {
                return Err(ReceiptError::ReplayMismatch {
                    path_index: i,
                    reason: "two emitters overlap under agent_size=1.0",
                });
            }
        }
    }

    let all_reached = per_path.iter().all(|p| p.reached_service_point);
    Ok(ReplayReport {
        per_path,
        all_reached,
    })
}

// ---------------------------------------------------------------------------
// Internal — Edmonds–Karp on a vertex-split unit-capacity graph
// ---------------------------------------------------------------------------

/// Build the vertex-split flow graph and decode `min(|E|, |S|)` augmenting
/// paths via Edmonds–Karp BFS.
///
/// Node layout (compact, dense):
///   - super-source = 0
///   - super-sink   = 1
///   - cell `c` is split into `c_in = 2 + 2*c` and `c_out = 2 + 2*c + 1`
///
/// Capacities (all unit, except the super-sink↔ServicePoint edge which is
/// also unit since each S can absorb one path — pigeon-hole on the S side
/// is automatically respected when |S| < |E|; on the warehouse map
/// |S| = 28144 ≫ |E| = 352, so it's slack).
fn max_flow_disjoint_paths(grid: &Grid, emitters: &[u32], service_points: &[u32]) -> Vec<Vec<u32>> {
    let n_cells = grid.cells.len();
    let n_nodes = 2 + 2 * n_cells;
    let source = 0usize;
    let sink = 1usize;
    let cell_in = |c: usize| 2 + 2 * c;
    let cell_out = |c: usize| 2 + 2 * c + 1;

    // Adjacency list with capacities. Each directed edge stores its index in
    // the forward `adj[u]` list AND its reverse pair; we encode this with the
    // standard "even/odd index" trick: adjacency holds (to, cap, rev_idx).
    let mut adj: Vec<Vec<(usize, i32, usize)>> = vec![Vec::new(); n_nodes];

    let add_edge = |adj: &mut Vec<Vec<(usize, i32, usize)>>, u: usize, v: usize, cap: i32| {
        let u_idx = adj[u].len();
        let v_idx = adj[v].len();
        adj[u].push((v, cap, v_idx));
        adj[v].push((u, 0, u_idx));
    };

    // Vertex-split unit capacities for every cell.
    for c in 0..n_cells {
        add_edge(&mut adj, cell_in(c), cell_out(c), 1);
    }
    // Lattice 4-connectivity: cell_out(u) -> cell_in(v) when v is a free
    // neighbour of u (free = traversable, including E and S).
    let cols = grid.cols as i32;
    let rows = grid.rows as i32;
    for r in 0..rows {
        for c in 0..cols {
            let here = (r * cols + c) as usize;
            if !grid.cells[here].is_traversable() {
                continue;
            }
            // Right, Down (we add both directions explicitly below).
            let neighbours = [(r, c + 1), (r, c - 1), (r + 1, c), (r - 1, c)];
            for (nr, nc) in neighbours {
                if nr < 0 || nc < 0 || nr >= rows || nc >= cols {
                    continue;
                }
                let there = (nr * cols + nc) as usize;
                if !grid.cells[there].is_traversable() {
                    continue;
                }
                add_edge(&mut adj, cell_out(here), cell_in(there), 1);
            }
        }
    }
    // Super-source -> every emitter's cell_in (unit capacity).
    for &e in emitters {
        add_edge(&mut adj, source, cell_in(e as usize), 1);
    }
    // Every service point's cell_out -> super-sink (unit capacity).
    for &s in service_points {
        add_edge(&mut adj, cell_out(s as usize), sink, 1);
    }

    // Edmonds–Karp: BFS until no augmenting path. We track which forward
    // edges we added (so we can later identify saturated forward edges to
    // decode flow-paths cleanly — BFS chains may include reverse cancelling
    // edges that don't correspond to actual flow paths).
    //
    // After saturation, decode disjoint paths by greedy walks from each
    // emitter through saturated forward edges only.
    //
    // Snapshot: capture each forward edge's initial cap so we can detect
    // saturation by `initial_cap - current_cap > 0` for unit edges.
    let initial_caps: Vec<Vec<i32>> = adj
        .iter()
        .map(|edges| edges.iter().map(|&(_, cap, _)| cap).collect())
        .collect();

    loop {
        // BFS from source, record predecessor edge for each node.
        let mut parent: Vec<Option<(usize, usize)>> = vec![None; n_nodes];
        parent[source] = Some((source, usize::MAX));
        let mut q: VecDeque<usize> = VecDeque::new();
        q.push_back(source);
        'bfs: while let Some(u) = q.pop_front() {
            if u == sink {
                break 'bfs;
            }
            for (idx, &(v, cap, _rev)) in adj[u].iter().enumerate() {
                if cap > 0 && parent[v].is_none() {
                    parent[v] = Some((u, idx));
                    if v == sink {
                        break 'bfs;
                    }
                    q.push_back(v);
                }
            }
        }
        if parent[sink].is_none() {
            break;
        }

        // Push unit flow along the BFS-discovered augmenting path.
        let mut node = sink;
        while node != source {
            let (prev, edge_idx) = parent[node].expect("parent set during BFS");
            adj[prev][edge_idx].1 -= 1;
            let rev_idx = adj[prev][edge_idx].2;
            adj[node][rev_idx].1 += 1;
            node = prev;
        }
    }

    // Decode disjoint flow paths from saturated forward edges. For each
    // emitter `e` whose `source -> cell_in(e)` edge is saturated, walk
    // forward through saturated forward edges until reaching the sink.
    //
    // Each cell-internal edge (cell_in -> cell_out) carries unit capacity,
    // and each lattice edge carries unit capacity, so a saturated forward
    // edge lies on exactly one flow path. We mark consumed edges to keep
    // the walks deterministic.
    let mut paths: Vec<Vec<u32>> = Vec::new();
    let saturated = |adj: &Vec<Vec<(usize, i32, usize)>>,
                     initial_caps: &Vec<Vec<i32>>,
                     u: usize,
                     idx: usize|
     -> bool { adj[u][idx].1 < initial_caps[u][idx] };

    let mut consumed: Vec<Vec<bool>> = (0..n_nodes).map(|u| vec![false; adj[u].len()]).collect();

    // Indices on `source` corresponding to emitters.
    for (e_idx_on_source, &(v, _cap, _rev)) in adj[source].clone().iter().enumerate() {
        if !saturated(&adj, &initial_caps, source, e_idx_on_source) {
            continue;
        }
        if consumed[source][e_idx_on_source] {
            continue;
        }
        consumed[source][e_idx_on_source] = true;
        // Walk: v is a cell_in node.
        let mut cur = v;
        let mut cells_path: Vec<u32> = Vec::new();
        if (cur - 2) % 2 == 0 {
            cells_path.push(((cur - 2) / 2) as u32);
        }
        let mut safety: usize = 0;
        loop {
            safety += 1;
            if safety > n_nodes {
                break; // defensive: malformed flow
            }
            if cur == sink {
                break;
            }
            // Pick the first saturated, unconsumed forward edge.
            let mut chosen: Option<usize> = None;
            for (idx, &(_to, _cap, _rev)) in adj[cur].iter().enumerate() {
                if saturated(&adj, &initial_caps, cur, idx) && !consumed[cur][idx] {
                    chosen = Some(idx);
                    break;
                }
            }
            let idx = match chosen {
                Some(i) => i,
                None => break,
            };
            consumed[cur][idx] = true;
            let next_node = adj[cur][idx].0;
            cur = next_node;
            if cur == sink {
                break;
            }
            // Only push cell ids for cell_in nodes (avoid duplicate per cell).
            if (cur - 2) % 2 == 0 {
                cells_path.push(((cur - 2) / 2) as u32);
            }
        }
        if !cells_path.is_empty() {
            paths.push(cells_path);
        }
    }
    paths
}

// ---------------------------------------------------------------------------
// Tiny module-level tests (full warehouse acceptance gate lives in
// tests/warehouse_receipt.rs)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulator::parse::parse_map;

    #[test]
    fn tiny_2x3_one_e_one_s() {
        let m = "type octile\nheight 2\nwidth 3\nmap\nE.S\n...\n";
        let g = parse_map(m).unwrap();
        let r = build_receipt(&g).unwrap();
        assert_eq!(r.e_count, 1);
        assert_eq!(r.s_count, 1);
        assert_eq!(r.paths.len(), 1);
        let p = &r.paths[0];
        assert_eq!(p.first(), Some(&0u32)); // E at (0,0) = id 0
        assert_eq!(p.last(), Some(&2u32)); // S at (0,2) = id 2
        let rep = replay_receipt(&r, &g).unwrap();
        assert!(rep.all_reached);
    }

    #[test]
    fn no_emitters_errors() {
        let m = "type octile\nheight 1\nwidth 2\nmap\n.S\n";
        let g = parse_map(m).unwrap();
        let err = build_receipt(&g).unwrap_err();
        assert_eq!(err, ReceiptError::NoEmitters);
    }

    #[test]
    fn map_hash_changes_with_bytes() {
        let m = "type octile\nheight 1\nwidth 2\nmap\nES\n";
        let g = parse_map(m).unwrap();
        let r1 = build_receipt_with_map_bytes(&g, b"alpha").unwrap();
        let r2 = build_receipt_with_map_bytes(&g, b"beta").unwrap();
        assert_ne!(r1.upper_cut.map_hash, r2.upper_cut.map_hash);
    }
}
