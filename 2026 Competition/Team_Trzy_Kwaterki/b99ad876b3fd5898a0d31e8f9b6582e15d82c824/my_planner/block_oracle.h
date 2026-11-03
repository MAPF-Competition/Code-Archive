#pragma once

// Block-component distance oracle for huge maps.
//
// Built once at preprocess time (map only). Nodes are connected components
// of free cells within BxB blocks; edges join touching components of
// adjacent blocks. Per-goal hop fields over this graph (~1 ms each) are
// computed on demand and cached; h(cell, goal) ~ hops * B gives the
// supplemental router an obstacle-aware heuristic that manhattan distance
// cannot provide on terrain maps (iron, orz).
//
// Thread model: build() and ensure_goal() are called from one thread
// (planner thread); h() is safe to call concurrently AFTER ensure_goal()
// returned for that goal (read-only lookups).

#include <vector>
#include <unordered_map>
#include <cstdint>

namespace BlockOracle {

// build the node graph from the map; no-op if already built
void build(const std::vector<int>& map, int rows, int cols, int block_size = 8);

bool built();

// compute (or fetch cached) hop field for this goal cell; returns field id
// or -1 if oracle unavailable. Call serially before parallel h() queries.
int ensure_goal(int goal_cell);

// heuristic estimate of distance cell -> goal (uses the field from
// ensure_goal); falls back to manhattan if anything is missing.
// reachable=false means the oracle proves goal unreachable from cell.
int h(int cell, int goal_cell, int field_id, bool& reachable);

// --- fat preprocess oracle (all-pairs over the component graph) ---
// Build hop distances between ALL node pairs at preprocess time
// (OMP-parallel BFS per node; iron: 37.6k nodes, 2.8 GB, ~1 s on 32 threads).
// After this, h_direct() answers any (cell, goal) query in O(1) with no
// per-goal field bookkeeping — safe to call from any thread, including the
// scheduler. Skipped automatically if the table would exceed the memory cap.
void build_apsp();

bool apsp_ready();

// O(1) distance estimate cell -> goal: max(manhattan, (hops-1)*B).
// reachable=false means the cells are provably in different components
// (the component graph preserves connectivity exactly).
int h_direct(int cell, int goal_cell, bool& reachable);

// Route-aware smooth variant of h_direct: pulls toward the centroid of the next
// node on the shortest block-path (gradient varies within a block and detours
// around obstacles), fixing the block-flat "grille" plateau and the manhattan
// "drive into the wall" fallback. O(node-degree). Falls back to h_direct() when
// APSP isn't ready or data is missing. Safe to call concurrently after build_apsp().
int h_smooth(int cell, int goal_cell, bool& reachable);

// --- one-way field (the "third field", alongside obstacles + lanes) ----------
// Loaded per-map at build() time from LORR_ONEWAY_FILE: a list of forbidden
// directed moves between orthogonally adjacent free cells (one "from to" pair
// per line; cell = r*cols+c). When present it makes the component graph DIRECTED
// (the against-flow node edge is dropped), so oracle distances, the per-goal
// field, and PIBT all honour the one-way automatically. Absent => no-op.
// True iff moving directly from `from` to (adjacent) `to` is forbidden.
bool oneway_blocked(int from, int to);
bool oneway_active();

// --- narrow-corridor congestion support (scheduler route-load penalty) ---
// Per-cell passage width = min(horizontal free-run, vertical free-run); each
// node gets the MIN width among its cells. Call once after build_apsp().
void mark_widths(const std::vector<int>& map);

int num_nodes();
int node_of_cell(int cell);   // -1 for obstacle / out of range
int node_width(int node);     // min passage width in the node (cells), 99 if unset

// Reconstruct the component-graph node path from -> to by greedy descent on
// the APSP hop table. out is filled with node ids (from..to inclusive).
// Returns hop count (>=0) or -1 if APSP not ready / unreachable / off-map.
int route_nodes(int from_cell, int to_cell, std::vector<int>& out);

}  // namespace BlockOracle
