#pragma once
// Custom A* search with direction-aware flow cost.
// Replaces DefaultPlanner::astar() to penalize same-direction congestion.
// Uses per-corridor saturating penalty (not per-edge additive).

#include "Types.h"
#include "utils.h"
#include "Memory.h"
#include "heap.h"
#include "search_node.h"
#include "heuristics.h"

namespace CustomPlanner {

// Flow cost weights
// ws: same-direction corridor penalty weight.
//   Applied ONCE per corridor on the path (saturating).
//   ws=0 → original behavior. ws=0.5 → moderate penalty per corridor crossing.
struct FlowCostWeights {
    float ws = 0.2f;         // per-corridor same-direction penalty weight
    float ws_edge = 0.0f;    // V6 OFF — measuring FW overhead
    float ws_balance = 0.0f; // Phase 2 OFF — measuring FW overhead
    int balance_thresh = 2;  // min total entries before balance penalty activates
    float entry_bias = 1.0f; // Layer A: corridor entry bias (soft, check_entering only)
                             // penalty = entry_bias * corridor_length when O > 0
                             // v2 test: 93% entry reduction, 0.5% detour, 7 seeds stable
    float wo = 1.0f;         // opposite-direction weight (unused, kept for future)
    float wm = 1.0f;         // multiplicative interaction weight (unused, kept for future)
};

extern FlowCostWeights g_flow_weights;

// Stuck cell penalty: cells where agents have been stuck for many ticks.
// Updated each planning cycle in custom_planner.cpp.
// custom_astar adds this as vertex cost to discourage routing through stuck areas.
extern std::vector<int> g_stuck_penalty;

// Custom A* with per-corridor saturating same-direction penalty.
// cell_to_corridor: maps each cell to corridor ID (-1 = not in corridor).
//   Passed from CorridorRegistry. Can be nullptr (penalty disabled).
DefaultPlanner::s_node custom_astar(
    SharedEnvironment* env,
    std::vector<DefaultPlanner::Int4>& flow,
    DefaultPlanner::HeuristicTable& ht,
    DefaultPlanner::Traj& traj,
    DefaultPlanner::MemoryPool& mem,
    int start, int goal,
    DefaultPlanner::Neighbors* ns,
    const std::vector<int>* cell_to_corridor = nullptr);

} // namespace CustomPlanner
