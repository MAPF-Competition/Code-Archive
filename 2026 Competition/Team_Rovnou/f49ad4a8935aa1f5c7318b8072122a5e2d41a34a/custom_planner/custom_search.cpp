// Custom A* search with direction-aware flow cost for warehouse congestion.
// Based on default_planner/search.cpp.
//
// Changes from original (S+1)*O:
//   1. V6 per-edge sqrt(S) penalty: ws_edge * sqrt(S) on EVERY edge
//      Sublinear growth — gentle but consistent same-dir awareness.
//   2. V1 per-corridor penalty: ws * S applied ONCE per corridor entry
//      Prevents same-corridor re-entry accumulation.
//
// Combined: (S+1)*O + round(ws_edge*sqrt(S)) + round(ws*S) [corridor entry only]

#include "custom_search.h"
#include "custom_flow.h"
#include "CorridorRegistry.h"
#include "const.h"
#include "serving_window_controller.h"
#include "adaptive_guide_cost.h"
#include <cmath>

// Phase 4 (v1, deprecated): Serving window controller
extern ServingWindowController* g_serving_controller;

// Phase 1 (v3): Adaptive guide cost (set from custom_planner.cpp)
extern AdaptiveGuideCost* g_adaptive_guide;

namespace CustomPlanner {

using namespace DefaultPlanner;

FlowCostWeights g_flow_weights;
std::vector<int> g_stuck_penalty;

// O(1) corridor bitmask per cell.
// corridor_mask[cell] = bitmask of corridors visited on the path to cell.
// Replaces O(path_length) parent chain traversal with O(1) bit check.
// Supports up to 64 corridors (warehouse_small = 52, warehouse_large ≈ 1500).
// For maps with >64 corridors, falls back to no-check (always apply penalty).
static std::vector<uint64_t> corridor_mask;
static bool use_corridor_bitmask = false;

s_node custom_astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns,
    const std::vector<int>* cell_to_corridor)
{
    mem.reset();

    // Initialize corridor bitmask if applicable
    if (cell_to_corridor != nullptr) {
        int max_cor = -1;
        // Lazy init: check max corridor ID once
        static int cached_max_cor = -2;
        if (cached_max_cor == -2) {
            for (int c : *cell_to_corridor) if (c > cached_max_cor) cached_max_cor = c;
        }
        use_corridor_bitmask = (cached_max_cor >= 0 && cached_max_cor < 64);
        if (use_corridor_bitmask) {
            if (corridor_mask.size() != env->map.size())
                corridor_mask.resize(env->map.size(), 0);
            // Reset only start cell (others cleared on generation)
            corridor_mask[start] = 0;
            if ((*cell_to_corridor)[start] >= 0)
                corridor_mask[start] = 1ULL << (*cell_to_corridor)[start];
        }
    } else {
        use_corridor_bitmask = false;
    }

    int h;
    if (ht.empty())
        h = manhattanDistance(start, goal, env);
    else
        h = get_heuristic(ht, env, start, ns);

    s_node* root = mem.generate_node(start, 0, h, 0, 0, 0);

    if (start == goal) {
        traj.clear();
        traj.push_back(start);
        return *root;
    }

    pqueue_min_of open;
    re_of re;

    open.push(root);

    int diff, d, cost, op_flow, all_vertex_flow, depth;
    int p_diff, p_d;
    int temp_op, temp_vertex;
    double tie_breaker;

    const float ws = g_flow_weights.ws;

    s_node* goal_node = nullptr;
    int neighbors[4];

    while (open.size() > 0) {
        s_node* curr = open.pop();
        curr->close();

        if (curr->id == goal) {
            goal_node = curr;
            break;
        }

        getNeighborLocs(ns, neighbors, curr->id);

        for (int i = 0; i < 4; i++) {
            int next = neighbors[i];
            if (next == -1)
                continue;

            cost = curr->g + 1;

            assert(next >= 0 && next < static_cast<int>(env->map.size()));
            depth = curr->depth + 1;

            op_flow = 0;
            all_vertex_flow = 0;

            if (ht.empty())
                h = manhattanDistance(next, goal, env);
            else
                h = get_heuristic(ht, env, next, ns);

            diff = next - curr->id;
            d = get_d(diff, env);
            tie_breaker = 0;
            if (curr->parent != nullptr) {
                p_diff = curr->id - curr->parent->id;
                p_d = get_d(p_diff, env);
                if (p_d != d)
                    tie_breaker = 0.1;
            }

            // === FLOW COST ===
            {
                int S = flow[curr->id].d[d];
                int O = flow[next].d[(d + 2) % 4];

                // Original formula: preserved exactly
                int original_cost = (S + 1) * O;

                // V6: Per-edge sqrt(S) penalty — always-on, sublinear growth.
                // sqrt(S) grows slowly → gentle but consistent same-dir awareness.
                // Applied on EVERY edge (not just corridor entry).
                // Evaluation test shows this is the best spread/safety tradeoff.
                int edge_penalty = 0;
                const float ws_e = g_flow_weights.ws_edge;
                if (ws_e > 0.0f && S > 0) {
                    edge_penalty = static_cast<int>(
                        ws_e * std::sqrt(static_cast<float>(S)) + 0.5f);
                }

                // Per-corridor saturating penalty (V1, kept as additional signal):
                // Applied ONCE when first entering a corridor with same-dir flow.
                // O(1) bitmask check replaces O(path_length) parent chain traversal.
                int corridor_penalty = 0;
                int balance_penalty = 0;
                if (cell_to_corridor != nullptr) {
                    int cor = (*cell_to_corridor)[next];
                    if (cor >= 0) {
                        // O(1) check: is this corridor already on the path?
                        bool already_on_path = false;
                        if (use_corridor_bitmask && cor < 64) {
                            already_on_path = (corridor_mask[curr->id] >> cor) & 1;
                        }
                        // For >64 corridors: skip check (always apply penalty)

                        if (!already_on_path) {
                            if (ws > 0.0f && S > 0) {
                                corridor_penalty = static_cast<int>(ws * static_cast<float>(S) + 0.5f);
                            }

                            // Phase 2: entry balance penalty
                            if (g_flow_weights.ws_balance > 0.0f &&
                                g_corridor_registry.is_active()) {
                                int side = g_corridor_registry.entry_direction(curr->id, next);
                                if (side >= 0) {
                                    balance_penalty = g_entry_tracker.balance_penalty(
                                        cor, side,
                                        g_flow_weights.ws_balance,
                                        g_flow_weights.balance_thresh);
                                }
                            }
                        }
                    }
                }

                // Layer A: Corridor entry bias (soft, planner-level).
                // Penalizes entering a corridor that has opposite-direction flow.
                // Uses check_entering() to fire on entry edges ONLY (not internal).
                // v2 test: 93% entry reduction, 0.5% detour, 7 seeds stable.
                int entry_bias_penalty = 0;
                if (g_flow_weights.entry_bias > 0.0f && O > 0 &&
                    g_corridor_registry.is_active()) {
                    int entry_cor = g_corridor_registry.check_entering(curr->id, next);
                    if (entry_cor >= 0) {
                        int cor_len = 1;
                        if (entry_cor < static_cast<int>(g_corridor_registry.corridors.size()))
                            cor_len = std::max(1, g_corridor_registry.corridors[entry_cor].length);
                        entry_bias_penalty = static_cast<int>(
                            g_flow_weights.entry_bias * static_cast<float>(cor_len) + 0.5f);
                    }
                }

                // Phase 4: Serving window penalty — discourage routes through
                // corridors closed to agent's direction. Uses high-but-finite
                // penalty (500) so A* finds a detour if one exists, but the
                // corridor remains reachable as a last resort.
                // NOT infinity: that would cause assert crash when no alt path.
                int serving_penalty = 0;
                if (DefaultPlanner::USE_FW_SERVING_BARRIER &&
                    g_corridor_registry.is_active()) {
                    int entry_cor = g_corridor_registry.check_entering(curr->id, next);
                    if (entry_cor >= 0) {
                        int edir = g_corridor_registry.entry_direction(curr->id, next);
                        if (edir >= 0 && g_serving_controller &&
                            !g_serving_controller->admits(-1, entry_cor, edir)) {
                            serving_penalty = 500;
                        }
                    }
                }

                // v3 Phase 1: Adaptive guide cost (replaces fixed penalties when ON)
                int adaptive_cost = 0;
                if (DefaultPlanner::USE_ADAPTIVE_GUIDE && g_adaptive_guide) {
                    adaptive_cost = g_adaptive_guide->edge_cost(
                        curr->id, next, cell_to_corridor);
                }

                // v3: adaptive cost is ADDITIVE to existing penalties (not replacement).
                // Existing penalties are tuned and proven; adaptive adds live congestion signal.
                temp_op = original_cost + edge_penalty + corridor_penalty
                          + balance_penalty + entry_bias_penalty + serving_penalty
                          + adaptive_cost;
            }
            // === END FLOW COST ===

            // Vertex flow: unchanged from original
            temp_vertex = 1;
            for (int j = 0; j < 4; j++) {
                temp_vertex += flow[next].d[j];
            }

            // Stuck cell penalty: DISABLED.
            // Local real-map test showed -3% regression.
            // Penalty distorts PIBT heuristic → agents take worse detours.
            // Only GOAL_EVAC (priority reduction) is effective.

            op_flow += temp_op;
            all_vertex_flow += (temp_vertex - 1) / 2;

            op_flow += curr->op_flow;
            all_vertex_flow += curr->all_vertex_flow;

            s_node temp_node(next, cost, h, op_flow, depth);
            temp_node.tie_breaker = tie_breaker;
            temp_node.set_all_flow(op_flow, all_vertex_flow);

            if (!mem.has_node(next)) {
                s_node* next_node = mem.generate_node(next, cost, h, op_flow, depth, all_vertex_flow);
                next_node->parent = curr;
                next_node->tie_breaker = tie_breaker;
                // Propagate corridor bitmask: inherit parent's mask + next's corridor
                if (use_corridor_bitmask) {
                    uint64_t mask = corridor_mask[curr->id];
                    if (cell_to_corridor && (*cell_to_corridor)[next] >= 0 &&
                        (*cell_to_corridor)[next] < 64)
                        mask |= 1ULL << (*cell_to_corridor)[next];
                    corridor_mask[next] = mask;
                }
                open.push(next_node);
            } else {
                s_node* existing = mem.get_node(next);

                if (!existing->is_closed()) {
                    if (re(temp_node, *existing)) {
                        existing->g = cost;
                        existing->parent = curr;
                        existing->depth = depth;
                        existing->tie_breaker = tie_breaker;
                        // Update corridor bitmask on path change
                        if (use_corridor_bitmask) {
                            uint64_t mask = corridor_mask[curr->id];
                            if (cell_to_corridor && (*cell_to_corridor)[next] >= 0 &&
                                (*cell_to_corridor)[next] < 64)
                                mask |= 1ULL << (*cell_to_corridor)[next];
                            corridor_mask[next] = mask;
                        }
                        existing->set_all_flow(op_flow, all_vertex_flow);
                        open.decrease_key(existing);
                    }
                } else {
                    if (re(temp_node, *existing)) {
                        std::cout << "error in custom_astar: re-expansion" << std::endl;
                        assert(false);
                        exit(1);
                    }
                }
            }
        }
    }

    if (goal_node == nullptr) {
        std::cout << "error in custom_astar: no path found " << start << "," << goal << std::endl;
        assert(false);
        exit(1);
    }

    traj.resize(goal_node->depth + 1);
    s_node* curr = goal_node;
    for (int i = goal_node->depth; i >= 0; i--) {
        traj[i] = curr->id;
        curr = curr->parent;
    }

    return *goal_node;
}

} // namespace CustomPlanner
