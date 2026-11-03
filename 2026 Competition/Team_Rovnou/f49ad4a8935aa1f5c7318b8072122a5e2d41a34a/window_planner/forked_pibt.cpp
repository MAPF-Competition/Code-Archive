// Forked PIBT implementation.
// This is a direct fork of default_planner/pibt.cpp with corridor admission hooks.
// When g_serving and g_admission are nullptr, behavior is identical to causalPIBT.

#include "forked_pibt.h"
#include "pibt_features.h"
#include "macro_scorer.h"
#include "execution_aware.h"
#include "joint_solver.h"
#include "corridor_admission.h"
#include "pibt.h"      // for get_gp_h, PIBT_C
#include "utils.h"     // for getNeighborLocs, validateMove
#include "heuristics.h" // for get_heuristic, get_dist_2_path
#include "CorridorRegistry.h"

#include <algorithm>
#include <cassert>
#include <unordered_map>

// Global joint preferences (set before PIBT loop, cleared after)
std::unordered_map<int, int> g_joint_preferred;  // agent_id → preferred location
#include <iostream>

namespace WindowPlanner {

bool forkedPIBT(
    int curr_id, int higher_id,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    DefaultPlanner::TrajLNS& lns,
    const ServingSchedule* g_serving,
    AdmissionController* g_admission,
    const PIBTPreferenceContext* g_pref
) {
    assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
    int prev_orientation = prev_states[curr_id].orientation;
    int next_arr[4] = {
        prev_loc + 1,
        prev_loc + lns.env->cols,
        prev_loc - 1,
        prev_loc - lns.env->cols
    };
    int orien_next_v = next_arr[prev_orientation];

    assert(prev_loc >= 0 && prev_loc < static_cast<int>(lns.env->map.size()));

    int target = lns.tasks.at(curr_id);

    if (higher_id == -1) {
        occupied[prev_loc] = true;
    }

    // Generate successors
    std::vector<int> neighbors;
    std::vector<DefaultPlanner::PIBT_C> successors;
    DefaultPlanner::getNeighborLocs(&(lns.neighbors), neighbors, prev_loc);

    // Check if this agent should use macro scoring (hotspot + root level)
    bool use_macro = false;
    if (g_pref && g_pref->active && higher_id == -1) {
        int agent_cor = (!g_corridor_registry.cell_to_corridor.empty())
            ? g_corridor_registry.cell_to_corridor[prev_loc] : -1;
        // Also check hub neighbors
        if (agent_cor < 0) {
            for (int nb : neighbors) {
                int nc = g_corridor_registry.cell_to_corridor[nb];
                if (nc >= 0 && g_pref->hotspot_majority.count(nc)) {
                    use_macro = true; break;
                }
            }
        } else if (g_pref->hotspot_majority.count(agent_cor)) {
            use_macro = true;
        }
    }

    if (use_macro) {
        // Macro-aware successor generation for hotspot agents.
        //
        // KEY FIX: CR+FW macro is represented by setting successor location
        // to the FW-after-rotation cell. getAction() detects orientation mismatch
        // and returns CR/CCR. This is PIBT's native mechanism — no external injection.
        //
        // Standard PIBT successors: each neighbor cell (FW in facing dir) + wait.
        // Macro adds: cells reachable after rotation+FW (not in neighbor list).
        //
        // Example: agent facing E at cell 15.
        //   Standard neighbors: 16(E), 25(S), 14(W), 5(N), 15(wait)
        //   Macro adds: none new (all neighbors are already in the list)
        //   But macro RESCORES: cell 25 (S) gets CR+FW score instead of pure FW score
        //   because getAction(facing_E, target_S) returns CR, then next step FW to 25.
        //
        // So macro scoring doesn't add new locations — it changes how existing
        // neighbor locations are scored when they require rotation to reach.

        int goal = lns.tasks.at(curr_id);
        int cols = lns.env->cols;
        int map_size = static_cast<int>(lns.env->map.size());
        MacroScorerWeights mw;
        int moves[4] = {1, cols, -1, -cols};

        auto macros = generate_macro_candidates(prev_loc, prev_orientation, goal,
                                                 cols, map_size, lns.env->map, mw);

        // Map: end_location → best macro score for reaching that location.
        // For FW: end_loc = prev_loc + moves[orientation] (1 step, 10 ticks)
        // For CR+FW: end_loc = prev_loc + moves[(orient+1)%4] (2 steps, 20 ticks)
        // For CCR+FW: end_loc = prev_loc + moves[(orient+3)%4] (2 steps, 20 ticks)
        // For FW+FW: end_loc = prev_loc + 2*moves[orientation] (2 steps, 20 ticks)
        // For W: end_loc = prev_loc (1 step, 10 ticks)
        std::unordered_map<int, float> end_loc_score;
        for (const auto& mc : macros) {
            int eloc = mc.end_location;
            if (!end_loc_score.count(eloc) || mc.score > end_loc_score[eloc]) {
                end_loc_score[eloc] = mc.score;
            }
        }

        // Build successors: for each neighbor, use macro score if available.
        // Neighbor cells that require rotation (not in facing direction) will
        // naturally get CR+FW or CCR+FW macro scores. getAction() will return
        // CR/CCR because the target cell is not in the facing direction.
        for (auto& neighbor : neighbors) {
            assert(DefaultPlanner::validateMove(prev_loc, neighbor, lns.env));
            int base_h = DefaultPlanner::get_gp_h(lns, curr_id, neighbor);

            // Macro score offset only (no blocking penalty in heuristic)
            auto it = end_loc_score.find(neighbor);
            if (it != end_loc_score.end()) {
                int offset = static_cast<int>(-it->second * 5.0f);
                successors.emplace_back(neighbor, std::max(0, base_h + offset), -1, rand());
            } else {
                successors.emplace_back(neighbor, base_h, -1, rand());
            }
        }

        // Wait successor
        int base_wait_h = DefaultPlanner::get_gp_h(lns, curr_id, prev_loc);
        auto wit = end_loc_score.find(prev_loc);
        if (wit != end_loc_score.end()) {
            int offset = static_cast<int>(-wit->second * 5.0f);
            successors.emplace_back(prev_loc, std::max(0, base_wait_h + offset), -1, rand());
        } else {
            successors.emplace_back(prev_loc, base_wait_h, -1, rand());
        }
    } else {
        // Standard successor generation (identical to causalPIBT)
        for (auto& neighbor : neighbors) {
            assert(DefaultPlanner::validateMove(prev_loc, neighbor, lns.env));
            int min_heuristic = DefaultPlanner::get_gp_h(lns, curr_id, neighbor);
            successors.emplace_back(neighbor, min_heuristic, -1, rand());
        }
        int wait_heuristic = DefaultPlanner::get_gp_h(lns, curr_id, prev_loc);
        successors.emplace_back(prev_loc, wait_heuristic, -1, rand());
    }

    // Sort successors by heuristic (lower = better).
    // Original PIBT sort: heuristic ASC, forward tie-break, random.
    // ETA-aware tie-break removed (Exp 9: -20 tasks regression).
    std::sort(successors.begin(), successors.end(),
        [&](DefaultPlanner::PIBT_C& a, DefaultPlanner::PIBT_C& b) {
            if (a.heuristic == b.heuristic) {
                if (a.location == orien_next_v && b.location != orien_next_v)
                    return true;
                if (a.location != orien_next_v && b.location == orien_next_v)
                    return false;
                return a.tie_breaker < b.tie_breaker;
            }
            return a.heuristic < b.heuristic;
        });

    // Joint solver: promote preferred successor to front (root level only)
    if (higher_id == -1 && !g_joint_preferred.empty()) {
        auto jit = g_joint_preferred.find(curr_id);
        if (jit != g_joint_preferred.end()) {
            int pref_loc = jit->second;
            for (int j = 1; j < static_cast<int>(successors.size()); j++) {
                if (successors[j].location == pref_loc) {
                    std::swap(successors[0], successors[j]);
                    break;
                }
            }
        }
    }

    // Successor evaluation loop (with corridor admission hooks)
    for (auto& next : successors) {
        if (occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
            continue;
        assert(DefaultPlanner::validateMove(prev_loc, next.location, lns.env));

        if (next.location == -1)
            continue;
        if (decision[next.location] != -1)
            continue;
        if (higher_id != -1 && prev_decision[next.location] == higher_id)
            continue;

        // === NEW: serving window + token check ===
        // Serving and admission are independently optional.
        bool token_granted = false;
        int granted_cor_id = -1;
        {
            int cor_id = (g_serving || g_admission)
                ? g_corridor_registry.check_entering(prev_loc, next.location) : -1;
            if (cor_id >= 0) {
                int dir = g_corridor_registry.entry_direction(prev_loc, next.location);
                // Serving check (direction control)
                if (g_serving && !g_serving->admits(curr_id, cor_id, dir))
                    continue;
                // Admission check (capacity control)
                if (g_admission) {
                    if (!g_admission->request_entry(curr_id, cor_id, dir))
                        continue;
                    token_granted = true;
                    granted_cor_id = cor_id;
                }
            }
        }
        // === END NEW ===

        next_states.at(curr_id) = State(next.location, -1, -1);
        decision.at(next.location) = curr_id;

        if (prev_decision.at(next.location) != -1 &&
            next_states.at(prev_decision.at(next.location)).location == -1) {
            int lower_id = prev_decision.at(next.location);
            if (!forkedPIBT(lower_id, curr_id, prev_states, next_states,
                            prev_decision, decision, occupied, lns,
                            g_serving, g_admission)) {
                // === NEW: rollback token on backtrack ===
                if (token_granted) {
                    g_admission->rollback_entry(curr_id, granted_cor_id);
                }
                // === END ROLLBACK ===
                continue;
            }
        }

        return true;
    }

    // All successors failed → wait in place
    next_states.at(curr_id) = State(prev_loc, -1, -1);
    decision.at(prev_loc) = curr_id;

#ifndef NDEBUG
    std::cout << "false: " << next_states[curr_id].location << ","
              << next_states[curr_id].orientation << std::endl;
#endif

    return false;
}

Action forkedGetAction(State& prev, State& next) {
    if (prev.location == next.location && prev.orientation == next.orientation)
        return Action::W;
    if (prev.location != next.location && prev.orientation == next.orientation)
        return Action::FW;
    if (next.orientation == (prev.orientation + 1) % 4)
        return Action::CR;
    if (next.orientation == (prev.orientation + 3) % 4)
        return Action::CCR;
    assert(false);
    return Action::W;
}

Action forkedGetAction(State& prev, int next_loc, SharedEnvironment* env) {
    if (prev.location == next_loc)
        return Action::W;
    int diff = next_loc - prev.location;
    int orientation = 0;
    if (diff == 1) orientation = 0;
    if (diff == -1) orientation = 2;
    if (diff == env->cols) orientation = 1;
    if (diff == -env->cols) orientation = 3;
    if (orientation == prev.orientation)
        return Action::FW;
    if (orientation == (prev.orientation + 1) % 4)
        return Action::CR;
    if (orientation == (prev.orientation + 3) % 4)
        return Action::CCR;
    if (orientation == (prev.orientation + 2) % 4)
        return Action::CR;
    assert(false);
    return Action::W;
}

bool forkedMoveCheck(
    int id,
    std::vector<bool>& checked,
    std::vector<DefaultPlanner::DCR>& decided,
    std::vector<Action>& actions,
    std::vector<int>& prev_decision
) {
    if (checked.at(id) && actions.at(id) == Action::FW)
        return true;
    checked.at(id) = true;

    if (actions.at(id) != Action::FW)
        return false;

    int target_loc = decided.at(id).loc;
    assert(target_loc != -1);

    int na = prev_decision[target_loc];
    if (na == -1)
        return true;

    if (forkedMoveCheck(na, checked, decided, actions, prev_decision))
        return true;
    actions.at(id) = Action::W;
    return false;
}

} // namespace WindowPlanner
