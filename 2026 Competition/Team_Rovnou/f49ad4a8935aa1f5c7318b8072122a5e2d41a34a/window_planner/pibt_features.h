#pragma once
// Phase 2c: PIBT preference features for successor comparator.
// All features are non-negative. Bonuses add to score, costs subtract.

#include <vector>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <unordered_set>

struct PIBTPreferenceWeights {
    float productive_fwd = 3.0f;
    float hindrance_cost = 5.0f;
    float opposite_entry = 8.0f;
    float evacuation = 6.0f;
};

struct PIBTPreferenceContext {
    PIBTPreferenceWeights weights;

    // Hotspot corridors: corridor_id → majority direction (0 or 1)
    std::unordered_map<int, int> hotspot_majority;

    // Precomputed: for each agent, the cell of their best successor (lowest base_h)
    // Used for hindrance computation at root level only.
    std::vector<int> best_candidate_cell;  // [agent_id] → cell (-1 if unknown)

    // Pointer to the priority vector (owned by planner, not copied)
    const std::vector<double>* priorities = nullptr;

    // Execution-aware context (system_states based, read-only)
    const void* exec_ctx = nullptr;  // ExecutionAwareContext* (forward decl avoidance)

    bool active = false;  // false = all features disabled, pure base_h
};

// Compute productive_fwd for a candidate.
// Returns bonus (>=0) if FW toward goal.
inline float compute_productive_fwd(
    int candidate_loc, int current_loc, int goal_loc, int cols,
    bool is_forward_move, float weight
) {
    if (!is_forward_move || weight <= 0.0f) return 0.0f;
    int cur_dist = std::abs(current_loc / cols - goal_loc / cols)
                 + std::abs(current_loc % cols - goal_loc % cols);
    int cand_dist = std::abs(candidate_loc / cols - goal_loc / cols)
                  + std::abs(candidate_loc % cols - goal_loc % cols);
    return (cand_dist < cur_dist) ? weight : 0.0f;
}

// Compute hindrance_cost for a candidate cell at ROOT level only.
// Returns cost (>=0) if choosing this cell blocks a higher-priority neighbor.
inline float compute_hindrance(
    int candidate_cell, int agent_id, int cols, int map_size,
    const std::vector<int>& prev_decision,  // cell → agent at that cell
    const std::vector<double>& priorities,
    const std::vector<int>& best_candidate_cell,
    float weight
) {
    if (weight <= 0.0f) return 0.0f;

    float cost = 0.0f;
    int nbs[4] = {candidate_cell + 1, candidate_cell + cols,
                  candidate_cell - 1, candidate_cell - cols};

    for (int nb : nbs) {
        if (nb < 0 || nb >= map_size) continue;
        int neighbor_agent = prev_decision[nb];
        if (neighbor_agent < 0) continue;
        if (neighbor_agent == agent_id) continue;

        // Only penalize if neighbor has higher priority
        if (priorities[neighbor_agent] <= priorities[agent_id]) continue;

        // Check if neighbor's best candidate is this cell
        if (neighbor_agent < static_cast<int>(best_candidate_cell.size()) &&
            best_candidate_cell[neighbor_agent] == candidate_cell) {
            cost += weight;
        }
    }
    return cost;
}

// Compute opposite_entry cost for entering a hotspot corridor against majority.
// Returns cost (>=0).
inline float compute_opposite_entry(
    int corridor_id, int entry_direction,
    const PIBTPreferenceContext& ctx
) {
    if (corridor_id < 0) return 0.0f;
    auto it = ctx.hotspot_majority.find(corridor_id);
    if (it == ctx.hotspot_majority.end()) return 0.0f;
    if (entry_direction == it->second) return 0.0f;  // same as majority → no cost
    return ctx.weights.opposite_entry;
}

// Compute evacuation bonus for contra-body agent moving toward hub.
// Returns bonus (>=0).
inline float compute_evacuation(
    int candidate_loc, int current_loc, int nearest_hub, int cols,
    bool is_on_hotspot_body, bool is_contra_direction,
    float weight
) {
    if (!is_on_hotspot_body || !is_contra_direction || weight <= 0.0f) return 0.0f;
    if (nearest_hub < 0) return 0.0f;

    int cur_dist = std::abs(current_loc / cols - nearest_hub / cols)
                 + std::abs(current_loc % cols - nearest_hub % cols);
    int cand_dist = std::abs(candidate_loc / cols - nearest_hub / cols)
                  + std::abs(candidate_loc % cols - nearest_hub % cols);
    return (cand_dist < cur_dist) ? weight : 0.0f;
}

// Compute full composite score for a successor candidate.
inline float compute_composite_score(
    int base_h,
    float productive_fwd,
    float hindrance_cost,
    float opposite_entry_cost,
    float evacuation_bonus
) {
    return static_cast<float>(-base_h)
           + productive_fwd
           - hindrance_cost
           - opposite_entry_cost
           + evacuation_bonus;
}
