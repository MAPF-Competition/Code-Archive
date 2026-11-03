#pragma once
// Phase 3: Hotspot-Local Joint Completion Solver.
// Evaluates 4-8 agents near a hotspot corridor JOINTLY,
// then outputs preferred_successor per agent for forkedPIBT.

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>

struct JointCandidate {
    int agent_id;
    int location;       // candidate cell (FW target, or current for CR/CCR/W)
    int end_location;   // cell after full macro completion
    bool is_forward;    // true if this is a FW move
    bool is_crossing;   // true if moves through corridor in majority direction
    bool clears_body;   // true if contra-body agent vacates body
    bool is_rotation;   // true if CR/CCR
};

struct JointSolverWeights {
    float w_crossing = 10.0f;     // per agent crossing in majority direction
    float w_clear = 8.0f;         // per contra-body agent vacating
    float w_rotation = -2.0f;     // per rotation action (negative = penalty)
    float w_wait = -1.0f;         // per waiting agent (negative = penalty)
};

struct JointSolverResult {
    std::unordered_map<int, int> preferred;  // agent_id → preferred successor location
    float best_score = 0.0f;
    int agents_evaluated = 0;
};

// Solve joint assignment for a hotspot corridor neighborhood.
//
// agents: agent_id, location, orientation, goal
// corridor_body: set of body cells
// majority_dir: 0 (a→b) or 1 (b→a)
// hub_a, hub_b: hub cells
// cols: map columns
// map: walkability
// map_size: total cells
inline JointSolverResult solve_joint(
    const std::vector<std::tuple<int,int,int,int>>& agents,  // (id, loc, orient, goal)
    const std::unordered_set<int>& corridor_body,
    int majority_dir,
    int hub_a, int hub_b,
    int cols, const std::vector<int>& map, int map_size,
    const JointSolverWeights& weights = JointSolverWeights{}
) {
    JointSolverResult result;
    int na = static_cast<int>(agents.size());
    result.agents_evaluated = na;
    if (na == 0) return result;

    int moves[4] = {1, cols, -1, -cols};

    auto is_valid = [&](int loc) {
        return loc >= 0 && loc < map_size && map[loc] == 0;
    };

    auto manhattan = [&](int from, int to) {
        return std::abs(from / cols - to / cols) + std::abs(from % cols - to % cols);
    };

    // For each agent, generate candidates
    struct AgentInfo {
        int id, loc, orient, goal;
        bool on_body;
        bool is_contra;  // on body going against majority
        std::vector<JointCandidate> candidates;
    };

    std::vector<AgentInfo> infos;
    for (const auto& [id, loc, orient, goal] : agents) {
        AgentInfo ai;
        ai.id = id; ai.loc = loc; ai.orient = orient; ai.goal = goal;
        ai.on_body = corridor_body.count(loc) > 0;

        // Determine direction: goal closer to hub_a or hub_b?
        int d_a = (hub_a >= 0) ? manhattan(goal, hub_a) : 9999;
        int d_b = (hub_b >= 0) ? manhattan(goal, hub_b) : 9999;
        int agent_dir = (d_b < d_a) ? 0 : 1;  // heading toward hub_b = dir 0
        ai.is_contra = ai.on_body && (agent_dir != majority_dir);

        // Generate 4 candidates: FW + 3 non-FW (stay for CR/CCR/W)
        // FW
        int fw_loc = loc + moves[orient];
        if (is_valid(fw_loc)) {
            bool crossing = ai.on_body && (agent_dir == majority_dir);
            bool clears = ai.is_contra;  // FW away from body = clearing
            ai.candidates.push_back({id, fw_loc, fw_loc, true, crossing, clears, false});
        }
        // CR (stay at current cell, will rotate)
        {
            int new_orient = (orient + 1) % 4;
            int cr_fw_loc = loc + moves[new_orient];
            bool cr_crossing = false;
            if (is_valid(cr_fw_loc) && ai.on_body) {
                // After CR+FW, would this be a crossing?
                int d_a2 = (hub_a >= 0) ? manhattan(cr_fw_loc, hub_a) : 9999;
                int d_b2 = (hub_b >= 0) ? manhattan(cr_fw_loc, hub_b) : 9999;
                // If moving closer to the majority-side hub, it's a potential crossing direction
            }
            ai.candidates.push_back({id, loc, cr_fw_loc, false, false, false, true});
        }
        // CCR
        {
            int new_orient = (orient + 3) % 4;
            int ccr_fw_loc = loc + moves[new_orient];
            ai.candidates.push_back({id, loc, ccr_fw_loc, false, false, false, true});
        }
        // W
        ai.candidates.push_back({id, loc, loc, false, false, false, false});

        infos.push_back(ai);
    }

    // Greedy sequential assignment (priority order).
    // Sort by: on_body first, then by distance to goal (shorter = higher priority)
    std::sort(infos.begin(), infos.end(), [&](const AgentInfo& a, const AgentInfo& b) {
        // Body agents first (they matter most for corridor throughput)
        if (a.on_body != b.on_body) return a.on_body > b.on_body;
        // Then by manhattan to goal (shorter = process first)
        return manhattan(a.loc, a.goal) < manhattan(b.loc, b.goal);
    });

    std::unordered_set<int> claimed_cells;
    float total_score = 0.0f;

    for (auto& ai : infos) {
        JointCandidate* best = nullptr;
        float best_score = -9999.0f;

        for (auto& cand : ai.candidates) {
            // Cell conflict check: FW candidates claim a new cell
            int claim_cell = cand.is_forward ? cand.location : -1;
            if (claim_cell >= 0 && claimed_cells.count(claim_cell)) continue;

            // Score this candidate
            float score = 0.0f;
            if (cand.is_crossing) score += weights.w_crossing;
            if (cand.clears_body) score += weights.w_clear;
            if (cand.is_rotation) score += weights.w_rotation;
            if (!cand.is_forward && !cand.is_rotation) score += weights.w_wait;

            // Manhattan progress bonus (mild, secondary to joint objectives)
            float progress = static_cast<float>(
                manhattan(ai.loc, ai.goal) - manhattan(cand.end_location, ai.goal));
            score += progress * 0.5f;

            if (score > best_score) {
                best_score = score;
                best = &cand;
            }
        }

        if (best) {
            // Claim cell if FW
            if (best->is_forward) {
                claimed_cells.insert(best->location);
            }
            // Record preference: the cell PIBT should try first
            result.preferred[ai.id] = best->location;
            total_score += best_score;
        }
    }

    result.best_score = total_score;
    return result;
}
