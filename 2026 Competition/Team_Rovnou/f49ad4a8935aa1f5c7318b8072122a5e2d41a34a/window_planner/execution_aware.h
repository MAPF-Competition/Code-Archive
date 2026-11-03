#pragma once
// Execution-Aware Penalty Layer.
// Reads system_states (real runtime state) to compute penalties for
// macro scorer. Does NOT modify any planner state — read-only.

#include <vector>
#include <algorithm>
#include <cmath>

struct ExecAwareWeights {
    float mid_action_penalty = 3.0f;    // per remaining tick of blocking agent
    float delay_penalty = 5.0f;         // agent is in random delay
    float staged_queue_penalty = 1.0f;  // per staged action ahead in queue
};

// Per-cell execution friction, precomputed once per planning cycle.
struct CellFriction {
    int occupant_agent = -1;       // agent at this cell (system_states)
    int remaining_ticks = 0;       // ticks until occupant completes current action
    bool in_delay = false;         // occupant is in random delay
    int staged_depth = 0;          // number of staged actions for occupant
};

class ExecutionAwareContext {
public:
    std::vector<CellFriction> cell_friction;  // [cell] → friction
    ExecAwareWeights weights;
    bool active = false;

    // Build from system_states. Called once per planning cycle.
    // system_locs: real location per agent
    // counter_counts: counter.count per agent (0=stationary)
    // max_counter: ticks per action (typically 10)
    // in_delay: delay.inDelay per agent
    // staged_depths: staged_actions.size() per agent
    void build(
        int map_size,
        int num_agents,
        const std::vector<int>& system_locs,
        const std::vector<int>& counter_counts,
        int max_counter,
        const std::vector<bool>& in_delay,
        const std::vector<int>& staged_depths
    ) {
        cell_friction.assign(map_size, CellFriction{});
        for (int a = 0; a < num_agents; a++) {
            int loc = system_locs[a];
            if (loc < 0 || loc >= map_size) continue;

            int remaining = (counter_counts[a] > 0)
                ? (max_counter - counter_counts[a]) : 0;

            auto& cf = cell_friction[loc];
            cf.occupant_agent = a;
            cf.remaining_ticks = remaining;
            cf.in_delay = in_delay[a];
            cf.staged_depth = staged_depths[a];
        }
        active = true;
    }

    // Compute blocking penalty for a candidate cell.
    // Returns penalty (>=0, higher = worse).
    float blocking_penalty(int candidate_cell, int agent_id) const {
        if (!active) return 0.0f;
        if (candidate_cell < 0 || candidate_cell >= static_cast<int>(cell_friction.size()))
            return 0.0f;

        const auto& cf = cell_friction[candidate_cell];
        if (cf.occupant_agent < 0 || cf.occupant_agent == agent_id)
            return 0.0f;  // empty cell or own cell

        float penalty = 0.0f;

        // Mid-action: occupant won't move for remaining_ticks
        if (cf.remaining_ticks > 0) {
            penalty += weights.mid_action_penalty
                     * static_cast<float>(cf.remaining_ticks);
        }

        // In delay: occupant is stuck for unpredictable duration
        if (cf.in_delay) {
            penalty += weights.delay_penalty;
        }

        // Staged queue: occupant has planned actions, less likely to yield
        if (cf.staged_depth > 0) {
            penalty += weights.staged_queue_penalty
                     * static_cast<float>(cf.staged_depth);
        }

        return penalty;
    }
};
