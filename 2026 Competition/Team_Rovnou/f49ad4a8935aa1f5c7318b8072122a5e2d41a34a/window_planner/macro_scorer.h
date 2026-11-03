#pragma once
// Phase 2d: Completion-Aware Macro Scorer.
// Evaluates action sequences (FW, CR+FW, CCR+FW, FW+FW) by
// progress_per_tick, not per-step. Hotspot corridor agents only.

#include <vector>
#include <cmath>
#include <algorithm>

// Action in the macro model
enum class MacroAct { FW, CR, CCR, W };

struct MacroCandidate {
    MacroAct first_action;      // what to commit this step
    int ticks_to_complete;      // total ticks for the macro sequence
    int end_location;           // location after full sequence completes
    int end_orientation;        // orientation after full sequence
    int rotation_count;         // number of rotation actions in sequence
    float score;                // computed by scorer
};

struct MacroScorerWeights {
    float progress_per_tick = 10.0f;   // best: Exp 6 original
    float rotation_penalty = 2.0f;     // best: Exp 6 original
    float blocking_penalty = 3.0f;
};

// Generate macro candidates for an agent.
// orientation: 0=E, 1=S, 2=W, 3=N
// Returns candidates sorted by score (best first).
inline std::vector<MacroCandidate> generate_macro_candidates(
    int location, int orientation, int goal, int cols, int map_size,
    const std::vector<int>& map,  // 0=free, 1=wall
    const MacroScorerWeights& weights
) {
    int moves[4] = {1, cols, -1, -cols};

    auto manhattan = [&](int loc) {
        return std::abs(loc / cols - goal / cols) + std::abs(loc % cols - goal % cols);
    };

    auto is_valid = [&](int loc) {
        return loc >= 0 && loc < map_size && map[loc] == 0;
    };

    int cur_dist = manhattan(location);
    std::vector<MacroCandidate> candidates;

    // 1. FW (single action, 10 ticks)
    {
        int end_loc = location + moves[orientation];
        if (is_valid(end_loc)) {
            float progress = static_cast<float>(cur_dist - manhattan(end_loc));
            float score = weights.progress_per_tick * (progress / 10.0f);
            candidates.push_back({MacroAct::FW, 10, end_loc, orientation, 0, score});
        }
    }

    // 2. CR+FW (rotate clockwise then forward, 20 ticks)
    {
        int new_orient = (orientation + 1) % 4;
        int end_loc = location + moves[new_orient];
        if (is_valid(end_loc)) {
            float progress = static_cast<float>(cur_dist - manhattan(end_loc));
            float score = weights.progress_per_tick * (progress / 20.0f)
                        - weights.rotation_penalty;
            candidates.push_back({MacroAct::CR, 20, end_loc, new_orient, 1, score});
        }
    }

    // 3. CCR+FW (rotate counter-clockwise then forward, 20 ticks)
    {
        int new_orient = (orientation + 3) % 4;
        int end_loc = location + moves[new_orient];
        if (is_valid(end_loc)) {
            float progress = static_cast<float>(cur_dist - manhattan(end_loc));
            float score = weights.progress_per_tick * (progress / 20.0f)
                        - weights.rotation_penalty;
            candidates.push_back({MacroAct::CCR, 20, end_loc, new_orient, 1, score});
        }
    }

    // 4. FW+FW (forward twice, 20 ticks, same direction)
    {
        int mid_loc = location + moves[orientation];
        int end_loc = mid_loc + moves[orientation];
        if (is_valid(mid_loc) && is_valid(end_loc)) {
            float progress = static_cast<float>(cur_dist - manhattan(end_loc));
            float score = weights.progress_per_tick * (progress / 20.0f);
            candidates.push_back({MacroAct::FW, 20, end_loc, orientation, 0, score});
        }
    }

    // 5. W (wait, 10 ticks, no progress — always available as fallback)
    {
        candidates.push_back({MacroAct::W, 10, location, orientation, 0, 0.0f});
    }

    // Sort by score descending
    std::sort(candidates.begin(), candidates.end(),
        [](const MacroCandidate& a, const MacroCandidate& b) {
            return a.score > b.score;
        });

    return candidates;
}

// macro_to_pibt_heuristic removed — offset is computed inline in forked_pibt.cpp
// with scale factor 5.0 (not 10.0) for moderate influence on sorting.
