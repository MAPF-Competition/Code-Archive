#pragma once
// Pre-PIBT Hotspot Seed Planner.
// Converts neighborhood solver output into seeded decisions
// that are injected BEFORE PIBT runs. Seeded agents are skipped
// by PIBT — their cells are pre-claimed in decision[].

#include "neighborhood_solver.h"
#include <vector>
#include <unordered_set>
#include <functional>

struct SeedDecision {
    int agent_id;
    int next_location;
};

struct SeedPlannerResult {
    int agents_seeded = 0;
    int agents_skipped = 0;
    int crossing_progress = 0;
    int unresolved = 0;
};

// Generate seeds from solver output.
// Mid-action agents are skipped. Double-claims are rejected.
inline SeedPlannerResult generate_seeds(
    const std::vector<NSExecState>& agents,
    const std::vector<NSAct>& solver_output,
    const std::vector<NSAct>& pibt_baseline,
    int cols,
    const std::function<bool(int)>& is_valid,
    std::vector<SeedDecision>& seeds_out
) {
    SeedPlannerResult result;
    seeds_out.clear();
    std::unordered_set<int> claimed;

    for (int i = 0; i < static_cast<int>(agents.size()); i++) {
        const auto& ag = agents[i];
        NSAct act = solver_output[i];

        if (ag.counter > 0) { result.agents_skipped++; continue; }

        auto pred = ns_predict(ag, act, cols);
        int target = (act == NSAct::FW) ? pred.location : ag.location;

        if (act == NSAct::FW && !is_valid(target)) { result.agents_skipped++; continue; }
        if (claimed.count(target)) { result.agents_skipped++; continue; }

        seeds_out.push_back({ag.agent_id, target});
        claimed.insert(target);
        result.agents_seeded++;

        if (act == NSAct::FW) {
            auto manh = [&](int loc) {
                return std::abs(ag.goal / cols - loc / cols) + std::abs(ag.goal % cols - loc % cols);
            };
            result.crossing_progress += manh(ag.location) - manh(target);
        }
    }
    return result;
}

// Apply seeds to PIBT state vectors. Returns set of seeded agent IDs.
inline std::unordered_set<int> apply_seeds(
    const std::vector<SeedDecision>& seeds,
    std::vector<int>& next_states_location,
    std::vector<int>& decision,
    std::vector<bool>& occupied
) {
    std::unordered_set<int> seeded;
    for (const auto& s : seeds) {
        next_states_location[s.agent_id] = s.next_location;
        decision[s.next_location] = s.agent_id;
        seeded.insert(s.agent_id);
    }
    return seeded;
}
