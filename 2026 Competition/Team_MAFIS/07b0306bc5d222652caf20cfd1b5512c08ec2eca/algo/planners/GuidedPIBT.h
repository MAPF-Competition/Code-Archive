#pragma once
#include "IPlannerStrategy.h"
#include "common/GuidanceGraph.h"
#include "TrajLNS.h"
#include "pibt.h"
#include "flow.h"
#include "search.h"
#include "planner.h"
#include <random>

namespace DP = DefaultPlanner;

// Guided PIBT Planner (P4) — NOVEL
// Creates its own TrajLNS with guidance-biased initial flow values.
// Uses the same PIBT+flow pipeline as the default planner, but the
// guidance bias causes A* to avoid counter-flow paths in warehouse aisles.
// This eliminates head-on conflicts — the #1 throughput killer at scale.

class GuidedPIBT : public IPlannerStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    void plan(SharedEnvironment* env, int time_limit, Plan& plan) override;
    const GuidanceGraph& get_guidance() const { return guidance; }

private:
    GuidanceGraph guidance;

    // Our own TrajLNS with guidance flow
    DP::TrajLNS* lns = nullptr;

    // PIBT state (mirrors default planner's static state)
    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<double> p;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> p_copy;
    std::vector<bool> occupied;
    std::vector<DP::DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    std::mt19937 mt1;
    bool initialized = false;
};
