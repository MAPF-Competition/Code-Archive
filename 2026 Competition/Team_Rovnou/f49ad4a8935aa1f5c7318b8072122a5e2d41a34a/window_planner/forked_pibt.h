#pragma once
// Forked PIBT: drop-in replacement for causalPIBT with corridor admission hooks.
// When serving schedule and admission controller are null, behaves identically
// to the original causalPIBT.

#include <vector>
#include "States.h"
#include "TrajLNS.h"
#include "Types.h"

// Forward declarations for corridor control (optional dependencies)
struct AdmissionController;

#include "serving_schedule.h"

struct PIBTPreferenceContext;  // forward declaration (defined in pibt_features.h)

namespace WindowPlanner {

// Forked causalPIBT with optional serving window + admission control + preference features.
bool forkedPIBT(
    int curr_id, int higher_id,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    DefaultPlanner::TrajLNS& lns,
    // Optional corridor control (nullptr = disabled)
    const ServingSchedule* g_serving = nullptr,
    AdmissionController* g_admission = nullptr,
    // Optional preference features (nullptr = pure base_h sort)
    const PIBTPreferenceContext* g_pref = nullptr
);

// Forked getAction: identical to DefaultPlanner::getAction.
Action forkedGetAction(State& prev, State& next);
Action forkedGetAction(State& prev, int next_loc, SharedEnvironment* env);

// Forked moveCheck: identical to DefaultPlanner::moveCheck.
bool forkedMoveCheck(
    int id,
    std::vector<bool>& checked,
    std::vector<DefaultPlanner::DCR>& decided,
    std::vector<Action>& actions,
    std::vector<int>& prev_decision
);

} // namespace WindowPlanner
