// Session 26: WHCA* — Windowed Hierarchical Cooperative A*.
//
// Major architectural alternative to the kit's PIBT-based pipeline.
// For each tick:
//   1. Sort agents by priority.
//   2. For each agent in priority order, run A* over the (cell, time)
//      space-time graph, up to a window W cells of progress toward goal.
//   3. Higher-priority agents' planned paths are marked in a global
//      reservation table; lower-priority agents avoid those (cell, time)
//      conflicts.
//   4. Emit the first step of each agent's plan as its action.
//
// Compared to PIBT:
//   - Real W-step lookahead per agent (vs PIBT's 1 step).
//   - Proactive corridor-avoidance instead of reactive waiting.
//   - O(N * W * |neighbors|) cost — scales to 10K agents at W=10-15.
//   - Composes with our heuristic improvements (ALT, regions, lanes).
//
// V1 ignores orientation: plan cells only, let getAction() compute
// the rotation/FW sequence. Same simplification PIBT uses.

#ifndef WHCA_H
#define WHCA_H

#include "Types.h"
#include "TrajLNS.h"
#include "SharedEnv.h"
#include <vector>

namespace DefaultPlanner {
namespace whca {

// Window size in cells: agents plan W ticks ahead.
static constexpr int WHCA_WINDOW = 10;

void initialize(SharedEnvironment* env);

// Same I/O contract as lacam_true::step / causalPIBT runners.
void step(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int time_budget_ms
);

}  // namespace whca
}  // namespace DefaultPlanner

#endif  // WHCA_H
