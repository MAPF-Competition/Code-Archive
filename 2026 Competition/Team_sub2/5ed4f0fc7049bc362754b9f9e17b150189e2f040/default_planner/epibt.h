// Enhanced PIBT (EPIBT) — multi-action-operation variant of PIBT.
//
// Reference:
//   Yukhnevich, E. & Andreychuk, A. "Enhancing PIBT via Multi-Action Operations."
//   AAAI-26, pp. 29865-29873.
//
// This implementation plugs into the start-kit's existing TrajLNS + heuristics
// infrastructure (traffic-flow guide paths from Chen et al. 2024). It replaces
// the single-step causalPIBT call in default_planner/planner.cpp with a
// multi-step operation-sampling routine, then derives per-tick actions from
// the chosen multi-action operations.
//
// Three enhancements over plain causalPIBT:
//   1. Multi-action operations (length 3) — each agent picks a sequence of
//      up to 3 actions in one decision, expanding reachable space from 2 to 11
//      cells (Table 1 of the paper).
//   2. Limited revisiting (L=10) — agents may re-pick their operation if a
//      collision is found later. Caps run-time blow-up on dense maps.
//   3. Operation inheritance — at each planning episode, each agent's initial
//      operation is the previous episode's operation shifted left by one
//      action with W appended. Avoids "cold start" cost-of-resolving every
//      conflict from scratch.

#ifndef EPIBT_HPP
#define EPIBT_HPP

#include <array>
#include <cstdint>
#include <vector>

#include "Types.h"
#include "TrajLNS.h"

namespace DefaultPlanner {

// Compile-time tunables -------------------------------------------------------

// Operation length. 3 is the paper's recommended sweet spot for both
// throughput and runtime. 4-5 give diminishing returns and risk timeouts.
static constexpr int EPIBT_OP_LEN = 3;

// Maximum number of times each agent may be revisited within a single
// planning episode. The paper recommends 10; unlimited revisiting causes
// runtime to hit the time budget on dense maps.
static constexpr int EPIBT_REVISIT_LIMIT = 50;

// Weight applied to the heuristic component of an operation's score.
// Operations are sorted by (h_value * EPIBT_ALPHA + tiebreak), so a large
// alpha guarantees h dominates and the tiebreak only matters within ties.
static constexpr int EPIBT_ALPHA = 1000;

// Tiebreak preferences. Lower is better. Forward < rotate < wait.
static constexpr int EPIBT_TIEBREAK_FW = 0;
static constexpr int EPIBT_TIEBREAK_ROT = 1;
static constexpr int EPIBT_TIEBREAK_WAIT = 2;

// Per-agent operation buffer. Action::NA marks an unused slot.
struct EpibtOp {
    std::array<Action, EPIBT_OP_LEN> acts;
    int len;     // active length (1..EPIBT_OP_LEN)

    EpibtOp() : len(0) { acts.fill(Action::NA); }
};

// Public API -----------------------------------------------------------------

// Initialise EPIBT internal state. Called once after the start-kit's main
// initialize() so we can size buffers against env->num_of_agents.
void epibt_initialize(SharedEnvironment* env);

// Inherit operations from the previous planning episode.
// Each agent's last-known operation is shifted left by one action (the first
// action having been executed) and a W is appended at the end.
// Should be called at the start of every episode BEFORE epibt_plan_step.
void epibt_inherit_operations();

// Run one EPIBT step. Sets one_step_actions[i] = first action of agent i's
// chosen operation, applied to the multi-step rollout in planner.cpp.
// `local_priority` mirrors what run_multistep_pibt_once expects: agents are
// sorted by descending local_priority.
void epibt_step(SharedEnvironment* env,
                std::vector<State>& prev_states,
                std::vector<State>& next_states,
                std::vector<int>& prev_decision,
                std::vector<int>& decision,
                std::vector<bool>& occupied,
                TrajLNS& lns,
                std::vector<double>& local_priority,
                std::vector<Action>& one_step_actions);

// Telemetry — useful for tuning and debugging.
struct EpibtStats {
    std::uint64_t agents_planned = 0;
    std::uint64_t revisits = 0;
    std::uint64_t cold_starts = 0;       // agents with no inherited op
    std::uint64_t collisions_resolved = 0;
};

EpibtStats epibt_last_stats();

}  // namespace DefaultPlanner

#endif  // EPIBT_HPP
