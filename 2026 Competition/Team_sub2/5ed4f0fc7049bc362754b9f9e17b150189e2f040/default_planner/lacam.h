// LaCAM (Lazy Constraints Addition for MAPF) — single-step depth, foundation
// for depth-extended LaCAM* in a follow-up session.
//
// Reference:
//   Okumura, K. (2023). "LaCAM: search-based algorithm for quick multi-agent
//   pathfinding." Proceedings of the AAAI Conference on Artificial Intelligence
//   (Vol. 37, No. 10).
//
// Core idea: rather than committing to PIBT's first joint move, treat that
// move as the root of a search tree. Each node holds a joint configuration
// (where the agents are right now in the search) and a stack of constraint
// extensions that, when popped and applied via constraint-aware PIBT,
// generate sibling configurations. The search backtracks when a config
// has already been visited or yields no progress. Within the planner's
// per-step time budget, we keep popping the best discovered config.

#ifndef LACAM_H
#define LACAM_H

#include <array>
#include <cstdint>
#include <vector>

#include "Types.h"
#include "TrajLNS.h"

namespace DefaultPlanner {

// Compile-time tunables.
//
// Session 2 outcome: depth-K DFS search with sum-of-h cumulative cost did
// not beat plain PIBT at any depth (1, 2, 3) within the per-tick budget
// the rollout has available. The infrastructure (constraint-aware PIBT,
// node tree, explored-set, lazy alt generation) is sound; what doesn't
// work is using sum-of-h as the search objective, plus DFS exploration
// strategy that goes deep before wide. Session 3 needs:
//   - One LaCAM call per outer planning episode (not per inner tick) so
//     the full time budget can fund a single deeper search.
//   - A cost function aligned with task throughput, not heuristic distance.
//   - Beam-search or best-first exploration (focused on promising paths)
//     instead of DFS, which currently exhausts the budget on one branch.
static constexpr int LACAM_MAX_DEPTH = 2;

static constexpr int LACAM_MAX_NODES = 500;

// One-time initialisation. Sizes the explored-set storage.
void lacam_initialize(SharedEnvironment* env);

// Single LaCAM planning step. Same I/O contract as causalPIBT / epibt_step:
// reads prev_states, writes next_states, populates one_step_actions.
void lacam_step(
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

// Full-LaCAM episode search: ONE search per outer planning episode that
// produces a multi-tick joint plan. This is the architectural fix that
// gives depth-K search a real time budget (sums what was previously
// fragmented across per-tick lacam_step calls).
//
// Output joint_plan[depth][agent] = location of agent at that depth in the
// path. joint_plan[0] is the root config (current state). joint_plan[K]
// is the depth-K terminal config. Length is at most target_depth+1.
//
// Returns false on infeasibility (e.g., constraint conflicts at the root).
// The caller should fall back to per-tick PIBT in that case.
bool lacam_episode_search(
    SharedEnvironment* env,
    std::vector<State>& start_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    int target_depth,
    int max_nodes,
    int time_budget_ms,
    std::vector<std::vector<int>>& joint_plan
);

// Telemetry for tuning.
struct LacamStats {
    std::uint64_t nodes_expanded = 0;
    std::uint64_t configs_visited = 0;
    std::uint64_t constraint_pops = 0;
    std::uint64_t improved_baseline = 0;
};
LacamStats lacam_last_stats();

}  // namespace DefaultPlanner

#endif  // LACAM_H
