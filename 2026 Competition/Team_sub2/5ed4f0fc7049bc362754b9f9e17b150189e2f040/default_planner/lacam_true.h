// True LaCAM* (work in progress). See lacam_true.cpp for the full plan.
//
// This is the fresh rewrite of LaCAM that addresses the fundamental
// limitation of `lacam.cpp`: orientation-blindness. Sessions 1-3 of the
// project hit a wall because configurations were vector<int> locations, so
// rotations weren't real transitions in the search. Multi-tick plans
// diverged from reality as soon as any agent had to rotate.
//
// In this module:
//   - Configurations are vector<State{loc, ori}>. Every transition is a
//     real one-tick action: FW (when facing right), CR, CCR, or W.
//   - PIBT enumerates 4 candidate successors per agent and respects
//     orientation in heuristic scoring and conflict checks.
//   - LaCAM high-level: DFS over joint configs with proper LowLevel
//     constraint trees (session 2 brings that; session 1 is single-step).
//   - Anytime LaCAM* improvement (session 3+).
//
// Phase plan:
//   1 (this session): orientation-aware PIBT + depth-1 LaCAM, validate
//     correctness via depth-1 parity with baseline PIBT.
//   2: proper LowLevel constraint tree (per-agent action enumeration).
//   3: anytime LaCAM* — keep improving after first solution.
//   4: lifelong integration (episode-mode replay, K tuning, dispatch).
//   5: polish (memory, hash, pruning).
//
// The existing lacam.{h,cpp} is left intact as a reference and ablation
// baseline. This module lives in a separate namespace to keep symbols
// distinct.

#ifndef LACAM_TRUE_H
#define LACAM_TRUE_H

#include <cstdint>
#include <vector>

#include "Types.h"
#include "TrajLNS.h"

namespace DefaultPlanner {
namespace lacam_true {

// Per-agent packed state used inside the search. Distinct from the kit's
// State struct (which carries timestep, counter, delay, etc. that the
// search doesn't need).
struct LState {
    int loc;
    std::uint8_t ori;  // 0=E, 1=S, 2=W, 3=N
    bool operator==(const LState& o) const noexcept {
        return loc == o.loc && ori == o.ori;
    }
};

using Configuration = std::vector<LState>;

// Compile-time tunables — session 4. Tunable for Phase 5 polish.
// Runtime-tunable (session 28). Defaults match the prior constexpr
// values. Override via env vars LT_MAX_DEPTH / LT_MAX_NODES at startup.
extern int LT_MAX_DEPTH;
extern int LT_MAX_NODES;

// Initialise the module's working buffers.
void initialize(SharedEnvironment* env);

// Reset the episode-mode cache. Called by planner.cpp's plan() at the
// start of each outer planning episode so step() knows to re-search
// rather than replay stale cache.
void reset_episode_cache();

// Single planning step entry point. Same I/O contract as lacam_step /
// holo_step / epibt_step / causalPIBT-based runners — populates next_states
// and one_step_actions, leaves decision[] clean.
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

// LNS2 hook (session 37). Re-run PIBT on a subset of agents while
// treating all OTHER agents' next-tick locations as fixed reservations.
// This is the constraint-aware repair primitive: subset agents can
// recursively displace each other via priority inheritance but cannot
// touch any cell reserved by a non-subset agent.
//
// Inputs:
//   fixed_targets[i] — next-tick location of agent i for non-subset
//                      agents. For subset agents, set to -1 (the search
//                      decides their location).
//   subset_agents    — list of agent IDs to relax/replan.
//
// Outputs:
//   out_new_locations[i] — chosen next-tick location for every agent.
//                          For non-subset agents this equals
//                          fixed_targets[i] (or current loc if the
//                          pre-commit conflicted and was dropped).
//
// Returns true if at least one subset agent's new location differs from
// its current physical location (i.e. real movement was found).
bool subset_pibt_repair(
    SharedEnvironment* env,
    const std::vector<State>& prev_states,
    const std::vector<int>& fixed_targets,
    const std::vector<int>& subset_agents,
    TrajLNS& lns,
    const std::vector<double>& local_priority,
    std::vector<int>& out_new_locations
);

}  // namespace lacam_true
}  // namespace DefaultPlanner

#endif  // LACAM_TRUE_H
