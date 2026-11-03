// Holographic PIBT — many-worlds randomized rollouts as the inner planner.
//
// Idea: each LaCAM/EPIBT call commits to ONE PIBT trajectory. Instead, run N
// independent PIBT variants with randomized priority orderings and pick the
// joint move with the lowest aggregate cost. This is Stage 1: a serial CPU
// reference implementation that validates the *idea* before paying CUDA
// engineering cost. Stage 2/3 ports the inner loop to CUDA so we can do
// thousands of rollouts per tick.
//
// Why this works (the hypothesis): PIBT's quality is dominated by the
// priority ordering. A single ordering picks one corner of the joint-move
// space; many orderings sample it. Even modest sampling (N=32) should find
// joint moves the deterministic ordering misses, especially on congested
// maps where the "right" priority order depends on instantaneous geometry.
//
// Stage-1 success criterion: at modest N (≤32), beat baseline PIBT on at
// least one map without regressing others. If that fails, the idea is wrong
// and we don't move to CUDA.

#ifndef HOLO_H
#define HOLO_H

#include <vector>

#include "Types.h"
#include "TrajLNS.h"

namespace DefaultPlanner {

// Compile-time tunables.
static constexpr int HOLO_DEFAULT_ROLLOUTS = 32;

void holo_initialize(SharedEnvironment* env);

// Single planning step: run up to `num_rollouts` PIBT variants (or until
// `time_budget_ms` elapses), pick the lowest-score one, emit actions.
// Same I/O contract as causalPIBT / epibt_step / lacam_step.
void holo_step(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int num_rollouts,
    int time_budget_ms
);

struct HoloStats {
    std::uint64_t rollouts_run = 0;
    std::uint64_t baseline_won = 0;     // rollout 0 (deterministic) was best
    std::uint64_t perturbation_won = 0; // a perturbed rollout beat the baseline
    double last_best_score = 0.0;
    double last_baseline_score = 0.0;
};
HoloStats holo_last_stats();

}  // namespace DefaultPlanner

#endif  // HOLO_H
