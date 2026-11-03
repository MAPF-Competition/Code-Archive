#pragma once

#include <environment/action_model.hpp>
#include <environment/environment.hpp>
#include <planner/tfog_pibt/path_distance.hpp>
#include <planner/tfog_pibt/types.hpp>

#include <random>


namespace straple {

namespace tfog_pibt {

struct PibtContext {
    const Environment *env = nullptr;
    const AdjacencyList *adjacency = nullptr;
    std::vector<PathDistanceTable> *path_dists = nullptr;
    std::vector<int> *tasks = nullptr;
    std::vector<State> *prev_states = nullptr;
    std::vector<State> *next_states = nullptr;
    std::vector<int> *prev_decision = nullptr;
    std::vector<int> *decision = nullptr;
    std::vector<bool> *occupied = nullptr;
    std::mt19937 *rng = nullptr;
};

// Глубина рекурсии Causal PIBT в худшем случае = длина swap-цепи. Ставим
// явный потолок: любой патологический сценарий деградирует в WAIT вместо
// stack overflow. Реальные цепочки даже на 10k агентов обычно <50.
constexpr int kPibtMaxRecursionDepth = 4096;

[[nodiscard]] int compute_guide_heuristic(PibtContext &ctx, int agent, int location);

bool run_causal_pibt(PibtContext &ctx, int agent_id, int higher_id, int depth = 0);

[[nodiscard]] ActionType derive_action(const State &previous, int next_location, int cols);

bool propagate_forward_check(int agent_id, std::vector<bool> &checked,
                             std::vector<CommittedMove> &committed,
                             std::vector<ActionType> &actions,
                             const std::vector<int> &prev_decision);

}// namespace tfog_pibt

}// namespace straple
