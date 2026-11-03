#pragma once

#include "ActionModel.h"
#include "SharedEnv.h"

#include <chrono>
#include <cstdint>
#include <random>
#include <vector>

namespace optsvr {

// Fixed-action-horizon adaptation of LaCAM3's configuration generator.
// It deliberately omits guide paths, Scatter/SUO, refiners, and full-goal
// LaCAM* search; every search depth corresponds to one returned action.
class LacamPIBTPlanner {
public:
    void initialize(int preprocess_time_limit, SharedEnvironment* env);
    void plan(int time_limit, std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env, int num_steps);

private:
    struct SearchNode {
        std::vector<State> states;
        std::vector<double> priorities;
        std::vector<std::vector<Action>> steps;
        double score = 0.0;
        std::uint64_t hash = 0;
    };

    struct CandidateAction {
        Action action = Action::W;
        State next;
        double score = 0.0;
        std::uint32_t tie = 0;
    };

    struct AssignmentChange {
        int agent = -1;
        int next_location = -1;
        State previous_state;
    };

    SharedEnvironment* env_ = nullptr;
    bool initialized_ = false;
    bool game_map_ = false;

    int candidate_count_ = 3;
    int beam_width_ = 3;
    int max_expansions_ = 24;
    int deadline_reserve_ms_ = 30;
    std::uint64_t plan_calls_ = 0;
    double wait_penalty_ = 1.0;
    double turn_penalty_ = 0.25;
    double priority_noise_ = 0.05;

    std::vector<int> goals_;
    std::vector<unsigned char> has_real_goal_;
    std::vector<int> order_;

    // Reused one-candidate PIBT workspace.
    std::vector<State> work_states_;
    std::vector<Action> work_actions_;
    std::vector<unsigned char> work_decided_;
    std::vector<int> occupied_now_;
    std::vector<int> occupied_next_;
    std::vector<int> touched_now_;
    std::vector<int> touched_next_;
    std::vector<AssignmentChange> assignment_log_;
    std::mt19937 rng_{0};

    int heuristic(int agent, int location) const;
    int orientation_to(int from, int to) const;
    int turn_distance(int from, int to) const;
    bool move_allowed(int from, int to) const;
    State apply_action(const State& state, Action action) const;
    double evaluate_node(const SearchNode& node) const;
    std::uint64_t hash_states(const std::vector<State>& states) const;

    void clear_workspace();
    void rollback_assignments(std::size_t marker);
    std::vector<CandidateAction> make_candidates(int agent);
    bool assign_agent(int agent,
                      std::chrono::steady_clock::time_point deadline);
    bool generate_successor(const SearchNode& parent, int trial,
                            SearchNode& child,
                            std::chrono::steady_clock::time_point deadline);
    void update_priorities(const SearchNode& parent, SearchNode& child) const;

    static int env_int(const char* name, int fallback, int min_value);
    static double env_double(const char* name, double fallback,
                             double min_value);
};

} // namespace optsvr
