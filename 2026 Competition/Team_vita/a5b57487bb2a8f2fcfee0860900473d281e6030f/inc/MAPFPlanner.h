#pragma once
#include <ctime>
#include <random>
#include <tuple>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"
#include "TrajLNS.h"


class MAPFPlanner
{
private:

    std::string path_planning_method = "build_row_column_highway";

    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<double> priorities;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> initial_priorities;
    std::vector<bool> occupied;
    std::vector<DefaultPlanner::DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    DefaultPlanner::TrajLNS trajLNS;
    std::mt19937 mt1;
    std::vector<std::vector<int>> grid;
    std::vector<std::vector<int>> extra_weights;

    static std::tuple<int, int, int> find_longest_zeros(const std::vector<int>& vec);
    void initialize_extra_weights();
    void build_row_column_highway();
    State rollout_next_state_for_my_plan(const State& state, Action action) const;
    void initialize_dummy_goals_if_needed_for_my_plan();
    void setup_multistep_episode_state_for_my_plan(TimePoint flow_end_time,
                                                   std::vector<double>& local_priority);
    void update_guide_paths_once_for_my_plan(TimePoint flow_end_time);
    void refresh_multistep_step_state_for_my_plan(std::vector<double>& local_priority);
    void run_multistep_pibt_once_for_my_plan(std::vector<double>& local_priority,
                                             std::vector<Action>& one_step_actions);
    void append_actions_and_rollout_states_for_my_plan(std::vector<std::vector<Action>>& actions,
                                                       const std::vector<Action>& one_step_actions);

public:
    SharedEnvironment* env;

	MAPFPlanner(SharedEnvironment* env): env(env){};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner(){delete env;};


    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, Plan & plan);
    void my_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);

};
