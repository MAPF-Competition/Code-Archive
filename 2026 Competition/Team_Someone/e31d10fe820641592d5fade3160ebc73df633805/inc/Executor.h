#pragma once
#include "ActionModel.h"
#include "ExecutorHelpers.h"
#include "Plan.h"
#include "SharedEnv.h"

#include <list>
#include <vector>

enum ProcessPlanType {APPEND_ONE, APPEND_ALL, APPEND_WINDOW};

class Executor
{
public:
    SharedEnvironment* env;
    Executor(SharedEnvironment* env): env(env){};
    Executor(){env = new SharedEnvironment();};
    virtual ~Executor(){delete env;};

    virtual void initialize(int preprocess_time_limit);
    virtual vector<State> process_new_plan(int sync_time_limit, Plan & plan, vector<vector<Action>> & staged_actions);
    virtual void next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command);

    vector<list<int>> tpg;
    vector<int> previous_locations;
    vector<State> predicted_states;
    vector<int> wait_age;
    vector<int> cell_degree;
    vector<int> location_owner;

    ProcessPlanType process_plan_type = APPEND_WINDOW;
    int window_size = 1;

    executor_helpers::StrategyMode strategy_mode = executor_helpers::StrategyMode::ConvoyTurns;
    bool preserve_waits = false;

    bool mcp(int agent_id, std::vector<int> & visit_state, std::vector<ExecutionCommand> & agent_command);
    bool can_follow_in_convoy(int agent_id, int blocking_agent_id) const;
    bool should_request_go(int agent_id, std::vector<int> & visit_state, std::vector<ExecutionCommand> & agent_command);
    void sync_tpg_with_system_state();
    int find_first_visitor(int location) const;
    int find_second_visitor(int location) const;
    int next_location_if_forward(int location, int orientation) const;
    int get_cell_degree(int location) const;
    int queue_size(int location) const;
    int current_goal_location(int agent_id) const;
    long long priority_score(int agent_id) const;
    std::vector<int> build_decision_order() const;
    bool should_hold_bottleneck_entry(int agent_id) const;
    bool can_enter_location_now(int agent_id, int location) const;
    void refresh_location_owner();
};
