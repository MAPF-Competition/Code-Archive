#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"
#include <fstream>

// Set to 1 to enable per-tick data logging for RL training
#ifndef EXECUTOR_LOG_DATA
#define EXECUTOR_LOG_DATA 0
#endif

// Set to 1 to enable RL policy inference (requires LibTorch)
#ifndef EXECUTOR_USE_RL
#define EXECUTOR_USE_RL 0
#endif

#if EXECUTOR_USE_RL
#include "TorchWrapper.h"
#endif

enum ProcessPlanType {APPEND_ONE, APPEND_ALL, APPEND_WINDOW};

class Executor
{
public:

    SharedEnvironment* env;
    Executor(SharedEnvironment* env): env(env){};
    Executor(){env = new SharedEnvironment();};
    virtual ~Executor();

    // initialisation before processing any plan
    virtual void initialize(int preprocess_time_limit);
    // return the predicted states after processing the new plan, and staged actions for each agent
    virtual vector<State> process_new_plan(int sync_time_limit, Plan & plan, vector<vector<Action>> & staged_actions);
    // return the next execution command for each agent based on the current state and staged actions
    virtual void next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command);

    vector<list<int>> tpg; //dependency graph for location visiting orders
    vector<int> previous_locations; //record the previous locations of agents for tpg update
    vector<State> predicted_states;

    ProcessPlanType process_plan_type = APPEND_WINDOW;
    int window_size;

    bool mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command);

    // Delay-aware helpers
    int get_tpg_queue_length(int location);
    int get_target_location(int agent_id);
    int get_heuristic_to_goal(int agent_id);
    int compute_divergence(int agent_id);
    void resync_diverged_agents();

    // Divergence threshold: resync predicted state if Manhattan distance exceeds this
    static const int DIVERGENCE_THRESHOLD = 3;

#if EXECUTOR_USE_RL
    TorchModel* rl_model = nullptr;
    bool rl_model_loaded = false;
    float rl_norm_cols = 56.0f;
    float rl_norm_rows = 32.0f;
    void rl_next_command(std::vector<ExecutionCommand> & agent_command);
#endif

#if EXECUTOR_LOG_DATA
    std::ofstream log_file;
    void log_tick_data(const std::vector<ExecutionCommand>& agent_command);
#endif
};
