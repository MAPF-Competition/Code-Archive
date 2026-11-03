#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"

enum ProcessPlanType {APPEND_ONE, APPEND_ALL, APPEND_WINDOW};

class Executor
{
public:

    SharedEnvironment* env;
    Executor(SharedEnvironment* env): env(env){};
    Executor(){env = new SharedEnvironment();};
    virtual ~Executor(){delete env;};   
    
    // initialisation before processing any plan
    virtual void initialize(int preprocess_time_limit);
    // return the predicted states after processing the new plan, and staged actions for each agent
    virtual vector<State> process_new_plan(int sync_time_limit, Plan & plan, vector<vector<Action>> & staged_actions);
    // return the next execution command for each agent based on the current state and staged actions
    virtual void next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command);

    struct TPGEntry {
        int agent_id;
        int timestep; // expected timestep when agent occupies this location
    };
    vector<list<TPGEntry>> tpg; //dependency graph for location visiting orders with time ranges
    //vector<list<int>> temp_tpg; //temporary dependency graph for current timestep, used for mcp
    vector<int> previous_locations; //record the previous locations of agents for tpg update
    vector<State> predicted_states;

    ProcessPlanType process_plan_type = APPEND_WINDOW; //the default process plan type is to append windoed actions to staged actions, window = min_planner_communication_time/simulator_time_limit, which means we will only execute the part of the plan that can be executed within the communication time limit.
    int window_size;

    // Dynamic window adaptation state
    int base_window_size;
    int min_window_size;
    int max_window_size;
    int stats_window;           // number of ticks to accumulate stats before adjusting
    int stats_counter;          // current tick counter within stats window
    int recent_pop_count;       // successful TPG pops (agents moved)
    int recent_block_count;     // agents blocked due to TPG order conflict
    int recent_stop_count;      // agents stopped due to no staged actions
    float block_rate_threshold_high;  // above this, shrink window
    float block_rate_threshold_low;   // below this, grow window

    // Local consistency repair parameters (variant 1.1: single-step lookahead)
    // FW: 0 repairs allowed (immediate truncate on conflict)
    // CR/CCR: 1 repair allowed (insert 1 W, truncate if still conflicting)

    void update_window_size();  // adjust window_size based on recent stats
    void reset_stats();         // reset counters for new stats window

    bool mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command);

    // Priority-based preemption (variant 1.2)
    vector<float> agent_priorities; // current priority score for each agent
    vector<int> agent_goals; // goal location for each agent
    vector<int> initial_plan_lengths; // to track completion progress
    vector<int> consecutive_stops; // to prevent starvation

    // Congestion-aware window adjustment (variant 1.1)
    std::vector<int> agent_window_limits; // per-agent adaptive window limits
    float congestion_weight = 0.5f; // Weight for congestion impact on window (0-1)
    int max_congestion_lookahead = 10; // Max steps to look ahead for congestion check

    float compute_priority(int agent_id);
    void update_priorities();
    int calculate_path_congestion(int agent_id, const vector<State>& curr_states, 
                                  const vector<vector<Action>>& plan, int max_lookahead) const;

};
