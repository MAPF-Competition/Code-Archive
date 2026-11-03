#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"

enum ProcessPlanType {APPEND_ONE, APPEND_ALL, APPEND_WINDOW};

// Competition build: disable heavy telemetry for performance
#ifndef ENABLE_DETAILED_TELEMETRY
#define ENABLE_DETAILED_TELEMETRY 0
#endif

// E4: Versioned TPG entry
struct TPGEntry {
    int agent_id;
    int epoch;
    bool is_anchor;
};

// E4 flag: when false, prune_stale_front is a no-op (E1 behavior)
static constexpr bool ENABLE_TPG_VERSIONING = false;  // E1 mode (best: 606)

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

    vector<list<TPGEntry>> tpg; // E4: versioned dependency graph
    int tpg_epoch = 0;          // incremented on each process_new_plan call

    // E4 prune stats
    long long prune_count = 0;

    // Helper: pop stale entries from front of a queue
    void prune_stale_front(std::list<TPGEntry>& q) {
        if (!ENABLE_TPG_VERSIONING) return;  // E1 mode: no pruning
        while (!q.empty() && !q.front().is_anchor && q.front().epoch < tpg_epoch) {
            q.pop_front();
            prune_count++;
        }
    }

    // Helper: get front agent after pruning stale
    int get_front_agent(std::list<TPGEntry>& q) {
        prune_stale_front(q);
        return q.empty() ? -1 : q.front().agent_id;
    }
    //vector<list<int>> temp_tpg; //temporary dependency graph for current timestep, used for mcp
    vector<int> previous_locations; //record the previous locations of agents for tpg update
    vector<State> predicted_states;

    ProcessPlanType process_plan_type = APPEND_WINDOW; //the default process plan type is to append windoed actions to staged actions, window = min_planner_communication_time/simulator_time_limit, which means we will only execute the part of the plan that can be executed within the communication time limit.
    int window_size;

    bool mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command);

    // Stage 2: rotate suspect ghost fronts to back of queue (feature-flagged)
    void rotate_suspect_fronts(long long current_tick);

    // Stage 1 metrics: track how long each TPG queue front has been unchanged
    // (front_agent_id, tick_when_became_front)
    vector<std::pair<int, int>> tpg_front_tracker;

};