#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"
#include <fstream>
#include <sstream>

struct PerAgentDebug {
    int go_cmds = 0;
    int stop_empty = 0;      // STOP: no staged actions available (waiting for plan)
    int stop_tpg = 0;        // STOP: blocked by TPG dependency (another agent ahead)
    int stop_delay = 0;      // STOP: agent currently in delay state
    int stop_other = 0;      // STOP: other/unclassified reason
    int max_queue_len = 0;   // peak staged action queue depth
    int total_fw_cmd = 0;    // total forward actions commanded
    int total_rot_cmd = 0;   // total rotate actions commanded
    int longest_stop_streak = 0;    // longest consecutive STOP sequence
    int cur_stop_streak = 0;        // current stop streak tracker
    int empty_ticks = 0;     // ticks where staged_actions was empty

    void record_go(bool is_fw) {
        go_cmds++;
        if (is_fw) total_fw_cmd++;
        else total_rot_cmd++;
        cur_stop_streak = 0;
    }

    void record_stop(int reason, int queue_len) {
        // reason: 0=empty, 1=tpg, 2=delay, 3=other
        switch (reason) {
            case 0: stop_empty++; break;
            case 1: stop_tpg++; break;
            case 2: stop_delay++; break;
            default: stop_other++; break;
        }
        cur_stop_streak++;
        if (cur_stop_streak > longest_stop_streak)
            longest_stop_streak = cur_stop_streak;
        if (queue_len == 0) empty_ticks++;
        if (queue_len > max_queue_len) max_queue_len = queue_len;
    }
};

class Executor
{
public:

    SharedEnvironment* env;
    Executor(SharedEnvironment* env): env(env){ debug_enabled_flag = true; };
    Executor(){env = new SharedEnvironment(); debug_enabled_flag = true; };
    virtual ~Executor();

    // initialisation before processing any plan
    virtual void initialize(int preprocess_time_limit);
    // return the predicted states after processing the new plan, and staged actions for each agent
    virtual vector<State> process_new_plan(int sync_time_limit, Plan & plan, vector<vector<Action>> & staged_actions);
    // return the next execution command for each agent based on the current state and staged actions
    virtual void next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command);

    std::unordered_map<int, std::list<int>> tpg; //dependency graph for location visiting orders
    std::unordered_map<int, std::list<int>> temp_tpg; //temporary dependency graph for current timestep, used for process new plan

    vector<int> previous_locations; //record the previous locations of agents for tpg update
    vector<State> predicted_states;

    // the default process plan type is to keep a windoed actions to staged actions, window = min_planner_communication_time/simulator_time_limit, which means we will only execute the part of the plan that can be executed within the communication time limit.
    int window_size;
    bool first_execution = true;

    bool mcp(int agent_id, std::vector<ExecutionCommand> & agent_command);

    // Debug infrastructure
    std::vector<PerAgentDebug> debug_stats;
    std::unordered_map<int, int> location_stop_hotspots; // location -> STOP count due to TPG
    int debug_tick_count = 0;

    void enable_debug() { debug_stats.clear(); location_stop_hotspots.clear(); debug_tick_count = 0; }
    void dump_debug_stats() const;
    bool debug_enabled_flag = false;

};
