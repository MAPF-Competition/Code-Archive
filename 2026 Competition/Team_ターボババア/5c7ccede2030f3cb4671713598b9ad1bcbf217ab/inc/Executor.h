#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"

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

    std::unordered_map<int, std::list<int>> tpg; //dependency graph for location visiting orders
    std::unordered_map<int, std::list<int>> temp_tpg; //temporary dependency graph rebuilt while processing a new plan

    vector<int> previous_locations; //previous locations of agents, for tpg advancement each tick
    vector<State> predicted_states;

    // staging window in plan steps: min_planner_communication_time/(action_time*max_counter)+1
    int window_size;
    bool first_execution = true;

    bool mcp(int agent_id, std::vector<ExecutionCommand> & agent_command);

    // --- delay observation & residual-duration estimation (M1) ---
    // inDelay onset tick per agent (-1 when not delayed); completed durations
    // are accumulated as samples for the empirical residual estimator.
    vector<int> delay_onset;
    vector<int> delay_samples;
    void observe_delays();               // called once per tick from next_command
    int rhat(int elapsed) const;         // E[remaining delay | elapsed], in ticks

    // --- lazy BTPG-style overtaking (M3) ---
    // when a delayed agent blocks a follower at a cell, the follower may be
    // hoisted ahead in that cell's visit order if their remaining window
    // paths are disjoint (a sufficient no-deadlock condition).
    void try_overtakes(std::vector<ExecutionCommand>& agent_command);
    void remaining_targets(int agent, int skip_front, std::vector<int>& out) const;

    // --- adaptive staging horizon (M2) ---
    // observed tick gap between consecutive plan arrivals; when the planner
    // runs late (large maps) the horizon grows so agents keep a deeper staged
    // backlog instead of stalling on an empty queue.
    double ewma_gap_ticks = 0.0;
    int last_plan_tick = -1;

    // delay-freeze gating by LOCAL reroutability instead of map family:
    // truncating a delayed robot's plan only helps when other robots can
    // actually route around it (server: maze +9~19% vs fulfill -16.4%).
    // rmap[c]=1 iff cell c lies on a cycle of the free-cell graph (has >=2
    // non-bridge incident edges, Tarjan bridge detection in initialize);
    // 1-wide corridors and their junctions get 0. Freeze applies only when
    // the majority of the agent's next committed cells are reroutable.
    // EXEC_FREEZE: 0=never freeze, 1=always freeze, unset=R-gated.
    std::vector<uint8_t> rmap;
    int freeze_mode = 2; // 0=off, 1=on, 2=R-gated
    void build_rmap();
    bool reroutable_ahead(int agent) const;

};
