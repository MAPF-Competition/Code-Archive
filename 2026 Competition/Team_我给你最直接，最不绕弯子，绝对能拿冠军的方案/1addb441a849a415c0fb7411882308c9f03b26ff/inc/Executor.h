#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"
#include <unordered_map>
#include <list>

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

    std::unordered_map<int, std::list<int>> tpg;
    std::unordered_map<int, std::list<int>> temp_tpg;

    vector<int> previous_locations;
    vector<State> predicted_states;

    int window_size;
    bool first_execution = true;

private:
    bool mcp(int agent_id, std::vector<ExecutionCommand> & agent_command);

    // 新增：为每个格点维护时间槽位容量
    // 每个格点在每个时间步最多允许多少个agent进入
    int cell_capacity;
    // 记录每个格点在未来时间步内已安排的agent数量
    // 键：location，值：vector<int>，长度为window_size，记录每个时间步的agent数量
    std::unordered_map<int, std::vector<int>> cell_time_slot_usage;
    // 重新计算容量限制下的行动安排
    void adjust_staged_actions_for_capacity(std::vector<std::vector<Action>>& staged_actions,
                                            const std::vector<State>& start_states,
                                            int num_agents, int rows, int cols);
};
