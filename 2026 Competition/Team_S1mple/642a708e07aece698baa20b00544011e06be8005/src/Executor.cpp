#include "Executor.h"

#include "combined_track_executor.h"

void Executor::initialize(int preprocess_time_limit)
{
    CombinedTrackExecutor::initialize(*this, preprocess_time_limit);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    return CombinedTrackExecutor::process_new_plan(*this, sync_time_limit, plan_struct, staged_actions);
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    CombinedTrackExecutor::next_command(*this, exec_time_limit, agent_command);
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    return CombinedTrackExecutor::mcp(*this, agent_id, curr_decision, agent_command);
}
