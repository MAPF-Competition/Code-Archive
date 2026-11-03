#include <cassert>
#include <iostream>
#include <vector>

#include "Executor.h"
#include "combined_track_executor.h"

namespace {

class NonOwningExecutor : public Executor
{
public:
    explicit NonOwningExecutor(SharedEnvironment* env) : Executor(env) {}
    ~NonOwningExecutor() override { env = nullptr; }
};

} // namespace

int main()
{
    SharedEnvironment env;
    env.num_of_agents = 2;
    env.rows = 2;
    env.cols = 2;
    env.map = {0, 0, 0, 0};
    env.system_states = {
        State(0, 0, 0, 1),
        State(3, 0, 2, 1),
    };
    env.staged_actions.resize(env.num_of_agents);

    NonOwningExecutor executor(&env);
    executor.tpg.resize(env.map.size());
    executor.previous_locations.assign(env.num_of_agents, -1);

    std::vector<ExecutionCommand> commands;

    CombinedTrackExecutor::next_command(executor, 100, commands);
    assert(commands.size() == static_cast<std::size_t>(env.num_of_agents));
    assert(commands[0] == ExecutionCommand::STOP);
    assert(commands[1] == ExecutionCommand::STOP);

    env.staged_actions[0].push_back(Action::FW);
    CombinedTrackExecutor::next_command(executor, 100, commands);
    assert(commands[0] == ExecutionCommand::GO);
    assert(commands[1] == ExecutionCommand::STOP);

    env.staged_actions[0].clear();
    env.map = {0, 1, 0, 0};
    env.staged_actions[0].push_back(Action::FW);
    CombinedTrackExecutor::next_command(executor, 100, commands);
    assert(commands[0] == ExecutionCommand::STOP);
    assert(env.staged_actions[0].empty());

    std::cout << "combined_executor_idle_regression_test passed" << std::endl;
    return 0;
}
