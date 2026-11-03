#pragma once

#include "Executor.h"

#include <memory>

class ExecutorBackend
{
public:
    virtual ~ExecutorBackend() = default;

    virtual void initialize(int preprocess_time_limit) = 0;
    virtual vector<State> process_new_plan(
        int sync_time_limit,
        Plan& plan,
        vector<vector<Action>>& staged_actions) = 0;
    virtual void next_command(
        int exec_time_limit,
        std::vector<ExecutionCommand>& agent_command) = 0;
};

namespace executor_ca5119c
{
std::unique_ptr<ExecutorBackend> make_executor(SharedEnvironment* env);
}

namespace executor_f5da724
{
std::unique_ptr<ExecutorBackend> make_executor(SharedEnvironment* env);
}

namespace executor_e73dae1
{
std::unique_ptr<ExecutorBackend> make_executor(SharedEnvironment* env);
}

namespace executor_rand
{
std::unique_ptr<ExecutorBackend> make_executor(SharedEnvironment* env);
}

namespace executor_room_a
{
std::unique_ptr<ExecutorBackend> make_executor(SharedEnvironment* env);
}

namespace executor_room_b
{
std::unique_ptr<ExecutorBackend> make_executor(SharedEnvironment* env);
}

std::unique_ptr<ExecutorBackend> select_executor_backend(
    SharedEnvironment* env);
