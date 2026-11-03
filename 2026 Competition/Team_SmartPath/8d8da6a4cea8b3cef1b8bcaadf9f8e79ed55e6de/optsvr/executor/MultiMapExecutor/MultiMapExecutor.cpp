#include "MultiMapExecutor.h"

#include "Executor.h"
#include "ExecutorBackend.h"

#include <stdexcept>

namespace optsvr {

MultiMapExecutor::MultiMapExecutor() = default;
MultiMapExecutor::~MultiMapExecutor() = default;

void MultiMapExecutor::initialize(
    Executor* exec,
    int preprocess_time_limit)
{
    if (exec == nullptr || exec->env == nullptr) {
        throw std::invalid_argument(
            "MultiMapExecutor requires an Executor with an environment");
    }

    exec_ = exec;
    backend_ = select_executor_backend(exec_->env);
    backend_->initialize(preprocess_time_limit);
}

vector<State> MultiMapExecutor::process_new_plan(
    int sync_time_limit,
    Plan& plan,
    vector<vector<Action>>& staged_actions)
{
    if (!backend_) {
        throw std::logic_error(
            "MultiMapExecutor::initialize must be called before process_new_plan");
    }
    return backend_->process_new_plan(
        sync_time_limit, plan, staged_actions);
}

void MultiMapExecutor::next_command(
    int exec_time_limit,
    std::vector<ExecutionCommand>& agent_command)
{
    if (!backend_) {
        throw std::logic_error(
            "MultiMapExecutor::initialize must be called before next_command");
    }
    backend_->next_command(exec_time_limit, agent_command);
}

} // namespace optsvr
