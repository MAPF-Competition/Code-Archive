#pragma once

#include "ActionModel.h"
#include "Plan.h"
#include "SharedEnv.h"

#include <memory>

class Executor;
class ExecutorBackend;

namespace optsvr {

// Facade for the map-specific executor portfolio preserved under IDEA/Ex.
// One runtime mode owns one backend selected from the evaluation map.
class MultiMapExecutor {
public:
    MultiMapExecutor();
    ~MultiMapExecutor();

    MultiMapExecutor(const MultiMapExecutor&) = delete;
    MultiMapExecutor& operator=(const MultiMapExecutor&) = delete;

    void initialize(Executor* exec, int preprocess_time_limit);
    bool is_initialized() const { return backend_ != nullptr; }

    vector<State> process_new_plan(
        int sync_time_limit,
        Plan& plan,
        vector<vector<Action>>& staged_actions);
    void next_command(
        int exec_time_limit,
        std::vector<ExecutionCommand>& agent_command);

private:
    Executor* exec_ = nullptr;
    std::unique_ptr<ExecutorBackend> backend_;
};

} // namespace optsvr
