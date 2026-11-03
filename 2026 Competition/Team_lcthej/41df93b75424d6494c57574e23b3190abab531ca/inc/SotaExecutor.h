#pragma once

#include "Plan.h"
#include "SharedEnv.h"
#include "SotaContext.h"

#include <vector>

namespace sota {

struct ExecutorRunSummary {
    int agents = 0;
    int go_commands = 0;
    int stop_commands = 0;
    int delayed_forced_stops = 0;
    int mid_action_go = 0;
    int mid_action_stop = 0;
    int stale_plan_trims = 0;
    int corridor_token_waits = 0;
    int max_queue_length = 0;
    bool hit_time_guard = false;
};

class SotaExecutor {
public:
    bool initialize(int preprocess_time_limit, SharedEnvironment* env) noexcept;
    bool process_new_plan(int sync_time_limit,
                          Plan& plan,
                          std::vector<std::vector<Action>>& staged_actions,
                          std::vector<State>& predicted_states,
                          SharedEnvironment* env) noexcept;
    bool next_command(int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command,
                      SharedEnvironment* env) noexcept;
    void observe_processed_plan(const std::vector<State>& predicted_states, SharedEnvironment* env) noexcept;
    void observe_commands(const std::vector<ExecutionCommand>& agent_command, SharedEnvironment* env) noexcept;
    ExecutorRunSummary last_run_summary(SharedEnvironment* env) const noexcept;
};

} // namespace sota
