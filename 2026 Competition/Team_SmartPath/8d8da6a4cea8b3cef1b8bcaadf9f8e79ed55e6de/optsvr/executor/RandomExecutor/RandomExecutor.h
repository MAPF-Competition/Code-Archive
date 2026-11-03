// optsvr/executor/RandomExecutor/RandomExecutor.h
// 来源: IDEA/Executor_r_E.cpp
// Random 域专用执行器：DHFULL TPG + 更积极的临时穿越 + 非法动作恢复。
#pragma once

#include "Executor.h"

#include <list>
#include <unordered_map>
#include <vector>

namespace optsvr {

class RandomExecutor {
public:
    void initialize(Executor* exec);
    bool is_initialized() const { return exec_ != nullptr; }

    std::vector<State> process_new_plan(
        int sync_time_limit, Plan& plan_struct,
        std::vector<std::vector<Action>>& staged_actions);

    void next_command(int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command);

private:
    Executor* exec_ = nullptr;
    SharedEnvironment* env_ = nullptr;

    std::unordered_map<int, std::list<int>> tpg_;
    std::unordered_map<int, std::list<int>> temp_tpg_;
    std::vector<State> predicted_states_;
    std::vector<int> previous_locations_;
    std::vector<bool> agent_illegal_action_;
    int window_size_ = 1;
    bool first_execution_ = true;

    // 保留 IDEA/Executor_r_E.cpp 的原始策略常量。
    static constexpr int TEMPORARY_PASS_MIN_ACTIONS_AWAY = 2;
    static constexpr int TEMPORARY_PASS_NOT_REACHED = 1000000000;

    static int get_next_location(const State& state, SharedEnvironment* env);
    static int planned_actions_to_location(
        int agent_id, int target_location,
        const std::vector<State>& states,
        const std::vector<std::vector<Action>>& staged_actions,
        const std::vector<int>& action_index,
        SharedEnvironment* env);
    static int planned_actions_to_leave_location_after_entry(
        int agent_id, int entered_location,
        const std::vector<State>& states,
        const std::vector<std::vector<Action>>& staged_actions,
        const std::vector<int>& action_index,
        SharedEnvironment* env);
    static bool location_is_currently_empty(
        int location, int agent_id, const std::vector<State>& states);

    bool is_valid_location(int location) const;
    bool promote_temporary_pass_if_safe(
        int location, int agent_id,
        const std::vector<State>& states,
        const std::vector<std::vector<Action>>& staged_actions,
        const std::vector<int>& action_index);
    void mcp(int agent_id, std::vector<ExecutionCommand>& agent_command);
};

} // namespace optsvr
