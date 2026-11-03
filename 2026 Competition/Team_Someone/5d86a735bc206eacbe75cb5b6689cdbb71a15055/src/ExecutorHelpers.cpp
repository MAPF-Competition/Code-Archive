#include "ExecutorHelpers.h"

#include <algorithm>
#include <string>

namespace ExecutorHelpers
{

bool is_maze_map(const SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return false;
    }
    const std::string& map_name = env->map_name;
    return map_name.find("maze") != std::string::npos ||
           map_name.find("Maze") != std::string::npos;
}

int default_executor_window_size(const SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return 1;
    }
    const int denom = std::max(1, env->action_time * env->max_counter);
    return std::max(1, env->min_planner_communication_time / denom + 1);
}

int compact_maze_window_size(const SharedEnvironment* env,
                             const std::vector<std::vector<Action>>& staged_actions)
{
    const int base_window = default_executor_window_size(env);
    if (env == nullptr || !is_maze_map(env) || base_window != 4)
    {
        return base_window;
    }

    const int n = std::max(1, env->num_of_agents);
    long long staged_backlog = 0;
    for (const auto& queue : staged_actions)
    {
        staged_backlog += static_cast<int>(queue.size());
    }

    int currently_delayed = 0;
    const int state_count = std::min(env->num_of_agents,
                                     static_cast<int>(env->system_states.size()));
    for (int i = 0; i < state_count; i++)
    {
        if (env->system_states[i].delay.inDelay)
        {
            currently_delayed++;
        }
    }

    // A maze is mostly one-cell corridors. If many agents still have unexecuted
    // staged actions at a planning boundary, the deterministic future state used
    // by the next planner call is likely too optimistic. In that case, stage one
    // fewer macro-action. The 250/1000 threshold means average remaining backlog
    // is above 0.25 actions/agent.
    const bool has_meaningful_backlog = staged_backlog * 1000LL > 250LL * n;
    if (has_meaningful_backlog || currently_delayed > 0)
    {
        return 3;
    }
    return base_window;
}

} // namespace ExecutorHelpers
