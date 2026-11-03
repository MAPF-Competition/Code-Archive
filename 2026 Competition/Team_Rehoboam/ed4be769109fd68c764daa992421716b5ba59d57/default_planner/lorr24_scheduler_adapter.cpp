#include "lorr24_scheduler_adapter.h"

#include <algorithm>
#include <unordered_map>
#include <memory>

#include "const.h"
#include "evaluation_map_switches.h"
#include "map_strategy.h"
#include <Objects/Basic/time.hpp>
#include <Objects/Environment/environment.hpp>
#include <Objects/Environment/info.hpp>
#include <Scheduler/scheduler.hpp>

namespace LORR24SchedulerAdapter {

namespace {

SharedEnvironment* active_env = nullptr;
std::unique_ptr<MyScheduler> active_scheduler;

void configure_runtime()
{
    get_scheduler_type() = SchedulerType::GREEDY;
    get_scheduler_lns_solve_time() = 0;
}

void configure_runtime(SharedEnvironment* env)
{
    configure_runtime();

    if (env == nullptr)
        return;

    if (DefaultPlanner::is_room_map(env) &&
        DefaultPlanner::ROOM_SCHEDULER_LNS_SOLVE_TIME_MS > 0)
    {
        get_scheduler_type() = SchedulerType::GREEDY;
        get_scheduler_lns_solve_time() =
            DefaultPlanner::ROOM_SCHEDULER_LNS_SOLVE_TIME_MS;
        return;
    }

    if (DefaultPlanner::use_current_lorr26_runtime(env) &&
        DefaultPlanner::MAZE_SCHEDULER_LNS_SOLVE_TIME_MS > 0)
    {
        get_scheduler_type() = SchedulerType::GREEDY;
        get_scheduler_lns_solve_time() =
            DefaultPlanner::MAZE_SCHEDULER_LNS_SOLVE_TIME_MS;
        return;
    }

    if (DefaultPlanner::use_current_lorr26_runtime(env) &&
        DefaultPlanner::USE_MAZE_HUNGARIAN_SCHEDULER)
    {
        get_scheduler_type() = SchedulerType::HUNGARIAN;
        return;
    }

    if (DefaultPlanner::is_city_map(env) &&
        DefaultPlanner::CITY_SCHEDULER_LNS_SOLVE_TIME_MS > 0)
    {
        get_scheduler_type() = SchedulerType::GREEDY;
        get_scheduler_lns_solve_time() =
            DefaultPlanner::CITY_SCHEDULER_LNS_SOLVE_TIME_MS;
        return;
    }

    if (DefaultPlanner::is_city_map(env) &&
        DefaultPlanner::USE_CITY_HUNGARIAN_SCHEDULER)
    {
        get_scheduler_type() = SchedulerType::HUNGARIAN;
    }
}

void ensure_scheduler(SharedEnvironment* env)
{
    if (active_env != env || active_scheduler == nullptr)
    {
        active_env = env;
        active_scheduler = std::make_unique<MyScheduler>(env);
    }
}

void sanitize_schedule_snapshot(SharedEnvironment* env,
                                std::vector<int>& proposed_schedule)
{
    proposed_schedule.resize(env->num_of_agents, -1);

    std::unordered_map<int, int> chosen_task_to_agent;
    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        const int current_task =
            agent < static_cast<int>(env->curr_task_schedule.size())
                ? env->curr_task_schedule[agent]
                : -1;
        const auto current_it = env->task_pool.find(current_task);
        const bool current_task_opened =
            current_it != env->task_pool.end() &&
            current_it->second.idx_next_loc > 0;

        int task_id = proposed_schedule[agent];
        if (task_id == -1)
        {
            if (current_task_opened)
                proposed_schedule[agent] = current_task;
            continue;
        }

        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
        {
            proposed_schedule[agent] = current_task_opened ? current_task : -1;
            continue;
        }

        if (current_task_opened && task_id != current_task)
        {
            task_id = current_task;
        }

        const auto chosen_it = chosen_task_to_agent.find(task_id);
        if (chosen_it != chosen_task_to_agent.end() &&
            chosen_it->second != agent)
        {
            proposed_schedule[agent] = current_task_opened ? current_task : -1;
            continue;
        }

        if (task_it->second.idx_next_loc > 0 &&
            task_it->second.agent_assigned != agent)
        {
            proposed_schedule[agent] = current_task_opened ? current_task : -1;
            continue;
        }

        proposed_schedule[agent] = task_id;
        chosen_task_to_agent[task_id] = agent;
    }
}

} // namespace

void initialize_runtime(SharedEnvironment* env, int)
{
    configure_runtime(env);
    init_environment(*env);
    ensure_scheduler(env);
}

void plan_schedule(SharedEnvironment* env,
                   int time_limit,
                   std::vector<int>& proposed_schedule)
{
    configure_runtime(env);
    init_environment(*env);
    update_environment(*env);
    ensure_scheduler(env);

    const int remaining = std::max(
        1,
        time_limit -
            static_cast<int>(
                std::chrono::duration_cast<milliseconds>(
                    std::chrono::steady_clock::now() - env->plan_start_time)
                    .count()) -
            DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);

    const TimePoint end_time = env->plan_start_time + Milliseconds(remaining);
    active_scheduler->plan(end_time, proposed_schedule);
    sanitize_schedule_snapshot(env, proposed_schedule);
}

} // namespace LORR24SchedulerAdapter
