#include "scheduler.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <tuple>
#include <utility>
#include <vector>

#include "default_planner/heuristics.h"
#include "hungarian.h"
#include "settings.h"

namespace CustomScheduler {
namespace {

TimePoint now()
{
    return std::chrono::steady_clock::now();
}

int location_x(const SharedEnvironment* env, int location)
{
    return location % env->cols;
}

int location_y(const SharedEnvironment* env, int location)
{
    return location / env->cols;
}

int clamp_hungarian_cost(uint64_t score)
{
    if (score >= static_cast<uint64_t>(Hungarian::FORBID))
    {
        return Hungarian::FORBID;
    }
    return static_cast<int>(score);
}

int remaining_budget_ms(TimePoint end_time)
{
    return std::max(
        0,
        static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(end_time - now()).count()));
}

void merge_solver_schedule(std::vector<int>& proposed_schedule, const std::vector<int>& solver_schedule)
{
    const size_t limit = std::min(proposed_schedule.size(), solver_schedule.size());
    for (size_t index = 0; index < limit; ++index)
    {
        if (solver_schedule[index] != -1)
        {
            proposed_schedule[index] = solver_schedule[index];
        }
    }
}

size_t bucket_parts(size_t free_robot_count)
{
    if (free_robot_count < 2)
    {
        return 1;
    }
    const size_t capped = std::min<size_t>(THREADS, free_robot_count);
    return std::max<size_t>(1, static_cast<size_t>(std::sqrt(static_cast<double>(capped))));
}

template <typename BucketTable>
void fill_axis_partition(const std::vector<std::tuple<int, size_t, bool>>& axis,
                         size_t robot_count,
                         size_t parts,
                         BucketTable& robot_part,
                         BucketTable& task_part,
                         bool fill_first_axis)
{
    const size_t target_robots_per_part = std::max<size_t>(1, (robot_count + parts - 1) / parts);
    size_t robots_in_current_part = 0;
    size_t current_part = 0;

    for (const auto& [coordinate, index, is_robot] : axis)
    {
        (void)coordinate;
        if (is_robot && robots_in_current_part >= target_robots_per_part && current_part + 1 < parts)
        {
            ++current_part;
            robots_in_current_part = 0;
        }

        if (is_robot)
        {
            if (fill_first_axis)
            {
                robot_part[index].first = current_part;
            }
            else
            {
                robot_part[index].second = current_part;
            }
            ++robots_in_current_part;
        }
        else
        {
            if (fill_first_axis)
            {
                task_part[index].first = current_part;
            }
            else
            {
                task_part[index].second = current_part;
            }
        }
    }
}

} // namespace

MyScheduler::MyScheduler(SharedEnvironment* env) : env(env), solver(env) {}

void MyScheduler::initialize()
{
    if (env != nullptr)
    {
        DefaultPlanner::init_heuristics(env);
    }
}

void MyScheduler::record_budget_short_circuit(
    SchedulerBudgetMode mode,
    SchedulerBudgetReason reason,
    int remaining_budget_ms_value)
{
    budget_snapshot.policy_applied = true;
    budget_snapshot.mode = mode;
    budget_snapshot.reason = reason;
    budget_snapshot.early_return = true;
    budget_snapshot.rebuild_ran = false;
    budget_snapshot.lazy_ran = false;
    budget_snapshot.lns_ran = false;
    budget_snapshot.remaining_budget_ms = std::max(0, remaining_budget_ms_value);
    budget_snapshot.max_instability_score = 0.0;
    budget_snapshot.max_prefix_pressure_score = 0.0;
    budget_snapshot.active_guardrail_cooldowns = 0;
}

void MyScheduler::solver_schedule(TimePoint end_time, std::vector<int>& proposed_schedule)
{
    solver.update();

    const AblationMode ablation_mode = get_ablation_mode();
    if (ablation_mode != AblationMode::FULL_STACK)
    {
        budget_snapshot = SchedulerBudgetSnapshot{};
        solver.rebuild_dp(std::min(end_time, now() + std::chrono::milliseconds(SCHEDULER_REBUILD_DP_TIME)));
        solver.lazy_solve(std::min(end_time, now() + std::chrono::milliseconds(SCHEDULER_LAZY_SOLVE_TIME)));
        proposed_schedule = solver.get_schedule();
        return;
    }

    budget_snapshot.policy_applied = true;
    budget_snapshot.mode = SchedulerBudgetMode::FAST_RETURN;
    budget_snapshot.reason = SchedulerBudgetReason::NONE;
    budget_snapshot.early_return = false;
    budget_snapshot.rebuild_ran = false;
    budget_snapshot.lazy_ran = false;
    budget_snapshot.lns_ran = false;
    budget_snapshot.remaining_budget_ms = remaining_budget_ms(end_time);
    budget_snapshot.max_instability_score = 0.0;
    budget_snapshot.max_prefix_pressure_score = 0.0;
    budget_snapshot.active_guardrail_cooldowns = 0;

    const auto& free_robots = solver.get_free_robots();
    const auto& feedback_snapshots = solver.get_feedback_snapshots();
    const auto& guardrail_snapshots = solver.get_reassignment_guardrail_snapshots();

    for (uint32_t robot_id : free_robots)
    {
        if (robot_id < feedback_snapshots.size())
        {
            budget_snapshot.max_instability_score = std::max(
                budget_snapshot.max_instability_score,
                feedback_snapshots[robot_id].instability_score);
            budget_snapshot.max_prefix_pressure_score = std::max(
                budget_snapshot.max_prefix_pressure_score,
                feedback_snapshots[robot_id].prefix_pressure_score);
        }
        if (robot_id < guardrail_snapshots.size() && guardrail_snapshots[robot_id].cooldown_ticks > 0)
        {
            budget_snapshot.active_guardrail_cooldowns += 1;
        }
    }

    const bool no_remaining_budget =
        budget_snapshot.remaining_budget_ms < SCHEDULER_MIN_REMAINING_BUDGET_FOR_REBUILD_MS;
    const bool unstable_round =
        budget_snapshot.max_instability_score >= SCHEDULER_FAST_RETURN_INSTABILITY_THRESHOLD ||
        budget_snapshot.max_prefix_pressure_score >= SCHEDULER_FAST_RETURN_PREFIX_PRESSURE_THRESHOLD ||
        budget_snapshot.active_guardrail_cooldowns > 0;

    if (free_robots.empty())
    {
        budget_snapshot.mode = SchedulerBudgetMode::FAST_RETURN;
        budget_snapshot.reason = SchedulerBudgetReason::NONE;
        budget_snapshot.early_return = true;
        merge_solver_schedule(proposed_schedule, solver.get_schedule());
        return;
    }

    if (no_remaining_budget || unstable_round)
    {
        budget_snapshot.mode = SchedulerBudgetMode::FAST_RETURN;
        budget_snapshot.reason = no_remaining_budget ?
            SchedulerBudgetReason::LOW_REMAINING_BUDGET :
            SchedulerBudgetReason::INSTABILITY;
        budget_snapshot.early_return = true;
        merge_solver_schedule(proposed_schedule, solver.get_schedule());
        return;
    }

    budget_snapshot.mode = SchedulerBudgetMode::REBUILD_ONLY;
    budget_snapshot.reason = SchedulerBudgetReason::NONE;
    solver.rebuild_dp(std::min(end_time, now() + std::chrono::milliseconds(SCHEDULER_REBUILD_DP_TIME)));
    budget_snapshot.rebuild_ran = true;
    budget_snapshot.remaining_budget_ms = remaining_budget_ms(end_time);

    const bool allow_lazy =
        budget_snapshot.remaining_budget_ms >= SCHEDULER_MIN_REMAINING_BUDGET_FOR_LAZY_MS &&
        budget_snapshot.max_instability_score <= SCHEDULER_LAZY_SOLVE_INSTABILITY_THRESHOLD &&
        budget_snapshot.max_prefix_pressure_score <= SCHEDULER_LAZY_SOLVE_PREFIX_PRESSURE_THRESHOLD &&
        budget_snapshot.active_guardrail_cooldowns == 0;

    if (allow_lazy)
    {
        budget_snapshot.mode = SchedulerBudgetMode::REBUILD_AND_LAZY;
        solver.lazy_solve(std::min(end_time, now() + std::chrono::milliseconds(SCHEDULER_LAZY_SOLVE_TIME)));
        budget_snapshot.lazy_ran = true;
        budget_snapshot.remaining_budget_ms = remaining_budget_ms(end_time);
    }

    budget_snapshot.lns_ran = false;
    proposed_schedule = solver.get_schedule();
}

void MyScheduler::hungarian_schedule(TimePoint end_time, std::vector<int>& proposed_schedule)
{
    (void)end_time;
    solver.update();
    proposed_schedule = solver.get_schedule();

    const auto& free_robots = solver.get_free_robots();
    const auto& free_tasks = solver.get_free_tasks();
    if (free_robots.empty() || free_tasks.empty())
    {
        return;
    }

    std::vector<std::tuple<int, size_t, bool>> xs;
    std::vector<std::tuple<int, size_t, bool>> ys;
    xs.reserve(free_robots.size() + free_tasks.size());
    ys.reserve(free_robots.size() + free_tasks.size());

    for (size_t index = 0; index < free_robots.size(); ++index)
    {
        const uint32_t robot_id = free_robots[index];
        const int location = env->curr_states[robot_id].location;
        xs.emplace_back(location_x(env, location), index, true);
        ys.emplace_back(location_y(env, location), index, true);
    }

    for (size_t index = 0; index < free_tasks.size(); ++index)
    {
        const uint32_t task_id = free_tasks[index];
        const int location = env->task_pool.at(task_id).locations.front();
        xs.emplace_back(location_x(env, location), index, false);
        ys.emplace_back(location_y(env, location), index, false);
    }

    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());

    const size_t parts_y = bucket_parts(free_robots.size());
    const size_t parts_x = bucket_parts(free_robots.size());

    std::vector<std::pair<size_t, size_t>> robot_parts(free_robots.size(), {0, 0});
    std::vector<std::pair<size_t, size_t>> task_parts(free_tasks.size(), {0, 0});
    fill_axis_partition(ys, free_robots.size(), parts_y, robot_parts, task_parts, true);
    fill_axis_partition(xs, free_robots.size(), parts_x, robot_parts, task_parts, false);

    std::vector<std::vector<std::vector<size_t>>> bucketed_robots(
        parts_y, std::vector<std::vector<size_t>>(parts_x));
    std::vector<std::vector<std::vector<size_t>>> bucketed_tasks(
        parts_y, std::vector<std::vector<size_t>>(parts_x));

    for (size_t index = 0; index < robot_parts.size(); ++index)
    {
        bucketed_robots[robot_parts[index].first][robot_parts[index].second].push_back(index);
    }
    for (size_t index = 0; index < task_parts.size(); ++index)
    {
        bucketed_tasks[task_parts[index].first][task_parts[index].second].push_back(index);
    }

    for (size_t bucket_y = 0; bucket_y < parts_y; ++bucket_y)
    {
        for (size_t bucket_x = 0; bucket_x < parts_x; ++bucket_x)
        {
            const auto& robot_bucket = bucketed_robots[bucket_y][bucket_x];
            const auto& task_bucket = bucketed_tasks[bucket_y][bucket_x];
            if (robot_bucket.empty() || task_bucket.empty())
            {
                continue;
            }

            const size_t rows = std::min(robot_bucket.size(), task_bucket.size());
            std::vector<std::vector<int>> cost_matrix(
                rows + 1, std::vector<int>(task_bucket.size() + 1, Hungarian::UNWANTED));

            for (size_t row = 0; row < rows; ++row)
            {
                const uint32_t robot_id = free_robots[robot_bucket[row]];
                for (size_t col = 0; col < task_bucket.size(); ++col)
                {
                    const uint32_t task_id = free_tasks[task_bucket[col]];
                    if (!solver.allows_reassignment(robot_id, task_id))
                    {
                        cost_matrix[row + 1][col + 1] = Hungarian::FORBID;
                        continue;
                    }
                    cost_matrix[row + 1][col + 1] = clamp_hungarian_cost(solver.get_dist(robot_id, task_id));
                }
            }

            const auto assignment = Hungarian::DoHungarian(cost_matrix);
            for (size_t row = 1; row < assignment.size(); ++row)
            {
                const int assigned_col = assignment[row];
                if (assigned_col <= 0)
                {
                    continue;
                }

                const uint32_t robot_id = free_robots[robot_bucket[row - 1]];
                const uint32_t task_id = free_tasks[task_bucket[assigned_col - 1]];
                if (proposed_schedule[robot_id] == -1)
                {
                    proposed_schedule[robot_id] = static_cast<int>(task_id);
                }
            }
        }
    }
}

void MyScheduler::plan(TimePoint end_time, std::vector<int>& proposed_schedule)
{
    budget_snapshot = SchedulerBudgetSnapshot{};

    if (env == nullptr)
    {
        proposed_schedule.clear();
        return;
    }

    if (proposed_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }

    if (get_scheduler_type() == SchedulerType::GREEDY)
    {
        solver_schedule(end_time, proposed_schedule);
        return;
    }

    if (get_scheduler_type() == SchedulerType::HUNGARIAN)
    {
        hungarian_schedule(end_time, proposed_schedule);
        return;
    }

    proposed_schedule.assign(env->num_of_agents, -1);
}

} // namespace CustomScheduler
