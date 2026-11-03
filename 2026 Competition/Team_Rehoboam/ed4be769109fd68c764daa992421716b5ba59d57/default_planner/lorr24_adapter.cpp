#include "lorr24_adapter.h"

#include <algorithm>
#include <vector>

#include "const.h"
#include <Objects/Basic/assert.hpp>
#include <Objects/Basic/time.hpp>
#include <Objects/Environment/environment.hpp>
#include <Objects/Environment/info.hpp>
#include <Planner/epibt.hpp>
#include <Planner/epibt_lns.hpp>
#include "evaluation_map_switches.h"
#include "map_strategy.h"
#include "traffic_flow_price.h"

namespace LORR24Adapter {

namespace {

constexpr uint32_t kMinEpibtDepth = 3;
constexpr uint32_t kMaxEpibtDepth = DEPTH;

uint32_t clamp_operation_depth(int depth)
{
    return std::max<uint32_t>(
        kMinEpibtDepth,
        std::min<uint32_t>(kMaxEpibtDepth, static_cast<uint32_t>(depth)));
}

uint32_t active_operation_depth()
{
    return clamp_operation_depth(static_cast<int>(get_epibt_operation_depth()));
}

void configure_runtime()
{
    get_planner_type() = PlannerType::EPIBT;
    get_graph_guidance_type() = GraphGuidanceType::ENABLE;
    get_epibt_operation_depth() = clamp_operation_depth(4);
    get_disable_agents() = 0;
}

void configure_runtime(SharedEnvironment* env)
{
    configure_runtime();

    if (env == nullptr)
        return;

    if (DefaultPlanner::is_room_map(env))
    {
        get_epibt_operation_depth() =
            clamp_operation_depth(DefaultPlanner::ROOM_EPIBT_DEPTH);
        if (DefaultPlanner::USE_ROOM_EPIBT_LNS)
        {
            get_planner_type() =
                DefaultPlanner::USE_ROOM_PARALLEL_EPIBT_LNS
                    ? PlannerType::PEPIBT_LNS
                    : PlannerType::EPIBT_LNS;
        }
        return;
    }

    if (DefaultPlanner::use_current_lorr26_runtime(env))
    {
        get_epibt_operation_depth() =
            clamp_operation_depth(DefaultPlanner::MAZE_EPIBT_DEPTH);
    }

    if (DefaultPlanner::use_current_lorr26_runtime(env) &&
        DefaultPlanner::USE_MAZE_EPIBT_LNS)
    {
        get_planner_type() = DefaultPlanner::USE_MAZE_PARALLEL_EPIBT_LNS
                                 ? PlannerType::PEPIBT_LNS
                                 : PlannerType::EPIBT_LNS;
    }
}

int plan_horizon(const SharedEnvironment* env)
{
    if (env == nullptr || env->action_time <= 0 || env->max_counter <= 0)
        return 1;
    return std::max(
        1,
        env->min_planner_communication_time /
                (env->action_time * env->max_counter) +
            1);
}

uint32_t compute_task_priority(uint32_t start_node, const Task& task)
{
    uint32_t dist = 0;
    uint32_t node = start_node;
    for (int i = task.idx_next_loc; i < static_cast<int>(task.locations.size()); ++i)
    {
        const uint32_t target_pos = static_cast<uint32_t>(task.locations[i] + 1);
        dist += get_hm().get(node, target_pos);
        node = get_graph().get_node(Position(target_pos, 0));
    }
    return dist;
}

void refresh_virtual_robot(Robot& robot,
                           const TaskPool& task_pool,
                           int task_id)
{
    robot.target = 0;
    robot.priority = static_cast<uint32_t>(-1);

    if (task_id < 0)
        return;

    const auto task_it = task_pool.find(task_id);
    if (task_it == task_pool.end())
        return;

    const Task& task = task_it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
        return;

    robot.target = static_cast<uint32_t>(task.locations[task.idx_next_loc] + 1);
    robot.priority = compute_task_priority(robot.node, task);
}

void apply_virtual_action(Robot& robot,
                          Action action,
                          int task_id,
                          TaskPool& task_pool)
{
    ASSERT(action != Action::NA, "unexpected NA action in virtual rollout");

    robot.node = get_graph().get_to_node(robot.node, static_cast<uint32_t>(action));
    robot.pos = get_graph().get_pos(robot.node).get_pos();

    if (task_id >= 0)
    {
        auto task_it = task_pool.find(task_id);
        if (task_it != task_pool.end())
        {
            Task& task = task_it->second;
            while (task.idx_next_loc < static_cast<int>(task.locations.size()) &&
                   robot.pos == static_cast<uint32_t>(task.locations[task.idx_next_loc] + 1))
            {
                task.idx_next_loc++;
            }
        }
    }

    refresh_virtual_robot(robot, task_pool, task_id);
}

std::vector<std::vector<Action>> solve_chunk(SharedEnvironment* env,
                                             const std::vector<Robot>& robots,
                                             TimePoint chunk_end_time,
                                             uint32_t chunk_horizon)
{
    if (get_planner_type() == PlannerType::PEPIBT_LNS)
    {
        EPIBT_LNS epibt(robots, chunk_end_time);
        const bool include_serial_candidate =
            env == nullptr || !DefaultPlanner::is_room_map(env);
        epibt.parallel_solve(42, include_serial_candidate);
        epibt.sync_persistent_blocker_hits();
        return epibt.get_action_plans(chunk_horizon);
    }

    if (get_planner_type() == PlannerType::EPIBT_LNS)
    {
        EPIBT_LNS epibt(robots, chunk_end_time);
        epibt.solve(42);
        epibt.sync_persistent_blocker_hits();
        return epibt.get_action_plans(chunk_horizon);
    }

    EPIBT epibt(robots, chunk_end_time);
    epibt.solve();
    epibt.sync_persistent_blocker_hits();
    return epibt.get_action_plans(chunk_horizon);
}

std::vector<std::vector<Action>> build_chunked_action_plans(
    SharedEnvironment* env,
    TimePoint end_time,
    uint32_t horizon)
{
    const uint32_t chunk_size = active_operation_depth();
    std::vector<std::vector<Action>> plans(
        get_robots_handler().size(),
        std::vector<Action>(horizon, Action::W));

    std::vector<Robot> virtual_robots = get_robots_handler().get_robots();
    TaskPool virtual_task_pool = env->task_pool;

    for (uint32_t offset = 0; offset < horizon; offset += chunk_size)
    {
        const uint32_t now_remaining_ms = static_cast<uint32_t>(std::max<int64_t>(
            1,
            std::chrono::duration_cast<milliseconds>(
                end_time - std::chrono::steady_clock::now())
                .count()));
        const uint32_t chunk_horizon = std::min<uint32_t>(chunk_size, horizon - offset);
        const uint32_t remaining_chunks =
            (horizon - offset + chunk_size - 1) / chunk_size;
        const uint32_t chunk_budget_ms =
            std::max<uint32_t>(1, now_remaining_ms / remaining_chunks);
        const TimePoint chunk_end_time =
            std::min(end_time, std::chrono::steady_clock::now() +
                                   Milliseconds(chunk_budget_ms));

        const auto chunk_plan =
            solve_chunk(env, virtual_robots, chunk_end_time, chunk_horizon);
        ASSERT(chunk_plan.size() == virtual_robots.size(), "chunk plan size mismatch");

        for (uint32_t r = 0; r < chunk_plan.size(); ++r)
        {
            ASSERT(chunk_plan[r].size() == chunk_horizon, "chunk horizon mismatch");
            for (uint32_t step = 0; step < chunk_horizon; ++step)
            {
                plans[r][offset + step] = chunk_plan[r][step];
            }
        }

        for (uint32_t step = 0; step < chunk_horizon; ++step)
        {
            for (uint32_t r = 0; r < virtual_robots.size(); ++r)
            {
                const int task_id =
                    r < env->curr_task_schedule.size() ? env->curr_task_schedule[r] : -1;
                apply_virtual_action(
                    virtual_robots[r],
                    chunk_plan[r][step],
                    task_id,
                    virtual_task_pool);
            }
        }
    }

    return plans;
}

} // namespace

void initialize_runtime(SharedEnvironment* env, int)
{
    configure_runtime(env);
    init_environment(*env);
}

void plan_with_epibt(SharedEnvironment* env, int time_limit, Plan& plan)
{
    configure_runtime(env);
    update_environment(*env);
    DefaultPlanner::get_runtime_traffic_flow_price_context() =
        DefaultPlanner::build_traffic_flow_price_context(env, env->curr_states);

    const int remaining = std::max(
        1,
        time_limit -
            static_cast<int>(
                std::chrono::duration_cast<milliseconds>(
                    std::chrono::steady_clock::now() - env->plan_start_time)
                    .count()) -
            DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE);

    const TimePoint end_time = env->plan_start_time + Milliseconds(remaining);

    const uint32_t horizon = static_cast<uint32_t>(plan_horizon(env));
    plan.actions = build_chunked_action_plans(env, end_time, horizon);
}

} // namespace LORR24Adapter
