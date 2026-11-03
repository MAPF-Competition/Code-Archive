#include "iron11_scheduler.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "heuristics.h"

namespace Iron11Scheduler {
namespace {

using TimePoint = std::chrono::steady_clock::time_point;

struct StateData
{
    std::string map_name;
    int rows = 0;
    int cols = 0;
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
    std::unordered_map<int, int> task_assignment_start;
    std::unordered_map<int, int> task_assignment_agent;
    std::unordered_map<int, int> task_steal_cooldown_until;
    int last_global_steal_time = -1000000;
    int total_pre_service_steals = 0;
    int workforce_shortage_streak = 0;
};

StateData state;

struct StealChoice
{
    int benefit = 0;
    int task = -1;
    int holder = -1;
    int thief = -1;
};

struct AssignmentCandidate
{
    int agent = -1;
    int score = std::numeric_limits<int>::max();
    int pickup_distance = std::numeric_limits<int>::max();
};

constexpr int IRON_LONG_HAUL_ROUTE_THRESHOLD = 700;
constexpr int IRON_MEDIUM_HAUL_ROUTE_THRESHOLD = 850;
constexpr int IRON_HARD_LONG_HAUL_ROUTE_THRESHOLD = 1000;
constexpr int IRON_ROUTE_PRIORITY_WEIGHT = 10;
constexpr int IRON_PICKUP_PRIORITY_WEIGHT = 4;
constexpr int IRON_AGE_PRIORITY_CREDIT_PER_TICK = 6;
constexpr int IRON_LOCAL_SUPPLY_PRIORITY_CREDIT = 120;
constexpr int IRON_TARGET_WORKING_AGENT_PERCENT = 60;

bool same_signature(const SharedEnvironment* env)
{
    return env != nullptr &&
           state.map_name == env->map_name &&
           state.rows == env->rows &&
           state.cols == env->cols;
}

int scheduler_time(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(env->system_timestep, env->curr_timestep);
}

int iron_block_size(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 48;
    if (env->rows >= 1500 || env->cols >= 1500)
        return 48;
    return 32;
}

int iron_block_cols(const SharedEnvironment* env)
{
    const int block_size = iron_block_size(env);
    return std::max(1, (env->cols + block_size - 1) / block_size);
}

int iron_block_rows(const SharedEnvironment* env)
{
    const int block_size = iron_block_size(env);
    return std::max(1, (env->rows + block_size - 1) / block_size);
}

int iron_block_id_for_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return 0;
    const int block_size = iron_block_size(env);
    const int rows = iron_block_rows(env);
    const int cols = iron_block_cols(env);
    const int row = std::max(0, std::min(env->rows - 1, location / env->cols));
    const int col = std::max(0, std::min(env->cols - 1, location % env->cols));
    const int block_row = std::max(0, std::min(rows - 1, row / block_size));
    const int block_col = std::max(0, std::min(cols - 1, col / block_size));
    return block_row * cols + block_col;
}

int task_location_at_offset(const SharedEnvironment* env, int task_id, int offset)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
        return -1;
    const Task& task = task_it->second;
    const int index = task.idx_next_loc + offset;
    if (index < 0 || index >= static_cast<int>(task.locations.size()))
        return -1;
    return task.locations[index];
}

int task_route_cost(const SharedEnvironment* env, int task_id)
{
    int total = 0;
    int current = task_location_at_offset(env, task_id, 0);
    if (current < 0)
        return std::numeric_limits<int>::max();

    for (int offset = 1;; offset++)
    {
        const int next = task_location_at_offset(env, task_id, offset);
        if (next < 0)
            break;
        total += DefaultPlanner::get_h(
            const_cast<SharedEnvironment*>(env), current, next);
        current = next;
    }
    return total;
}

int task_full_route_cost(const SharedEnvironment* env, int task_id)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.locations.empty())
        return std::numeric_limits<int>::max();

    int total = 0;
    int current = task_it->second.locations.front();
    for (size_t index = 1; index < task_it->second.locations.size(); index++)
    {
        const int next = task_it->second.locations[index];
        total += DefaultPlanner::get_h(
            const_cast<SharedEnvironment*>(env), current, next);
        current = next;
    }
    return total;
}

int task_age(const SharedEnvironment* env, int task_id)
{
    const auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.t_revealed < 0)
        return 0;
    return std::max(0, scheduler_time(env) - task_it->second.t_revealed);
}

int task_revealed_time(const SharedEnvironment* env, int task_id)
{
    const auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
        return std::numeric_limits<int>::max();
    return task_it->second.t_revealed;
}

bool task_is_long_haul(const SharedEnvironment* env, int task_id)
{
    return task_full_route_cost(env, task_id) >= IRON_LONG_HAUL_ROUTE_THRESHOLD;
}

int task_quality_tier(int route_cost)
{
    if (route_cost < IRON_LONG_HAUL_ROUTE_THRESHOLD)
        return 0;
    if (route_cost < IRON_MEDIUM_HAUL_ROUTE_THRESHOLD)
        return 1;
    if (route_cost < IRON_HARD_LONG_HAUL_ROUTE_THRESHOLD)
        return 2;
    return 3;
}

int active_long_haul_limit(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(128, env->num_of_agents / 8);
}

int current_long_haul_count(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;

    int count = 0;
    for (int agent = 0;
         agent < env->num_of_agents &&
         agent < static_cast<int>(env->curr_task_schedule.size());
         agent++)
    {
        const int task_id = env->curr_task_schedule[agent];
        if (task_id < 0)
            continue;
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_it->second.t_completed >= 0)
            continue;
        if (task_is_long_haul(env, task_id))
            count++;
    }
    return count;
}

int weighted_task_score(const SharedEnvironment* env, int agent, int task_id)
{
    if (env == nullptr || agent < 0 ||
        agent >= static_cast<int>(env->curr_states.size()))
    {
        return std::numeric_limits<int>::max();
    }

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return std::numeric_limits<int>::max();

    int score = 0;
    score += DefaultPlanner::get_h(
        const_cast<SharedEnvironment*>(env),
        env->curr_states[agent].location,
        first) * 8;
    score += task_route_cost(env, task_id) * 3;

    const auto task_it = env->task_pool.find(task_id);
    if (task_it != env->task_pool.end() && task_it->second.t_revealed >= 0)
    {
        const int age = std::max(0, scheduler_time(env) - task_it->second.t_revealed);
        score -= std::min(24, age / 20);
    }
    return score;
}

int target_working_agents(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return (env->num_of_agents * IRON_TARGET_WORKING_AGENT_PERCENT + 99) / 100;
}

int working_agent_count(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return env->num_of_agents - static_cast<int>(state.free_agents.size());
}

int release_quota_for_tier(const SharedEnvironment* env,
                           int release_tier,
                           int workforce_deficit)
{
    if (env == nullptr || workforce_deficit <= 0)
        return 0;
    if (release_tier == 1)
        return std::min(workforce_deficit, std::max(48, env->num_of_agents / 200));
    if (release_tier == 2)
        return std::min(workforce_deficit, std::max(24, env->num_of_agents / 400));
    if (release_tier == 3)
        return std::min(workforce_deficit, std::max(8, env->num_of_agents / 1000));
    return workforce_deficit;
}

int max_release_tier(const SharedEnvironment* env,
                     int current_working_agents,
                     int desired_working_agents)
{
    if (env == nullptr)
        return 0;
    if (current_working_agents >= desired_working_agents)
        return 0;

    const int deficit = desired_working_agents - current_working_agents;
    const int mild_shortage = std::max(48, env->num_of_agents / 40);
    const int moderate_shortage = std::max(96, env->num_of_agents / 20);

    if (state.workforce_shortage_streak >= 40 && deficit >= moderate_shortage)
        return 3;
    if (state.workforce_shortage_streak >= 12 && deficit >= mild_shortage)
        return 2;
    return 1;
}

bool task_assignment_admissible(const SharedEnvironment* env,
                                int task_id,
                                const AssignmentCandidate& candidate,
                                int active_long_haul_count,
                                int release_tier)
{
    const int route_cost = task_full_route_cost(env, task_id);
    const int task_tier = task_quality_tier(route_cost);
    if (task_tier > release_tier)
        return false;
    if (task_tier == 0)
        return true;

    const int age = task_age(env, task_id);
    const int occupancy =
        candidate.pickup_distance * IRON_PICKUP_PRIORITY_WEIGHT +
        route_cost * IRON_ROUTE_PRIORITY_WEIGHT;
    const int age_credit = std::min(
        occupancy / 2,
        age * IRON_AGE_PRIORITY_CREDIT_PER_TICK);
    const int long_haul_limit = active_long_haul_limit(env);

    if (task_tier == 1)
        return true;
    if (task_tier == 2)
        return occupancy <= 5600 + age_credit;
    if (active_long_haul_count >= long_haul_limit)
        return occupancy <= 4500 + age_credit;
    return occupancy <= 6200 + age_credit;
}

int task_agent_search_radius(const SharedEnvironment* env, int task_id)
{
    if (env == nullptr)
        return 0;

    const int rows = iron_block_rows(env);
    const int cols = iron_block_cols(env);
    const int age = std::max(0, scheduler_time(env) - task_revealed_time(env, task_id));
    const int route_cost = task_route_cost(env, task_id);

    int radius = 2;
    radius += std::min(4, age / 120);
    if (route_cost >= 160)
        radius += 1;
    if (route_cost >= 280)
        radius += 1;

    return std::min(std::max(rows, cols) - 1, radius);
}

int task_candidate_target(const SharedEnvironment* env, int task_id)
{
    const int age = std::max(0, scheduler_time(env) - task_revealed_time(env, task_id));
    const int route_cost = task_route_cost(env, task_id);

    int target = 6;
    target += std::min(10, age / 160);
    if (route_cost >= 160)
        target += 2;
    if (route_cost >= 280)
        target += 2;
    return std::min(20, target);
}

int task_local_free_supply(const SharedEnvironment* env,
                           int task_id,
                           const std::vector<std::vector<int>>& agent_buckets)
{
    if (env == nullptr || agent_buckets.empty())
        return 0;

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return 0;

    const int rows = iron_block_rows(env);
    const int cols = iron_block_cols(env);
    const int origin_block = iron_block_id_for_location(env, first);
    const int origin_row = origin_block / cols;
    const int origin_col = origin_block % cols;
    int supply = 0;

    for (int radius = 0; radius <= 1; radius++)
    {
        for (int br = origin_row - radius; br <= origin_row + radius; br++)
        {
            if (br < 0 || br >= rows)
                continue;
            for (int bc = origin_col - radius; bc <= origin_col + radius; bc++)
            {
                if (bc < 0 || bc >= cols)
                    continue;
                if (radius > 0 &&
                    std::abs(br - origin_row) != radius &&
                    std::abs(bc - origin_col) != radius)
                {
                    continue;
                }
                const int block = br * cols + bc;
                supply += static_cast<int>(agent_buckets[block].size());
            }
        }
    }

    return supply;
}

int task_priority_score(const SharedEnvironment* env,
                        int task_id,
                        const std::vector<std::vector<int>>& agent_buckets)
{
    const int route_cost = task_full_route_cost(env, task_id);
    const int age = task_age(env, task_id);
    const int local_supply = task_local_free_supply(env, task_id, agent_buckets);

    int score = route_cost * IRON_ROUTE_PRIORITY_WEIGHT;
    score -= std::min(score / 2, age * IRON_AGE_PRIORITY_CREDIT_PER_TICK);
    score -= std::min(1800, local_supply * IRON_LOCAL_SUPPLY_PRIORITY_CREDIT);
    return score;
}

void refresh_pre_service_assignment_tracking(SharedEnvironment* env)
{
    const int now = scheduler_time(env);
    std::unordered_set<int> active_tasks;
    for (int agent = 0;
         agent < env->num_of_agents &&
         agent < static_cast<int>(env->curr_task_schedule.size());
         agent++)
    {
        const int task_id = env->curr_task_schedule[agent];
        if (task_id < 0)
            continue;

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_it->second.t_completed >= 0)
            continue;

        active_tasks.insert(task_id);
        if (!state.task_assignment_start.count(task_id) ||
            state.task_assignment_agent[task_id] != agent)
        {
            state.task_assignment_start[task_id] = now;
            state.task_assignment_agent[task_id] = agent;
        }
    }

    for (auto it = state.task_assignment_start.begin();
         it != state.task_assignment_start.end();)
    {
        if (!active_tasks.count(it->first))
        {
            state.task_assignment_agent.erase(it->first);
            it = state.task_assignment_start.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void sanitize_state(SharedEnvironment* env)
{
    if (!same_signature(env))
    {
        state = StateData();
        state.map_name = env->map_name;
        state.rows = env->rows;
        state.cols = env->cols;
    }

    state.free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    state.free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    for (auto it_task = state.free_tasks.begin(); it_task != state.free_tasks.end();)
    {
        auto task_it = env->task_pool.find(*it_task);
        if (task_it == env->task_pool.end() ||
            task_it->second.t_completed >= 0 ||
            task_it->second.idx_next_loc >= static_cast<int>(task_it->second.locations.size()) ||
            task_it->second.agent_assigned != -1)
        {
            it_task = state.free_tasks.erase(it_task);
        }
        else
        {
            ++it_task;
        }
    }

    for (auto it_agent = state.free_agents.begin(); it_agent != state.free_agents.end();)
    {
        const int agent = *it_agent;
        if (agent < 0 ||
            agent >= env->num_of_agents ||
            agent >= static_cast<int>(env->curr_task_schedule.size()) ||
            env->curr_task_schedule[agent] != -1)
        {
            it_agent = state.free_agents.erase(it_agent);
        }
        else
        {
            ++it_agent;
        }
    }
}

void build_free_agent_buckets(SharedEnvironment* env,
                              const std::vector<int>& proposed_schedule,
                              std::vector<std::vector<int>>& agent_buckets)
{
    agent_buckets.assign(iron_block_rows(env) * iron_block_cols(env), {});
    for (int agent : state.free_agents)
    {
        if (agent < 0 || agent >= env->num_of_agents ||
            agent >= static_cast<int>(env->curr_states.size()) ||
            agent >= static_cast<int>(proposed_schedule.size()))
        {
            continue;
        }
        if (env->curr_task_schedule[agent] != -1 || proposed_schedule[agent] != -1)
            continue;

        const int block = iron_block_id_for_location(env, env->curr_states[agent].location);
        if (block >= 0 && block < static_cast<int>(agent_buckets.size()))
            agent_buckets[block].push_back(agent);
    }
}

void collect_agent_candidates_for_task(const SharedEnvironment* env,
                                       int task_id,
                                       const std::vector<std::vector<int>>& agent_buckets,
                                       std::vector<AssignmentCandidate>& candidates)
{
    candidates.clear();
    if (env == nullptr || agent_buckets.empty())
        return;

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return;

    const int rows = iron_block_rows(env);
    const int cols = iron_block_cols(env);
    const int origin_block = iron_block_id_for_location(env, first);
    const int origin_row = origin_block / cols;
    const int origin_col = origin_block % cols;
    const int max_radius = task_agent_search_radius(env, task_id);
    const int desired_count = task_candidate_target(env, task_id);

    for (int radius = 0;
         radius <= max_radius &&
         static_cast<int>(candidates.size()) < desired_count;
         radius++)
    {
        for (int br = origin_row - radius;
             br <= origin_row + radius &&
             static_cast<int>(candidates.size()) < desired_count;
             br++)
        {
            if (br < 0 || br >= rows)
                continue;
            for (int bc = origin_col - radius;
                 bc <= origin_col + radius &&
                 static_cast<int>(candidates.size()) < desired_count;
                 bc++)
            {
                if (bc < 0 || bc >= cols)
                    continue;
                if (radius > 0 &&
                    std::abs(br - origin_row) != radius &&
                    std::abs(bc - origin_col) != radius)
                {
                    continue;
                }

                const int block = br * cols + bc;
                for (int agent : agent_buckets[block])
                {
                    if (!state.free_agents.count(agent))
                        continue;

                    const int pickup_distance = DefaultPlanner::get_h(
                        const_cast<SharedEnvironment*>(env),
                        env->curr_states[agent].location,
                        first);
                    if (pickup_distance >= std::numeric_limits<int>::max() / 2)
                        continue;

                    candidates.push_back({agent, pickup_distance, pickup_distance});
                    if (static_cast<int>(candidates.size()) >= desired_count)
                        break;
                }
            }
        }
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const AssignmentCandidate& lhs, const AssignmentCandidate& rhs) {
            if (lhs.score != rhs.score)
                return lhs.score < rhs.score;
            if (lhs.pickup_distance != rhs.pickup_distance)
                return lhs.pickup_distance < rhs.pickup_distance;
            return lhs.agent < rhs.agent;
        });
}

void refine_agent_candidates(const SharedEnvironment* env,
                             int task_id,
                             std::vector<AssignmentCandidate>& candidates)
{
    if (env == nullptr || candidates.empty())
        return;

    const size_t refine_count = std::min<size_t>(candidates.size(), 3);
    for (size_t i = 0; i < refine_count; i++)
    {
        candidates[i].score =
            weighted_task_score(env, candidates[i].agent, task_id);
    }
    for (size_t i = refine_count; i < candidates.size(); i++)
    {
        candidates[i].score =
            candidates[i].pickup_distance * 8 + task_route_cost(env, task_id) * 3;
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const AssignmentCandidate& lhs, const AssignmentCandidate& rhs) {
            if (lhs.score != rhs.score)
                return lhs.score < rhs.score;
            if (lhs.pickup_distance != rhs.pickup_distance)
                return lhs.pickup_distance < rhs.pickup_distance;
            return lhs.agent < rhs.agent;
        });
}

bool steal_window_open(const SharedEnvironment* env)
{
    if (env == nullptr)
        return false;
    const int now = scheduler_time(env);
    if (now - state.last_global_steal_time < 90)
        return false;
    const int steal_budget = std::max(4, env->num_of_agents / 40);
    if (state.total_pre_service_steals >= steal_budget)
        return false;
    return true;
}

bool try_pre_service_task_steal(SharedEnvironment* env,
                                std::vector<int>& proposed_schedule)
{
    if (env == nullptr || state.free_agents.empty())
        return false;
    if (!steal_window_open(env))
        return false;

    std::vector<std::vector<int>> agent_buckets;
    build_free_agent_buckets(env, proposed_schedule, agent_buckets);

    const int now = scheduler_time(env);
    StealChoice best_choice;
    for (int holder = 0;
         holder < env->num_of_agents &&
         holder < static_cast<int>(env->curr_task_schedule.size());
         holder++)
    {
        const int task_id = env->curr_task_schedule[holder];
        if (task_id < 0)
            continue;

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task.t_completed >= 0 || task.idx_next_loc != 0 ||
            task.agent_assigned != holder || task.locations.empty())
        {
            continue;
        }

        const int assigned_at = state.task_assignment_start.count(task_id) ?
            state.task_assignment_start[task_id] : now;
        const int held_ticks = now - assigned_at;
        if (held_ticks < 24 || held_ticks > 240)
            continue;
        if (state.task_steal_cooldown_until.count(task_id) &&
            now < state.task_steal_cooldown_until[task_id])
        {
            continue;
        }

        const int first_target = task.locations.front();
        const int holder_dist = DefaultPlanner::get_h(
            env, env->curr_states[holder].location, first_target);
        if (holder_dist <= 24)
            continue;

        const int holder_score = weighted_task_score(env, holder, task_id);
        std::vector<AssignmentCandidate> candidates;
        collect_agent_candidates_for_task(env, task_id, agent_buckets, candidates);
        if (candidates.empty())
            continue;
        refine_agent_candidates(env, task_id, candidates);

        const AssignmentCandidate& best_thief = candidates.front();
        if (best_thief.pickup_distance >= holder_dist)
            continue;

        const int benefit = holder_score - best_thief.score;
        const int pickup_gain = holder_dist - best_thief.pickup_distance;
        if (pickup_gain < 16 || benefit < 120)
            continue;

        if (benefit > best_choice.benefit ||
            (benefit == best_choice.benefit && task_id < best_choice.task))
        {
            best_choice.benefit = benefit;
            best_choice.task = task_id;
            best_choice.holder = holder;
            best_choice.thief = best_thief.agent;
        }
    }

    if (best_choice.task < 0)
        return false;

    proposed_schedule[best_choice.holder] = -1;
    proposed_schedule[best_choice.thief] = best_choice.task;
    state.free_agents.erase(best_choice.thief);
    state.free_tasks.erase(best_choice.task);
    state.free_agents.insert(best_choice.holder);
    state.task_assignment_start[best_choice.task] = now;
    state.task_assignment_agent[best_choice.task] = best_choice.thief;
    state.task_steal_cooldown_until[best_choice.task] = now + 240;
    state.last_global_steal_time = now;
    state.total_pre_service_steals++;
    return true;
}

void assign_tasks(SharedEnvironment* env,
                  const TimePoint& deadline,
                  std::vector<int>& proposed_schedule)
{
    if (env == nullptr || state.free_agents.empty() || state.free_tasks.empty())
        return;

    std::vector<std::vector<int>> agent_buckets;
    build_free_agent_buckets(env, proposed_schedule, agent_buckets);

    std::vector<int> ordered_tasks(state.free_tasks.begin(), state.free_tasks.end());
    std::sort(ordered_tasks.begin(), ordered_tasks.end(), [&](int lhs, int rhs) {
        const int lhs_priority = task_priority_score(env, lhs, agent_buckets);
        const int rhs_priority = task_priority_score(env, rhs, agent_buckets);
        if (lhs_priority != rhs_priority)
            return lhs_priority < rhs_priority;

        const int lhs_route = task_full_route_cost(env, lhs);
        const int rhs_route = task_full_route_cost(env, rhs);
        if (lhs_route != rhs_route)
            return lhs_route < rhs_route;

        const int lhs_revealed = task_revealed_time(env, lhs);
        const int rhs_revealed = task_revealed_time(env, rhs);
        if (lhs_revealed != rhs_revealed)
            return lhs_revealed < rhs_revealed;
        return lhs < rhs;
    });

    const int task_cap = std::min(
        static_cast<int>(ordered_tasks.size()),
        std::max(192, static_cast<int>(state.free_agents.size()) * 2));

    int active_long_haul_count = current_long_haul_count(env);
    const int desired_working_agents = target_working_agents(env);
    const int initial_working_agents = working_agent_count(env);
    const int maximum_release_tier =
        max_release_tier(env, initial_working_agents, desired_working_agents);

    for (int release_tier = 0;
         release_tier <= maximum_release_tier &&
         !state.free_agents.empty() &&
         std::chrono::steady_clock::now() <= deadline;
         release_tier++)
    {
        const int current_working_agents = working_agent_count(env);
        if (release_tier > 0 && current_working_agents >= desired_working_agents)
            break;

        const int pass_quota =
            release_tier == 0
                ? task_cap
                : release_quota_for_tier(
                      env,
                      release_tier,
                      desired_working_agents - current_working_agents);
        if (pass_quota <= 0)
            continue;

        int assigned_this_pass = 0;
        for (int index = 0;
             index < task_cap &&
             !state.free_agents.empty() &&
             std::chrono::steady_clock::now() <= deadline;
             index++)
        {
            if (release_tier > 0 && assigned_this_pass >= pass_quota)
                break;

            const int task_id = ordered_tasks[index];
            if (!state.free_tasks.count(task_id))
                continue;

            const int route_cost = task_full_route_cost(env, task_id);
            const int tier = task_quality_tier(route_cost);
            if (tier != release_tier)
                continue;

            std::vector<AssignmentCandidate> candidates;
            collect_agent_candidates_for_task(env, task_id, agent_buckets, candidates);
            if (candidates.empty())
                continue;
            refine_agent_candidates(env, task_id, candidates);

            int chosen_agent = -1;
            for (const AssignmentCandidate& candidate : candidates)
            {
                if (!state.free_agents.count(candidate.agent))
                    continue;
                if (!task_assignment_admissible(
                        env,
                        task_id,
                        candidate,
                        active_long_haul_count,
                        release_tier))
                {
                    continue;
                }
                chosen_agent = candidate.agent;
                break;
            }
            if (chosen_agent < 0)
                continue;

            proposed_schedule[chosen_agent] = task_id;
            state.free_agents.erase(chosen_agent);
            state.free_tasks.erase(task_id);
            state.task_assignment_start[task_id] = scheduler_time(env);
            state.task_assignment_agent[task_id] = chosen_agent;
            assigned_this_pass++;
            if (task_is_long_haul(env, task_id))
                active_long_haul_count++;
        }
    }
}

} // namespace

void initialize(int, SharedEnvironment* env)
{
    state = StateData();
    if (env != nullptr)
    {
        state.map_name = env->map_name;
        state.rows = env->rows;
        state.cols = env->cols;
    }
}

void plan(int time_limit,
          std::vector<int>& proposed_schedule,
          SharedEnvironment* env)
{
    if (env == nullptr)
        return;

    sanitize_state(env);
    refresh_pre_service_assignment_tracking(env);

    const int desired_working_agents = target_working_agents(env);
    const int current_working_agents = working_agent_count(env);
    if (current_working_agents < desired_working_agents)
        state.workforce_shortage_streak++;
    else
        state.workforce_shortage_streak = 0;

    const TimePoint deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    try_pre_service_task_steal(env, proposed_schedule);
    assign_tasks(env, deadline, proposed_schedule);

    for (int idle_agent : state.free_agents)
        proposed_schedule[idle_agent] = -1;
}

} // namespace Iron11Scheduler
