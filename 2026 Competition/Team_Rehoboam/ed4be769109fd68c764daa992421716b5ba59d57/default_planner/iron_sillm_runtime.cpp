#include "iron_sillm_runtime.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <limits>
#include <memory>
#include <queue>
#include <random>
#include <unordered_map>
#include <unordered_set>

#include "TrajLNS.h"
#include "clearance_guidance.h"
#include "const.h"
#include "evaluation_map_switches.h"
#include "iron0_scheduler.h"
#include "iron1_scheduler.h"
#include "iron_solution2_lite.h"
#include "flow.h"
#include "heuristics.h"
#include "iron11_scheduler.h"
#include "map_strategy.h"
#include "pibt.h"

namespace IronSILLMRuntime {

namespace {

using DefaultPlanner::DCR;
using DefaultPlanner::DONE;
using DefaultPlanner::TrajLNS;

struct SchedulerState
{
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
    std::string map_name;
    int rows = 0;
    int cols = 0;
};

struct PlannerState
{
    bool initialized = false;
    std::string map_name;
    int rows = 0;
    int cols = 0;
    int agents = 0;

    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<int> ids;
    std::vector<int> dummy_goals;
    std::vector<int> last_goal;
    std::vector<int> priority_goal;
    std::vector<int> last_guide_attempt_goal;
    std::vector<int> guide_retry_timestep;
    std::vector<int> guide_next;
    std::vector<int> guide_deviation;
    std::vector<int> goal_endpoint;
    std::vector<int> location_pressure;
    std::vector<int> clearance_penalty;
    std::vector<std::vector<int>> local_repair_prefix;
    int local_repair_window = 0;
    std::vector<double> priority;
    std::vector<double> base_priority;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<bool> occupied;
    std::vector<bool> checked;
    std::vector<DCR> decided;
    std::unique_ptr<TrajLNS> traj;
    std::mt19937 rng{0};
};

SchedulerState scheduler_state;
PlannerState planner_state;

constexpr int kIronBucketRows = 8;
constexpr int kIronBucketCols = 8;
constexpr int kIronCandidateTarget = 12;
constexpr int kIronAgeCreditDivisor = 20;
constexpr int kIronMaxAgeCredit = 48;
constexpr int kIronGuideBuildCap = 24;
constexpr int kIronGuideRepairCap = 6;
constexpr int kIronGuideDeviationThreshold = 24;
constexpr int kIronGuideRepairSlackMs = 40;
constexpr int kIronGuideRetryCooldown = 200;
constexpr int kIronLocalRepairCap = 8;
constexpr int kIronLocalRepairWindow = 4;
constexpr int kIronLocalRepairSlackMs = 35;
constexpr int kIronLocalRepairReservationRadius = 12;

struct TaskCandidate
{
    int agent = -1;
    int task = -1;
    int score = std::numeric_limits<int>::max();
    int pickup = std::numeric_limits<int>::max();
};

struct IronPIBTCandidate
{
    int location = -1;
    int heuristic = std::numeric_limits<int>::max();
    int soft_penalty = 0;
    unsigned int tie_breaker = 0;
};

int iron_time(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(env->curr_timestep, env->system_timestep);
}

bool same_iron_signature(const SharedEnvironment* env,
                         const std::string& map_name,
                         int rows,
                         int cols)
{
    return env != nullptr &&
           env->map_name == map_name &&
           env->rows == rows &&
           env->cols == cols;
}

int bucket_id_for_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->rows <= 0 || env->cols <= 0 || location < 0)
        return 0;

    const int row = std::max(0, std::min(env->rows - 1, location / env->cols));
    const int col = std::max(0, std::min(env->cols - 1, location % env->cols));
    const int bucket_row =
        std::max(0, std::min(kIronBucketRows - 1, row * kIronBucketRows / env->rows));
    const int bucket_col =
        std::max(0, std::min(kIronBucketCols - 1, col * kIronBucketCols / env->cols));
    return bucket_row * kIronBucketCols + bucket_col;
}

bool task_is_schedulable(const SharedEnvironment* env, int task_id)
{
    if (env == nullptr)
        return false;
    const auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end())
        return false;
    const Task& task = it->second;
    return task.t_completed < 0 &&
           task.idx_next_loc < static_cast<int>(task.locations.size()) &&
           task.agent_assigned == -1;
}

int task_next_location(const SharedEnvironment* env, int task_id)
{
    const auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end())
        return -1;
    const Task& task = it->second;
    if (task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return -1;
    }
    return task.locations[task.idx_next_loc];
}

int task_remaining_route_cost(const SharedEnvironment* env, int task_id)
{
    const auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end())
        return std::numeric_limits<int>::max() / 4;

    const Task& task = it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
        return 0;

    int total = 0;
    int current = task.locations[task.idx_next_loc];
    for (int idx = task.idx_next_loc + 1;
         idx < static_cast<int>(task.locations.size());
         idx++)
    {
        const int next = task.locations[idx];
        total += DefaultPlanner::get_h(
            const_cast<SharedEnvironment*>(env), current, next);
        current = next;
    }
    return total;
}

int task_age_credit(const SharedEnvironment* env, int task_id)
{
    const auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.t_revealed < 0)
        return 0;
    const int age = std::max(0, iron_time(env) - it->second.t_revealed);
    return std::min(kIronMaxAgeCredit, age / kIronAgeCreditDivisor);
}

int task_route_priority(const SharedEnvironment* env, int task_id)
{
    const int route = task_remaining_route_cost(env, task_id);
    return route - task_age_credit(env, task_id);
}

int next_guide_location(const TrajLNS& traj, int agent, int current_location)
{
    if (agent < 0 ||
        agent >= static_cast<int>(traj.trajs.size()) ||
        traj.trajs[agent].size() <= 1)
    {
        return -1;
    }

    const auto& guide = traj.trajs[agent];
    for (int idx = 0; idx + 1 < static_cast<int>(guide.size()); idx++)
    {
        if (guide[idx] == current_location)
            return guide[idx + 1];
    }
    return -1;
}

bool guide_path_matches_task(const TrajLNS& traj, int agent)
{
    return agent >= 0 &&
           agent < static_cast<int>(traj.trajs.size()) &&
           agent < static_cast<int>(traj.tasks.size()) &&
           !traj.trajs[agent].empty() &&
           traj.trajs[agent].back() == traj.tasks[agent];
}

int guide_path_deviation(TrajLNS& traj, int agent, int current_location)
{
    if (!guide_path_matches_task(traj, agent) ||
        agent >= static_cast<int>(traj.traj_dists.size()) ||
        traj.traj_dists[agent].empty())
    {
        return 0;
    }

    return DefaultPlanner::get_source_2_path(
               traj.traj_dists[agent],
               traj.env,
               current_location,
               &(traj.neighbors))
        .first;
}

State rollout_next_state(const State& state,
                         Action action,
                         const SharedEnvironment* env);

bool has_local_repair_slack(const TimePoint& deadline)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               deadline - std::chrono::steady_clock::now())
               .count() >= kIronLocalRepairSlackMs;
}

long long local_repair_state_key(int location, int orientation, int time_index)
{
    return (static_cast<long long>(time_index) << 32) ^
           (static_cast<long long>(orientation & 0xF) << 28) ^
           static_cast<unsigned int>(location);
}

struct LocalRepairNode
{
    State state;
    int time_index = 0;
    int g = 0;
    int f = 0;
    int parent = -1;
    Action action = Action::W;
};

struct LocalRepairOpenEntry
{
    int f = 0;
    int node_index = -1;
    bool operator<(const LocalRepairOpenEntry& other) const
    {
        if (f != other.f)
            return f > other.f;
        return node_index > other.node_index;
    }
};

int grid_manhattan(const SharedEnvironment* env, int lhs, int rhs)
{
    if (env == nullptr || lhs < 0 || rhs < 0)
        return std::numeric_limits<int>::max() / 4;
    const int lhs_row = lhs / env->cols;
    const int lhs_col = lhs % env->cols;
    const int rhs_row = rhs / env->cols;
    const int rhs_col = rhs % env->cols;
    return std::abs(lhs_row - rhs_row) + std::abs(lhs_col - rhs_col);
}

struct BaselineStepPrediction
{
    Action action = Action::W;
    State next_state;
    int remaining_distance = 0;
};

int local_repair_goal_heuristic(SharedEnvironment* env,
                                int location,
                                int goal)
{
    if (goal < 0 || env == nullptr)
        return 0;
    return DefaultPlanner::get_h(env, location, goal);
}

int local_repair_step_cost(SharedEnvironment* env,
                           int goal,
                           const State& from,
                           const State& to,
                           Action action)
{
    int cost = 1;
    if (action == Action::W && from.location != goal)
        cost += 3;
    if ((action == Action::CR || action == Action::CCR) && from.location != goal)
        cost += 1;
    if (to.location >= 0 &&
        to.location < static_cast<int>(planner_state.location_pressure.size()))
    {
        cost += planner_state.location_pressure[to.location] / 6;
    }
    return cost;
}

int iron_movement_direction(const SharedEnvironment* env, int from, int to)
{
    if (env == nullptr || from == to)
        return -1;
    const int diff = to - from;
    if (diff == 1)
        return 0;
    if (diff == env->cols)
        return 1;
    if (diff == -1)
        return 2;
    if (diff == -env->cols)
        return 3;
    return -1;
}

int iron_turn_distance(int from_orientation, int to_orientation)
{
    if (from_orientation < 0 || to_orientation < 0)
        return 0;
    const int delta = (to_orientation - from_orientation + 4) % 4;
    if (delta == 0)
        return 0;
    if (delta == 2)
        return 2;
    return 1;
}

bool iron_guide_matches_task(const TrajLNS& traj, int agent)
{
    return agent >= 0 &&
           agent < static_cast<int>(traj.trajs.size()) &&
           agent < static_cast<int>(traj.tasks.size()) &&
           !traj.trajs[agent].empty() &&
           traj.trajs[agent].back() == traj.tasks[agent];
}

int iron_gp_h(TrajLNS& traj, int agent, int location)
{
    if (agent < 0 ||
        agent >= static_cast<int>(traj.tasks.size()) ||
        location < 0)
    {
        return std::numeric_limits<int>::max() / 4;
    }

    if (iron_guide_matches_task(traj, agent) &&
        agent < static_cast<int>(traj.traj_dists.size()) &&
        !traj.traj_dists[agent].empty())
    {
        return DefaultPlanner::get_dist_2_path(
            traj.traj_dists[agent],
            traj.env,
            location,
            &(traj.neighbors));
    }

    if (!DefaultPlanner::is_large_map(traj.env) &&
        !traj.heuristics[traj.tasks[agent]].empty())
    {
        return DefaultPlanner::get_heuristic(
            traj.heuristics[traj.tasks[agent]],
            traj.env,
            location,
            &(traj.neighbors));
    }

    return DefaultPlanner::manhattanDistance(location, traj.tasks[agent], traj.env);
}

int iron_step_penalty(TrajLNS& traj, int agent, int from, int to)
{
    if (traj.env == nullptr ||
        agent < 0 ||
        agent >= static_cast<int>(traj.tasks.size()) ||
        from < 0 ||
        to < 0 ||
        from >= static_cast<int>(traj.env->map.size()) ||
        to >= static_cast<int>(traj.env->map.size()))
    {
        return 0;
    }

    const int goal = traj.tasks[agent];
    if (to == from)
    {
        int penalty = goal == from ? 0 : 24;
        if (from < static_cast<int>(planner_state.location_pressure.size()))
            penalty += planner_state.location_pressure[from] * 2;
        return penalty;
    }

    int penalty = 0;
    const int expected_next =
        agent < static_cast<int>(planner_state.guide_next.size()) ?
            planner_state.guide_next[agent] : -1;
    if (expected_next >= 0 && to != expected_next)
        penalty += 8;

    const int guide_deviation =
        agent < static_cast<int>(planner_state.guide_deviation.size()) ?
            planner_state.guide_deviation[agent] : 0;
    if (expected_next >= 0 && to == expected_next && guide_deviation > 12)
        penalty = std::max(0, penalty - 3);

    const int orientation =
        agent < static_cast<int>(traj.env->start_states.size()) ?
            traj.env->start_states[agent].orientation : -1;
    const int direction = iron_movement_direction(traj.env, from, to);
    penalty += iron_turn_distance(orientation, direction) * 3;

    if (to < static_cast<int>(planner_state.clearance_penalty.size()))
        penalty += planner_state.clearance_penalty[to] * 2;
    if (to < static_cast<int>(planner_state.location_pressure.size()))
        penalty += planner_state.location_pressure[to] * 3;

    const bool endpoint_goal =
        agent < static_cast<int>(planner_state.goal_endpoint.size()) &&
        planner_state.goal_endpoint[agent] != 0;
    if (endpoint_goal && to != goal)
        penalty += 4;

    if (agent >= 0 &&
        agent < static_cast<int>(planner_state.local_repair_prefix.size()) &&
        planner_state.local_repair_prefix[agent].size() >= 2 &&
        planner_state.local_repair_prefix[agent][0] == from)
    {
        const int preferred_next = planner_state.local_repair_prefix[agent][1];
        if (to == preferred_next)
            penalty = std::max(0, penalty - 18);
        else if (to != from)
            penalty += 12;
        else
            penalty += 16;
    }

    return penalty;
}

bool iron_causal_pibt(int current_agent,
                      int higher_agent,
                      std::vector<State>& prev_states,
                      std::vector<State>& next_states,
                      std::vector<int>& prev_decision,
                      std::vector<int>& decision,
                      std::vector<bool>& occupied,
                      TrajLNS& traj)
{
    assert(next_states[current_agent].location == -1);

    const int previous_location = prev_states[current_agent].location;
    const int previous_orientation = prev_states[current_agent].orientation;
    const int forward_locations[4] = {
        previous_location + 1,
        previous_location + traj.env->cols,
        previous_location - 1,
        previous_location - traj.env->cols};
    const int forward_location = forward_locations[previous_orientation];

    assert(previous_location >= 0 &&
           previous_location < static_cast<int>(traj.env->map.size()));

    if (higher_agent == -1)
        occupied[previous_location] = true;

    std::vector<int> neighbor_locations;
    DefaultPlanner::getNeighborLocs(
        &(traj.neighbors), neighbor_locations, previous_location);

    std::vector<IronPIBTCandidate> candidates;
    candidates.reserve(neighbor_locations.size() + 1);
    for (int neighbor : neighbor_locations)
    {
        assert(DefaultPlanner::validateMove(previous_location, neighbor, traj.env));
        candidates.push_back(
            {neighbor,
             iron_gp_h(traj, current_agent, neighbor),
             iron_step_penalty(traj, current_agent, previous_location, neighbor),
             static_cast<unsigned int>(planner_state.rng())});
    }

    candidates.push_back(
        {previous_location,
         iron_gp_h(traj, current_agent, previous_location),
         iron_step_penalty(traj, current_agent, previous_location, previous_location),
         static_cast<unsigned int>(planner_state.rng())});

    std::sort(
        candidates.begin(),
        candidates.end(),
        [&](const IronPIBTCandidate& lhs, const IronPIBTCandidate& rhs) {
            const int lhs_score = lhs.heuristic + lhs.soft_penalty / 6;
            const int rhs_score = rhs.heuristic + rhs.soft_penalty / 6;
            if (lhs_score != rhs_score)
                return lhs_score < rhs_score;
            if (lhs.soft_penalty != rhs.soft_penalty)
                return lhs.soft_penalty < rhs.soft_penalty;
            if (lhs.location == forward_location && rhs.location != forward_location)
                return true;
            if (lhs.location != forward_location && rhs.location == forward_location)
                return false;
            return lhs.tie_breaker < rhs.tie_breaker;
        });

    for (const IronPIBTCandidate& candidate : candidates)
    {
        const int next_location = candidate.location;
        if (next_location < 0)
            continue;
        if (occupied[next_location] &&
            !(higher_agent == -1 && previous_location == next_location))
        {
            continue;
        }
        assert(DefaultPlanner::validateMove(
            previous_location, next_location, traj.env));
        if (decision[next_location] != -1)
            continue;
        if (higher_agent != -1 &&
            prev_decision[next_location] == higher_agent)
        {
            continue;
        }

        next_states[current_agent] = State(next_location, -1, -1);
        decision[next_location] = current_agent;

        if (prev_decision[next_location] != -1 &&
            next_states[prev_decision[next_location]].location == -1)
        {
            const int lower_agent = prev_decision[next_location];
            if (!iron_causal_pibt(
                    lower_agent,
                    current_agent,
                    prev_states,
                    next_states,
                    prev_decision,
                    decision,
                    occupied,
                    traj))
            {
                continue;
            }
        }

        return true;
    }

    next_states[current_agent] = State(previous_location, -1, -1);
    decision[previous_location] = current_agent;
    return false;
}

BaselineStepPrediction predict_baseline_step(SharedEnvironment* env, int agent)
{
    BaselineStepPrediction prediction;
    if (env == nullptr ||
        agent < 0 ||
        agent >= env->num_of_agents)
    {
        return prediction;
    }

    const State current = env->start_states[agent];
    prediction.next_state = current;

    if (env->goal_locations[agent].empty())
        return prediction;

    const int goal = env->goal_locations[agent].front().first;
    prediction.remaining_distance = DefaultPlanner::get_h(env, current.location, goal);

    const int guide_next =
        agent < static_cast<int>(planner_state.guide_next.size()) ?
            planner_state.guide_next[agent] : -1;
    const int clearance =
        current.location >= 0 &&
                current.location < static_cast<int>(planner_state.clearance_penalty.size()) ?
            planner_state.clearance_penalty[current.location] : 0;
    const int endpoint_goal =
        agent < static_cast<int>(planner_state.goal_endpoint.size()) ?
            planner_state.goal_endpoint[agent] : 0;

    const std::array<Action, 4> actions = {
        Action::W, Action::CR, Action::CCR, Action::FW};

    long long best_score = std::numeric_limits<long long>::max();
    Action best_action = Action::W;
    State best_state = current;

    for (Action action : actions)
    {
        State next = rollout_next_state(current, action, env);
        if (action == Action::FW && next.location == current.location)
            continue;

        long long score = 0;
        const int next_distance = DefaultPlanner::get_h(env, next.location, goal);
        score += static_cast<long long>(next_distance) * 32;
        score += static_cast<long long>(
                     local_repair_step_cost(env, goal, current, next, action)) *
                 12;

        if (guide_next >= 0 && guide_next != next.location)
        {
            if (action == Action::W)
                score += 28;
            else
                score += 12;
        }

        if (action == Action::W && current.location != goal)
            score += 24 + prediction.remaining_distance * 2;

        if (action != Action::FW && next_distance >= prediction.remaining_distance)
            score += 6;

        if (next.location >= 0 &&
            next.location < static_cast<int>(planner_state.location_pressure.size()))
        {
            score += static_cast<long long>(
                         planner_state.location_pressure[next.location]) *
                     4;
        }

        if (endpoint_goal != 0 && action == Action::W && current.location != goal)
            score += 10;

        score += clearance;

        if (score < best_score ||
            (score == best_score && next_distance < DefaultPlanner::get_h(env, best_state.location, goal)))
        {
            best_score = score;
            best_action = action;
            best_state = next;
        }
    }

    prediction.action = best_action;
    prediction.next_state = best_state;
    return prediction;
}

BaselineStepPrediction predict_baseline_step_from_state(
    SharedEnvironment* env,
    int agent,
    const State& current)
{
    BaselineStepPrediction prediction;
    if (env == nullptr ||
        agent < 0 ||
        agent >= env->num_of_agents)
    {
        prediction.next_state = current;
        return prediction;
    }

    prediction.next_state = current;

    if (env->goal_locations[agent].empty())
        return prediction;

    const int goal = env->goal_locations[agent].front().first;
    prediction.remaining_distance = DefaultPlanner::get_h(env, current.location, goal);

    const int guide_next =
        agent < static_cast<int>(planner_state.guide_next.size()) ?
            planner_state.guide_next[agent] : -1;
    const int clearance =
        current.location >= 0 &&
                current.location < static_cast<int>(planner_state.clearance_penalty.size()) ?
            planner_state.clearance_penalty[current.location] : 0;
    const int endpoint_goal =
        agent < static_cast<int>(planner_state.goal_endpoint.size()) ?
            planner_state.goal_endpoint[agent] : 0;

    const std::array<Action, 4> actions = {
        Action::W, Action::CR, Action::CCR, Action::FW};

    long long best_score = std::numeric_limits<long long>::max();
    Action best_action = Action::W;
    State best_state = current;

    for (Action action : actions)
    {
        State next = rollout_next_state(current, action, env);
        if (action == Action::FW && next.location == current.location)
            continue;

        long long score = 0;
        const int next_distance = DefaultPlanner::get_h(env, next.location, goal);
        score += static_cast<long long>(next_distance) * 32;
        score += static_cast<long long>(
                     local_repair_step_cost(env, goal, current, next, action)) *
                 12;

        if (guide_next >= 0 && guide_next != next.location)
        {
            if (action == Action::W)
                score += 28;
            else
                score += 12;
        }

        if (action == Action::W && current.location != goal)
            score += 24 + prediction.remaining_distance * 2;

        if (action != Action::FW && next_distance >= prediction.remaining_distance)
            score += 6;

        if (next.location >= 0 &&
            next.location < static_cast<int>(planner_state.location_pressure.size()))
        {
            score += static_cast<long long>(
                         planner_state.location_pressure[next.location]) *
                     4;
        }

        if (endpoint_goal != 0 && action == Action::W && current.location != goal)
            score += 10;

        score += clearance;

        if (score < best_score ||
            (score == best_score &&
             next_distance < DefaultPlanner::get_h(env, best_state.location, goal)))
        {
            best_score = score;
            best_action = action;
            best_state = next;
        }
    }

    prediction.action = best_action;
    prediction.next_state = best_state;
    return prediction;
}

void predict_baseline_prefix(SharedEnvironment* env,
                             int agent,
                             int window,
                             std::vector<int>& prefix)
{
    prefix.clear();
    if (env == nullptr ||
        agent < 0 ||
        agent >= env->num_of_agents ||
        window <= 0)
    {
        return;
    }

    State current = env->start_states[agent];
    prefix.push_back(current.location);
    for (int step = 0; step < window; step++)
    {
        const BaselineStepPrediction prediction =
            predict_baseline_step_from_state(env, agent, current);
        current = prediction.next_state;
        prefix.push_back(current.location);
    }
}

bool local_repair_reservation_conflict(
    int time_index,
    int from,
    int to,
    const std::vector<std::unordered_set<int>>& reserved_vertices,
    const std::vector<std::unordered_set<long long>>& reserved_edges)
{
    if (time_index + 1 < static_cast<int>(reserved_vertices.size()) &&
        reserved_vertices[time_index + 1].count(to) > 0)
    {
        return true;
    }

    if (time_index < static_cast<int>(reserved_edges.size()))
    {
        const long long reverse_edge =
            (static_cast<long long>(to) << 32) ^
            static_cast<unsigned int>(from);
        if (reserved_edges[time_index].count(reverse_edge) > 0)
            return true;
    }

    return false;
}

bool local_repair_search_agent(
    SharedEnvironment* env,
    int agent,
    int window,
    const std::vector<std::unordered_set<int>>& reserved_vertices,
    const std::vector<std::unordered_set<long long>>& reserved_edges,
    std::vector<int>& prefix)
{
    prefix.clear();
    if (env == nullptr ||
        agent < 0 ||
        agent >= env->num_of_agents ||
        env->goal_locations[agent].empty())
    {
        return false;
    }

    const int goal = env->goal_locations[agent].front().first;
    const State start = env->start_states[agent];

    std::vector<LocalRepairNode> nodes;
    nodes.reserve(256);
    std::priority_queue<LocalRepairOpenEntry> open;
    std::unordered_map<long long, int> best_g;
    best_g.reserve(512);

    nodes.push_back(
        {start,
         0,
         0,
         local_repair_goal_heuristic(env, start.location, goal),
         -1,
         Action::W});
    open.push({nodes[0].f, 0});
    best_g.insert_or_assign(
        local_repair_state_key(start.location, start.orientation, 0), 0);

    int best_terminal = -1;
    int best_terminal_score = std::numeric_limits<int>::max();
    const std::array<Action, 4> actions = {
        Action::W, Action::CR, Action::CCR, Action::FW};

    while (!open.empty())
    {
        const LocalRepairOpenEntry top = open.top();
        open.pop();
        const LocalRepairNode& curr = nodes[top.node_index];
        const long long curr_key = local_repair_state_key(
            curr.state.location, curr.state.orientation, curr.time_index);
        auto best_it = best_g.find(curr_key);
        if (best_it == best_g.end() || best_it->second != curr.g)
            continue;

        if (curr.time_index == window)
        {
            const int terminal_score =
                curr.g + local_repair_goal_heuristic(env, curr.state.location, goal);
            if (terminal_score < best_terminal_score)
            {
                best_terminal = top.node_index;
                best_terminal_score = terminal_score;
            }
            continue;
        }

        for (Action action : actions)
        {
            State next = rollout_next_state(curr.state, action, env);
            if (action == Action::FW && next.location == curr.state.location)
                continue;

            if (local_repair_reservation_conflict(
                    curr.time_index,
                    curr.state.location,
                    next.location,
                    reserved_vertices,
                    reserved_edges))
            {
                continue;
            }

            const int next_g =
                curr.g + local_repair_step_cost(env, goal, curr.state, next, action);
            const int next_time = curr.time_index + 1;
            const long long key = local_repair_state_key(
                next.location, next.orientation, next_time);
            auto next_best_it = best_g.find(key);
            if (next_best_it != best_g.end() && next_best_it->second <= next_g)
                continue;

            best_g.insert_or_assign(key, next_g);
            const int next_f =
                next_g + local_repair_goal_heuristic(env, next.location, goal);
            nodes.push_back({next, next_time, next_g, next_f, top.node_index, action});
            open.push({next_f, static_cast<int>(nodes.size()) - 1});
        }
    }

    if (best_terminal < 0)
        return false;

    std::vector<int> reversed_prefix;
    reversed_prefix.reserve(window + 1);
    int node_index = best_terminal;
    while (node_index >= 0)
    {
        reversed_prefix.push_back(nodes[node_index].state.location);
        node_index = nodes[node_index].parent;
    }
    std::reverse(reversed_prefix.begin(), reversed_prefix.end());
    if (static_cast<int>(reversed_prefix.size()) != window + 1)
        return false;

    prefix = std::move(reversed_prefix);
    return true;
}

void reserve_local_repair_prefix(
    const std::vector<int>& prefix,
    std::vector<std::unordered_set<int>>& reserved_vertices,
    std::vector<std::unordered_set<long long>>& reserved_edges)
{
    if (prefix.empty())
        return;

    for (int t = 0; t < static_cast<int>(prefix.size()); t++)
    {
        if (t < static_cast<int>(reserved_vertices.size()))
            reserved_vertices[t].insert(prefix[t]);
        if (t + 1 < static_cast<int>(prefix.size()) &&
            t < static_cast<int>(reserved_edges.size()))
        {
            const long long edge =
                (static_cast<long long>(prefix[t]) << 32) ^
                static_cast<unsigned int>(prefix[t + 1]);
            reserved_edges[t].insert(edge);
        }
    }
}

void collect_local_repair_agents(
    SharedEnvironment* env,
    const std::vector<double>& local_priority,
    const std::vector<BaselineStepPrediction>& baseline_predictions,
    std::vector<int>& selected_agents)
{
    selected_agents.clear();
    std::vector<std::pair<long long, int>> ranked;
    ranked.reserve(env->num_of_agents);

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
            continue;
        if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER &&
            !IronSolution2Lite::agent_is_active(agent))
        {
            continue;
        }

        const int current = env->start_states[agent].location;
        const int goal = env->goal_locations[agent].front().first;
        const int distance = DefaultPlanner::get_h(env, current, goal);
        if (distance <= 1)
            continue;

        const int pressure =
            current >= 0 && current < static_cast<int>(planner_state.location_pressure.size()) ?
                planner_state.location_pressure[current] : 0;
        const int deviation =
            agent < static_cast<int>(planner_state.guide_deviation.size()) ?
                planner_state.guide_deviation[agent] : 0;
        const int endpoint_penalty =
            agent < static_cast<int>(planner_state.goal_endpoint.size()) &&
                    planner_state.goal_endpoint[agent] != 0 ?
                8 : 0;
        const bool first_step_wait =
            agent < static_cast<int>(baseline_predictions.size()) &&
            baseline_predictions[agent].action == Action::W &&
            baseline_predictions[agent].remaining_distance > 6;
        const bool congested_wait =
            first_step_wait && (pressure >= 3 || deviation >= 2);
        const int wait_boost =
            congested_wait ?
                48 + baseline_predictions[agent].remaining_distance * 3 :
                0;
        const int seed_rank =
            DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER ?
                IronSolution2Lite::seed_rank(agent) :
                std::numeric_limits<int>::max();
        const int seed_bonus =
            seed_rank != std::numeric_limits<int>::max() ?
                256 - std::min(255, seed_rank * 12) :
                0;
        const long long score =
            static_cast<long long>(seed_bonus) +
            static_cast<long long>(deviation) * 32 +
            static_cast<long long>(pressure) * 16 +
            static_cast<long long>(distance) -
            endpoint_penalty +
            wait_boost +
            static_cast<long long>(local_priority[agent] * 8.0);
        ranked.emplace_back(-score, agent);
    }

    std::sort(ranked.begin(), ranked.end());
    const int repair_cap =
        DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER ?
            std::max(
                IronSolution2Lite::local_repair_cap(kIronLocalRepairCap),
                IronSolution2Lite::seed_agent_cap(kIronLocalRepairCap)) :
            kIronLocalRepairCap;
    const int limit = std::min(repair_cap, static_cast<int>(ranked.size()));
    for (int idx = 0; idx < limit; idx++)
        selected_agents.push_back(ranked[idx].second);
}

void compute_local_repair_prefixes(SharedEnvironment* env,
                                   const std::vector<double>& local_priority,
                                   int window,
                                   const TimePoint& deadline)
{
    planner_state.local_repair_window = 0;
    for (auto& prefix : planner_state.local_repair_prefix)
        prefix.clear();

    if (!has_local_repair_slack(deadline))
        return;

    const int repair_window =
        DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER ?
            std::max(
                IronSolution2Lite::local_repair_window_cap(kIronLocalRepairWindow),
                IronSolution2Lite::seed_window_cap(kIronLocalRepairWindow)) :
            kIronLocalRepairWindow;
    const int bounded_window = std::max(1, std::min(repair_window, window));
    std::vector<BaselineStepPrediction> baseline_predictions(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
        baseline_predictions[agent] = predict_baseline_step(env, agent);

    std::vector<int> selected_agents;
    collect_local_repair_agents(
        env, local_priority, baseline_predictions, selected_agents);
    if (selected_agents.empty())
        return;

    if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
    {
        std::stable_sort(
            selected_agents.begin(),
            selected_agents.end(),
            [&](int lhs, int rhs) {
                const int lhs_rank = IronSolution2Lite::seed_rank(lhs);
                const int rhs_rank = IronSolution2Lite::seed_rank(rhs);
                if (lhs_rank != rhs_rank)
                    return lhs_rank < rhs_rank;
                return local_priority[lhs] > local_priority[rhs];
            });
    }

    std::vector<bool> selected_mask(env->num_of_agents, false);
    for (int agent : selected_agents)
        selected_mask[agent] = true;

    std::vector<std::unordered_set<int>> reserved_vertices(bounded_window + 1);
    std::vector<std::unordered_set<long long>> reserved_edges(bounded_window);
    std::vector<int> reserved_prefix;
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (selected_mask[agent])
            continue;
        const int current = env->start_states[agent].location;
        const int predicted = baseline_predictions[agent].next_state.location;
        reserved_vertices[0].insert(current);
        bool reserve_prediction = false;
        for (int selected : selected_agents)
        {
            const int selected_location = env->start_states[selected].location;
            if (grid_manhattan(env, current, selected_location) <=
                    kIronLocalRepairReservationRadius ||
                grid_manhattan(env, predicted, selected_location) <=
                    kIronLocalRepairReservationRadius)
            {
                reserve_prediction = true;
                break;
            }
        }
        if (reserve_prediction)
        {
            if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
            {
                predict_baseline_prefix(env, agent, bounded_window, reserved_prefix);
                if (reserved_prefix.size() == static_cast<size_t>(bounded_window + 1))
                {
                    reserve_local_repair_prefix(
                        reserved_prefix,
                        reserved_vertices,
                        reserved_edges);
                }
                else
                {
                    reserved_vertices[1].insert(predicted);
                    if (predicted != current)
                    {
                        const long long edge =
                            (static_cast<long long>(current) << 32) ^
                            static_cast<unsigned int>(predicted);
                        reserved_edges[0].insert(edge);
                    }
                }
            }
            else
            {
                reserved_vertices[1].insert(predicted);
                if (predicted != current)
                {
                    const long long edge =
                        (static_cast<long long>(current) << 32) ^
                        static_cast<unsigned int>(predicted);
                    reserved_edges[0].insert(edge);
                }
            }
        }
        else
        {
            reserved_vertices[1].insert(current);
        }
    }

    for (int agent : selected_agents)
    {
        if (!has_local_repair_slack(deadline))
            break;

        std::vector<int> prefix;
        if (!local_repair_search_agent(
                env,
                agent,
                bounded_window,
                reserved_vertices,
                reserved_edges,
                prefix))
        {
            continue;
        }

        planner_state.local_repair_prefix[agent] = prefix;
        reserve_local_repair_prefix(prefix, reserved_vertices, reserved_edges);
    }

    planner_state.local_repair_window = bounded_window;
}

void shift_local_repair_prefixes()
{
    if (planner_state.local_repair_window <= 0)
        return;

    for (auto& prefix : planner_state.local_repair_prefix)
    {
        if (prefix.size() >= 2)
            prefix.erase(prefix.begin());
        else
            prefix.clear();
    }

    planner_state.local_repair_window =
        std::max(0, planner_state.local_repair_window - 1);
}

void sanitize_scheduler_state(SharedEnvironment* env)
{
    if (!same_iron_signature(
            env,
            scheduler_state.map_name,
            scheduler_state.rows,
            scheduler_state.cols))
    {
        scheduler_state = SchedulerState();
        scheduler_state.map_name = env->map_name;
        scheduler_state.rows = env->rows;
        scheduler_state.cols = env->cols;
    }

    scheduler_state.free_agents.insert(
        env->new_freeagents.begin(), env->new_freeagents.end());
    scheduler_state.free_tasks.insert(
        env->new_tasks.begin(), env->new_tasks.end());

    for (auto it = scheduler_state.free_agents.begin();
         it != scheduler_state.free_agents.end();)
    {
        const int agent = *it;
        if (agent < 0 ||
            agent >= env->num_of_agents ||
            agent >= static_cast<int>(env->curr_task_schedule.size()) ||
            env->curr_task_schedule[agent] != -1)
        {
            it = scheduler_state.free_agents.erase(it);
        }
        else
        {
            ++it;
        }
    }

    for (auto it = scheduler_state.free_tasks.begin();
         it != scheduler_state.free_tasks.end();)
    {
        if (!task_is_schedulable(env, *it))
            it = scheduler_state.free_tasks.erase(it);
        else
            ++it;
    }
}

void build_free_agent_buckets(
    const SharedEnvironment* env,
    std::array<std::vector<int>, kIronBucketRows * kIronBucketCols>& buckets)
{
    for (auto& bucket : buckets)
        bucket.clear();

    for (int agent : scheduler_state.free_agents)
    {
        const int location = env->curr_states[agent].location;
        buckets[bucket_id_for_location(env, location)].push_back(agent);
    }
}

void collect_candidate_agents(
    const SharedEnvironment* env,
    int task_id,
    const std::array<std::vector<int>, kIronBucketRows * kIronBucketCols>& buckets,
    std::vector<int>& candidates)
{
    candidates.clear();
    const int target = task_next_location(env, task_id);
    if (target < 0)
        return;

    const int target_bucket = bucket_id_for_location(env, target);
    const int origin_row = target_bucket / kIronBucketCols;
    const int origin_col = target_bucket % kIronBucketCols;

    std::unordered_set<int> seen;
    for (int radius = 0;
         radius < std::max(kIronBucketRows, kIronBucketCols) &&
         static_cast<int>(candidates.size()) < kIronCandidateTarget;
         radius++)
    {
        for (int row = std::max(0, origin_row - radius);
             row <= std::min(kIronBucketRows - 1, origin_row + radius);
             row++)
        {
            for (int col = std::max(0, origin_col - radius);
                 col <= std::min(kIronBucketCols - 1, origin_col + radius);
                 col++)
            {
                if (std::abs(row - origin_row) + std::abs(col - origin_col) != radius)
                    continue;

                const int bucket = row * kIronBucketCols + col;
                for (int agent : buckets[bucket])
                {
                    if (seen.insert(agent).second)
                        candidates.push_back(agent);
                }
            }
        }
    }
}

TaskCandidate best_candidate_for_task(
    const SharedEnvironment* env,
    int task_id,
    const std::vector<int>& candidates)
{
    TaskCandidate best;
    const int first = task_next_location(env, task_id);
    if (first < 0)
        return best;

    const int remaining_route = task_remaining_route_cost(env, task_id);
    const int age_credit = task_age_credit(env, task_id);

    for (int agent : candidates)
    {
        const int pickup =
            DefaultPlanner::get_h(
                const_cast<SharedEnvironment*>(env),
                env->curr_states[agent].location,
                first);
        const int score = pickup * 8 + remaining_route * 3 - age_credit;
        if (score < best.score ||
            (score == best.score && pickup < best.pickup) ||
            (score == best.score && pickup == best.pickup && agent < best.agent))
        {
            best.agent = agent;
            best.task = task_id;
            best.score = score;
            best.pickup = pickup;
        }
    }

    return best;
}

State rollout_next_state(const State& state,
                         Action action,
                         const SharedEnvironment* env)
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
        return next;

    int delta = 0;
    if (state.orientation == 0)
        delta = 1;
    else if (state.orientation == 1)
        delta = env->cols;
    else if (state.orientation == 2)
        delta = -1;
    else if (state.orientation == 3)
        delta = -env->cols;

    const int next_loc = state.location + delta;
    if (next_loc >= 0 &&
        next_loc < static_cast<int>(env->map.size()) &&
        DefaultPlanner::validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

void ensure_planner_initialized(SharedEnvironment* env)
{
    const bool signature_changed =
        !planner_state.initialized ||
        !same_iron_signature(
            env,
            planner_state.map_name,
            planner_state.rows,
            planner_state.cols) ||
        planner_state.agents != env->num_of_agents;

    if (!signature_changed)
        return;

    planner_state = PlannerState();
    planner_state.initialized = true;
    planner_state.map_name = env->map_name;
    planner_state.rows = env->rows;
    planner_state.cols = env->cols;
    planner_state.agents = env->num_of_agents;

    planner_state.decision.assign(env->map.size(), -1);
    planner_state.prev_decision.assign(env->map.size(), -1);
    planner_state.ids.resize(env->num_of_agents);
    planner_state.dummy_goals.assign(env->num_of_agents, -1);
    planner_state.last_goal.assign(env->num_of_agents, -1);
    planner_state.priority_goal.assign(env->num_of_agents, -1);
    planner_state.last_guide_attempt_goal.assign(env->num_of_agents, -1);
    planner_state.guide_retry_timestep.assign(env->num_of_agents, 0);
    planner_state.guide_next.assign(env->num_of_agents, -1);
    planner_state.guide_deviation.assign(env->num_of_agents, 0);
    planner_state.goal_endpoint.assign(env->num_of_agents, 0);
    planner_state.location_pressure.assign(env->map.size(), 0);
    planner_state.clearance_penalty.assign(env->map.size(), 0);
    planner_state.local_repair_prefix.assign(env->num_of_agents, {});
    planner_state.local_repair_window = 0;
    planner_state.priority.assign(env->num_of_agents, 0.0);
    planner_state.base_priority.assign(env->num_of_agents, 0.0);
    planner_state.prev_states.resize(env->num_of_agents);
    planner_state.next_states.resize(env->num_of_agents);
    planner_state.occupied.assign(env->map.size(), false);
    planner_state.checked.assign(env->num_of_agents, false);
    planner_state.decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

    DefaultPlanner::init_heuristics(env);
    planner_state.traj =
        std::make_unique<TrajLNS>(
            env, DefaultPlanner::global_heuristictable, DefaultPlanner::global_neighbors);
    planner_state.traj->init_mem();
    planner_state.clearance_penalty = DefaultPlanner::build_clearance_penalty(env);

    for (int agent = 0; agent < env->num_of_agents; agent++)
        planner_state.ids[agent] = agent;

    std::shuffle(
        planner_state.ids.begin(),
        planner_state.ids.end(),
        planner_state.rng);
    for (int idx = 0; idx < static_cast<int>(planner_state.ids.size()); idx++)
    {
        const int agent = planner_state.ids[idx];
        const double value =
            static_cast<double>(planner_state.ids.size() - idx) /
            static_cast<double>(planner_state.ids.size() + 1);
        planner_state.priority[agent] = value;
        planner_state.base_priority[agent] = value;
    }
}

void initialize_dummy_goals(SharedEnvironment* env)
{
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (planner_state.dummy_goals[agent] < 0)
            planner_state.dummy_goals[agent] = env->start_states[agent].location;
    }
}

void setup_episode_state(SharedEnvironment* env, std::vector<double>& local_priority)
{
    std::fill(
        planner_state.prev_decision.begin(),
        planner_state.prev_decision.end(),
        -1);

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
        {
            planner_state.traj->tasks[agent] = planner_state.dummy_goals[agent];
            planner_state.last_goal[agent] = -1;
            planner_state.priority_goal[agent] = -1;
            planner_state.last_guide_attempt_goal[agent] = -1;
            planner_state.guide_retry_timestep[agent] = 0;
            local_priority[agent] = planner_state.base_priority[agent];
            planner_state.goal_endpoint[agent] = 0;
            if (!planner_state.traj->trajs[agent].empty())
            {
                DefaultPlanner::remove_traj(*planner_state.traj, agent);
                planner_state.traj->trajs[agent].clear();
            }
            planner_state.traj->traj_dists[agent] = DefaultPlanner::Dist2Path();
        }
        else
        {
            const int goal = env->goal_locations[agent].front().first;
            planner_state.traj->tasks[agent] = goal;
            if (planner_state.priority_goal[agent] != goal)
            {
                local_priority[agent] = planner_state.base_priority[agent];
                planner_state.priority_goal[agent] = goal;
            }
            else
            {
                local_priority[agent] = local_priority[agent] + 1.0;
            }
            planner_state.goal_endpoint[agent] =
                planner_state.traj->neighbors[goal].size() == 1 ? 1 : 0;
        }

        planner_state.prev_states[agent] = env->start_states[agent];
        planner_state.next_states[agent] = State();
        planner_state.prev_decision[env->start_states[agent].location] = agent;

        if (planner_state.decided[agent].loc == -1)
            planner_state.decided[agent].loc = env->start_states[agent].location;
        if (planner_state.prev_states[agent].location == planner_state.decided[agent].loc)
            planner_state.decided[agent].state = DONE::DONE;
        if (planner_state.decided[agent].state == DONE::NOT_DONE)
        {
            planner_state.decision[planner_state.decided[agent].loc] = agent;
            planner_state.next_states[agent] =
                State(planner_state.decided[agent].loc, -1, -1);
        }
    }
}

void refresh_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
{
    std::fill(
        planner_state.prev_decision.begin(),
        planner_state.prev_decision.end(),
        -1);

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
        {
            planner_state.traj->tasks[agent] = planner_state.dummy_goals[agent];
            local_priority[agent] = planner_state.base_priority[agent];
            planner_state.priority_goal[agent] = -1;
            planner_state.goal_endpoint[agent] = 0;
        }
        else
        {
            const int goal = env->goal_locations[agent].front().first;
            planner_state.traj->tasks[agent] = goal;
            if (planner_state.priority_goal[agent] != goal)
            {
                local_priority[agent] = planner_state.base_priority[agent];
                planner_state.priority_goal[agent] = goal;
            }
            planner_state.goal_endpoint[agent] =
                planner_state.traj->neighbors[goal].size() == 1 ? 1 : 0;
        }

        planner_state.prev_states[agent] = env->start_states[agent];
        planner_state.next_states[agent] = State();
        planner_state.prev_decision[env->start_states[agent].location] = agent;

        if (planner_state.prev_states[agent].location == planner_state.decided[agent].loc)
            planner_state.decided[agent].state = DONE::DONE;
        if (planner_state.decided[agent].state == DONE::NOT_DONE)
        {
            planner_state.decision[planner_state.decided[agent].loc] = agent;
            planner_state.next_states[agent] =
                State(planner_state.decided[agent].loc, -1, -1);
        }
    }
}

void refresh_iron_scoring_context(SharedEnvironment* env, int step_index)
{
    std::fill(
        planner_state.location_pressure.begin(),
        planner_state.location_pressure.end(),
        0);

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        const int location = env->start_states[agent].location;
        if (location < 0 || location >= static_cast<int>(env->map.size()))
            continue;

        planner_state.location_pressure[location] += 2;
        std::vector<int> neighbors;
        DefaultPlanner::getNeighborLocs(
            &(planner_state.traj->neighbors), neighbors, location);
        for (int neighbor : neighbors)
            planner_state.location_pressure[neighbor] += 1;
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        const int current = env->start_states[agent].location;
        planner_state.guide_next[agent] =
            next_guide_location(*planner_state.traj, agent, current);

        planner_state.guide_deviation[agent] =
            guide_path_deviation(*planner_state.traj, agent, current);

    }

}

bool has_valid_guide_path(int agent)
{
    return agent >= 0 &&
           agent < static_cast<int>(planner_state.traj->trajs.size()) &&
           !planner_state.traj->trajs[agent].empty() &&
           planner_state.traj->trajs[agent].back() == planner_state.traj->tasks[agent];
}

int guide_deviation(int agent, int current_location)
{
    if (agent < 0 ||
        agent >= static_cast<int>(planner_state.traj->traj_dists.size()) ||
        planner_state.traj->traj_dists[agent].empty())
    {
        return std::numeric_limits<int>::max() / 4;
    }

    return DefaultPlanner::get_source_2_path(
               planner_state.traj->traj_dists[agent],
               planner_state.traj->env,
               current_location,
               &(planner_state.traj->neighbors))
        .first;
}

bool has_repair_slack(const TimePoint& deadline)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               deadline - std::chrono::steady_clock::now())
               .count() >= kIronGuideRepairSlackMs;
}

bool guide_attempt_is_cooling_down(SharedEnvironment* env, int agent, int goal)
{
    if (agent < 0 || agent >= env->num_of_agents)
        return false;
    return planner_state.last_guide_attempt_goal[agent] == goal &&
           iron_time(env) < planner_state.guide_retry_timestep[agent];
}

void collect_sparse_guide_builds(SharedEnvironment* env,
                                 std::vector<int>& build_agents)
{
    build_agents.clear();
    std::vector<std::pair<int, int>> priorities;
    priorities.reserve(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
            continue;
        if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER &&
            !IronSolution2Lite::agent_is_active(agent))
        {
            continue;
        }

        const int goal = planner_state.traj->tasks[agent];
        if (planner_state.last_goal[agent] == goal &&
            has_valid_guide_path(agent))
        {
            continue;
        }
        if (guide_attempt_is_cooling_down(env, agent, goal))
            continue;

        const int distance = DefaultPlanner::get_h(
            env, env->start_states[agent].location, goal);
        const int changed_goal_bonus =
            planner_state.last_goal[agent] != goal ? 1000000 : 0;
        priorities.emplace_back(-(changed_goal_bonus - distance), agent);
    }

    std::sort(priorities.begin(), priorities.end());
    const int build_cap =
        DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER ?
            IronSolution2Lite::guide_build_cap(kIronGuideBuildCap) :
            kIronGuideBuildCap;
    const int limit =
        std::min(build_cap, static_cast<int>(priorities.size()));
    for (int idx = 0; idx < limit; idx++)
        build_agents.push_back(priorities[idx].second);
}

void collect_local_repair_agents(SharedEnvironment* env,
                                 std::vector<int>& repair_agents)
{
    repair_agents.clear();
    std::vector<std::pair<int, int>> priorities;
    priorities.reserve(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty() || !has_valid_guide_path(agent))
            continue;
        if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER &&
            !IronSolution2Lite::agent_is_active(agent))
        {
            continue;
        }

        const int deviation =
            guide_deviation(agent, env->start_states[agent].location);
        if (deviation <= kIronGuideDeviationThreshold)
            continue;

        priorities.emplace_back(-deviation, agent);
    }

    std::sort(priorities.begin(), priorities.end());
    const int repair_cap =
        DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER ?
            IronSolution2Lite::guide_repair_cap(kIronGuideRepairCap) :
            kIronGuideRepairCap;
    const int limit =
        std::min(repair_cap, static_cast<int>(priorities.size()));
    for (int idx = 0; idx < limit; idx++)
        repair_agents.push_back(priorities[idx].second);
}

void rebuild_sparse_guide(TrajLNS& traj, int agent, const TimePoint& deadline)
{
    const int goal = traj.tasks[agent];
    planner_state.last_guide_attempt_goal[agent] = goal;
    if (!traj.trajs[agent].empty())
        DefaultPlanner::remove_traj(traj, agent);
    traj.trajs[agent].clear();
    traj.traj_dists[agent] = DefaultPlanner::Dist2Path();
    if (DefaultPlanner::update_traj(traj, agent, &deadline))
    {
        planner_state.last_goal[agent] = traj.tasks[agent];
        planner_state.guide_retry_timestep[agent] = 0;
    }
    else
    {
        planner_state.guide_retry_timestep[agent] =
            iron_time(traj.env) + kIronGuideRetryCooldown;
    }
}

void refresh_static_guidance(SharedEnvironment* env, const TimePoint& deadline)
{
    if (planner_state.traj == nullptr)
        return;

    std::vector<int> build_agents;
    collect_sparse_guide_builds(env, build_agents);
    for (int agent : build_agents)
    {
        if (std::chrono::steady_clock::now() >= deadline)
            break;
        rebuild_sparse_guide(*planner_state.traj, agent, deadline);
    }

    if (!has_repair_slack(deadline))
        return;

    std::vector<int> repair_agents;
    collect_local_repair_agents(env, repair_agents);
    for (int agent : repair_agents)
    {
        if (std::chrono::steady_clock::now() >= deadline)
            break;
        rebuild_sparse_guide(*planner_state.traj, agent, deadline);
    }
}

void run_pibt_step(SharedEnvironment* env,
                   std::vector<double>& local_priority,
                   std::vector<Action>& one_step_actions)
{
    std::sort(
        planner_state.ids.begin(),
        planner_state.ids.end(),
        [&](int lhs, int rhs) {
            const bool lhs_disabled = planner_state.goal_endpoint[lhs] != 0;
            const bool rhs_disabled = planner_state.goal_endpoint[rhs] != 0;
            if (lhs_disabled != rhs_disabled)
                return rhs_disabled;
            return local_priority[lhs] > local_priority[rhs];
        });

    std::fill(
        planner_state.occupied.begin(),
        planner_state.occupied.end(),
        false);

    for (int agent : planner_state.ids)
    {
        if (planner_state.decided[agent].state == DONE::NOT_DONE)
            continue;
        if (planner_state.next_states[agent].location == -1)
        {
            iron_causal_pibt(
                agent,
                -1,
                planner_state.prev_states,
                planner_state.next_states,
                planner_state.prev_decision,
                planner_state.decision,
                planner_state.occupied,
                *planner_state.traj);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int agent : planner_state.ids)
    {
        if (planner_state.next_states[agent].location != -1)
            planner_state.decision[planner_state.next_states[agent].location] = -1;
        if (planner_state.next_states[agent].location >= 0)
        {
            planner_state.decided[agent] =
                DCR({planner_state.next_states[agent].location, DONE::NOT_DONE});
        }
        one_step_actions[agent] = DefaultPlanner::getAction(
            planner_state.prev_states[agent],
            planner_state.decided[agent].loc,
            env);
        planner_state.checked[agent] = false;
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (!planner_state.checked[agent] &&
            one_step_actions[agent] == Action::FW)
        {
            DefaultPlanner::moveCheck(
                agent,
                planner_state.checked,
                planner_state.decided,
                one_step_actions,
                planner_state.prev_decision);
        }
    }

    planner_state.prev_states = planner_state.next_states;
}

void append_actions_and_rollout(SharedEnvironment* env,
                                std::vector<std::vector<Action>>& actions,
                                const std::vector<Action>& one_step_actions)
{
    for (int agent = 0; agent < env->num_of_agents; agent++)
        actions[agent].push_back(one_step_actions[agent]);

    std::vector<State> rolled_states(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        rolled_states[agent] =
            rollout_next_state(env->start_states[agent], one_step_actions[agent], env);
    }
    env->start_states = rolled_states;
    env->curr_timestep += 1;
}

} // namespace

void initialize_scheduler(int, SharedEnvironment* env)
{
    if (DefaultPlanner::USE_IRON_0_SCHEDULER)
    {
        Iron0Scheduler::initialize(0, env);
        return;
    }

    if (DefaultPlanner::USE_IRON_1_SCHEDULER)
    {
        Iron1Scheduler::initialize(0, env);
        return;
    }

    if (DefaultPlanner::USE_IRON_11_SCHEDULER)
    {
        Iron11Scheduler::initialize(0, env);
        return;
    }

    scheduler_state = SchedulerState();
    if (env != nullptr)
    {
        scheduler_state.map_name = env->map_name;
        scheduler_state.rows = env->rows;
        scheduler_state.cols = env->cols;
    }
}

void plan_schedule(int time_limit,
                   std::vector<int>& proposed_schedule,
                   SharedEnvironment* env)
{
    if (DefaultPlanner::USE_IRON_0_SCHEDULER)
    {
        Iron0Scheduler::plan(time_limit, proposed_schedule, env);
        return;
    }

    if (DefaultPlanner::USE_IRON_1_SCHEDULER)
    {
        Iron1Scheduler::plan(time_limit, proposed_schedule, env);
        return;
    }

    if (DefaultPlanner::USE_IRON_11_SCHEDULER)
    {
        Iron11Scheduler::plan(time_limit, proposed_schedule, env);
        return;
    }

    if (env == nullptr)
        return;

    sanitize_scheduler_state(env);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    std::array<std::vector<int>, kIronBucketRows * kIronBucketCols> buckets;
    build_free_agent_buckets(env, buckets);

    std::vector<int> tasks(
        scheduler_state.free_tasks.begin(),
        scheduler_state.free_tasks.end());
    std::sort(
        tasks.begin(),
        tasks.end(),
        [&](int lhs, int rhs) {
            const int lhs_priority = task_route_priority(env, lhs);
            const int rhs_priority = task_route_priority(env, rhs);
            if (lhs_priority != rhs_priority)
                return lhs_priority < rhs_priority;
            return lhs < rhs;
        });

    std::vector<int> candidates;
    for (int task_id : tasks)
    {
        if (std::chrono::steady_clock::now() >= deadline)
            break;
        if (!scheduler_state.free_tasks.count(task_id))
            continue;

        collect_candidate_agents(env, task_id, buckets, candidates);
        if (candidates.empty())
            continue;

        const TaskCandidate best = best_candidate_for_task(env, task_id, candidates);
        if (best.agent < 0)
            continue;

        proposed_schedule[best.agent] = task_id;
        scheduler_state.free_agents.erase(best.agent);
        scheduler_state.free_tasks.erase(task_id);

        const int bucket = bucket_id_for_location(env, env->curr_states[best.agent].location);
        auto& bucket_agents = buckets[bucket];
        bucket_agents.erase(
            std::remove(bucket_agents.begin(), bucket_agents.end(), best.agent),
            bucket_agents.end());
    }

    for (int agent : scheduler_state.free_agents)
        proposed_schedule[agent] = -1;
}

void initialize_planner(int, SharedEnvironment* env)
{
    ensure_planner_initialized(env);
    if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
        IronSolution2Lite::initialize(0, env);
}

void plan_actions(int time_limit,
                  std::vector<std::vector<Action>>& actions,
                  SharedEnvironment* env,
                  int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
        return;

    ensure_planner_initialized(env);
    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
        return;

    const int effective_num_steps =
        DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER ?
            IronSolution2Lite::execution_window_cap(num_steps) :
            num_steps;
    if (effective_num_steps <= 0)
        return;

    if (env->start_states.size() != static_cast<size_t>(env->num_of_agents))
        env->start_states = env->curr_states;

    initialize_dummy_goals(env);

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint deadline =
        episode_start + std::chrono::milliseconds(std::max(0, time_limit));

    std::vector<double> local_priority = planner_state.priority;
    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DCR> original_decided = planner_state.decided;

    planner_state.decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));
    setup_episode_state(env, local_priority);
    planner_state.priority = local_priority;
    planner_state.local_repair_window = 0;
    if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
    {
        IronSolution2Lite::begin_episode(
            env,
            planner_state.base_priority,
            local_priority,
            planner_state.clearance_penalty);
    }
    refresh_iron_scoring_context(env, 0);
    if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
        compute_local_repair_prefixes(env, local_priority, effective_num_steps, deadline);

    bool guidance_applied = false;
    for (int step = 0; step < effective_num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= deadline)
            break;

        if (step > 0)
        {
            refresh_step_state(env, local_priority);
            if (!guidance_applied && has_repair_slack(deadline))
            {
                refresh_static_guidance(env, deadline);
                guidance_applied = true;
            }
        }

        refresh_iron_scoring_context(env, step);
        if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
        {
            IronSolution2Lite::refresh_step(
                env,
                step,
                planner_state.guide_deviation,
                planner_state.goal_endpoint,
                planner_state.location_pressure,
                planner_state.base_priority,
                local_priority,
                planner_state.clearance_penalty);
            compute_local_repair_prefixes(
                env,
                local_priority,
                effective_num_steps - step,
                deadline);
        }
        std::vector<Action> one_step_actions;
        run_pibt_step(env, local_priority, one_step_actions);
        append_actions_and_rollout(env, actions, one_step_actions);
        if (DefaultPlanner::USE_IRON_SOLUTION2_LITE_PLANNER)
            shift_local_repair_prefixes();
    }

    planner_state.priority = local_priority;
    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    planner_state.decided = original_decided;
}

} // namespace IronSILLMRuntime
