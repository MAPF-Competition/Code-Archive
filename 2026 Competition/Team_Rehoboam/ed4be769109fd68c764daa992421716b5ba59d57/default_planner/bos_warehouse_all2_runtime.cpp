#include "bos_warehouse_all2_runtime.h"

#include <algorithm>
#include <chrono>
#include <numeric>
#include <unordered_set>
#include <vector>

#include "const.h"
#include "flow.h"
#include "heuristics.h"
#include "map_strategy.h"
#include "pibt.h"
#include "planner.h"
#include "traffic_flow_price.h"
#include "TrajLNS.h"
#include "Types.h"
#include "utils.h"

namespace BosWarehouseAll2Runtime {
namespace {

using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;
using TimePoint = std::chrono::steady_clock::time_point;

struct PlannerState
{
    std::string map_name;
    int rows = 0;
    int cols = 0;
    int agents = 0;
    std::unique_ptr<DefaultPlanner::TrajLNS> traj;
    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<double> priority;
    std::vector<double> base_priority;
    std::vector<DefaultPlanner::DCR> decided;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<bool> occupied;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    std::mt19937 rng{0};
    int warehouse_refresh_cursor = 0;
};

PlannerState planner_state;

bool same_signature(const SharedEnvironment* env)
{
    return env != nullptr &&
           planner_state.traj != nullptr &&
           planner_state.map_name == env->map_name &&
           planner_state.rows == env->rows &&
           planner_state.cols == env->cols &&
           planner_state.agents == env->num_of_agents;
}

bool agent_has_goal(const SharedEnvironment* env, int agent)
{
    return env != nullptr &&
           agent >= 0 &&
           agent < static_cast<int>(env->goal_locations.size()) &&
           !env->goal_locations[agent].empty();
}

State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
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
    else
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

void initialize_dummy_goals_if_needed(SharedEnvironment* env)
{
    if (env->curr_timestep != 0)
        return;
    planner_state.dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
        planner_state.dummy_goals[i] = env->start_states[i].location;
}

int location_degree(const SharedEnvironment* env, int location)
{
    if (env == nullptr || location < 0 ||
        location >= static_cast<int>(env->map.size()) ||
        env->map[location] != 0)
    {
        return 0;
    }

    int degree = 0;
    const int candidates[4] = {
        location + 1,
        location + env->cols,
        location - 1,
        location - env->cols,
    };
    for (int next : candidates)
    {
        if (next >= 0 &&
            next < static_cast<int>(env->map.size()) &&
            DefaultPlanner::validateMove(location, next, env))
        {
            degree++;
        }
    }
    return degree;
}

bool is_boundary_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return true;
    const int row = location / env->cols;
    const int col = location % env->cols;
    return row == 0 || col == 0 || row + 1 == env->rows || col + 1 == env->cols;
}

std::vector<int> compute_local_reachable_distances(
    const SharedEnvironment* env,
    int start,
    int max_radius)
{
    std::vector<int> distances;
    if (env == nullptr ||
        start < 0 ||
        start >= static_cast<int>(env->map.size()) ||
        env->map[start] != 0 ||
        max_radius < 0)
    {
        return distances;
    }

    distances.assign(env->map.size(), -1);
    std::deque<int> open;
    distances[start] = 0;
    open.push_back(start);

    while (!open.empty())
    {
        const int current = open.front();
        open.pop_front();
        const int current_dist = distances[current];
        if (current_dist >= max_radius)
            continue;

        const int neighbors[4] = {
            current + 1,
            current + env->cols,
            current - 1,
            current - env->cols,
        };
        for (int next : neighbors)
        {
            if (next < 0 ||
                next >= static_cast<int>(env->map.size()) ||
                distances[next] != -1 ||
                !DefaultPlanner::validateMove(current, next, env))
            {
                continue;
            }

            distances[next] = current_dist + 1;
            open.push_back(next);
        }
    }

    return distances;
}

int select_city_idle_target(
    const SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context,
    const std::vector<unsigned char>& blocked_locations,
    int agent)
{
    const int current = env->curr_states[agent].location;
    constexpr int kSearchRadius = 10;
    const std::vector<int> local_distances =
        compute_local_reachable_distances(env, current, kSearchRadius);
    if (local_distances.empty())
        return current;

    int best = current;
    int best_score = INT_MAX;
    int best_dist = 0;
    for (int dr = -kSearchRadius; dr <= kSearchRadius; dr++)
    {
        const int row = current / env->cols + dr;
        if (row < 0 || row >= env->rows)
            continue;
        const int remaining = kSearchRadius - std::abs(dr);
        for (int dc = -remaining; dc <= remaining; dc++)
        {
            const int col = current % env->cols + dc;
            if (col < 0 || col >= env->cols)
                continue;
            const int candidate = row * env->cols + col;
            if (candidate < 0 ||
                candidate >= static_cast<int>(env->map.size()) ||
                env->map[candidate] != 0)
            {
                continue;
            }
            if (local_distances[candidate] < 0)
                continue;
            if (blocked_locations[candidate] && candidate != current)
                continue;

            const int degree = location_degree(env, candidate);
            if (degree <= 1)
                continue;

            const int dist = local_distances[candidate];
            const int location_price =
                DefaultPlanner::traffic_flow_location_price(traffic_context, candidate);
            int score = location_price * 8 + dist * 3;
            if (degree >= 3)
                score += 16;
            else
                score -= 4;
            if (is_boundary_location(env, candidate))
                score += 10;

            if (score < best_score || (score == best_score && dist < best_dist))
            {
                best = candidate;
                best_score = score;
                best_dist = dist;
            }
        }
    }
    return best;
}

int select_warehouse_idle_target(
    const SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context,
    const std::vector<unsigned char>& blocked_locations,
    int agent)
{
    const int current = env->curr_states[agent].location;
    constexpr int kSearchRadius = 10;
    const std::vector<int> local_distances =
        compute_local_reachable_distances(env, current, kSearchRadius);
    if (local_distances.empty())
        return current;

    int best = current;
    int best_score = INT_MAX;
    int best_dist = 0;
    for (int dr = -kSearchRadius; dr <= kSearchRadius; dr++)
    {
        const int row = current / env->cols + dr;
        if (row < 0 || row >= env->rows)
            continue;
        const int remaining = kSearchRadius - std::abs(dr);
        for (int dc = -remaining; dc <= remaining; dc++)
        {
            const int col = current % env->cols + dc;
            if (col < 0 || col >= env->cols)
                continue;
            const int candidate = row * env->cols + col;
            if (candidate < 0 ||
                candidate >= static_cast<int>(env->map.size()) ||
                env->map[candidate] != 0)
            {
                continue;
            }
            if (local_distances[candidate] < 0)
                continue;
            if (blocked_locations[candidate] && candidate != current)
                continue;

            const int degree = location_degree(env, candidate);
            if (degree <= 1)
                continue;

            const int dist = local_distances[candidate];
            const int location_price =
                DefaultPlanner::traffic_flow_location_price(traffic_context, candidate);
            int score = location_price * 8 + dist * 3;
            if (degree >= 3)
                score += 18;
            else
                score -= 4;
            if (is_boundary_location(env, candidate))
                score += 8;

            if (score < best_score || (score == best_score && dist < best_dist))
            {
                best = candidate;
                best_score = score;
                best_dist = dist;
            }
        }
    }
    return best;
}

void refresh_city_idle_goals(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.dummy_goals.resize(env->num_of_agents);
    std::vector<unsigned char> blocked_locations(env->map.size(), 0);
    for (const State& state : env->curr_states)
    {
        if (state.location >= 0 &&
            state.location < static_cast<int>(blocked_locations.size()))
        {
            blocked_locations[state.location] = 1;
        }
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        planner_state.dummy_goals[agent] = env->curr_states[agent].location;
        if (agent_has_goal(env, agent))
            continue;

        const int current = env->curr_states[agent].location;
        if (current >= 0 && current < static_cast<int>(blocked_locations.size()))
            blocked_locations[current] = 0;

        const int target =
            select_city_idle_target(env, traffic_context, blocked_locations, agent);
        planner_state.dummy_goals[agent] = target;
        if (target >= 0 && target < static_cast<int>(blocked_locations.size()))
            blocked_locations[target] = 1;
    }
}

void refresh_warehouse_idle_goals(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.dummy_goals.resize(env->num_of_agents);
    std::vector<unsigned char> blocked_locations(env->map.size(), 0);
    for (const State& state : env->curr_states)
    {
        if (state.location >= 0 &&
            state.location < static_cast<int>(blocked_locations.size()))
        {
            blocked_locations[state.location] = 1;
        }
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        planner_state.dummy_goals[agent] = env->curr_states[agent].location;
        if (agent_has_goal(env, agent))
            continue;

        const int current = env->curr_states[agent].location;
        if (current >= 0 && current < static_cast<int>(blocked_locations.size()))
            blocked_locations[current] = 0;

        const int target =
            select_warehouse_idle_target(env, traffic_context, blocked_locations, agent);
        planner_state.dummy_goals[agent] = target;
        if (target >= 0 && target < static_cast<int>(blocked_locations.size()))
            blocked_locations[target] = 1;
    }
}

void refresh_city_guidance_penalties(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    (void)env;
    (void)traffic_context;
}

void refresh_warehouse_guidance_penalties(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    (void)env;
    (void)traffic_context;
}

void ensure_initialized(SharedEnvironment* env)
{
    if (same_signature(env))
        return;

    planner_state = PlannerState();
    planner_state.map_name = env->map_name;
    planner_state.rows = env->rows;
    planner_state.cols = env->cols;
    planner_state.agents = env->num_of_agents;

    planner_state.priority.resize(env->num_of_agents);
    planner_state.base_priority.resize(env->num_of_agents);
    planner_state.decision.assign(env->map.size(), -1);
    planner_state.prev_decision.assign(env->map.size(), -1);
    planner_state.prev_states.resize(env->num_of_agents);
    planner_state.next_states.resize(env->num_of_agents);
    planner_state.decided.assign(
        env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    planner_state.occupied.assign(env->map.size(), false);
    planner_state.checked.assign(env->num_of_agents, false);
    planner_state.ids.resize(env->num_of_agents);
    planner_state.require_guide_path.assign(env->num_of_agents, false);
    planner_state.dummy_goals.assign(env->num_of_agents, -1);
    std::iota(planner_state.ids.begin(), planner_state.ids.end(), 0);

    DefaultPlanner::init_heuristics(env);
    planner_state.traj = std::make_unique<DefaultPlanner::TrajLNS>(
        env, DefaultPlanner::global_heuristictable, DefaultPlanner::global_neighbors);
    planner_state.traj->init_mem();

    std::shuffle(planner_state.ids.begin(), planner_state.ids.end(), planner_state.rng);
    for (int i = 0; i < static_cast<int>(planner_state.ids.size()); i++)
    {
        planner_state.priority[planner_state.ids[i]] =
            static_cast<double>(planner_state.ids.size() - i) /
            static_cast<double>(planner_state.ids.size() + 1);
    }
    planner_state.base_priority = planner_state.priority;
}

int warehouse_refresh_quota(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(64, std::min(160, env->num_of_agents / 20));
}

void collect_warehouse_refresh_agents(
    const SharedEnvironment* env,
    std::vector<int>& refresh_agents)
{
    refresh_agents.clear();
    if (env == nullptr || env->num_of_agents <= 0)
        return;

    const int quota = warehouse_refresh_quota(env);
    const int count = env->num_of_agents;
    const int start = planner_state.warehouse_refresh_cursor % count;

    auto scan = [&](bool active_only) {
        for (int offset = 0;
             offset < count &&
             static_cast<int>(refresh_agents.size()) < quota;
             offset++)
        {
            const int agent = (start + offset) % count;
            if (!planner_state.require_guide_path[agent])
                continue;
            if (agent_has_goal(env, agent) != active_only)
                continue;
            refresh_agents.push_back(agent);
        }
    };

    scan(true);
    scan(false);
    if (!refresh_agents.empty())
        planner_state.warehouse_refresh_cursor = (refresh_agents.back() + 1) % count;
}

void setup_episode_state(SharedEnvironment* env,
                         const TimePoint& flow_end_time,
                         std::vector<double>& local_priority)
{
    planner_state.prev_decision.assign(env->map.size(), -1);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (Clock::now() < flow_end_time)
        {
            for (int goal_index = 0;
                 goal_index < static_cast<int>(env->goal_locations[agent].size());
                 goal_index++)
            {
                const int goal_loc = env->goal_locations[agent][goal_index].first;
                if (planner_state.traj->heuristics.find(goal_loc) ==
                        planner_state.traj->heuristics.end() ||
                    planner_state.traj->heuristics[goal_loc].empty())
                {
                    DefaultPlanner::init_heuristic(
                        planner_state.traj->heuristics[goal_loc], env, goal_loc);
                }
            }
        }

        if (env->goal_locations[agent].empty())
        {
            planner_state.traj->tasks[agent] = planner_state.dummy_goals[agent];
            local_priority[agent] = planner_state.base_priority[agent];
        }
        else
        {
            planner_state.traj->tasks[agent] = env->goal_locations[agent].front().first;
        }

        planner_state.require_guide_path[agent] = false;
        if (planner_state.traj->trajs[agent].empty() ||
            planner_state.traj->trajs[agent].back() != planner_state.traj->tasks[agent])
        {
            planner_state.require_guide_path[agent] = true;
        }

        planner_state.prev_states[agent] = env->start_states[agent];
        planner_state.next_states[agent] = State();
        planner_state.prev_decision[env->start_states[agent].location] = agent;
        if (planner_state.decided[agent].loc == -1)
            planner_state.decided[agent].loc = env->start_states[agent].location;
        if (planner_state.prev_states[agent].location == planner_state.decided[agent].loc)
            planner_state.decided[agent].state = DefaultPlanner::DONE::DONE;
        if (planner_state.decided[agent].state == DefaultPlanner::DONE::NOT_DONE)
        {
            planner_state.decision[planner_state.decided[agent].loc] = agent;
            planner_state.next_states[agent] =
                State(planner_state.decided[agent].loc, -1, -1);
        }

        if (planner_state.require_guide_path[agent])
            local_priority[agent] = planner_state.base_priority[agent];
        else if (!env->goal_locations[agent].empty())
            local_priority[agent] += 1.0;

        if (!env->goal_locations[agent].empty() &&
            planner_state.traj->neighbors[env->start_states[agent].location].size() == 1)
        {
            local_priority[agent] += 10.0;
        }
    }
}

void update_guide_paths_once(SharedEnvironment* env, const TimePoint& flow_end_time)
{
    if (DefaultPlanner::is_warehouse_map(env))
    {
        std::vector<int> refresh_agents;
        collect_warehouse_refresh_agents(env, refresh_agents);
        for (int agent : refresh_agents)
        {
            if (Clock::now() > flow_end_time)
                break;
            std::vector<int> old_traj = planner_state.traj->trajs[agent];
            if (!planner_state.traj->trajs[agent].empty())
                DefaultPlanner::remove_traj(*planner_state.traj, agent);
            if (!DefaultPlanner::update_traj(*planner_state.traj, agent, &flow_end_time))
            {
                planner_state.traj->trajs[agent] = old_traj;
                if (!old_traj.empty())
                    DefaultPlanner::add_traj(*planner_state.traj, agent);
                break;
            }
        }
        return;
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (Clock::now() > flow_end_time)
            break;
        if (!planner_state.require_guide_path[agent])
            continue;

        std::vector<int> old_traj = planner_state.traj->trajs[agent];
        if (!planner_state.traj->trajs[agent].empty())
            DefaultPlanner::remove_traj(*planner_state.traj, agent);
        if (!DefaultPlanner::update_traj(*planner_state.traj, agent, &flow_end_time))
        {
            planner_state.traj->trajs[agent] = old_traj;
            if (!old_traj.empty())
                DefaultPlanner::add_traj(*planner_state.traj, agent);
            break;
        }
    }

    std::unordered_set<int> updated;
    DefaultPlanner::frank_wolfe(*planner_state.traj, updated, flow_end_time);
}

void refresh_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
{
    planner_state.prev_decision.assign(env->map.size(), -1);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
        {
            planner_state.traj->tasks[agent] = planner_state.dummy_goals[agent];
            local_priority[agent] = planner_state.base_priority[agent];
        }
        else
        {
            planner_state.traj->tasks[agent] = env->goal_locations[agent].front().first;
            local_priority[agent] += 1.0;
        }

        planner_state.prev_states[agent] = env->start_states[agent];
        planner_state.next_states[agent] = State();
        planner_state.prev_decision[env->start_states[agent].location] = agent;

        if (planner_state.prev_states[agent].location == planner_state.decided[agent].loc)
            planner_state.decided[agent].state = DefaultPlanner::DONE::DONE;
        if (planner_state.decided[agent].state == DefaultPlanner::DONE::NOT_DONE)
        {
            planner_state.decision[planner_state.decided[agent].loc] = agent;
            planner_state.next_states[agent] =
                State(planner_state.decided[agent].loc, -1, -1);
        }

        if (!env->goal_locations[agent].empty() &&
            planner_state.traj->neighbors[env->start_states[agent].location].size() == 1)
        {
            local_priority[agent] += 10.0;
        }
    }
}

void run_pibt_step(SharedEnvironment* env,
                   std::vector<double>& local_priority,
                   std::vector<Action>& one_step_actions)
{
    std::sort(planner_state.ids.begin(), planner_state.ids.end(), [&](int a, int b) {
        return local_priority[a] > local_priority[b];
    });

    std::fill(planner_state.occupied.begin(), planner_state.occupied.end(), false);
    for (int agent : planner_state.ids)
    {
        if (planner_state.decided[agent].state == DefaultPlanner::DONE::NOT_DONE)
            continue;
        if (planner_state.next_states[agent].location == -1)
        {
            DefaultPlanner::causalPIBT(agent,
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
    for (int id : planner_state.ids)
    {
        if (planner_state.next_states[id].location != -1)
            planner_state.decision[planner_state.next_states[id].location] = -1;
        if (planner_state.next_states[id].location >= 0)
        {
            planner_state.decided[id] =
                DefaultPlanner::DCR({planner_state.next_states[id].location,
                                     DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions[id] = DefaultPlanner::getAction(
            planner_state.prev_states[id], planner_state.decided[id].loc, env);
        planner_state.checked[id] = false;
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!planner_state.checked[id] && one_step_actions[id] == Action::FW)
        {
            DefaultPlanner::moveCheck(id,
                                      planner_state.checked,
                                      planner_state.decided,
                                      one_step_actions,
                                      planner_state.prev_decision);
        }
    }

    planner_state.prev_states = planner_state.next_states;
}

void append_actions_and_rollout_states(
    SharedEnvironment* env,
    std::vector<std::vector<Action>>& actions,
    const std::vector<Action>& one_step_actions)
{
    for (int aid = 0; aid < env->num_of_agents; aid++)
        actions[aid].push_back(one_step_actions[aid]);

    std::vector<State> rolled_states(env->num_of_agents);
    for (int aid = 0; aid < env->num_of_agents; aid++)
        rolled_states[aid] =
            rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
    env->start_states = rolled_states;
    env->curr_timestep += 1;
}

} // namespace

void initialize_planner(int, SharedEnvironment* env)
{
    if (env == nullptr)
        return;
    ensure_initialized(env);
}

void plan_actions(int time_limit,
                  std::vector<std::vector<Action>>& actions,
                  SharedEnvironment* env,
                  int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
        return;

    ensure_initialized(env);
    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
        return;

    if (env->start_states.size() != static_cast<size_t>(env->num_of_agents))
        env->start_states = env->curr_states;

    const auto episode_start = Clock::now();
    const TimePoint episode_deadline =
        episode_start + Milliseconds(std::max(0, time_limit));
    int pibt_time =
        DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0)
        pibt_time = 1;
    const int flow_budget_ms =
        std::max(0, time_limit -
                        std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps) -
                        DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    const TimePoint flow_end_time = episode_start + Milliseconds(flow_budget_ms);

    std::vector<double> local_priority = planner_state.priority;
    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = planner_state.decided;
    const DefaultPlanner::TrafficFlowPriceContext original_flow_context =
        DefaultPlanner::get_runtime_traffic_flow_price_context();

    planner_state.decided.assign(
        env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed(env);
    DefaultPlanner::TrafficFlowPriceContext flow_context =
        DefaultPlanner::build_traffic_flow_price_context(env, env->curr_states);
    DefaultPlanner::get_runtime_traffic_flow_price_context() = flow_context;

    if (DefaultPlanner::is_city_map(env))
    {
        refresh_city_idle_goals(env, flow_context);
        refresh_city_guidance_penalties(env, flow_context);
    }
    else
    {
        refresh_warehouse_idle_goals(env, flow_context);
        refresh_warehouse_guidance_penalties(env, flow_context);
    }

    setup_episode_state(env, flow_end_time, local_priority);
    update_guide_paths_once(env, flow_end_time);
    planner_state.priority = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (Clock::now() >= episode_deadline)
            break;

        std::vector<Action> one_step_actions;
        if (step > 0)
            refresh_step_state(env, local_priority);

        run_pibt_step(env, local_priority, one_step_actions);
        append_actions_and_rollout_states(env, actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    DefaultPlanner::get_runtime_traffic_flow_price_context() = original_flow_context;
    planner_state.decided = original_decided;
}

} // namespace BosWarehouseAll2Runtime
