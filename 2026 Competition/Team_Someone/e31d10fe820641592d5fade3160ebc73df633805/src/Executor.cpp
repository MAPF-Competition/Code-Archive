#include "Executor.h"

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <numeric>

namespace {
bool contains_token(const std::string& text, const std::string& token)
{
    return text.find(token) != std::string::npos;
}
}

void Executor::initialize(int preprocess_time_limit)
{
    (void)preprocess_time_limit;
    tpg.clear();
    tpg.resize(env->map.size());
    previous_locations.assign(env->num_of_agents, -1);
    predicted_states.clear();
    wait_age.assign(env->num_of_agents, 0);
    location_owner.assign(env->map.size(), -1);
    cell_degree.assign(env->map.size(), 0);

    bool warehouse_like = false;
    bool sortation_like = false;
    bool random_like = false;
    if (executor_helpers::has_map_analysis())
    {
        const auto& analysis = executor_helpers::map_analysis();
        if (analysis.degree.size() == env->map.size())
        {
            cell_degree = analysis.degree;
        }
        warehouse_like = analysis.warehouse_like;
        sortation_like = analysis.sortation_like;
        random_like = analysis.random_like;
    }

    if (cell_degree.empty() || cell_degree.size() != env->map.size() ||
        std::all_of(cell_degree.begin(), cell_degree.end(), [](int value) { return value == 0; }))
    {
        cell_degree.assign(env->map.size(), 0);
        for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
        {
            if (env->map[loc] == 1)
            {
                continue;
            }
            const int row = loc / env->cols;
            const int col = loc % env->cols;
            int degree = 0;
            if (col + 1 < env->cols && env->map[loc + 1] == 0)
                degree++;
            if (row + 1 < env->rows && env->map[loc + env->cols] == 0)
                degree++;
            if (col - 1 >= 0 && env->map[loc - 1] == 0)
                degree++;
            if (row - 1 >= 0 && env->map[loc - env->cols] == 0)
                degree++;
            cell_degree[loc] = degree;
        }
    }

    const std::string& map_name = env->map_name;
    warehouse_like = warehouse_like || contains_token(map_name, "warehouse");
    sortation_like = sortation_like || contains_token(map_name, "sortation");
    random_like = random_like || contains_token(map_name, "random");

    if (warehouse_like || sortation_like || random_like)
    {
        strategy_mode = executor_helpers::StrategyMode::PriorityHold;
    }
    else
    {
        strategy_mode = executor_helpers::StrategyMode::ConvoyTurns;
    }
    preserve_waits = false;

    if (process_plan_type == APPEND_WINDOW)
    {
        window_size = env->min_planner_communication_time / (env->action_time * env->max_counter);
        if (window_size < 1)
        {
            window_size = 1;
        }
    }
    else if (process_plan_type == APPEND_ONE)
    {
        window_size = 1;
    }
    else
    {
        window_size = INT_MAX;
    }
}

int Executor::next_location_if_forward(int location, int orientation) const
{
    static const int move_x[4] = {1, 0, -1, 0};
    static const int move_y[4] = {0, 1, 0, -1};
    const int col = location % env->cols;
    const int row = location / env->cols;
    const int next_col = col + move_x[orientation];
    const int next_row = row + move_y[orientation];
    if (next_col < 0 || next_col >= env->cols || next_row < 0 || next_row >= env->rows)
    {
        return -1;
    }
    const int next = next_row * env->cols + next_col;
    if (next < 0 || next >= static_cast<int>(env->map.size()) || env->map[next] == 1)
    {
        return -1;
    }
    return next;
}

int Executor::get_cell_degree(int location) const
{
    if (location < 0 || location >= static_cast<int>(cell_degree.size()))
    {
        return 0;
    }
    return cell_degree[location];
}

int Executor::queue_size(int location) const
{
    if (location < 0 || location >= static_cast<int>(tpg.size()))
    {
        return 0;
    }
    return static_cast<int>(tpg[location].size());
}

int Executor::current_goal_location(int agent_id) const
{
    if (agent_id < 0 || agent_id >= static_cast<int>(env->goal_locations.size()))
    {
        return -1;
    }
    const auto& goals = env->goal_locations[agent_id];
    if (goals.empty())
    {
        return -1;
    }
    return goals.front().first;
}


bool Executor::can_enter_location_now(int agent_id, int location) const
{
    if (agent_id < 0 || agent_id >= env->num_of_agents || location < 0)
    {
        return false;
    }
    const auto& state = env->system_states[agent_id];
    if (state.delay.inDelay)
    {
        return false;
    }
    if (env->staged_actions[agent_id].empty())
    {
        return false;
    }
    if (env->staged_actions[agent_id].front() != Action::FW)
    {
        return false;
    }
    return next_location_if_forward(state.location, state.orientation) == location;
}

void Executor::refresh_location_owner()
{
    std::fill(location_owner.begin(), location_owner.end(), -1);
    for (int agent_id = 0; agent_id < static_cast<int>(env->system_states.size()); ++agent_id)
    {
        const int loc = env->system_states[agent_id].location;
        if (loc >= 0 && loc < static_cast<int>(location_owner.size()))
        {
            location_owner[loc] = agent_id;
        }
    }
}

long long Executor::priority_score(int agent_id) const
{
    const auto& state = env->system_states[agent_id];
    if (state.delay.inDelay)
    {
        return LLONG_MIN / 8 + wait_age[agent_id];
    }
    if (env->staged_actions[agent_id].empty())
    {
        return LLONG_MIN / 16 + wait_age[agent_id];
    }

    const Action front_action = env->staged_actions[agent_id].front();
    long long score = 0;
    score += std::min(wait_age[agent_id], 100000);

    const bool mid_action = state.counter.count > 0 && state.moveType != State::None && front_action != Action::W;
    if (mid_action)
    {
        score += 1000000000LL;
    }

    if (front_action == Action::FW)
    {
        const int curr_location = state.location;
        const int next_location = next_location_if_forward(curr_location, state.orientation);
        const int curr_deg = get_cell_degree(curr_location);
        const int next_deg = get_cell_degree(next_location);
        const int curr_queue = queue_size(curr_location);

        if (next_location == current_goal_location(agent_id))
        {
            score += 20000000LL;
        }
        score += 500000LL * std::max(0, curr_queue - 1);
        if (curr_deg <= 2)
        {
            score += 200000LL;
        }
        if (next_deg <= 2 && curr_deg > 2)
        {
            score -= 20000LL;
        }
        if (env->staged_actions[agent_id].size() >= 2)
        {
            const Action second_action = env->staged_actions[agent_id][1];
            if (second_action == Action::FW)
            {
                score += 15000LL;
            }
            else if (second_action == Action::W)
            {
                score -= 30000LL;
            }
            else
            {
                score -= 5000LL;
            }
        }
        else if (next_deg <= 2)
        {
            score -= 15000LL;
        }
    }
    else if (front_action == Action::CR || front_action == Action::CCR)
    {
        score += 10000000LL;
    }
    else if (front_action == Action::W)
    {
        score -= 100000LL;
    }

    return score * 10000LL - agent_id;
}

std::vector<int> Executor::build_decision_order() const
{
    std::vector<int> order(env->num_of_agents);
    std::iota(order.begin(), order.end(), 0);
    if (!executor_helpers::use_priority_order(strategy_mode))
    {
        return order;
    }

    std::stable_sort(order.begin(), order.end(), [this](int lhs, int rhs) {
        return priority_score(lhs) > priority_score(rhs);
    });
    return order;
}

bool Executor::should_hold_bottleneck_entry(int agent_id) const
{
    if (!executor_helpers::hold_bottleneck_entries(strategy_mode))
    {
        return false;
    }
    if (agent_id < 0 || agent_id >= env->num_of_agents || env->staged_actions[agent_id].empty())
    {
        return false;
    }

    const auto& state = env->system_states[agent_id];
    if (state.delay.inDelay)
    {
        return false;
    }

    const Action front_action = env->staged_actions[agent_id].front();
    if (front_action != Action::FW)
    {
        return false;
    }
    if (state.counter.count > 0 && state.moveType != State::None)
    {
        return false;
    }

    const int curr_location = state.location;
    const int next_location = next_location_if_forward(curr_location, state.orientation);
    if (next_location < 0)
    {
        return false;
    }
    if (next_location == current_goal_location(agent_id))
    {
        return false;
    }

    const int curr_deg = get_cell_degree(curr_location);
    const int next_deg = get_cell_degree(next_location);
    if (curr_deg <= 2 || next_deg > 2)
    {
        return false;
    }
    if (queue_size(curr_location) > 1)
    {
        return false;
    }

    if (env->staged_actions[agent_id].size() >= 2 && env->staged_actions[agent_id][1] == Action::FW)
    {
        return false;
    }

    const int exit_location = next_location_if_forward(next_location, state.orientation);
    if (exit_location < 0)
    {
        return false;
    }

    const int occupying_agent = (exit_location < static_cast<int>(location_owner.size())) ? location_owner[exit_location] : -1;
    if (occupying_agent < 0)
    {
        return false;
    }

    const auto& blocker_state = env->system_states[occupying_agent];
    if (blocker_state.delay.inDelay)
    {
        return true;
    }
    if (env->staged_actions[occupying_agent].empty())
    {
        return true;
    }
    if (env->staged_actions[occupying_agent].front() != Action::FW)
    {
        return true;
    }

    const int blocker_next = next_location_if_forward(blocker_state.location, blocker_state.orientation);
    return blocker_next == next_location;
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    (void)sync_time_limit;

    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    auto curr_states = predicted_states;

    if (env->system_timestep == 0)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            const int start_location = env->curr_states[i].location;
            if (start_location >= 0 && start_location < static_cast<int>(tpg.size()))
            {
                tpg[start_location].push_back(i);
            }
            previous_locations[i] = env->system_states[i].location;
        }
    }

    const std::vector<std::vector<Action>> plan = plan_struct.actions;
    if (plan.empty())
    {
        return predicted_states;
    }

    const int horizon = std::min(static_cast<int>(plan.front().size()), window_size);
    for (int timestep = 0; timestep < horizon; timestep++)
    {
        for (int i = 0; i < static_cast<int>(plan.size()); i++)
        {
            Action action = Action::NA;
            if (timestep < static_cast<int>(plan[i].size()))
            {
                action = plan[i][timestep];
            }

            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (action == Action::FW)
            {
                new_location = next_location_if_forward(curr_states[i].location, curr_states[i].orientation);
                if (new_location >= 0 && new_location < static_cast<int>(tpg.size()))
                {
                    tpg[new_location].push_back(i);
                }
            }
            else if (action == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (action == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation + 3) % 4;
            }

            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep += 1;
            curr_states[i] = predicted_states[i];

            if (action != Action::NA && (preserve_waits || action != Action::W))
            {
                staged_actions[i].push_back(action);
            }
        }
    }
    return predicted_states;
}

void Executor::sync_tpg_with_system_state()
{
    for (int i = 0; i < static_cast<int>(env->system_states.size()); i++)
    {
        const int prev_location = previous_locations[i];
        const int curr_location = env->system_states[i].location;
        if (prev_location < 0 || prev_location >= static_cast<int>(tpg.size()))
        {
            previous_locations[i] = curr_location;
            continue;
        }

        if (prev_location == curr_location)
        {
            continue;
        }

        auto& queue = tpg[prev_location];
        if (!queue.empty() && queue.front() == i)
        {
            queue.pop_front();
        }
        else
        {
            auto it = std::find(queue.begin(), queue.end(), i);
            if (it != queue.end())
            {
                queue.erase(it);
            }
        }
        previous_locations[i] = curr_location;
    }
}

int Executor::find_first_visitor(int location) const
{
    if (location < 0 || location >= static_cast<int>(tpg.size()) || tpg[location].empty())
    {
        return -1;
    }
    return tpg[location].front();
}

int Executor::find_second_visitor(int location) const
{
    if (location < 0 || location >= static_cast<int>(tpg.size()))
    {
        return -1;
    }
    const auto& queue = tpg[location];
    if (queue.size() < 2)
    {
        return -1;
    }
    auto it = queue.begin();
    ++it;
    return *it;
}

bool Executor::can_follow_in_convoy(int agent_id, int blocking_agent_id) const
{
    if (blocking_agent_id < 0 || blocking_agent_id >= env->num_of_agents || blocking_agent_id == agent_id)
    {
        return false;
    }

    const auto& follower_state = env->system_states[agent_id];
    const auto& blocker_state = env->system_states[blocking_agent_id];
    if (blocker_state.delay.inDelay)
    {
        return false;
    }
    if (env->staged_actions[blocking_agent_id].empty())
    {
        return false;
    }
    if (env->staged_actions[blocking_agent_id].front() != Action::FW)
    {
        return false;
    }

    const int follower_next = next_location_if_forward(follower_state.location, follower_state.orientation);
    if (follower_next != blocker_state.location)
    {
        return false;
    }

    if (!executor_helpers::allow_turning_convoy(strategy_mode) && follower_state.orientation != blocker_state.orientation)
    {
        return false;
    }

    const int blocker_next = next_location_if_forward(blocker_state.location, blocker_state.orientation);
    if (blocker_next < 0)
    {
        return false;
    }

    return true;
}

bool Executor::should_request_go(int agent_id, std::vector<int> & visit_state, std::vector<ExecutionCommand> & agent_command)
{
    const auto& state = env->system_states[agent_id];
    if (state.delay.inDelay)
    {
        return false;
    }
    if (env->staged_actions[agent_id].empty())
    {
        return false;
    }

    const Action front_action = env->staged_actions[agent_id].front();
    if (front_action == Action::NA)
    {
        return false;
    }

    if (state.counter.count > 0 && state.moveType != State::None && front_action != Action::W)
    {
        return true;
    }

    if (front_action != Action::FW)
    {
        return true;
    }

    if (executor_helpers::allow_all_forward(strategy_mode))
    {
        return true;
    }

    if (should_hold_bottleneck_entry(agent_id))
    {
        return false;
    }

    const int next_location = next_location_if_forward(state.location, state.orientation);
    const int occupying_agent = (next_location >= 0 && next_location < static_cast<int>(location_owner.size())) ? location_owner[next_location] : -1;

    if (next_location >= 0 && next_location < static_cast<int>(tpg.size()))
    {
        for (int queued_agent : tpg[next_location])
        {
            if (queued_agent == agent_id)
            {
                break;
            }
            if (queued_agent == occupying_agent)
            {
                continue;
            }
            if (!can_enter_location_now(queued_agent, next_location))
            {
                continue;
            }
            if (executor_helpers::allow_adaptive_overtake(strategy_mode))
            {
                if (!mcp(queued_agent, visit_state, agent_command))
                {
                    continue;
                }
            }
            return false;
        }
    }

    const int blocking_agent_id = find_first_visitor(next_location);
    if (blocking_agent_id < 0 || blocking_agent_id == agent_id)
    {
        return true;
    }

    if (!executor_helpers::allow_convoy(strategy_mode))
    {
        return false;
    }
    if (find_second_visitor(next_location) != agent_id)
    {
        if (!executor_helpers::allow_adaptive_overtake(strategy_mode))
        {
            return false;
        }
        if (occupying_agent != blocking_agent_id)
        {
            return false;
        }
    }
    if (!can_follow_in_convoy(agent_id, blocking_agent_id))
    {
        return false;
    }

    if (!mcp(blocking_agent_id, visit_state, agent_command))
    {
        return false;
    }
    return agent_command[blocking_agent_id] == ExecutionCommand::GO;
}

bool Executor::mcp(int agent_id, std::vector<int> & visit_state, std::vector<ExecutionCommand> & agent_command)
{
    if (visit_state[agent_id] == 2)
    {
        return agent_command[agent_id] == ExecutionCommand::GO;
    }
    if (visit_state[agent_id] == 1)
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }

    visit_state[agent_id] = 1;
    const bool go = should_request_go(agent_id, visit_state, agent_command);
    agent_command[agent_id] = go ? ExecutionCommand::GO : ExecutionCommand::STOP;
    visit_state[agent_id] = 2;
    return go;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    (void)exec_time_limit;
    agent_command.assign(env->num_of_agents, ExecutionCommand::STOP);
    sync_tpg_with_system_state();
    refresh_location_owner();

    std::vector<int> visit_state(env->num_of_agents, 0);
    const std::vector<int> order = build_decision_order();
    for (int agent_id : order)
    {
        if (visit_state[agent_id] == 0)
        {
            mcp(agent_id, visit_state, agent_command);
        }
    }

    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (agent_command[i] == ExecutionCommand::GO)
        {
            wait_age[i] = 0;
        }
        else if (wait_age[i] < INT_MAX)
        {
            wait_age[i] += 1;
        }
    }
}
