#include "MAPFPlanner.h"

#include <Entry.h>

#include <algorithm>
#include <cassert>
#include <chrono>
#include <iostream>
#include <random>
#include <unordered_set>

// default planner includes
#include "const.h"
#include "flow.h"
#include "HighwayFlow.h"
#include "heuristics.h"
#include "pibt.h"
#include "planner.h"

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 *
 * This uses the copied MAPFPlanner initialization state for my_plan tests.
 *
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit
        - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
        - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    // DefaultPlanner::initialize(limit, env);
    // return;

    assert(env->num_of_agents != 0);

    priorities.resize(env->num_of_agents);
    decision.resize(env->map.size(), -1);
    prev_states.resize(env->num_of_agents);
    next_states.resize(env->num_of_agents);
    decided.resize(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    occupied.resize(env->map.size(), false);
    checked.resize(env->num_of_agents, false);
    ids.resize(env->num_of_agents);
    require_guide_path.resize(env->num_of_agents, false);
    for (int i = 0; i < ids.size(); i++)
    {
        ids[i] = i;
    }

    DefaultPlanner::init_heuristics(env);
    initialize_extra_weights();
    // 测试build_row_column_highway
    if (path_planning_method == "build_row_column_highway")
    {
        if (env->num_of_agents == 10000 || env->num_of_agents == 5000) {
            build_row_column_highway();
        }
    }
    mt1.seed(0);
    srand(0);

    new (&trajLNS) DefaultPlanner::TrajLNS(env, DefaultPlanner::global_heuristictable, DefaultPlanner::global_neighbors);
    trajLNS.init_mem();

    std::shuffle(ids.begin(), ids.end(), mt1);
    for (int i = 0; i < ids.size(); i++)
    {
        priorities[ids[i]] = ((double)(ids.size() - i)) / ((double)(ids.size() + 1));
    }
    initial_priorities = priorities;
}

std::tuple<int, int, int> MAPFPlanner::find_longest_zeros(const std::vector<int>& vec)
{
    int max_length = 0;
    int start_index = -1;
    int end_index = -1;
    int current_start = -1;
    int current_length = 0;

    for (int i = 0; i < static_cast<int>(vec.size()); i++)
    {
        if (vec[i] == 0)
        {
            if (current_length == 0)
            {
                current_start = i;
            }
            current_length++;
            if (current_length > max_length)
            {
                max_length = current_length;
                start_index = current_start;
                end_index = i;
            }
        }
        else
        {
            current_length = 0;
        }
    }

    return {max_length, start_index, end_index};
}

void MAPFPlanner::initialize_extra_weights()
{
    if (env == nullptr)
    {
        return;
    }
    extra_weights.assign(env->rows * env->cols, std::vector<int>(4, 0));
}

void MAPFPlanner::build_row_column_highway()
{
    if (env == nullptr || env->rows <= 2 || env->cols <= 2)
    {
        return;
    }
    if (extra_weights.size() != static_cast<size_t>(env->rows * env->cols))
    {
        initialize_extra_weights();
    }

    grid.assign(env->rows, std::vector<int>(env->cols, 1));
    for (int row = 0; row < env->rows; row++)
    {
        for (int col = 0; col < env->cols; col++)
        {
            int loc = row * env->cols + col;
            grid[row][col] = env->map[loc];
        }
    }

    std::vector<int> rows_longest_zeros(env->rows, 0);
    for (int row = 0; row < env->rows; row++)
    {
        auto [max_length, start_index, end_index] = find_longest_zeros(grid[row]);
        (void)start_index;
        (void)end_index;
        rows_longest_zeros[row] = max_length;
    }

    std::vector<int> passage_rows;
    for (int row = 1; row < env->rows - 1; row++)
    {
        if (rows_longest_zeros[row] > env->cols / 2 &&
            rows_longest_zeros[row - 1] < env->cols / 2 &&
            rows_longest_zeros[row + 1] < env->cols / 2)
        {
            passage_rows.emplace_back(row);
        }
    }

    for (int i = 0; i < static_cast<int>(passage_rows.size()); i++)
    {
        int row = passage_rows[i];
        for (int col = 1; col < env->cols - 1; col++)
        {
            int loc = row * env->cols + col;
            if (i % 2 == 0)
            {
                extra_weights[loc][2] = MAX_TIMESTEP;
            }
            else
            {
                extra_weights[loc][0] = MAX_TIMESTEP;
            }
        }
    }

    std::vector<int> columns_longest_zeros(env->cols, 0);
    for (int col = 0; col < env->cols; col++)
    {
        std::vector<int> each_column(env->rows, 1);
        for (int row = 0; row < env->rows; row++)
        {
            each_column[row] = grid[row][col];
        }
        auto [max_length, start_index, end_index] = find_longest_zeros(each_column);
        (void)start_index;
        (void)end_index;
        columns_longest_zeros[col] = max_length;
    }

    std::vector<int> passage_columns;
    for (int col = 1; col < env->cols - 1; col++)
    {
        if (columns_longest_zeros[col] > env->rows / 2 &&
            columns_longest_zeros[col - 1] < env->rows / 2 &&
            columns_longest_zeros[col + 1] < env->rows / 2)
        {
            passage_columns.emplace_back(col);
        }
    }

    for (int i = 0; i < static_cast<int>(passage_columns.size()); i++)
    {
        int col = passage_columns[i];
        for (int row = 1; row < env->rows - 1; row++)
        {
            int loc = row * env->cols + col;
            if (i % 2 == 0)
            {
                extra_weights[loc][3] = MAX_TIMESTEP;
            }
            else
            {
                extra_weights[loc][1] = MAX_TIMESTEP;
            }
        }
    }

    std::cout << "MAPFPlanner row-column highway enabled: rows="
              << passage_rows.size() << ", columns=" << passage_columns.size() << std::endl;
}

/**
 * Plans a path using the default planner implementation.
 *
 * @param time_limit The time limit allocated for planning (in milliseconds).
 * @param plan The plan object whose actions vector will be populated.
 */
void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    int limit = time_limit
        - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
        - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;

    // DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);

    my_plan(limit, plan.actions, min_plan_steps);
}

State MAPFPlanner::rollout_next_state_for_my_plan(const State& state, Action action) const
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
    {
        return next;
    }

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;

    int next_loc = state.location + delta;
    if (next_loc >= 0 && next_loc < env->map.size() && DefaultPlanner::validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

void MAPFPlanner::initialize_dummy_goals_if_needed_for_my_plan()
{
    if (env->curr_timestep != 0)
        return;
    dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        dummy_goals.at(i) = env->start_states.at(i).location;
    }
}

void MAPFPlanner::setup_multistep_episode_state_for_my_plan(TimePoint flow_end_time,
                                                            std::vector<double>& local_priority)
{
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (std::chrono::steady_clock::now() < flow_end_time)
        {
            for (int j = 0; j < env->goal_locations[i].size(); j++)
            {
                int goal_loc = env->goal_locations[i][j].first;
                if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                    trajLNS.heuristics[goal_loc].empty())
                {
                    DefaultPlanner::init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
                }
            }
        }

        if (env->goal_locations[i].empty())
        {
            trajLNS.tasks[i] = dummy_goals.at(i);
            local_priority[i] = initial_priorities[i];
        }
        else
        {
            trajLNS.tasks[i] = env->goal_locations[i].front().first;
        }

        require_guide_path[i] = false;
        if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
            require_guide_path[i] = true;

        assert(env->start_states[i].location >= 0);
        prev_states[i] = env->start_states[i];
        next_states[i] = State();
        prev_decision[env->start_states[i].location] = i;
        if (decided[i].loc == -1)
        {
            decided[i].loc = env->start_states[i].location;
            assert(decided[i].state == DefaultPlanner::DONE::DONE);
        }
        if (prev_states[i].location == decided[i].loc)
        {
            decided[i].state = DefaultPlanner::DONE::DONE;
        }
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (require_guide_path[i])
            local_priority[i] = initial_priorities[i];
        else if (!env->goal_locations[i].empty())
            local_priority[i] = local_priority[i] + 1;

        if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1)
        {
            local_priority[i] = local_priority[i] + 10;
        }
    }
}

void MAPFPlanner::update_guide_paths_once_for_my_plan(TimePoint flow_end_time)
{
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (std::chrono::steady_clock::now() > flow_end_time)
            break;
        if (require_guide_path[i])
        {
            std::vector<int> old_traj = trajLNS.trajs[i];
            if (!trajLNS.trajs[i].empty())
                DefaultPlanner::remove_traj(trajLNS, i);
            bool updated = path_planning_method == "build_row_column_highway"
                ? HighwayPlanner::update_traj(trajLNS, extra_weights, i, &flow_end_time)
                : DefaultPlanner::update_traj(trajLNS, i, &flow_end_time);
            if (!updated)
            {
                trajLNS.trajs[i] = old_traj;
                if (!old_traj.empty())
                {
                    DefaultPlanner::add_traj(trajLNS, i);
                }
                break;
            }
        }
    }

    std::unordered_set<int> updated;
    if (path_planning_method == "build_row_column_highway")
    {
        HighwayPlanner::frank_wolfe(trajLNS, extra_weights, updated, flow_end_time);
    }
    else
    {
        DefaultPlanner::frank_wolfe(trajLNS, updated, flow_end_time);
    }
}

void MAPFPlanner::refresh_multistep_step_state_for_my_plan(std::vector<double>& local_priority)
{
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (env->goal_locations[i].empty())
        {
            trajLNS.tasks[i] = dummy_goals.at(i);
            local_priority[i] = initial_priorities[i];
        }
        else
        {
            trajLNS.tasks[i] = env->goal_locations[i].front().first;
            local_priority[i] = local_priority[i] + 1;
        }

        assert(env->start_states[i].location >= 0);
        prev_states[i] = env->start_states[i];
        next_states[i] = State();
        prev_decision[env->start_states[i].location] = i;

        if (prev_states[i].location == decided[i].loc)
        {
            decided[i].state = DefaultPlanner::DONE::DONE;
        }
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1)
        {
            local_priority[i] = local_priority[i] + 10;
        }
    }
}

void MAPFPlanner::run_multistep_pibt_once_for_my_plan(std::vector<double>& local_priority,
                                                      std::vector<Action>& one_step_actions)
{
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return local_priority.at(a) > local_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i : ids)
    {
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            continue;
        }
        if (next_states[i].location == -1)
        {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            DefaultPlanner::causalPIBT(i, -1, prev_states, next_states,
                                       prev_decision, decision,
                                       occupied, trajLNS);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids)
    {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
        {
            decided.at(id) = DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions.at(id) = DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
        {
            DefaultPlanner::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    prev_states = next_states;
}

void MAPFPlanner::append_actions_and_rollout_states_for_my_plan(std::vector<std::vector<Action>>& actions,
                                                                const std::vector<Action>& one_step_actions)
{
    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        actions[aid].push_back(one_step_actions[aid]);
    }

    std::vector<State> rolled_states(env->num_of_agents);
    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        rolled_states[aid] = rollout_next_state_for_my_plan(env->start_states[aid], one_step_actions[aid]);
    }
    env->start_states = rolled_states;
    env->curr_timestep += 1;
}

void MAPFPlanner::my_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    int pibt_time = DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0)
    {
        pibt_time = 1;
    }
    const int flow_budget_ms = std::max(0, time_limit - std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps) - DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(flow_end_time, local_priority);
    update_guide_paths_once_for_my_plan(flow_end_time);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        run_multistep_pibt_once_for_my_plan(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}
