#include <algorithm>
#include <cassert>
#include <chrono>
#include <memory>
#include <random>
#include <unordered_set>

#include <Entry.h>

#include "const.h"
#include "flow.h"
#include "heuristics.h"
#include "pibt.h"
#include "TrajLNS.h"
#include "utils.h"

namespace {

struct GuidedPIBTCandidate
{
    int location;
    int heuristic;
    int warm_mismatch;
    int tie_breaker;
};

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
    {
        return next;
    }

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;

    const int next_loc = state.location + delta;
    if (next_loc >= 0 &&
        next_loc < static_cast<int>(env->map.size()) &&
        DefaultPlanner::validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

} // namespace

struct MAPFPlannerState
{
    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<double> p;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> p_copy;
    std::vector<bool> occupied;
    std::vector<DefaultPlanner::DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    std::unique_ptr<DefaultPlanner::TrajLNS> traj_lns;
    std::mt19937 mt;
    int last_plan_timestep = -1;
    std::vector<std::vector<State>> last_predicted_states_by_step;
    std::vector<std::vector<int>> last_decided_locs_by_step;
    std::vector<int> last_goal_locs;

    void initialize(int preprocess_time_limit, SharedEnvironment* env)
    {
        (void)preprocess_time_limit;

        assert(env != nullptr);
        assert(env->num_of_agents != 0);

        p.resize(env->num_of_agents);
        decision.assign(env->map.size(), -1);
        prev_decision.clear();
        prev_states.resize(env->num_of_agents);
        next_states.resize(env->num_of_agents);
        decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
        occupied.assign(env->map.size(), false);
        checked.assign(env->num_of_agents, false);
        ids.resize(env->num_of_agents);
        require_guide_path.assign(env->num_of_agents, false);

        for (int i = 0; i < static_cast<int>(ids.size()); i++)
        {
            ids[i] = i;
        }

        DefaultPlanner::init_heuristics(env);
        mt.seed(0);
        srand(0);

        traj_lns = std::make_unique<DefaultPlanner::TrajLNS>(
            env,
            DefaultPlanner::global_heuristictable,
            DefaultPlanner::global_neighbors);
        traj_lns->init_mem();

        std::shuffle(ids.begin(), ids.end(), mt);
        for (int i = 0; i < static_cast<int>(ids.size()); i++)
        {
            p[ids[i]] = static_cast<double>(ids.size() - i) /
                        static_cast<double>(ids.size() + 1);
        }
        p_copy = p;
        dummy_goals.clear();
        last_plan_timestep = -1;
        last_predicted_states_by_step.clear();
        last_decided_locs_by_step.clear();
        last_goal_locs.clear();
    }

    void plan(int time_limit,
              std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env,
              int num_steps)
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

        if (traj_lns == nullptr)
        {
            initialize(0, env);
        }

        const auto episode_start = std::chrono::steady_clock::now();
        const TimePoint episode_deadline =
            episode_start + std::chrono::milliseconds(std::max(0, time_limit));
        int pibt_time =
            DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
        if (pibt_time <= 0)
        {
            pibt_time = 1;
        }
        const int flow_budget_ms = std::max(
            0,
            time_limit -
                std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps) -
                DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
        const TimePoint flow_end_time =
            episode_start + std::chrono::milliseconds(flow_budget_ms);

        std::vector<double> local_priority = p;

        const std::vector<State> original_states = env->start_states;
        const int original_timestep = env->curr_timestep;
        const std::vector<DefaultPlanner::DCR> original_decided = decided;
        const std::vector<int> current_goal_locs = collect_current_goal_locs(env);
        std::vector<std::vector<State>> predicted_states_by_step;
        std::vector<std::vector<int>> decided_locs_by_step;
        predicted_states_by_step.push_back(env->start_states);

        decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

        initialize_dummy_goals_if_needed(env);
        setup_multistep_episode_state(env, flow_end_time, local_priority);
        update_guide_paths_once_for_multistep(env, flow_end_time);

        p = local_priority;

        for (int step = 0; step < num_steps; step++)
        {
            if (std::chrono::steady_clock::now() >= episode_deadline)
            {
                break;
            }

            std::vector<Action> one_step_actions;
            std::vector<int> one_step_decided_locs;
            const std::vector<int> warm_targets = build_warm_targets_for_current_step(env);
            if (step > 0)
            {
                refresh_multistep_step_state(env, local_priority);
            }
            run_multistep_pibt_once(
                env,
                local_priority,
                warm_targets,
                one_step_actions,
                one_step_decided_locs);
            append_actions_and_rollout_states(env, actions, one_step_actions);
            decided_locs_by_step.push_back(one_step_decided_locs);
            predicted_states_by_step.push_back(env->start_states);
        }

        last_plan_timestep = original_timestep;
        last_predicted_states_by_step = predicted_states_by_step;
        last_decided_locs_by_step = decided_locs_by_step;
        last_goal_locs = current_goal_locs;

        env->start_states = original_states;
        env->curr_timestep = original_timestep;
        decided = original_decided;
    }

private:
    int get_current_goal_loc(SharedEnvironment* env, int agent_id) const
    {
        if (agent_id < 0 || agent_id >= static_cast<int>(env->goal_locations.size()))
        {
            return -1;
        }
        if (env->goal_locations[agent_id].empty())
        {
            return -1;
        }
        return env->goal_locations[agent_id].front().first;
    }

    std::vector<int> collect_current_goal_locs(SharedEnvironment* env) const
    {
        std::vector<int> goals(env->num_of_agents, -1);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            goals[i] = get_current_goal_loc(env, i);
        }
        return goals;
    }

    std::vector<int> build_warm_targets_for_current_step(SharedEnvironment* env) const
    {
        std::vector<int> warm_targets(env->num_of_agents, -1);
        const int offset = env->curr_timestep - last_plan_timestep;
        if (last_plan_timestep < 0 ||
            offset < 0 ||
            offset >= static_cast<int>(last_decided_locs_by_step.size()) ||
            offset >= static_cast<int>(last_predicted_states_by_step.size()) ||
            last_goal_locs.size() != static_cast<size_t>(env->num_of_agents) ||
            last_decided_locs_by_step[offset].size() != static_cast<size_t>(env->num_of_agents) ||
            last_predicted_states_by_step[offset].size() != static_cast<size_t>(env->num_of_agents))
        {
            return warm_targets;
        }

        for (int i = 0; i < env->num_of_agents; i++)
        {
            const int current_goal = get_current_goal_loc(env, i);
            if (current_goal < 0 || current_goal != last_goal_locs[i])
            {
                continue;
            }

            const State& expected = last_predicted_states_by_step[offset][i];
            const State& current = env->start_states[i];
            if (expected.location != current.location ||
                expected.orientation != current.orientation)
            {
                continue;
            }

            const int target = last_decided_locs_by_step[offset][i];
            if (target < 0 || target >= static_cast<int>(env->map.size()))
            {
                continue;
            }
            if (target != current.location &&
                !DefaultPlanner::validateMove(current.location, target, env))
            {
                continue;
            }

            warm_targets[i] = target;
        }

        return warm_targets;
    }

    void initialize_dummy_goals_if_needed(SharedEnvironment* env)
    {
        if (env->curr_timestep != 0)
        {
            return;
        }

        dummy_goals.resize(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            dummy_goals.at(i) = env->start_states.at(i).location;
        }
    }

    void setup_multistep_episode_state(SharedEnvironment* env,
                                       TimePoint flow_end_time,
                                       std::vector<double>& local_priority)
    {
        prev_decision.assign(env->map.size(), -1);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (std::chrono::steady_clock::now() < flow_end_time)
            {
                for (int j = 0; j < static_cast<int>(env->goal_locations[i].size()); j++)
                {
                    const int goal_loc = env->goal_locations[i][j].first;
                    auto& heuristic = traj_lns->heuristics[goal_loc];
                    if (heuristic.empty())
                    {
                        DefaultPlanner::init_heuristic(heuristic, env, goal_loc);
                    }
                }
            }

            if (env->goal_locations[i].empty())
            {
                traj_lns->tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else
            {
                traj_lns->tasks[i] = env->goal_locations[i].front().first;
            }

            require_guide_path[i] = false;
            if (traj_lns->trajs[i].empty() ||
                traj_lns->trajs[i].back() != traj_lns->tasks[i])
            {
                require_guide_path[i] = true;
            }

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
            {
                local_priority[i] = p_copy[i];
            }
            else if (!env->goal_locations[i].empty())
            {
                local_priority[i] = local_priority[i] + 1;
            }

            if (!env->goal_locations[i].empty() &&
                traj_lns->neighbors[env->start_states[i].location].size() == 1)
            {
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    void update_guide_paths_once_for_multistep(SharedEnvironment* env,
                                               TimePoint flow_end_time)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (std::chrono::steady_clock::now() > flow_end_time)
            {
                break;
            }
            if (require_guide_path[i])
            {
                std::vector<int> old_traj = traj_lns->trajs[i];
                if (!traj_lns->trajs[i].empty())
                {
                    DefaultPlanner::remove_traj(*traj_lns, i);
                }
                if (!DefaultPlanner::update_traj(*traj_lns, i, &flow_end_time))
                {
                    traj_lns->trajs[i] = old_traj;
                    if (!old_traj.empty())
                    {
                        DefaultPlanner::add_traj(*traj_lns, i);
                    }
                    break;
                }
            }
        }

        std::unordered_set<int> updated;
        DefaultPlanner::frank_wolfe(*traj_lns, updated, flow_end_time);
    }

    void refresh_multistep_step_state(SharedEnvironment* env,
                                      std::vector<double>& local_priority)
    {
        prev_decision.assign(env->map.size(), -1);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (env->goal_locations[i].empty())
            {
                traj_lns->tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else
            {
                traj_lns->tasks[i] = env->goal_locations[i].front().first;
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

            if (!env->goal_locations[i].empty() &&
                traj_lns->neighbors[env->start_states[i].location].size() == 1)
            {
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    bool guided_causal_pibt(int curr_id,
                            int higher_id,
                            const std::vector<int>& warm_targets,
                            SharedEnvironment* env)
    {
        assert(next_states[curr_id].location == -1);
        const int prev_loc = prev_states[curr_id].location;
        const int prev_orientation = prev_states[curr_id].orientation;
        const int orientation_next[4] = {
            prev_loc + 1,
            prev_loc + env->cols,
            prev_loc - 1,
            prev_loc - env->cols};
        const int forward_loc = orientation_next[prev_orientation];

        assert(prev_loc >= 0 && prev_loc < static_cast<int>(env->map.size()));

        if (higher_id == -1)
        {
            occupied[prev_loc] = true;
        }

        std::vector<int> neighbors;
        std::vector<GuidedPIBTCandidate> successors;
        DefaultPlanner::getNeighborLocs(&(traj_lns->neighbors), neighbors, prev_loc);
        for (int neighbor : neighbors)
        {
            assert(DefaultPlanner::validateMove(prev_loc, neighbor, env));
            successors.push_back(GuidedPIBTCandidate{
                neighbor,
                DefaultPlanner::get_gp_h(*traj_lns, curr_id, neighbor),
                (warm_targets[curr_id] >= 0 && neighbor == warm_targets[curr_id]) ? 0 : 1,
                rand()});
        }

        successors.push_back(GuidedPIBTCandidate{
            prev_loc,
            DefaultPlanner::get_gp_h(*traj_lns, curr_id, prev_loc),
            (warm_targets[curr_id] >= 0 && prev_loc == warm_targets[curr_id]) ? 0 : 1,
            rand()});

        std::sort(successors.begin(), successors.end(),
            [&](const GuidedPIBTCandidate& a, const GuidedPIBTCandidate& b)
            {
                if (a.heuristic != b.heuristic)
                {
                    return a.heuristic < b.heuristic;
                }
                if (a.warm_mismatch != b.warm_mismatch)
                {
                    return a.warm_mismatch < b.warm_mismatch;
                }
                if (a.location == forward_loc && b.location != forward_loc)
                {
                    return true;
                }
                if (a.location != forward_loc && b.location == forward_loc)
                {
                    return false;
                }
                return a.tie_breaker < b.tie_breaker;
            });

        for (const auto& next : successors)
        {
            if (occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
            {
                continue;
            }
            assert(DefaultPlanner::validateMove(prev_loc, next.location, env));

            if (next.location == -1)
            {
                continue;
            }
            if (decision[next.location] != -1)
            {
                continue;
            }
            if (higher_id != -1 && prev_decision[next.location] == higher_id)
            {
                continue;
            }

            next_states.at(curr_id) = State(next.location, -1, -1);
            decision.at(next.location) = curr_id;

            if (prev_decision.at(next.location) != -1 &&
                next_states.at(prev_decision.at(next.location)).location == -1)
            {
                const int lower_id = prev_decision.at(next.location);
                if (!guided_causal_pibt(lower_id, curr_id, warm_targets, env))
                {
                    continue;
                }
            }

            return true;
        }

        next_states.at(curr_id) = State(prev_loc, -1, -1);
        decision.at(prev_loc) = curr_id;
        return false;
    }

    void run_multistep_pibt_once(SharedEnvironment* env,
                                 std::vector<double>& local_priority,
                                 const std::vector<int>& warm_targets,
                                 std::vector<Action>& one_step_actions,
                                 std::vector<int>& one_step_decided_locs)
    {
        std::sort(ids.begin(), ids.end(),
            [&](int a, int b)
            {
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
                assert(prev_states[i].location >= 0 &&
                       prev_states[i].location < static_cast<int>(env->map.size()));
                guided_causal_pibt(i, -1, warm_targets, env);
            }
        }

        one_step_actions.resize(env->num_of_agents);
        one_step_decided_locs.assign(env->num_of_agents, -1);
        for (int id : ids)
        {
            if (next_states.at(id).location != -1)
            {
                decision.at(next_states.at(id).location) = -1;
            }
            if (next_states.at(id).location >= 0)
            {
                decided.at(id) =
                    DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
            }
            one_step_actions.at(id) =
                DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
            one_step_decided_locs.at(id) = decided.at(id).loc;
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

    void append_actions_and_rollout_states(SharedEnvironment* env,
                                           std::vector<std::vector<Action>>& actions,
                                           const std::vector<Action>& one_step_actions)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            actions[aid].push_back(one_step_actions[aid]);
        }

        std::vector<State> rolled_states(env->num_of_agents);
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            rolled_states[aid] =
                rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
        }
        env->start_states = rolled_states;
        env->curr_timestep += 1;
    }
};

MAPFPlanner::MAPFPlanner(SharedEnvironment* env) :
    env(env),
    state(new MAPFPlannerState())
{
}

MAPFPlanner::MAPFPlanner() :
    env(new SharedEnvironment()),
    state(new MAPFPlannerState())
{
}

MAPFPlanner::~MAPFPlanner()
{
    delete state;
    delete env;
}

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    const int limit =
        preprocess_time_limit -
        std::chrono::duration_cast<milliseconds>(
            std::chrono::steady_clock::now() - env->plan_start_time).count() -
        DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    state->initialize(limit, env);
}

void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    const int limit =
        time_limit -
        std::chrono::duration_cast<milliseconds>(
            std::chrono::steady_clock::now() - env->plan_start_time).count() -
        DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    const int min_plan_steps =
        static_cast<int>(env->min_planner_communication_time /
                         (env->action_time * env->max_counter)) +
        1;
    state->plan(limit, plan.actions, env, min_plan_steps);
}
