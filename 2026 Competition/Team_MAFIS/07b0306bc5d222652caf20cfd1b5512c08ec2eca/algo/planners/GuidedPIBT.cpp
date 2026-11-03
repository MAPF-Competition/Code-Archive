#include "GuidedPIBT.h"
#include "const.h"
#include <algorithm>
#include <iostream>
#include <unordered_set>

namespace DP = DefaultPlanner;

void GuidedPIBT::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    // Build guidance graph (fast, <1s)
    guidance.build(env);

    // Custom PIBT with guidance flow only for small-medium instances (≤500 agents).
    // For large instances (1000+ agents), the custom PIBT pipeline is too slow —
    // fall back to default planner. Guidance still helps via the executor.
    const int MAX_CUSTOM_PIBT_AGENTS = 500;

    if (guidance.is_active() && env->num_of_agents <= MAX_CUSTOM_PIBT_AGENTS)
    {
        // Small warehouse: init heuristics + use our own TrajLNS
        DP::init_heuristics(env);
        lns = new DP::TrajLNS(env, DP::global_heuristictable, DP::global_neighbors);
        lns->init_mem();
        guidance.apply_to_flow(lns->flow);
        std::cout << "[GuidedPIBT] Custom PIBT with guidance flow for "
                  << env->num_of_agents << " agents" << std::endl;
    }
    else
    {
        // Large warehouse or non-warehouse: use default planner
        // Guidance still benefits via the GuidedChainPush executor
        int limit = preprocess_time_limit -
            std::chrono::duration_cast<milliseconds>(
                std::chrono::steady_clock::now() - env->plan_start_time).count() -
            DP::PLANNER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::initialize(limit, env);
        std::cout << "[GuidedPIBT] Default planner fallback for "
                  << env->num_of_agents << " agents (guidance via executor only)" << std::endl;
        initialized = true;
        return;
    }

    // Initialize PIBT state (warehouse/sortation only)
    int N = env->num_of_agents;
    p.resize(N);
    decision.resize(env->map.size(), -1);
    prev_states.resize(N);
    next_states.resize(N);
    decided.resize(N, DP::DCR({-1, DP::DONE::DONE}));
    occupied.resize(env->map.size(), false);
    checked.resize(N, false);
    ids.resize(N);
    require_guide_path.resize(N, false);
    for (int i = 0; i < N; i++) ids[i] = i;

    mt1.seed(0);
    srand(0);

    // Assign initial priorities
    std::shuffle(ids.begin(), ids.end(), mt1);
    for (int i = 0; i < N; i++)
        p[ids[i]] = ((double)(N - i)) / ((double)(N + 1));
    p_copy = p;

    initialized = true;
}

void GuidedPIBT::plan(SharedEnvironment* env, int time_limit, Plan& plan)
{
    if (!initialized) return;

    // Fall back to default planner on non-warehouse maps
    // (guidance only helps on structured maps with aisles)
    if (!guidance.is_active() || !lns)
    {
        int limit = time_limit -
            std::chrono::duration_cast<milliseconds>(
                std::chrono::steady_clock::now() - env->plan_start_time).count() -
            DP::PLANNER_TIMELIMIT_TOLERANCE;
        int min_steps = (int)(env->min_planner_communication_time /
                              (env->action_time * env->max_counter)) + 1;
        DefaultPlanner::plan(limit, plan.actions, env, min_steps);
        return;
    }

    plan.actions.clear();
    if (env->num_of_agents <= 0) return;

    int N = env->num_of_agents;
    plan.actions.resize(N);

    int num_steps = (int)(env->min_planner_communication_time /
                          (env->action_time * env->max_counter)) + 1;
    if (num_steps <= 0) return;

    auto episode_start = std::chrono::steady_clock::now();
    int pibt_time = DP::PIBT_RUNTIME_PER_100_AGENTS * N / 100;
    if (pibt_time <= 0) pibt_time = 1;
    int flow_budget_ms = std::max(0, time_limit - pibt_time * num_steps -
                                  DP::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = p;

    // Save/restore state for internal rollout
    const auto original_states = env->curr_states;
    const int original_timestep = env->curr_timestep;
    const auto original_decided = decided;

    decided.assign(N, DP::DCR({-1, DP::DONE::DONE}));

    // Initialize dummy goals on first call
    if (env->curr_timestep == 0)
    {
        dummy_goals.resize(N);
        for (int i = 0; i < N; i++)
            dummy_goals[i] = env->curr_states[i].location;
    }

    // Setup for this planning episode
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);

    for (int i = 0; i < N; i++)
    {
        // Init heuristic tables for goals
        if (std::chrono::steady_clock::now() < flow_end_time)
        {
            for (size_t j = 0; j < env->goal_locations[i].size(); j++)
            {
                int goal_loc = env->goal_locations[i][j].first;
                if (lns->heuristics.at(goal_loc).empty())
                    DP::init_heuristic(lns->heuristics[goal_loc], env, goal_loc);
            }
        }

        // Set goals
        if (env->goal_locations[i].empty())
        {
            lns->tasks[i] = dummy_goals[i];
            local_priority[i] = p_copy[i];
        }
        else
        {
            lns->tasks[i] = env->goal_locations[i].front().first;
        }

        // Detect guide path mismatch
        require_guide_path[i] = false;
        if (lns->trajs[i].empty() || lns->trajs[i].back() != lns->tasks[i])
            require_guide_path[i] = true;

        // Update per-agent state
        prev_states[i] = env->curr_states[i];
        next_states[i] = State();
        prev_decision[env->curr_states[i].location] = i;

        if (decided[i].loc == -1)
        {
            decided[i].loc = env->curr_states[i].location;
        }
        if (prev_states[i].location == decided[i].loc)
            decided[i].state = DP::DONE::DONE;
        if (decided[i].state == DP::DONE::NOT_DONE)
        {
            decision[decided[i].loc] = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (require_guide_path[i])
            local_priority[i] = p_copy[i];
        else if (!env->goal_locations[i].empty())
            local_priority[i] += 1;

        if (!env->goal_locations[i].empty() &&
            lns->neighbors[env->curr_states[i].location].size() == 1)
            local_priority[i] += 10;
    }

    // Update guide paths (with guidance-biased flow)
    for (int i = 0; i < N; i++)
    {
        if (std::chrono::steady_clock::now() > flow_end_time) break;
        if (require_guide_path[i])
        {
            if (!lns->trajs[i].empty())
                DP::remove_traj(*lns, i);
            DP::update_traj(*lns, i);
        }
    }

    // Frank-Wolfe flow optimization
    std::unordered_set<int> updated;
    DP::frank_wolfe(*lns, updated, flow_end_time);

    // Commit priority update
    p = local_priority;

    // Multi-step PIBT
    for (int step = 0; step < num_steps; step++)
    {
        if (step > 0)
        {
            // Refresh state for next step
            prev_decision.clear();
            prev_decision.resize(env->map.size(), -1);
            for (int i = 0; i < N; i++)
            {
                if (env->goal_locations[i].empty())
                {
                    lns->tasks[i] = dummy_goals[i];
                    local_priority[i] = p_copy[i];
                }
                else
                {
                    lns->tasks[i] = env->goal_locations[i].front().first;
                    local_priority[i] += 1;
                }
                prev_states[i] = env->curr_states[i];
                next_states[i] = State();
                prev_decision[env->curr_states[i].location] = i;

                if (prev_states[i].location == decided[i].loc)
                    decided[i].state = DP::DONE::DONE;
                if (decided[i].state == DP::DONE::NOT_DONE)
                {
                    decision[decided[i].loc] = i;
                    next_states[i] = State(decided[i].loc, -1, -1);
                }
                if (!env->goal_locations[i].empty() &&
                    lns->neighbors[env->curr_states[i].location].size() == 1)
                    local_priority[i] += 10;
            }
        }

        // Sort by priority
        std::sort(ids.begin(), ids.end(), [&](int a, int b) {
            return local_priority[a] > local_priority[b];
        });

        std::fill(occupied.begin(), occupied.end(), false);

        // Run PIBT with our guidance-biased TrajLNS
        for (int i : ids)
        {
            if (decided[i].state == DP::DONE::NOT_DONE) continue;
            if (next_states[i].location == -1)
            {
                DP::causalPIBT(i, -1, prev_states, next_states,
                           prev_decision, decision, occupied, *lns);
            }
        }

        // Extract actions
        std::vector<Action> one_step_actions(N);
        for (int id : ids)
        {
            if (next_states[id].location != -1)
                decision[next_states[id].location] = -1;
            if (next_states[id].location >= 0)
                decided[id] = DP::DCR({next_states[id].location, DP::DONE::NOT_DONE});
            one_step_actions[id] = DP::getAction(prev_states[id], decided[id].loc, env);
            checked[id] = false;
        }

        for (int id = 0; id < N; id++)
        {
            if (!checked[id] && one_step_actions[id] == Action::FW)
                DP::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }

        // Append actions and rollout states
        int moves[4] = {1, env->cols, -1, -env->cols};
        for (int aid = 0; aid < N; aid++)
        {
            plan.actions[aid].push_back(one_step_actions[aid]);
        }

        // Rollout next states
        for (int aid = 0; aid < N; aid++)
        {
            State next = env->curr_states[aid];
            next.timestep += 1;
            Action act = one_step_actions[aid];
            if (act == Action::CR)
                next.orientation = (next.orientation + 1) % 4;
            else if (act == Action::CCR)
            {
                next.orientation = (next.orientation + 3) % 4;
            }
            else if (act == Action::FW)
            {
                int delta = moves[env->curr_states[aid].orientation];
                int nl = env->curr_states[aid].location + delta;
                if (nl >= 0 && nl < (int)env->map.size() &&
                    DP::validateMove(env->curr_states[aid].location, nl, env))
                    next.location = nl;
            }
            env->curr_states[aid] = next;
        }
        env->curr_timestep += 1;
        prev_states = next_states;
    }

    // Restore env state
    env->curr_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}
