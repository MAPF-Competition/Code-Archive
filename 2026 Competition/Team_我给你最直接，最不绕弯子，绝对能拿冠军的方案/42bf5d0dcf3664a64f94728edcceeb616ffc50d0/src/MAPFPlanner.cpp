#include <Entry.h>
#include "MAPFPlanner.h"

// Folded default planner core: kept local so future iterations can edit the
// important PIBT/flow pieces without changing the official MAPFPlanner API.
#include "const.h"
#include "flow.h"
#include "heuristics.h"
#include "planner.h"
#include "TrajLNS.h"
#include "utils.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdlib>
#include <random>
#include <unordered_set>
#include <vector>

using namespace std;

namespace {
namespace FoldedDefaultPlanner {
using namespace DefaultPlanner;

std::vector<int> decision, prev_decision, ids, dummy_goals;
std::vector<double> p, p_copy;
std::vector<State> prev_states, next_states;
std::vector<bool> occupied, checked, require_guide_path;
std::vector<DCR> decided;
TrajLNS trajLNS;
std::mt19937 mt1;

int get_gp_h(TrajLNS& lns, int ai, int target)
{
    if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
        return get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors));
    if (!is_large_map(lns.env) && !lns.heuristics[lns.tasks.at(ai)].empty())
        return get_heuristic(lns.heuristics[lns.tasks.at(ai)], lns.env, target, &(lns.neighbors));
    return manhattanDistance(target, lns.tasks.at(ai), lns.env);
}

struct EPIBTParams {
    int turn_cost_weight;
    int wait_penalty;
    int arrival_turn_cost;
    int proximity_boost_per_unit;
    int goal_neighborhood_h;
    int goal_neighborhood_boost;
};

static EPIBTParams g_params = {
    1,
    2,
    1,
    2,
    1,
    4
};

struct EPIBTSuccessor {
    int location;
    int effective_h;
    bool is_forward;
    int tie_breaker;
};

int get_move_orientation(int loc, int next_loc, const SharedEnvironment* env)
{
    if (env == nullptr || loc < 0 || next_loc < 0 || env->cols <= 0)
        return -1;

    int diff = next_loc - loc;
    if (diff == 1 && loc / env->cols == next_loc / env->cols)
        return 0;
    if (diff == env->cols)
        return 1;
    if (diff == -1 && loc / env->cols == next_loc / env->cols)
        return 2;
    if (diff == -env->cols)
        return 3;
    return -1;
}

int turn_cost(int curr_orientation, int target_orientation)
{
    if (curr_orientation < 0 || target_orientation < 0)
        return 0;
    int diff = (target_orientation - curr_orientation + 4) % 4;
    return diff <= 2 ? diff : 1;
}

int get_arrival_turn_cost(TrajLNS& lns, int ai, int from_loc, int candidate_loc,
                          int move_orientation, int base_h)
{
    if (g_params.arrival_turn_cost <= 0 || candidate_loc == from_loc ||
        move_orientation == -1 || candidate_loc == lns.tasks.at(ai))
        return 0;

    std::vector<int> next_neighbors;
    getNeighborLocs(&(lns.neighbors), next_neighbors, candidate_loc);

    int best_h = base_h;
    int best_orientation = -1;
    for (int next_loc : next_neighbors) {
        if (next_loc == from_loc)
            continue;
        int next_h = get_gp_h(lns, ai, next_loc);
        if (next_h < best_h) {
            best_h = next_h;
            best_orientation = get_move_orientation(candidate_loc, next_loc, lns.env);
        }
    }

    if (best_orientation == -1)
        return 0;
    return turn_cost(move_orientation, best_orientation);
}

bool causalPIBT(int curr_id, int higher_id, std::vector<State>& prev_states,
                std::vector<State>& next_states, std::vector<int>& prev_decision,
                std::vector<int>& decision, std::vector<bool>& occupied, TrajLNS& lns)
{
    assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
    int prev_orientation = prev_states[curr_id].orientation;

    assert(prev_loc >= 0 && prev_loc < lns.env->map.size());
    if (higher_id == -1)
        occupied[prev_loc] = true;

    int current_h = get_gp_h(lns, curr_id, prev_loc);

    std::vector<int> neighbors;
    std::vector<EPIBTSuccessor> successors;
    getNeighborLocs(&(lns.neighbors), neighbors, prev_loc);
    successors.reserve(neighbors.size() + 1);
    for (auto& neighbor : neighbors) {
        assert(validateMove(prev_loc, neighbor, lns.env));
        int base_h = get_gp_h(lns, curr_id, neighbor);
        int move_orientation = get_move_orientation(prev_loc, neighbor, lns.env);
        int departure_turn_cost = turn_cost(prev_orientation, move_orientation);
        int arrival_turn_cost = get_arrival_turn_cost(lns, curr_id, prev_loc, neighbor,
                                                      move_orientation, base_h);
        int proximity_bonus = 0;
        if (current_h > 0 && base_h < current_h)
            proximity_bonus -= g_params.proximity_boost_per_unit * (current_h - base_h);
        if (current_h > g_params.goal_neighborhood_h &&
            base_h <= g_params.goal_neighborhood_h)
            proximity_bonus -= g_params.goal_neighborhood_boost;
        int effective_h = base_h + departure_turn_cost * g_params.turn_cost_weight +
                          arrival_turn_cost * g_params.arrival_turn_cost + proximity_bonus;
        successors.push_back(EPIBTSuccessor({neighbor, effective_h,
                                             move_orientation == prev_orientation, rand()}));
    }
    int wait_h = get_gp_h(lns, curr_id, prev_loc);
    successors.push_back(EPIBTSuccessor({prev_loc, wait_h + g_params.wait_penalty,
                                         false, rand()}));

    std::sort(successors.begin(), successors.end(), [&](const EPIBTSuccessor& a,
                                                        const EPIBTSuccessor& b) {
        if (a.effective_h != b.effective_h)
            return a.effective_h < b.effective_h;
        if (a.is_forward != b.is_forward)
            return a.is_forward;
        return a.tie_breaker < b.tie_breaker;
    });

    for (auto& next : successors) {
        if (occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
            continue;
        assert(validateMove(prev_loc, next.location, lns.env));
        if (next.location == -1 || decision[next.location] != -1)
            continue;
        if (higher_id != -1 && prev_decision[next.location] == higher_id)
            continue;

        next_states.at(curr_id) = State(next.location, -1, -1);
        decision.at(next.location) = curr_id;
        if (prev_decision.at(next.location) != -1 &&
            next_states.at(prev_decision.at(next.location)).location == -1) {
            int lower_id = prev_decision.at(next.location);
            if (!causalPIBT(lower_id, curr_id, prev_states, next_states, prev_decision, decision, occupied, lns))
                continue;
        }
        return true;
    }

    next_states.at(curr_id) = State(prev_loc, -1, -1);
    decision.at(prev_loc) = curr_id;
    return false;
}

Action getAction(State& prev, int next_loc, SharedEnvironment* env)
{
    if (prev.location == next_loc)
        return Action::W;
    int diff = next_loc - prev.location;
    int orientation;
    if (diff == 1) orientation = 0;
    if (diff == -1) orientation = 2;
    if (diff == env->cols) orientation = 1;
    if (diff == -env->cols) orientation = 3;
    if (orientation == prev.orientation) return Action::FW;
    if (orientation == (prev.orientation + 1) % 4) return Action::CR;
    if (orientation == (prev.orientation + 3) % 4) return Action::CCR;
    if (orientation == (prev.orientation + 2) % 4) return Action::CR;
    assert(false);
}

bool moveCheck(int id, std::vector<bool>& checked, std::vector<DCR>& decided,
               std::vector<Action>& actions, std::vector<int>& prev_decision)
{
    if (checked.at(id) && actions.at(id) == Action::FW)
        return true;
    checked.at(id) = true;
    if (actions.at(id) != Action::FW)
        return false;

    int target = decided.at(id).loc;
    assert(target != -1);
    int na = prev_decision[target];
    if (na == -1)
        return true;
    if (moveCheck(na, checked, decided, actions, prev_decision))
        return true;
    actions.at(id) = Action::W;
    return false;
}

State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
{
    State next = state;
    next.timestep = state.timestep + 1;
    if (action == Action::CR) {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR) {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
        return next;

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;

    int next_loc = state.location + delta;
    if (next_loc >= 0 && next_loc < env->map.size() && validateMove(state.location, next_loc, env))
        next.location = next_loc;
    return next;
}

void initialize_dummy_goals_if_needed(SharedEnvironment* env)
{
    if (env->curr_timestep != 0)
        return;
    dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
        dummy_goals.at(i) = env->start_states.at(i).location;
}

void setup_multistep_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                                   std::vector<double>& local_priority)
{
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++) {
        if (std::chrono::steady_clock::now() < flow_end_time) {
            for (int j = 0; j < env->goal_locations[i].size(); j++) {
                int goal_loc = env->goal_locations[i][j].first;
                if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                    trajLNS.heuristics[goal_loc].empty())
                    init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
            }
        }

        if (env->goal_locations[i].empty()) {
            trajLNS.tasks[i] = dummy_goals.at(i);
            local_priority[i] = p_copy[i];
        } else {
            trajLNS.tasks[i] = env->goal_locations[i].front().first;
        }

        require_guide_path[i] = false;
        if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
            require_guide_path[i] = true;

        assert(env->start_states[i].location >= 0);
        prev_states[i] = env->start_states[i];
        next_states[i] = State();
        prev_decision[env->start_states[i].location] = i;
        if (decided[i].loc == -1) {
            decided[i].loc = env->start_states[i].location;
            assert(decided[i].state == DONE::DONE);
        }
        if (prev_states[i].location == decided[i].loc)
            decided[i].state = DONE::DONE;
        if (decided[i].state == DONE::NOT_DONE) {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (require_guide_path[i])
            local_priority[i] = p_copy[i];
        else if (!env->goal_locations[i].empty())
            local_priority[i] = local_priority[i] + 1;
        if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1)
            local_priority[i] = local_priority[i] + 10;
    }
}

void update_guide_paths_once_for_multistep(SharedEnvironment* env, TimePoint flow_end_time)
{
    for (int i = 0; i < env->num_of_agents; i++) {
        if (std::chrono::steady_clock::now() > flow_end_time)
            break;
        if (!require_guide_path[i])
            continue;
        std::vector<int> old_traj = trajLNS.trajs[i];
        if (!trajLNS.trajs[i].empty())
            remove_traj(trajLNS, i);
        if (!update_traj(trajLNS, i, &flow_end_time)) {
            trajLNS.trajs[i] = old_traj;
            if (!old_traj.empty())
                add_traj(trajLNS, i);
            break;
        }
    }

    int forced = 0;
    for (int i = 0; i < env->num_of_agents && forced < 5; i++) {
        if (std::chrono::steady_clock::now() > flow_end_time)
            break;
        if (require_guide_path[i])
            continue;
        if (trajLNS.trajs[i].size() <= 1)
            continue;

        int max_flow = 0;
        for (size_t j = 1; j < trajLNS.trajs[i].size(); j++) {
            int prev_loc = trajLNS.trajs[i][j - 1];
            int diff = trajLNS.trajs[i][j] - prev_loc;
            int d = DefaultPlanner::get_d(diff, trajLNS.env);
            if (d >= 0 && d < 4)
                max_flow = std::max(max_flow, (int)trajLNS.flow[prev_loc].d[d]);
        }
        if (max_flow < 8)
            continue;

        size_t old_len = trajLNS.trajs[i].size();
        std::vector<int> old_traj = trajLNS.trajs[i];
        remove_traj(trajLNS, i);
        if (!update_traj(trajLNS, i, &flow_end_time)) {
            trajLNS.trajs[i] = old_traj;
            add_traj(trajLNS, i);
        } else if (trajLNS.trajs[i].size() <= old_len * 115 / 100) {
            forced++;
        } else {
            remove_traj(trajLNS, i);
            trajLNS.trajs[i] = old_traj;
            add_traj(trajLNS, i);
        }
    }

    std::unordered_set<int> updated;
    frank_wolfe(trajLNS, updated, flow_end_time);
}

void refresh_multistep_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
{
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++) {
        if (env->goal_locations[i].empty()) {
            trajLNS.tasks[i] = dummy_goals.at(i);
            local_priority[i] = p_copy[i];
        } else {
            trajLNS.tasks[i] = env->goal_locations[i].front().first;
            local_priority[i] = local_priority[i] + 1;
        }

        assert(env->start_states[i].location >= 0);
        prev_states[i] = env->start_states[i];
        next_states[i] = State();
        prev_decision[env->start_states[i].location] = i;
        if (prev_states[i].location == decided[i].loc)
            decided[i].state = DONE::DONE;
        if (decided[i].state == DONE::NOT_DONE) {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }
        if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1)
            local_priority[i] = local_priority[i] + 10;
    }
}

void run_multistep_pibt_once(SharedEnvironment* env, std::vector<double>& local_priority,
                             std::vector<Action>& one_step_actions)
{
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return local_priority.at(a) > local_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i : ids) {
        if (decided[i].state == DONE::NOT_DONE)
            continue;
        if (next_states[i].location == -1) {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            causalPIBT(i, -1, prev_states, next_states, prev_decision, decision, occupied, trajLNS);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids) {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
            decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
        one_step_actions.at(id) = getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++) {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
            moveCheck(id, checked, decided, one_step_actions, prev_decision);
    }
    prev_states = next_states;
}

void append_actions_and_rollout_states(SharedEnvironment* env,
                                       std::vector<std::vector<Action>>& actions,
                                       const std::vector<Action>& one_step_actions)
{
    for (int aid = 0; aid < env->num_of_agents; aid++)
        actions[aid].push_back(one_step_actions[aid]);

    std::vector<State> rolled_states(env->num_of_agents);
    for (int aid = 0; aid < env->num_of_agents; aid++)
        rolled_states[aid] = rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
    env->start_states = rolled_states;
    env->curr_timestep += 1;
}

void initialize(int, SharedEnvironment* env)
{
    assert(env->num_of_agents != 0);
    p.resize(env->num_of_agents);
    decision.resize(env->map.size(), -1);
    prev_states.resize(env->num_of_agents);
    next_states.resize(env->num_of_agents);
    decided.resize(env->num_of_agents, DCR({-1, DONE::DONE}));
    occupied.resize(env->map.size(), false);
    checked.resize(env->num_of_agents, false);
    ids.resize(env->num_of_agents);
    require_guide_path.resize(env->num_of_agents, false);
    for (int i = 0; i < ids.size(); i++)
        ids[i] = i;

    init_heuristics(env);
    mt1.seed(0);
    srand(0);

    new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
    trajLNS.init_mem();

    std::shuffle(ids.begin(), ids.end(), mt1);
    for (int i = 0; i < ids.size(); i++)
        p[ids[i]] = ((double)(ids.size() - i)) / ((double)(ids.size() + 1));
    p_copy = p;
    return;
}

void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
        return;

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
        return;

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0)
        pibt_time = 1;
    const int flow_budget_ms = std::max(0, time_limit - std::max(MIN_PIBT_TIME, pibt_time * num_steps) - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = p;
    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));
    initialize_dummy_goals_if_needed(env);
    setup_multistep_episode_state(env, flow_end_time, local_priority);
    update_guide_paths_once_for_multistep(env, flow_end_time);
    p = local_priority;

    for (int step = 0; step < num_steps; step++) {
        if (std::chrono::steady_clock::now() >= episode_deadline)
            break;
        std::vector<Action> one_step_actions;
        if (step > 0)
            refresh_multistep_step_state(env, local_priority);
        run_multistep_pibt_once(env, local_priority, one_step_actions);
        append_actions_and_rollout_states(env, actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

} // namespace FoldedDefaultPlanner
} // namespace

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit
                - std::chrono::duration_cast<milliseconds>(
                      std::chrono::steady_clock::now() - env->plan_start_time).count()
                - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    FoldedDefaultPlanner::initialize(limit, env);
    return;
}

void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    int limit = time_limit
                - std::chrono::duration_cast<milliseconds>(
                      std::chrono::steady_clock::now() - env->plan_start_time).count()
                - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;
    FoldedDefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
    return;
}
