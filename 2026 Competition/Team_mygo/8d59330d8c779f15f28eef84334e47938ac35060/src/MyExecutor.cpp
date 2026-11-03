// MyExecutor — participant executor implementation.
// Currently mirrors the default TPG-based executor in default_planner/default_executor.cpp.

#include "MyExecutor.h"

#include <algorithm>
#include <cassert>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iterator>
#include <list>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>

namespace MyExecutor {

std::unordered_map<int, std::list<int>> tpg;
std::unordered_map<int, std::list<int>> temp_tpg;

vector<int> previous_locations;
vector<State> predicted_states;

int window_size;
bool first_execution = true;

// Ticks in one planner communication window. Used when baking delay promotions
// during process_new_plan so promoted agents still cover the next window.
int comm_budget_ticks = 0;

// Iron estimated-task-distance cache: full plan horizon endpoint (not just
// the staged communication window). Updated in process_new_plan.
vector<int> iron_plan_endpoint; // location after remaining staged + full plan
bool iron_plan_endpoint_valid = false;

// Per-map fixed executor knobs (env vars can still override).
struct MapPolicy
{
    bool default_use_v2 = false; // when adaptive policy is inactive
    bool delay_promote = true;
    bool dep_promote = false;
} map_policy;

enum class AdaptivePolicy
{
    NONE,
    FULFILL, // default v1; switch to v2 when delay pressure is low
    ROOM,    // default v2; switch to v1 when delay pressure is high
};

struct AdaptiveStrategyState
{
    AdaptivePolicy policy = AdaptivePolicy::NONE;
    bool enabled = true;
    bool use_v2 = false;
    int window_ticks = 500;

    std::deque<int> occupancy_samples;
    std::deque<int> event_samples;
    int occupancy_sum = 0;
    int event_sum = 0;
    std::vector<bool> prev_in_delay;
    std::vector<int> active_delay_ticks;
    std::deque<int> completed_delay_durations;
    long long completed_delay_duration_sum = 0;
    int min_duration_samples = 16;

    // Rolling delay occupancy: agents-in-delay / (window * teamSize).
    // Offline fulfill-C sits near occ≈0.018 (p≈0.003, duration≈6); keep enter
    // above that so light warehouse can reach v2, while A/B stay gated by
    // duration_max and much higher occupancy.
    double fulfill_occ_enter_v2 = 0.022;
    double fulfill_occ_exit_v2 = 0.035;
    // Rolling empirical pDelay proxy: new delay events / (window * teamSize).
    double fulfill_rate_enter_v2 = 0.004;
    double fulfill_rate_exit_v2 = 0.008;
    // Online mean duration of completed inDelay episodes. Only try v2 when
    // observed delays are modest; enable delay-promote for very long delays.
    double fulfill_duration_max = 30.0;
    double fulfill_duration_enable_delay = 50.0;

    double room_occ_enter_v1 = 0.300;
    double room_occ_exit_v1 = 0.220;
    double room_rate_enter_v1 = 0.014;
    double room_rate_exit_v1 = 0.011;

    int log_interval = 0;
    int ticks_since_log = 0;
} adaptive;

double env_double_or(const char *name, double fallback)
{
    if (const char *value = std::getenv(name))
    {
        return std::atof(value);
    }
    return fallback;
}

int env_int_or(const char *name, int fallback)
{
    if (const char *value = std::getenv(name))
    {
        return std::atoi(value);
    }
    return fallback;
}

bool env_bool_or(const char *name, bool fallback)
{
    if (const char *value = std::getenv(name))
    {
        return std::strcmp(value, "0") != 0 && std::strcmp(value, "false") != 0 &&
               std::strcmp(value, "FALSE") != 0;
    }
    return fallback;
}

bool map_name_has(const std::string &name, const char *token)
{
    return name.find(token) != std::string::npos;
}

void init_map_policy(SharedEnvironment *env)
{
    map_policy = MapPolicy{};
    const std::string &name = env->map_name;

    // Promote-mode legend (dep is off unless noted):
    //   policy  = delay on
    //   noDelay = delay off  (v2 room / maze)
    //   neither = delay off, dep off
    //   noDep   = delay on, dep off  (harsh fulfill only)
    //
    // maze:     v2 + noDelay
    // random:   v2 + policy (delay on)
    // room:     default v2 + noDelay; adapt→v1 also → policy
    // fulfill:  default v1 + neither; span>> → noDep; light → may adapt v2
    // bos/orz:  v1 + policy
    // iron:     v1 + neither
    if (map_name_has(name, "maze"))
    {
        map_policy.default_use_v2 = true;
        map_policy.delay_promote = false;
        map_policy.dep_promote = false;
    }
    else if (map_name_has(name, "random"))
    {
        map_policy.default_use_v2 = true;
        map_policy.delay_promote = true;
        map_policy.dep_promote = false;
    }
    else if (map_name_has(name, "room"))
    {
        map_policy.default_use_v2 = true;
        map_policy.delay_promote = false; // noDelay while v2
        map_policy.dep_promote = false;
    }
    else if (map_name_has(name, "fulfill") || map_name_has(name, "warehouse"))
    {
        map_policy.default_use_v2 = false;
        map_policy.delay_promote = false; // neither; may enable via span gate
        map_policy.dep_promote = false;
    }
    else if (map_name_has(name, "Boston") || map_name_has(name, "boston") ||
             map_name_has(name, "bos") || map_name_has(name, "city"))
    {
        map_policy.default_use_v2 = false;
        map_policy.delay_promote = true; // policy
        map_policy.dep_promote = false;
    }
    else if (map_name_has(name, "orz") || map_name_has(name, "game"))
    {
        map_policy.default_use_v2 = false;
        map_policy.delay_promote = true; // policy
        map_policy.dep_promote = false;
    }
    else if (map_name_has(name, "iron") || map_name_has(name, "scene_mp"))
    {
        map_policy.default_use_v2 = false;
        map_policy.delay_promote = false; // neither
        map_policy.dep_promote = false;
    }
    else
    {
        map_policy.default_use_v2 = false;
        map_policy.delay_promote = true;
        map_policy.dep_promote = false;
    }
}

void init_adaptive_strategy(SharedEnvironment *env)
{
    adaptive = AdaptiveStrategyState{};
    adaptive.window_ticks = std::max(1, env_int_or("LORR_ADAPT_WINDOW", 500));
    adaptive.enabled = env_bool_or("LORR_ADAPT", true);
    adaptive.log_interval = env_int_or("LORR_ADAPT_LOG", 0);
    adaptive.min_duration_samples =
        std::max(1, env_int_or("LORR_DELAY_DURATION_MIN_SAMPLES",
                               adaptive.min_duration_samples));

    adaptive.fulfill_occ_enter_v2 =
        env_double_or("LORR_FULFILL_OCC_ENTER_V2", adaptive.fulfill_occ_enter_v2);
    adaptive.fulfill_occ_exit_v2 =
        env_double_or("LORR_FULFILL_OCC_EXIT_V2", adaptive.fulfill_occ_exit_v2);
    adaptive.fulfill_rate_enter_v2 =
        env_double_or("LORR_FULFILL_RATE_ENTER_V2", adaptive.fulfill_rate_enter_v2);
    adaptive.fulfill_rate_exit_v2 =
        env_double_or("LORR_FULFILL_RATE_EXIT_V2", adaptive.fulfill_rate_exit_v2);
    adaptive.fulfill_duration_max = env_double_or(
        "LORR_FULFILL_DURATION_MAX",
        env_double_or("LORR_FULFILL_SPAN_MAX", adaptive.fulfill_duration_max));
    adaptive.fulfill_duration_enable_delay = env_double_or(
        "LORR_FULFILL_DURATION_ENABLE_DELAY",
        env_double_or("LORR_FULFILL_SPAN_ENABLE_DELAY",
                      adaptive.fulfill_duration_enable_delay));

    adaptive.room_occ_enter_v1 =
        env_double_or("LORR_ROOM_OCC_ENTER_V1", adaptive.room_occ_enter_v1);
    adaptive.room_occ_exit_v1 =
        env_double_or("LORR_ROOM_OCC_EXIT_V1", adaptive.room_occ_exit_v1);
    adaptive.room_rate_enter_v1 =
        env_double_or("LORR_ROOM_RATE_ENTER_V1", adaptive.room_rate_enter_v1);
    adaptive.room_rate_exit_v1 =
        env_double_or("LORR_ROOM_RATE_EXIT_V1", adaptive.room_rate_exit_v1);

    const std::string &name = env->map_name;
    if (map_name_has(name, "fulfill") || map_name_has(name, "warehouse"))
    {
        adaptive.policy = AdaptivePolicy::FULFILL;
        adaptive.use_v2 = false;
    }
    else if (map_name_has(name, "room"))
    {
        adaptive.policy = AdaptivePolicy::ROOM;
        adaptive.use_v2 = true;
    }

    if (adaptive.policy != AdaptivePolicy::NONE)
    {
        adaptive.prev_in_delay.assign(env->num_of_agents, false);
        adaptive.active_delay_ticks.assign(env->num_of_agents, 0);
    }
}

double observed_mean_delay_duration()
{
    if (static_cast<int>(adaptive.completed_delay_durations.size()) <
        adaptive.min_duration_samples)
    {
        return -1.0;
    }
    return static_cast<double>(adaptive.completed_delay_duration_sum) /
           adaptive.completed_delay_durations.size();
}

void maybe_log_adaptive_stats(double occupancy, double event_rate,
                              double mean_duration)
{
    if (adaptive.log_interval <= 0)
    {
        return;
    }

    adaptive.ticks_since_log++;
    if (adaptive.ticks_since_log < adaptive.log_interval)
    {
        return;
    }
    adaptive.ticks_since_log = 0;

    const char *policy_name = adaptive.policy == AdaptivePolicy::FULFILL ? "fulfill"
                            : adaptive.policy == AdaptivePolicy::ROOM    ? "room"
                                                                       : "none";
    std::fprintf(stderr,
                 "[LORR_ADAPT] policy=%s strategy=%s occ=%.5f rate=%.5f "
                 "duration=%.1f duration_samples=%zu window=%d\n",
                 policy_name, adaptive.use_v2 ? "v2" : "v1", occupancy, event_rate,
                 mean_duration, adaptive.completed_delay_durations.size(),
                 adaptive.window_ticks);
}

void update_adaptive_strategy(SharedEnvironment *env)
{
    if (!adaptive.enabled || adaptive.policy == AdaptivePolicy::NONE ||
        env->num_of_agents <= 0)
    {
        return;
    }

    int in_delay_count = 0;
    int new_delay_events = 0;
    if (static_cast<int>(adaptive.prev_in_delay.size()) != env->num_of_agents)
    {
        adaptive.prev_in_delay.assign(env->num_of_agents, false);
        adaptive.active_delay_ticks.assign(env->num_of_agents, 0);
    }

    for (int i = 0; i < env->num_of_agents; i++)
    {
        const bool in_delay = env->system_states[i].delay.inDelay;
        if (in_delay)
        {
            in_delay_count++;
        }
        if (in_delay && !adaptive.prev_in_delay[i])
        {
            new_delay_events++;
        }
        if (in_delay)
        {
            adaptive.active_delay_ticks[i]++;
        }
        else if (adaptive.prev_in_delay[i])
        {
            const int duration = adaptive.active_delay_ticks[i];
            if (duration > 0)
            {
                adaptive.completed_delay_durations.push_back(duration);
                adaptive.completed_delay_duration_sum += duration;
            }
            adaptive.active_delay_ticks[i] = 0;
        }
        adaptive.prev_in_delay[i] = in_delay;
    }

    while (static_cast<int>(adaptive.completed_delay_durations.size()) >
           adaptive.window_ticks)
    {
        adaptive.completed_delay_duration_sum -=
            adaptive.completed_delay_durations.front();
        adaptive.completed_delay_durations.pop_front();
    }

    adaptive.occupancy_samples.push_back(in_delay_count);
    adaptive.event_samples.push_back(new_delay_events);
    adaptive.occupancy_sum += in_delay_count;
    adaptive.event_sum += new_delay_events;

    while (static_cast<int>(adaptive.occupancy_samples.size()) >
           adaptive.window_ticks)
    {
        adaptive.occupancy_sum -= adaptive.occupancy_samples.front();
        adaptive.event_sum -= adaptive.event_samples.front();
        adaptive.occupancy_samples.pop_front();
        adaptive.event_samples.pop_front();
    }

    const double mean_duration = observed_mean_delay_duration();
    const bool duration_known = mean_duration >= 0.0;

    // Default neither. Enable noDep only after enough completed online delay
    // episodes show a long mean duration; do not depend on minDelay/maxDelay.
    if (adaptive.policy == AdaptivePolicy::FULFILL)
    {
        map_policy.dep_promote = false;
        if (!map_policy.delay_promote)
        {
            if (duration_known &&
                mean_duration > adaptive.fulfill_duration_enable_delay)
            {
                map_policy.delay_promote = true;
            }
        }
        else if (duration_known &&
                 mean_duration <= adaptive.fulfill_duration_enable_delay - 5.0)
        {
            map_policy.delay_promote = false;
        }
    }

    if (static_cast<int>(adaptive.occupancy_samples.size()) < adaptive.window_ticks)
    {
        return;
    }

    const double denom =
        static_cast<double>(adaptive.window_ticks * env->num_of_agents);
    const double occupancy = adaptive.occupancy_sum / denom;
    const double event_rate = adaptive.event_sum / denom;
    maybe_log_adaptive_stats(occupancy, event_rate, mean_duration);

    switch (adaptive.policy)
    {
    case AdaptivePolicy::FULFILL:
        // Formation adaptive (unchanged thresholds).
        if (!adaptive.use_v2)
        {
            if (occupancy < adaptive.fulfill_occ_enter_v2 &&
                event_rate < adaptive.fulfill_rate_enter_v2 &&
                duration_known &&
                mean_duration <= adaptive.fulfill_duration_max)
            {
                adaptive.use_v2 = true;
            }
        }
        else if (occupancy > adaptive.fulfill_occ_exit_v2 ||
                 event_rate > adaptive.fulfill_rate_exit_v2 ||
                 (duration_known &&
                  mean_duration > adaptive.fulfill_duration_max))
        {
            adaptive.use_v2 = false;
        }
        break;
    case AdaptivePolicy::ROOM:
        if (adaptive.use_v2)
        {
            if (occupancy > adaptive.room_occ_enter_v1 ||
                event_rate > adaptive.room_rate_enter_v1)
            {
                adaptive.use_v2 = false;
            }
        }
        else if (occupancy < adaptive.room_occ_exit_v1 &&
                 event_rate < adaptive.room_rate_exit_v1)
        {
            adaptive.use_v2 = true;
        }
        // v2 → noDelay; v1 → policy (delay on). dep always off.
        map_policy.dep_promote = false;
        map_policy.delay_promote = !adaptive.use_v2;
        break;
    case AdaptivePolicy::NONE:
        break;
    }
}

// Online evaluators may not expose delayConfig bounds on State. Strip them so
// local sims cannot accidentally depend on minDelay/maxDelay leakage.
void strip_delay_config_bounds(SharedEnvironment *env)
{
    const int n = std::min(env->num_of_agents,
                           static_cast<int>(env->system_states.size()));
    for (int i = 0; i < n; i++)
    {
        env->system_states[i].delay.minDelay = -1;
        env->system_states[i].delay.maxDelay = -1;
    }
}

void sync_tpg_with_actual_positions(SharedEnvironment *env)
{
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;

        if (prev_location < 0)
        {
            previous_locations[i] = curr_location;
            continue;
        }

        if (prev_location != curr_location)
        {
            auto &visit_order = tpg[prev_location];
            if (!visit_order.empty() && visit_order.front() == i)
            {
                visit_order.pop_front();
            }
            else
            {
                // Delay promote / formation reorder can desync strict front
                // assumptions; remove this agent wherever it sits.
                auto it = std::find(visit_order.begin(), visit_order.end(), i);
                if (it != visit_order.end())
                {
                    visit_order.erase(it);
                }
            }
            previous_locations[i] = curr_location;
        }
    }
}

void initialize(int preprocess_time_limit, SharedEnvironment *env)
{
    strip_delay_config_bounds(env);
    window_size = (int)env->min_planner_communication_time /
                      (env->action_time * env->max_counter) +
                  1;
    const int tick_duration_ms = std::max(1, env->action_time);
    comm_budget_ticks =
        std::max(1, env->min_planner_communication_time / tick_duration_ms);
    previous_locations.resize(env->num_of_agents, -1);
    init_map_policy(env);
    init_adaptive_strategy(env);
    iron_plan_endpoint.clear();
    iron_plan_endpoint_valid = false;
}

bool use_current_strategy(SharedEnvironment *env)
{
    // Offline A/B override: LORR_FORCE_STRATEGY=v1|v2|current|large
    if (const char *force = std::getenv("LORR_FORCE_STRATEGY"))
    {
        if (std::strcmp(force, "v2") == 0 || std::strcmp(force, "current") == 0)
        {
            return true;
        }
        if (std::strcmp(force, "v1") == 0 || std::strcmp(force, "large") == 0)
        {
            return false;
        }
    }

    if (adaptive.enabled && adaptive.policy != AdaptivePolicy::NONE)
    {
        return adaptive.use_v2;
    }

    return map_policy.default_use_v2;
}

void apply_action_to_projected_state(State &state, Action action, int cols)
{
    int moves[4] = {1, cols, -1, -cols};
    if (action == Action::FW)
    {
        state.location += moves[state.orientation];
    }
    else if (action == Action::CR)
    {
        state.orientation = (state.orientation + 1) % 4;
    }
    else if (action == Action::CCR)
    {
        state.orientation = (state.orientation - 1 + 4) % 4;
    }
    state.timestep += 1;
}

vector<State> project_staged_actions_from_actual(
    const vector<vector<Action>> &staged_actions,
    SharedEnvironment *env)
{
    vector<State> projected_states = env->system_states;
    for (int i = 0; i < env->num_of_agents; i++)
    {
        for (Action action : staged_actions[i])
        {
            apply_action_to_projected_state(projected_states[i], action,
                                            env->cols);
        }
    }
    return projected_states;
}

bool has_forward_action(int agent_id,
                        const vector<vector<Action>> &staged_actions,
                        const vector<int> &action_index)
{
    return agent_id >= 0 &&
           agent_id < static_cast<int>(staged_actions.size()) &&
           agent_id < static_cast<int>(action_index.size()) &&
           action_index[agent_id] >= 0 &&
           action_index[agent_id] < static_cast<int>(staged_actions[agent_id].size()) &&
           staged_actions[agent_id][action_index[agent_id]] == Action::FW;
}

int forward_location(const State &state, int cols)
{
    int moves[4] = {1, cols, -1, -cols};
    return state.location + moves[state.orientation];
}

bool is_immediate_follower_in_tpg(const std::unordered_map<int, std::list<int>> &visit_graph,
                                  int leader_id, int follower_id, int location)
{
    auto graph_iter = visit_graph.find(location);
    if (graph_iter == visit_graph.end())
    {
        return false;
    }

    const auto &visit_order = graph_iter->second;
    auto leader_iter = std::find(visit_order.begin(), visit_order.end(), leader_id);
    if (leader_iter == visit_order.end())
    {
        return false;
    }

    auto follower_iter = std::next(leader_iter);
    return follower_iter != visit_order.end() && *follower_iter == follower_id;
}

bool is_local_formation_pair(int leader_id, int follower_id,
                             const vector<State> &states,
                             const vector<vector<Action>> &staged_actions,
                             const vector<int> &action_index,
                             int cols)
{
    if (leader_id < 0 || leader_id == follower_id)
    {
        return false;
    }

    const State &leader_state = states[leader_id];
    const State &follower_state = states[follower_id];
    return has_forward_action(leader_id, staged_actions, action_index) &&
           has_forward_action(follower_id, staged_actions, action_index) &&
           leader_state.orientation == follower_state.orientation &&
           forward_location(follower_state, cols) == leader_state.location;
}

std::vector<int> agents_by_location(const vector<State> &states, int map_size)
{
    std::vector<int> agent_at_location(map_size, -1);
    for (int i = 0; i < static_cast<int>(states.size()); i++)
    {
        int location = states[i].location;
        if (location >= 0 && location < static_cast<int>(agent_at_location.size()))
        {
            agent_at_location[location] = i;
        }
    }
    return agent_at_location;
}

void move_follower_after_leader(std::unordered_map<int, std::list<int>> &visit_graph,
                                int leader_id, int follower_id, int location)
{
    auto &visit_order = visit_graph[location];
    auto leader_iter = std::find(visit_order.begin(), visit_order.end(), leader_id);
    auto follower_iter = std::find(visit_order.begin(), visit_order.end(), follower_id);
    if (leader_iter == visit_order.end() || follower_iter == visit_order.end())
    {
        return;
    }

    auto after_leader = std::next(leader_iter);
    if (after_leader == follower_iter)
    {
        return;
    }

    visit_order.splice(after_leader, visit_order, follower_iter);
}

int remaining_staged_ticks(int agent_id,
                           const vector<State> &states,
                           const vector<vector<Action>> &staged_actions,
                           const vector<int> &action_index,
                           int max_counter)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(staged_actions.size()) ||
        agent_id >= static_cast<int>(action_index.size()))
    {
        return 0;
    }

    const int idx = action_index[agent_id];
    const int remaining_actions =
        std::max(0, static_cast<int>(staged_actions[agent_id].size()) - idx);
    if (remaining_actions <= 0)
    {
        return 0;
    }

    const int ticks_per_action = std::max(1, max_counter);
    // Only the live head action may already be partially executed.
    int remaining_head_ticks = ticks_per_action;
    if (idx == 0 && agent_id < static_cast<int>(states.size()))
    {
        const int progressed = std::clamp(states[agent_id].counter.count,
                                          0, ticks_per_action - 1);
        remaining_head_ticks = ticks_per_action - progressed;
    }
    return remaining_head_ticks + (remaining_actions - 1) * ticks_per_action;
}

bool wants_forward_into(int agent_id, int location,
                        const vector<State> &states,
                        const vector<vector<Action>> &staged_actions,
                        const vector<int> &action_index,
                        int cols)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(staged_actions.size()) ||
        agent_id >= static_cast<int>(action_index.size()))
    {
        return false;
    }
    const int idx = action_index[agent_id];
    if (idx < 0 || idx >= static_cast<int>(staged_actions[agent_id].size()) ||
        staged_actions[agent_id][idx] != Action::FW)
    {
        return false;
    }
    return forward_location(states[agent_id], cols) == location;
}

bool same_formation_as_delayed_head(int delayed_id, int candidate_id,
                                    int location,
                                    const vector<State> &states,
                                    const vector<vector<Action>> &staged_actions,
                                    const vector<int> &action_index,
                                    int cols)
{
    // Same corridor / formation: approaching the cell from the same direction,
    // or already a local leader-follower pair with the delayed head.
    if (is_local_formation_pair(delayed_id, candidate_id, states,
                                staged_actions, action_index, cols) ||
        is_local_formation_pair(candidate_id, delayed_id, states,
                                staged_actions, action_index, cols))
    {
        return true;
    }

    const bool head_approaching =
        wants_forward_into(delayed_id, location, states, staged_actions,
                           action_index, cols);
    return head_approaching &&
           states[delayed_id].orientation == states[candidate_id].orientation;
}

bool delay_promote_enabled()
{
    return env_bool_or("LORR_DELAY_PROMOTE", map_policy.delay_promote);
}

// If a TPG head is delayed and has not occupied the cell yet, promote a later
// agent from another direction (not the same formation), provided that agent
// still has enough staged-action ticks to last until the next planner call.
// Used when baking visit order during process_new_plan prediction — not during
// per-tick next_command execution.
void promote_past_delayed_heads(std::unordered_map<int, std::list<int>> &visit_graph,
                                const vector<State> &states,
                                const vector<vector<Action>> &staged_actions,
                                const vector<int> &action_index,
                                SharedEnvironment *env,
                                int ticks_until)
{
    if (!delay_promote_enabled())
    {
        return;
    }

    const std::vector<int> agent_at_location =
        agents_by_location(states, static_cast<int>(env->map.size()));

    for (auto &entry : visit_graph)
    {
        const int location = entry.first;
        auto &visit_order = entry.second;
        if (visit_order.size() < 2)
        {
            continue;
        }

        // Only reclaim an empty reservation; never jump over an occupant.
        if (location < 0 ||
            location >= static_cast<int>(agent_at_location.size()) ||
            agent_at_location[location] >= 0)
        {
            continue;
        }

        const int head_id = visit_order.front();
        if (head_id < 0 || head_id >= env->num_of_agents)
        {
            continue;
        }
        // Head reserved this cell but has not arrived, and is currently delayed.
        if (states[head_id].location == location ||
            !states[head_id].delay.inDelay)
        {
            continue;
        }
        // Head already started FW into this cell: footprint may overlap it.
        if (wants_forward_into(head_id, location, states, staged_actions,
                               action_index, env->cols) &&
            states[head_id].counter.count > 0)
        {
            continue;
        }

        for (auto cand_iter = std::next(visit_order.begin());
             cand_iter != visit_order.end(); ++cand_iter)
        {
            const int candidate_id = *cand_iter;
            if (candidate_id < 0 || candidate_id >= env->num_of_agents)
            {
                continue;
            }
            if (states[candidate_id].delay.inDelay)
            {
                continue;
            }
            if (!wants_forward_into(candidate_id, location, states,
                                   staged_actions, action_index, env->cols))
            {
                continue;
            }
            // Candidate must be free to leave its current cell.
            const int cand_loc = states[candidate_id].location;
            auto curr_graph = visit_graph.find(cand_loc);
            if (curr_graph == visit_graph.end() || curr_graph->second.empty() ||
                curr_graph->second.front() != candidate_id)
            {
                continue;
            }
            if (same_formation_as_delayed_head(head_id, candidate_id, location,
                                               states, staged_actions,
                                               action_index, env->cols))
            {
                continue;
            }
            // ticks_until_planner <= staged_action_ticks
            if (ticks_until > remaining_staged_ticks(candidate_id, states,
                                                     staged_actions, action_index,
                                                     env->max_counter))
            {
                continue;
            }

            visit_order.splice(visit_order.begin(), visit_order, cand_iter);
            break;
        }
    }
}

bool is_iron_map(SharedEnvironment *env)
{
    const std::string &name = env->map_name;
    return name.find("iron") != std::string::npos ||
           name.find("scene_mp") != std::string::npos;
}

bool iron_short_promote_enabled(SharedEnvironment *env)
{
    if (!is_iron_map(env))
    {
        return false;
    }
    // Off by default: offline iron A/B showed no gain. Enable with =1 to test.
    return env_bool_or("LORR_IRON_SHORT_PROMOTE", false);
}

bool dep_promote_enabled(SharedEnvironment *env)
{
    (void)env;
    return env_bool_or("LORR_DEP_PROMOTE", map_policy.dep_promote);
}

// How many agents are queued behind agent_id in the TPG (direct followers
// across all cells where this agent appears). Higher => blocks more traffic.
int tpg_direct_dependent_count(const std::unordered_map<int, std::list<int>> &visit_graph,
                               int agent_id)
{
    int dependents = 0;
    for (const auto &entry : visit_graph)
    {
        const auto &visit_order = entry.second;
        auto it = std::find(visit_order.begin(), visit_order.end(), agent_id);
        if (it == visit_order.end())
        {
            continue;
        }
        dependents += static_cast<int>(std::distance(std::next(it), visit_order.end()));
    }
    return dependents;
}

// When several agents contend for an empty cell, promote the candidate that
// currently blocks the most other agents in the TPG (clear the bottleneck).
void promote_high_dependency_heads(std::unordered_map<int, std::list<int>> &visit_graph,
                                   const vector<State> &states,
                                   const vector<vector<Action>> &staged_actions,
                                   const vector<int> &action_index,
                                   SharedEnvironment *env)
{
    if (!dep_promote_enabled(env))
    {
        return;
    }

    const std::vector<int> agent_at_location =
        agents_by_location(states, static_cast<int>(env->map.size()));

    for (auto &entry : visit_graph)
    {
        const int location = entry.first;
        auto &visit_order = entry.second;
        if (visit_order.size() < 2)
        {
            continue;
        }
        if (location < 0 ||
            location >= static_cast<int>(agent_at_location.size()) ||
            agent_at_location[location] >= 0)
        {
            continue;
        }

        const int head_id = visit_order.front();
        if (head_id < 0 || head_id >= env->num_of_agents)
        {
            continue;
        }
        if (states[head_id].location == location)
        {
            continue;
        }
        if (wants_forward_into(head_id, location, states, staged_actions,
                               action_index, env->cols) &&
            states[head_id].counter.count > 0)
        {
            continue;
        }

        const int head_deps = tpg_direct_dependent_count(visit_graph, head_id);
        int best_id = -1;
        auto best_iter = visit_order.end();
        int best_deps = head_deps;

        for (auto cand_iter = std::next(visit_order.begin());
             cand_iter != visit_order.end(); ++cand_iter)
        {
            const int candidate_id = *cand_iter;
            if (candidate_id < 0 || candidate_id >= env->num_of_agents)
            {
                continue;
            }
            if (states[candidate_id].delay.inDelay)
            {
                continue;
            }
            if (!wants_forward_into(candidate_id, location, states,
                                   staged_actions, action_index, env->cols))
            {
                continue;
            }
            const int cand_loc = states[candidate_id].location;
            auto curr_graph = visit_graph.find(cand_loc);
            if (curr_graph == visit_graph.end() || curr_graph->second.empty() ||
                curr_graph->second.front() != candidate_id)
            {
                continue;
            }

            const int cand_deps =
                tpg_direct_dependent_count(visit_graph, candidate_id);
            if (cand_deps > best_deps)
            {
                best_deps = cand_deps;
                best_id = candidate_id;
                best_iter = cand_iter;
            }
        }

        if (best_id >= 0 && best_iter != visit_order.end())
        {
            visit_order.splice(visit_order.begin(), visit_order, best_iter);
        }
    }
}

int manhattan_loc(int loc_a, int loc_b, int cols)
{
    const int row_a = loc_a / cols;
    const int col_a = loc_a % cols;
    const int row_b = loc_b / cols;
    const int col_b = loc_b % cols;
    return std::abs(row_a - row_b) + std::abs(col_a - col_b);
}

// Prefer real remaining errand-chain distance when task_pool is populated on
// the executor env (usually empty online). Otherwise use cached full-plan
// endpoint from the last process_new_plan; fall back to staged-window projection.
int remaining_errand_chain_distance(int agent_id, SharedEnvironment *env)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents ||
        agent_id >= static_cast<int>(env->curr_task_schedule.size()))
    {
        return -1;
    }
    const int task_id = env->curr_task_schedule[agent_id];
    if (task_id < 0)
    {
        return -1;
    }
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end())
    {
        return -1;
    }

    const Task &task = it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return 0;
    }

    int dist = 0;
    int c_loc = env->system_states[agent_id].location;
    for (int k = task.idx_next_loc; k < static_cast<int>(task.locations.size());
         k++)
    {
        dist += manhattan_loc(c_loc, task.locations[k], env->cols);
        c_loc = task.locations[k];
    }
    return dist;
}

void refresh_iron_plan_endpoints(const vector<vector<Action>> &full_horizon_actions,
                                 SharedEnvironment *env)
{
    iron_plan_endpoint.assign(env->num_of_agents, -1);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        State projected = env->system_states[i];
        if (i < static_cast<int>(full_horizon_actions.size()))
        {
            for (Action action : full_horizon_actions[i])
            {
                if (action == Action::W || action == Action::NA)
                {
                    continue;
                }
                apply_action_to_projected_state(projected, action, env->cols);
            }
        }
        iron_plan_endpoint[i] = projected.location;
    }
    iron_plan_endpoint_valid = true;
}

int estimated_task_distance(int agent_id,
                            const vector<State> &states,
                            const vector<vector<Action>> &staged_actions,
                            const vector<int> &action_index,
                            SharedEnvironment *env)
{
    if (agent_id < 0 || agent_id >= static_cast<int>(states.size()))
    {
        return INT_MAX;
    }

    // 1) True remaining errand chain (if evaluator synced task info to executor).
    const int chain_dist = remaining_errand_chain_distance(agent_id, env);
    if (chain_dist >= 0)
    {
        return chain_dist;
    }

    // 2) Full-plan endpoint cached at last process_new_plan (beyond the
    //    communication window), live Manhattan from current cell.
    if (iron_plan_endpoint_valid &&
        agent_id < static_cast<int>(iron_plan_endpoint.size()) &&
        iron_plan_endpoint[agent_id] >= 0)
    {
        return manhattan_loc(states[agent_id].location,
                             iron_plan_endpoint[agent_id], env->cols);
    }

    // 3) Fallback: project remaining staged window only.
    if (agent_id >= static_cast<int>(staged_actions.size()) ||
        agent_id >= static_cast<int>(action_index.size()))
    {
        return INT_MAX;
    }
    State projected = states[agent_id];
    const int idx = std::max(0, action_index[agent_id]);
    for (int i = idx; i < static_cast<int>(staged_actions[agent_id].size()); i++)
    {
        apply_action_to_projected_state(projected, staged_actions[agent_id][i],
                                        env->cols);
    }
    return manhattan_loc(states[agent_id].location, projected.location,
                         env->cols);
}

// Iron-only: when several agents contend for an empty cell, promote a later
// visitor with a strictly smaller estimated task distance ahead of the head.
void promote_shorter_staged_heads(std::unordered_map<int, std::list<int>> &visit_graph,
                                  const vector<State> &states,
                                  const vector<vector<Action>> &staged_actions,
                                  const vector<int> &action_index,
                                  SharedEnvironment *env)
{
    if (!iron_short_promote_enabled(env))
    {
        return;
    }

    const std::vector<int> agent_at_location =
        agents_by_location(states, static_cast<int>(env->map.size()));

    for (auto &entry : visit_graph)
    {
        const int location = entry.first;
        auto &visit_order = entry.second;
        if (visit_order.size() < 2)
        {
            continue;
        }
        if (location < 0 ||
            location >= static_cast<int>(agent_at_location.size()) ||
            agent_at_location[location] >= 0)
        {
            continue;
        }

        const int head_id = visit_order.front();
        if (head_id < 0 || head_id >= env->num_of_agents)
        {
            continue;
        }
        if (states[head_id].location == location)
        {
            continue;
        }
        if (wants_forward_into(head_id, location, states, staged_actions,
                               action_index, env->cols) &&
            states[head_id].counter.count > 0)
        {
            continue;
        }

        const int head_dist =
            estimated_task_distance(head_id, states, staged_actions, action_index,
                                    env);
        int best_id = -1;
        auto best_iter = visit_order.end();
        int best_dist = head_dist;

        for (auto cand_iter = std::next(visit_order.begin());
             cand_iter != visit_order.end(); ++cand_iter)
        {
            const int candidate_id = *cand_iter;
            if (candidate_id < 0 || candidate_id >= env->num_of_agents)
            {
                continue;
            }
            if (states[candidate_id].delay.inDelay)
            {
                continue;
            }
            if (!wants_forward_into(candidate_id, location, states,
                                   staged_actions, action_index, env->cols))
            {
                continue;
            }
            const int cand_loc = states[candidate_id].location;
            auto curr_graph = visit_graph.find(cand_loc);
            if (curr_graph == visit_graph.end() || curr_graph->second.empty() ||
                curr_graph->second.front() != candidate_id)
            {
                continue;
            }

            const int cand_dist = estimated_task_distance(
                candidate_id, states, staged_actions, action_index, env);
            if (cand_dist < best_dist)
            {
                best_dist = cand_dist;
                best_id = candidate_id;
                best_iter = cand_iter;
            }
        }

        if (best_id >= 0 && best_iter != visit_order.end())
        {
            visit_order.splice(visit_order.begin(), visit_order, best_iter);
        }
    }
}

void reorder_local_formations(std::unordered_map<int, std::list<int>> &visit_graph,
                              const vector<State> &states,
                              const vector<vector<Action>> &staged_actions,
                              const vector<int> &action_index,
                              SharedEnvironment *env)
{
    const std::vector<int> agent_at_location =
        agents_by_location(states, static_cast<int>(env->map.size()));
    for (int follower_id = 0; follower_id < env->num_of_agents; follower_id++)
    {
        if (!has_forward_action(follower_id, staged_actions, action_index))
        {
            continue;
        }

        int target_location = forward_location(states[follower_id], env->cols);
        if (target_location < 0 ||
            target_location >= static_cast<int>(agent_at_location.size()))
        {
            continue;
        }

        int leader_id = agent_at_location[target_location];
        if (is_local_formation_pair(leader_id, follower_id, states,
                                    staged_actions, action_index, env->cols))
        {
            move_follower_after_leader(visit_graph, leader_id, follower_id,
                                       target_location);
        }
    }
}

void allow_local_formation_followers(std::vector<ExecutionCommand> &agent_command,
                                     const std::unordered_map<int, std::list<int>> &visit_graph,
                                     const vector<State> &states,
                                     const vector<vector<Action>> &staged_actions,
                                     const vector<int> &action_index,
                                     SharedEnvironment *env)
{
    const std::vector<int> agent_at_location =
        agents_by_location(states, static_cast<int>(env->map.size()));
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (int follower_id = 0; follower_id < env->num_of_agents; follower_id++)
        {
            if (agent_command[follower_id] != ExecutionCommand::STOP ||
                !has_forward_action(follower_id, staged_actions, action_index))
            {
                continue;
            }

            int target_location = forward_location(states[follower_id], env->cols);
            if (target_location < 0 ||
                target_location >= static_cast<int>(agent_at_location.size()))
            {
                continue;
            }

            int leader_id = agent_at_location[target_location];
            if (is_local_formation_pair(leader_id, follower_id, states,
                                        staged_actions, action_index, env->cols) &&
                agent_command[leader_id] == ExecutionCommand::GO &&
                is_immediate_follower_in_tpg(visit_graph, leader_id, follower_id,
                                             target_location))
            {
                agent_command[follower_id] = ExecutionCommand::GO;
                changed = true;
            }
        }
    }
}

vector<State> process_new_plan(int sync_time_limit, Plan &plan_struct,
                               vector<vector<Action>> &staged_actions,
                               SharedEnvironment *env)
{
    strip_delay_config_bounds(env);
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    if (first_execution)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
            {
                tpg[env->curr_states[i].location].push_back(i);
            }
        }
        first_execution = false;
    }

    sync_tpg_with_actual_positions(env);

    const bool use_current = use_current_strategy(env);
    auto curr_states = use_current
                           ? project_staged_actions_from_actual(staged_actions, env)
                           : predicted_states;

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // Iron: cache estimated goals from remaining staged + FULL planner plan
    // (not just the communication-window quota), so promote uses errand-scale
    // horizon rather than a short staging window.
    if (iron_short_promote_enabled(env))
    {
        std::vector<std::vector<Action>> full_horizon(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            full_horizon[i] = staged_actions[i];
            if (i < static_cast<int>(plan.size()))
            {
                for (Action action : plan[i])
                {
                    if (action != Action::W && action != Action::NA)
                    {
                        full_horizon[i].push_back(action);
                    }
                }
            }
        }
        refresh_iron_plan_endpoints(full_horizon, env);
    }

    // Dynamic per-agent staging quota:
    // Estimate how many NEW planner actions each agent can still consume
    // before the next communication window closes.
    //
    // comm_budget_ticks: total execution ticks available per communication cycle
    // backlog_ticks: ticks already occupied by currently staged actions
    //                (including partial progress via counter.count)
    //
    // We convert available ticks to action count and keep a +1 margin
    // (same spirit as the default fixed-window heuristic).
    const int ticks_per_action = std::max(1, env->max_counter);
    const int tick_duration_ms = std::max(1, env->action_time);
    const int comm_budget_ticks =
        std::max(0, env->min_planner_communication_time / tick_duration_ms);
    const int base_window_actions = std::max(1, window_size);

    std::vector<int> dynamic_quota(env->num_of_agents, 0);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        const int existing_actions = static_cast<int>(staged_actions[i].size());
        int backlog_ticks = 0;
        if (existing_actions > 0)
        {
            // The head action may already be in progress. counter.count tells
            // how many ticks it has consumed in the current execution.
            const int progressed = std::clamp(env->system_states[i].counter.count,
                                              0, ticks_per_action - 1);
            const int remaining_head_ticks = ticks_per_action - progressed;
            backlog_ticks = remaining_head_ticks +
                            std::max(0, existing_actions - 1) * ticks_per_action;
        }

        const int ticks_for_new = std::max(0, comm_budget_ticks - backlog_ticks);
        int quota = ticks_for_new / ticks_per_action;
        if (ticks_for_new > 0)
        {
            quota += 1;
        }
        dynamic_quota[i] = std::min(base_window_actions, quota);
    }

    int max_plan_horizon = 0;
    for (int i = 0; i < env->num_of_agents; i++)
    {
        max_plan_horizon =
            std::max(max_plan_horizon, static_cast<int>(plan[i].size()));
    }

    std::vector<int> appended_non_wait(env->num_of_agents, 0);
    for (int timestep = 0; timestep < max_plan_horizon; timestep++)
    {
        for (int i = 0; i < static_cast<int>(plan.size()); i++)
        {
            if (timestep >= static_cast<int>(plan[i].size()))
            {
                continue;
            }

            // Only stage up to this agent's dynamic quota.
            if (appended_non_wait[i] >= dynamic_quota[i])
            {
                continue;
            }

            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            const Action action = plan[i][timestep];

            if (action == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(i);
            }
            else if (action == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (action == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }

            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
            curr_states[i].timestep += 1;

            if (action != Action::NA && action != Action::W)
            {
                staged_actions[i].push_back(action);
                appended_non_wait[i]++;
            }
        }
    }

    vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;

    // Bake delay-aware promotions into the TPG used for windowed prediction.
    // Runtime next_command will follow this order and will not re-promote.
    promote_past_delayed_heads(tpg, curr_states, staged_actions, action_index, env,
                               std::max(1, comm_budget_ticks));
    promote_shorter_staged_heads(tpg, curr_states, staged_actions, action_index,
                                 env);
    promote_high_dependency_heads(tpg, curr_states, staged_actions, action_index,
                                  env);

    temp_tpg.clear();
    auto sim_tpg = tpg;

    for (int t = 0; t < base_window_actions; t++)
    {
        auto pre_states = curr_states;
        if (use_current)
        {
            std::vector<ExecutionCommand> sim_commands(env->num_of_agents,
                                                       ExecutionCommand::STOP);

            reorder_local_formations(sim_tpg, curr_states, staged_actions,
                                      action_index, env);

            for (int i = 0; i < env->num_of_agents; i++)
            {
                if (staged_actions[i].size() <= action_index[i])
                {
                    curr_states[i].timestep++;
                    continue;
                }

                Action curr_action = staged_actions[i][action_index[i]];
                int curr_location = curr_states[i].location;
                int curr_orientation = curr_states[i].orientation;

                assert(sim_tpg[curr_location].front() == i);

                if (curr_action == Action::FW)
                {
                    int new_location = curr_location + moves[curr_orientation];
                    assert(!sim_tpg[new_location].empty());
                    if (sim_tpg[new_location].front() == i)
                    {
                        sim_commands[i] = ExecutionCommand::GO;
                    }
                }
                else if (curr_action == Action::CR)
                {
                    sim_commands[i] = ExecutionCommand::GO;
                }
                else if (curr_action == Action::CCR)
                {
                    sim_commands[i] = ExecutionCommand::GO;
                }
            }

            allow_local_formation_followers(sim_commands, sim_tpg, curr_states,
                                            staged_actions, action_index, env);

            for (int i = 0; i < env->num_of_agents; i++)
            {
                if (staged_actions[i].size() <= action_index[i])
                {
                    continue;
                }

                Action curr_action = staged_actions[i][action_index[i]];
                int curr_location = pre_states[i].location;
                int curr_orientation = pre_states[i].orientation;
                int new_location = curr_location;
                int new_orientation = curr_orientation;

                if (sim_commands[i] == ExecutionCommand::GO)
                {
                    if (curr_action == Action::FW)
                    {
                        new_location = curr_location + moves[curr_orientation];
                        action_index[i]++;
                    }
                    else if (curr_action == Action::CR)
                    {
                        new_orientation = (curr_orientation + 1) % 4;
                        action_index[i]++;
                    }
                    else if (curr_action == Action::CCR)
                    {
                        new_orientation = (curr_orientation - 1) % 4;
                        if (new_orientation == -1)
                            new_orientation = 3;
                        action_index[i]++;
                    }
                }

                curr_states[i].location = new_location;
                curr_states[i].orientation = new_orientation;
            }
        }
        else
        {
            for (int i = 0; i < env->num_of_agents; i++)
            {
                if (staged_actions[i].size() <= action_index[i])
                {
                    curr_states[i].timestep++;
                    continue;
                }

                Action curr_action = staged_actions[i][action_index[i]];
                int curr_location = curr_states[i].location;
                int curr_orientation = curr_states[i].orientation;
                int new_location = curr_location;
                int new_orientation = curr_orientation;

                assert(sim_tpg[curr_location].front() == i);

                if (curr_action == Action::FW)
                {
                    new_location = curr_location + moves[curr_orientation];
                    assert(!sim_tpg[new_location].empty());
                    if (sim_tpg[new_location].front() == i)
                    {
                        action_index[i]++;
                    }
                    else
                    {
                        new_location = curr_location;
                    }
                }
                else if (curr_action == Action::CR)
                {
                    new_orientation = (curr_orientation + 1) % 4;
                    action_index[i]++;
                }
                else if (curr_action == Action::CCR)
                {
                    new_orientation = (curr_orientation - 1) % 4;
                    if (new_orientation == -1)
                        new_orientation = 3;
                    action_index[i]++;
                }
                curr_states[i].location = new_location;
                curr_states[i].orientation = new_orientation;
            }
        }

        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t == 0)
            {
                temp_tpg[pre_states[i].location].push_back(i);
            }

            if (pre_states[i].location != curr_states[i].location)
            {
                assert(sim_tpg[pre_states[i].location].front() == i);
                sim_tpg[pre_states[i].location].pop_front();
                temp_tpg[curr_states[i].location].push_back(i);
            }
        }
    }

    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (action_index[i] < staged_actions[i].size())
        {
            staged_actions[i].resize(action_index[i]);
        }
    }
    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;
}

void next_command(int exec_time_limit,
                  std::vector<ExecutionCommand> &agent_command,
                  SharedEnvironment *env)
{
    strip_delay_config_bounds(env);
    update_adaptive_strategy(env);
    sync_tpg_with_actual_positions(env);

    if (iron_short_promote_enabled(env))
    {
        std::vector<int> action_index(env->num_of_agents, 0);
        promote_shorter_staged_heads(tpg, env->system_states, env->staged_actions,
                                     action_index, env);
    }
    if (dep_promote_enabled(env))
    {
        std::vector<int> action_index(env->num_of_agents, 0);
        promote_high_dependency_heads(tpg, env->system_states, env->staged_actions,
                                      action_index, env);
    }

    if (use_current_strategy(env))
    {
        std::vector<int> action_index(env->num_of_agents, 0);
        reorder_local_formations(tpg, env->system_states, env->staged_actions,
                                 action_index, env);

        for (int i = 0; i < env->system_states.size(); i++)
        {
            mcp(i, agent_command, env);
        }

        allow_local_formation_followers(agent_command, tpg, env->system_states,
                                        env->staged_actions, action_index, env);
        return;
    }

    std::vector<std::vector<int>> wish_list(env->num_of_agents);
    for (int i = 0; i < env->system_states.size(); i++)
    {
        mcp(i, agent_command, env);

        if (agent_command[i] == ExecutionCommand::STOP &&
            !env->staged_actions[i].empty() &&
            env->staged_actions[i].front() == Action::FW)
        {
            int moves[4] = {1, env->cols, -1, -env->cols};
            int curr_location = env->system_states[i].location;
            int curr_orientation = env->system_states[i].orientation;
            int next_location = curr_location + moves[curr_orientation];
            auto &visit_order = tpg[next_location];

            if (visit_order.size() >= 2)
            {
                auto leader_iter = visit_order.begin();
                int leader_id = *leader_iter;
                ++leader_iter;

                if (*leader_iter == i &&
                    env->system_states[leader_id].location == next_location &&
                    !env->staged_actions[leader_id].empty() &&
                    env->staged_actions[leader_id].front() == Action::FW &&
                    env->system_states[leader_id].orientation == curr_orientation)
                {
                    wish_list[leader_id].push_back(i);
                }
            }
        }
    }

    std::queue<int> go_queue;
    for (int i = 0; i < env->system_states.size(); i++)
    {
        if (agent_command[i] == ExecutionCommand::GO)
        {
            go_queue.push(i);
        }
    }

    while (!go_queue.empty())
    {
        int leader_id = go_queue.front();
        go_queue.pop();

        for (int follower_id : wish_list[leader_id])
        {
            if (agent_command[follower_id] == ExecutionCommand::STOP)
            {
                agent_command[follower_id] = ExecutionCommand::GO;
                go_queue.push(follower_id);
            }
        }
    }
}

bool mcp(int agent_id, std::vector<ExecutionCommand> &agent_command,
         SharedEnvironment *env)
{
    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];

        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            agent_command[agent_id] = ExecutionCommand::GO;
            return true;
        }
        else
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }
    }
}

} // namespace MyExecutor
