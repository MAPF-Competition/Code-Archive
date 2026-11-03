#include "ExecutorBackend.h"

#include <algorithm>
#include <cassert>
#include <list>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// BEGIN temp/Executor_roomA.cpp: room-A
namespace executor_room_a
{
class RoomAExecutor final : public ExecutorBackend
{
public:
    enum class PlatoonHeadwayPolicy : unsigned char {
        Conservative,
        Contact,
        StraightRun,
        DoorwayRun,
    };

    explicit RoomAExecutor(SharedEnvironment* shared_env) : env(shared_env) {}

    void initialize(int preprocess_time_limit) override;
    vector<State> process_new_plan(
        int sync_time_limit,
        Plan& plan,
        vector<vector<Action>>& staged_actions) override;
    void next_command(
        int exec_time_limit,
        std::vector<ExecutionCommand>& agent_command) override;

    SharedEnvironment* env;
    std::unordered_map<int, std::list<int>> tpg;
    std::unordered_map<int, std::list<int>> temp_tpg;

    vector<int> previous_locations;
    vector<int> last_orientations;
    vector<bool> rotation_in_progress;
    vector<bool> fw_pre_approved;
    vector<bool> agent_illegal_action;
    vector<bool> platoon_follow_active;
    vector<int> platoon_follow_start_locations;
    vector<int> platoon_follow_leaders;
    vector<unsigned char> platoon_follow_headway_ticks;
    vector<bool> platoon_prediction_blocked;
    vector<bool> platoon_discard_next_plan;
    vector<int> platoon_occupant;
    vector<int> platoon_in_progress_owner;
    vector<int> platoon_incoming_or_reserved;
    vector<int> platoon_open_cell_claim;
    vector<int> platoon_occupant_touched;
    vector<int> platoon_in_progress_touched;
    vector<int> platoon_incoming_touched;
    vector<int> platoon_open_cell_claim_touched;
    vector<int> platoon_first_child;
    vector<int> platoon_next_child;
    vector<unsigned char> platoon_promote_on_reach;
    vector<unsigned char> platoon_certified;
    vector<int> platoon_queue;
    vector<unsigned short> simulated_occupancy_count;
    vector<int> simulated_occupancy_touched;
    vector<int> simulation_action_index;
    vector<int> simulation_previous_locations;
    vector<int> simulation_projected_locations;
    vector<int> simulation_projected_orientations;
    vector<State> simulation_states;
    vector<State> predicted_states;
    vector<unsigned char> map_free_degree;

    int window_size;
    bool enable_platooning = false;
    PlatoonHeadwayPolicy platoon_headway_policy =
        PlatoonHeadwayPolicy::Conservative;
    int platoon_default_headway_ticks = 2;
    bool enable_physical_priority = false;
    bool first_execution = true;

private:
    bool mcp(
        int agent_id,
        std::vector<ExecutionCommand>& agent_command);
    void apply_platoon_control(
        std::vector<ExecutionCommand>& agent_command);
    void reconcile_completed_platoon_follow(
        int agent_id,
        int current_location);

    struct SimAgentState {
        int location;
        int orientation;
    };

    bool simulate_go_set(
        const vector<int>& go_candidates,
        const vector<vector<Action>>& staged_actions,
        const vector<int>& action_indices,
        vector<int>& conflict_agents,
        std::unordered_map<int, std::list<int>>& local_tpg);
    bool check_vertex_conflict(
        int agent_a,
        int agent_b,
        int loc_a,
        int loc_b);
    bool check_edge_conflict(
        int agent_a,
        int agent_b,
        int loc_a_prev,
        int loc_a_next,
        int loc_b_prev,
        int loc_b_next);
    bool check_occupied_target_conflict(
        int moving_agent,
        int target_loc,
        int stationary_agent,
        const vector<vector<pair<int, int>>>& goal_locations);
};

// Constants
static const int TEMPORARY_PASS_MIN_ACTIONS_AWAY = 2;
static const int TEMPORARY_PASS_NOT_REACHED = 1000000000;

// ==================== Static helper functions ====================

static int get_next_location(const State& state, SharedEnvironment* env)
{
    int moves[4] = {1, env->cols, -1, -env->cols};
    return state.location + moves[state.orientation];
}

static int planned_actions_to_location(
    int agent_id,
    int target_location,
    const vector<State>& states,
    const vector<vector<Action>>& staged_actions,
    const vector<int>& action_index,
    SharedEnvironment* env)
{
    if (states[agent_id].location == target_location)
    {
        return 0;
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    int location = states[agent_id].location;
    int orientation = states[agent_id].orientation;
    int actions_to_target = 0;

    for (int k = action_index[agent_id]; k < staged_actions[agent_id].size(); k++)
    {
        Action action = staged_actions[agent_id][k];
        actions_to_target++;

        if (action == Action::FW)
        {
            location += moves[orientation];
            if (location == target_location)
            {
                return actions_to_target;
            }
        }
        else if (action == Action::CR)
        {
            orientation = (orientation + 1) % 4;
        }
        else if (action == Action::CCR)
        {
            orientation = (orientation - 1) % 4;
            if (orientation == -1)
                orientation = 3;
        }
    }
    return TEMPORARY_PASS_NOT_REACHED;
}

static int planned_actions_to_leave_location_after_entry(
    int agent_id,
    int entered_location,
    const vector<State>& states,
    const vector<vector<Action>>& staged_actions,
    const vector<int>& action_index,
    SharedEnvironment* env)
{
    int curr_action_index = action_index[agent_id];
    if (curr_action_index >= staged_actions[agent_id].size() ||
        staged_actions[agent_id][curr_action_index] != Action::FW ||
        get_next_location(states[agent_id], env) != entered_location)
    {
        return TEMPORARY_PASS_NOT_REACHED;
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    int location = entered_location;
    int orientation = states[agent_id].orientation;
    int actions_after_entry = 0;

    for (int k = curr_action_index + 1; k < staged_actions[agent_id].size(); k++)
    {
        Action action = staged_actions[agent_id][k];
        actions_after_entry++;

        if (action == Action::FW)
        {
            location += moves[orientation];
            if (location != entered_location)
            {
                return actions_after_entry;
            }
        }
        else if (action == Action::CR)
        {
            orientation = (orientation + 1) % 4;
        }
        else if (action == Action::CCR)
        {
            orientation = (orientation - 1) % 4;
            if (orientation == -1)
                orientation = 3;
        }
    }
    return TEMPORARY_PASS_NOT_REACHED;
}

static bool location_is_currently_empty(int location, int agent_id, const vector<State>& states)
{
    for (int i = 0; i < states.size(); i++)
    {
        if (i != agent_id && states[i].location == location)
        {
            return false;
        }
    }
    return true;
}

static bool is_valid_location(int location, SharedEnvironment* env)
{
    return location >= 0 && location < env->rows * env->cols && env->map[location] == 0;
}

static bool promote_temporary_pass_if_safe(
    int location,
    int agent_id,
    const vector<State>& states,
    const vector<vector<Action>>& staged_actions,
    const vector<int>& action_index,
    std::unordered_map<int, std::list<int>>& tpg,
    SharedEnvironment* env)
{
    auto tpg_it = tpg.find(location);
    if (tpg_it == tpg.end() || tpg_it->second.empty())
    {
        return false;
    }

    auto& visit_order = tpg_it->second;
    auto agent_visit = visit_order.end();
    for (auto it = visit_order.begin(); it != visit_order.end(); ++it)
    {
        if (*it == agent_id)
        {
            agent_visit = it;
            break;
        }
    }
    if (agent_visit == visit_order.end() || agent_visit == visit_order.begin())
    {
        return false;
    }

    if (!location_is_currently_empty(location, agent_id, states))
    {
        return false;
    }

    int actions_to_leave = planned_actions_to_leave_location_after_entry(
        agent_id, location, states, staged_actions, action_index, env);
    if (actions_to_leave == TEMPORARY_PASS_NOT_REACHED)
    {
        return false;
    }

    for (auto it = visit_order.begin(); it != agent_visit; ++it)
    {
        int blocking_agent = *it;
        int actions_away = planned_actions_to_location(
            blocking_agent, location, states, staged_actions, action_index, env);
        if (actions_away < TEMPORARY_PASS_MIN_ACTIONS_AWAY ||
            actions_to_leave > actions_away)
        {
            return false;
        }
    }

    visit_order.erase(agent_visit);
    visit_order.push_front(agent_id);
    return true;
}

// ==================== RoomAExecutor class methods ====================

void RoomAExecutor::initialize(int preprocess_time_limit)
{
    window_size = (int)env->min_planner_communication_time / (env->action_time * env->max_counter) + 4;
    previous_locations.resize(env->num_of_agents, -1);
    agent_illegal_action.resize(env->num_of_agents, false);
}

vector<State> RoomAExecutor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>>& staged_actions)
{
    // Default implementation: always append, update the predicted states based on moves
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

    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (agent_illegal_action[i])
        {
            staged_actions[i].clear();
            agent_illegal_action[i] = false;
        }
    }

    for (int i = 0; i < env->num_of_agents; i++)
    {
        previous_locations[i] = env->system_states[i].location;
    }

    auto curr_states = predicted_states;

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // First append all actions and tpg location to window size
    for (int timestep = 0; timestep < plan[0].size() && timestep < window_size; timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;

            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(i);
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }

            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
            curr_states[i].timestep += 1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }

    // Now run a mcp simulation assuming no delays for a windowed size, and obtain the actions
    vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    temp_tpg.clear();

    for (int t = 0; t < window_size; t++)
    {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (staged_actions[i].size() <= action_index[i])
            {
                curr_states[i].timestep++;
                continue;
            }

            // Simulate with mcp (no delay)
            Action curr_action = staged_actions[i][action_index[i]];
            int curr_location = curr_states[i].location;
            int curr_orientation = curr_states[i].orientation;
            int new_location = curr_location;
            int new_orientation = curr_orientation;

            assert(tpg[curr_location].front() == i);

            if (curr_action == Action::FW)
            {
                new_location = curr_location + moves[curr_orientation];
                assert(!tpg[new_location].empty());
                if (tpg[new_location].front() == i ||
                    promote_temporary_pass_if_safe(new_location, i, curr_states, staged_actions, action_index, tpg, env))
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
        // Clear dependency
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t == 0)
            {
                temp_tpg[pre_states[i].location].push_back(i);
            }

            if (pre_states[i].location != curr_states[i].location)
            {
                assert(tpg[pre_states[i].location].front() == i);
                tpg[pre_states[i].location].pop_front();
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

void RoomAExecutor::next_command(int exec_time_limit, std::vector<ExecutionCommand>& agent_command)
{
    // Update the tpg based on the current system states from last tick
    for (int i = 0; i < env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        assert(tpg[prev_location].front() == i);
        if (prev_location != curr_location && tpg[prev_location].front() == i)
        {
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }
    for (int i = 0; i < env->system_states.size(); i++)
    {
        mcp(i, agent_command);
    }
}

bool RoomAExecutor::mcp(int agent_id, std::vector<ExecutionCommand>& agent_command)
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

        if (!is_valid_location(next_location, env))
        {
            agent_illegal_action[agent_id] = true;
            env->staged_actions[agent_id].clear();
            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }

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

}  // namespace executor_room_a
// END temp/Executor_roomA.cpp: room-A

std::unique_ptr<ExecutorBackend> executor_room_a::make_executor(
    SharedEnvironment* env)
{
    return std::make_unique<RoomAExecutor>(env);
}
