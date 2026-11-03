#include "executor.h"
#include "default_planner/heuristics.h"
#include <unordered_map>
#include <list>
#include <cassert>

namespace MyPlanner
{

static std::unordered_map<int, std::list<int>> tpg;
static std::unordered_map<int, std::list<int>> temp_tpg;
static std::vector<int> previous_locations;
static std::vector<State> predicted_states;
static int window_size;
static bool first_execution = true;

// Delay tracking: per-location delay counts and total wait time
static std::unordered_map<int, int> location_delay_count;
static std::unordered_map<int, int> location_wait_time;

// Detect if granting agent_id access to next_location would create a deadlock cycle
static bool detect_deadlock(int agent_id, int next_location,
    SharedEnvironment* env, const std::vector<ExecutionCommand>& cmds)
{
    // If TPG is empty at next_location, no deadlock
    auto it = tpg.find(next_location);
    if (it == tpg.end() || it->second.empty()) return false;

    // If agent is at the front of the queue, no deadlock
    if (it->second.front() == agent_id) return false;

    // Check if the blocking agent is itself blocked in a cycle
    // We follow the chain: agent wants loc, loc is held by blocker,
    // blocker wants its own next loc, etc.
    // If we ever see agent_id again, there's a cycle

    int blocker = it->second.front();
    // The blocker might be stopped because its own next location is blocked
    // Check staged_actions for the blocker
    int visited_agent = blocker;
    int depth = 0;
    const int MAX_DEPTH = (int)env->num_of_agents + 1;

    while (depth < MAX_DEPTH)
    {
        if (visited_agent == agent_id) return true; // cycle detected

        if (visited_agent < 0 || visited_agent >= (int)env->num_of_agents) break;

        // Check what this agent wants to do
        if (visited_agent >= (int)env->staged_actions.size()) break;
        if (env->staged_actions[visited_agent].empty()) break;

        Action action = env->staged_actions[visited_agent].front();
        if (action != Action::FW) break; // rotating agents don't cause gridlock

        // Compute where this agent wants to go
        int moves[4] = {1, env->cols, -1, -env->cols};
        int loc = env->system_states[visited_agent].location;
        int ori = env->system_states[visited_agent].orientation;
        int target_loc = loc + moves[ori];

        // Check who holds TPG at the target
        auto tit = tpg.find(target_loc);
        if (tit == tpg.end() || tit->second.empty()) break;
        if (tit->second.front() == visited_agent) break; // agent can go

        visited_agent = tit->second.front();
        depth++;
    }

    return false;
}

void execute_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    window_size = (int)env->min_planner_communication_time
        / (env->action_time * env->max_counter) + 1;
    previous_locations.resize(env->num_of_agents, -1);
    location_delay_count.clear();
    location_wait_time.clear();
}

std::vector<State> execute_process_new_plan(
    int sync_time_limit, Plan& plan_struct,
    std::vector<std::vector<Action>>& staged_actions,
    SharedEnvironment* env)
{
    if (predicted_states.size() != env->num_of_agents)
        predicted_states = env->system_states;

    if (first_execution)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            int loc = env->curr_states[i].location;
            if (tpg.find(loc) == tpg.end())
                tpg[loc].push_back(i);
        }
        first_execution = false;
    }

    for (int i = 0; i < env->num_of_agents; i++)
        previous_locations[i] = env->system_states[i].location;

    auto curr_states = predicted_states;
    int moves[4] = {1, env->cols, -1, -env->cols};
    auto& plan = plan_struct.actions;

    // Stage actions and build TPG
    for (int timestep = 0; timestep < (int)plan[0].size() && timestep < window_size; timestep++)
    {
        for (int i = 0; i < (int)plan.size(); i++)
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
                if (new_orientation == -1) new_orientation = 3;
            }

            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
            curr_states[i].timestep += 1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
                staged_actions[i].push_back(plan[i][timestep]);
        }
    }

    // MCP simulation for windowed execution
    std::vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    temp_tpg.clear();

    for (int t = 0; t < window_size; t++)
    {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if ((int)staged_actions[i].size() <= action_index[i])
            {
                curr_states[i].timestep++;
                continue;
            }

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
                if (tpg[new_location].front() == i)
                {
                    action_index[i]++;
                }
                else
                {
                    new_location = curr_location;
                }
            }
            else if (curr_action == Action::CR || curr_action == Action::CCR)
            {
                if (curr_action == Action::CR)
                    new_orientation = (curr_orientation + 1) % 4;
                else
                {
                    new_orientation = (curr_orientation - 1) % 4;
                    if (new_orientation == -1) new_orientation = 3;
                }
                action_index[i]++;
            }

            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
        }

        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t == 0)
                temp_tpg[pre_states[i].location].push_back(i);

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
        if (action_index[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(action_index[i]);
    }

    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;
}

void execute_next_command(int exec_time_limit,
    std::vector<ExecutionCommand>& agent_command,
    SharedEnvironment* env)
{
    // Update TPG based on actual system states
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;

        if (tpg.count(prev_location) && !tpg[prev_location].empty())
        {
            if (tpg[prev_location].front() == i && prev_location != curr_location)
            {
                tpg[prev_location].pop_front();
                previous_locations[i] = curr_location;
            }
        }
    }

    // Issue commands with deadlock-aware MCP
    for (int i = 0; i < (int)env->system_states.size(); i++)
        mcp(i, agent_command, env);
}

bool mcp(int agent_id, std::vector<ExecutionCommand>& agent_command,
    SharedEnvironment* env)
{
    if ((int)env->staged_actions[agent_id].size() <= 0)
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }

    Action staged = env->staged_actions[agent_id].front();

    // Non-FW actions (rotations) are always allowed
    if (staged != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }

    // FW action: check TPG
    int moves[4] = {1, env->cols, -1, -env->cols};
    int curr_location = env->system_states[agent_id].location;
    int curr_orientation = env->system_states[agent_id].orientation;
    int next_location = curr_location + moves[curr_orientation];

    auto it = tpg.find(next_location);
    if (it == tpg.end() || it->second.empty())
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    // Priority-aware TPG: the highest-priority agent in the queue goes first.
    // This prevents cascading delays when a lower-priority agent is blocked.
    // Priority = distance to goal (lower = closer = higher priority).
    int best_priority = INT_MAX;
    int best_agent = -1;
    for (int a : it->second)
    {
        int p = 0;
        if (a < (int)env->goal_locations.size() && !env->goal_locations[a].empty())
            p = DefaultPlanner::get_h(env, env->curr_states[a].location,
                env->goal_locations[a].front().first);
        if (p < best_priority) {
            best_priority = p;
            best_agent = a;
        }
    }

    if (best_agent == agent_id)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    // Not highest priority — check for deadlock before STOP
    if (detect_deadlock(agent_id, next_location, env, agent_command))
    {
        location_delay_count[next_location]++;
        location_wait_time[next_location] += 1;
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    agent_command[agent_id] = ExecutionCommand::STOP;
    return false;
}

}
