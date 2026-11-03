#include "Executor.h"

#include "default_executor.h"

std::vector<int> consecutive_wait_times;
const int DEADLOCK_THRESHOLD = 15;

int get_free_neighbors(int location, SharedEnvironment* env) {
    int free_count = 0;
    int moves[4] = {1, env->cols, -1, -env->cols};
    for (int i = 0; i < 4; i++) {
        int neighbor = location + moves[i];
        if (neighbor >= 0 && neighbor < env->rows * env->cols) {
            if (env->map[neighbor] == 0) free_count++;
        }
    }
    return free_count;
}

void Executor::initialize(int preprocess_time_limit)
{
    // window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 1; //calculate the window size based on the communication time limit and action execution time
    // previous_locations.resize(env->num_of_agents, -1);
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
    consecutive_wait_times.assign(env->num_of_agents, 0);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions) {
    return DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command) {
    // baseline intentions
    DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
    
    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<int> cell_occupancy(env->rows * env->cols, -1);
    for (int i = 0; i < env->num_of_agents; i++) {
        cell_occupancy[env->system_states[i].location] = i;
    }

    // Pre-emptive policies
    for (int agent_id = 0; agent_id < env->num_of_agents; agent_id++) {
        if (env->staged_actions[agent_id].empty() || agent_command[agent_id] == ExecutionCommand::STOP) continue;

        if (env->staged_actions[agent_id].front() == Action::FW) {
            int curr_loc = env->system_states[agent_id].location;
            int curr_ori = env->system_states[agent_id].orientation;
            int next_loc = curr_loc + moves[curr_ori];

            // Convoy Spacing
            if (env->staged_actions[agent_id].size() > 1 && env->staged_actions[agent_id][1] == Action::FW) {
                int next_next_loc = next_loc + moves[curr_ori];
                if (next_next_loc >= 0 && next_next_loc < env->rows * env->cols) {
                    int far_agent = cell_occupancy[next_next_loc];

                    if (far_agent != -1 && consecutive_wait_times[far_agent] > 0) {
                        agent_command[agent_id] = ExecutionCommand::STOP;
                        continue;
                    }
                }
            }

            // Look-ahead for intersection safety
            int current_freedom = get_free_neighbors(curr_loc, env);
            int next_freedom = get_free_neighbors(next_loc, env);
            if (current_freedom <= 2 && next_freedom >= 3) {
                int lookahead_loc = curr_loc;
                int lookahead_ori = curr_ori;
                int intersection_steps = 0;
                bool blocked_exit = false;
                for (int step = 0; step < env->staged_actions[agent_id].size(); step++) {
                    if (intersection_steps > 2 && !blocked_exit) {
                        // intersection more than 2 steps long, go.
                        return;
                    }
                    Action act = env->staged_actions[agent_id][step];
                    if      (act == Action::CR)  lookahead_ori = (lookahead_ori + 1) % 4;
                    else if (act == Action::CCR) lookahead_ori = (lookahead_ori + 3) % 4;
                    else if (act == Action::FW) {
                        lookahead_loc += moves[lookahead_ori];
                        if (lookahead_loc < 0 || lookahead_loc >= env->rows * env->cols) break;

                        int step_freedom = get_free_neighbors(lookahead_loc, env);
                        int step_occupancy = cell_occupancy[lookahead_loc];
                        if (step_freedom >= 3) {
                            intersection_steps++;
                            if (step_occupancy != -1 && (agent_command[step_occupancy] == ExecutionCommand::STOP || consecutive_wait_times[step_occupancy] > 0)) {
                                // if the next step in the intersection is occupied, we consider the exit blocked and stop to wait for the jam ahead to clear, preventing getting stuck in the middle of the intersection.
                                blocked_exit = true;
                                break;
                            }

                        } else {
                            if (step_occupancy != -1 && (agent_command[step_occupancy] == ExecutionCommand::STOP || consecutive_wait_times[step_occupancy] > 0)) {
                                // exit blocked
                                blocked_exit = true;
                            }
                            // found exit
                            break; 
                        }
                    }
                }
                if (intersection_steps <= 2 && blocked_exit) {
                    agent_command[agent_id] = ExecutionCommand::STOP;
                    return;
                }
                
            }
        }
    }

    // Collision shielding
    bool changed = true;
    int passes = 0;
    while (changed && passes < env->num_of_agents) {
        changed = false;
        passes++;
        for (int agent_id = 0; agent_id < env->num_of_agents; agent_id++) {
            if (env->staged_actions[agent_id].empty() || agent_command[agent_id] == ExecutionCommand::STOP) continue;

            if (env->staged_actions[agent_id].front() == Action::FW) {
                int curr_loc = env->system_states[agent_id].location;
                int curr_ori = env->system_states[agent_id].orientation;
                int next_loc = curr_loc + moves[curr_ori];

                int blocking_agent = cell_occupancy[next_loc];
                // must stop if the agent immediately in front is stopped or deadlocked
                if (blocking_agent != -1 && agent_command[blocking_agent] == ExecutionCommand::STOP) {
                    agent_command[agent_id] = ExecutionCommand::STOP;
                    changed = true; 
                    // This triggers another pass to stop the agents behind
                }
            }
        }
    }

    // Deadlock tracking
    for (int i = 0; i < env->num_of_agents; i++) {
        if (!env->staged_actions[i].empty() && agent_command[i] == ExecutionCommand::STOP) {
            consecutive_wait_times[i]++;
        } else {
            consecutive_wait_times[i] = 0;
        }
    }

}