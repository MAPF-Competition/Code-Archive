#include "TaskScheduler.h"
#include "scheduler.h"
#include "const.h"
#include <vector>
#include <queue>
#include <unordered_set>
#include <cmath>
#include <iostream>

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);    
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    proposed_schedule = env->curr_task_schedule;
    
    std::unordered_set<int> busy_tasks;
    std::vector<int> free_robots;

    // =====================================================================
    // 1. FREEZE ACTIVE JOBS (BUG FIXED)
    // =====================================================================
    for (int i = 0; i < env->num_of_agents; ++i) {
        int current_task = proposed_schedule[i];
        
        if (current_task != -1) { 
            // CHECK IF THE TASK IS ACTUALLY FINISHED!
            if (env->task_pool[current_task].is_finished()) {
                // The robot finished its job. Free it up and clear the schedule.
                proposed_schedule[i] = -1;
                free_robots.push_back(i);
            } else {
                // The robot is still working. Lock it in.
                busy_tasks.insert(current_task);
            }
        } else {
            // Robot had no job to begin with.
            free_robots.push_back(i);
        }
    }

    if (free_robots.empty()) return;

    // =====================================================================
    // 2. MAP AVAILABLE TASKS
    // =====================================================================
    std::vector<std::vector<int>> tasks_at_loc(env->rows * env->cols);
    int available_task_count = 0;
    
    for (auto& pair : env->task_pool) {
        int task_id = pair.first;
        Task& task = pair.second;
        if (busy_tasks.find(task_id) == busy_tasks.end() && !task.is_finished()) {
            tasks_at_loc[task.get_next_loc()].push_back(task_id);
            available_task_count++;
        }
    }

    if (available_task_count == 0) return;

    // =====================================================================
    // 3. CONCURRENT MULTI-SOURCE FLOOD FILL (The Maze Killer)
    // =====================================================================
    std::queue<int> q;
    std::vector<int> source_robot(env->rows * env->cols, -1);
    std::vector<bool> robot_assigned(env->num_of_agents, false);

    // Seed the queue with all free robots
    for (int r : free_robots) {
        int loc = env->curr_states[r].location;
        q.push(loc);
        source_robot[loc] = r;
        
        // Instant check: Is a task directly underneath the robot right now?
        if (!tasks_at_loc[loc].empty()) {
            proposed_schedule[r] = tasks_at_loc[loc].back();
            tasks_at_loc[loc].pop_back();
            robot_assigned[r] = true;
            available_task_count--;
        }
    }

    int moves[4] = {-env->cols, 1, env->cols, -1}; // Up, Right, Down, Left

    while (!q.empty() && available_task_count > 0) 
    {
        int curr_loc = q.front();
        q.pop();

        int r = source_robot[curr_loc];
        
        if (robot_assigned[r]) continue; 

        int x = curr_loc % env->cols;
        
        for (int i = 0; i < 4; ++i) 
        {
            int next_loc = curr_loc + moves[i];
            
            // Strict Grid Boundaries
            if (i == 0 && curr_loc < env->cols) continue; // Cannot move Up
            if (i == 1 && x == env->cols - 1) continue;   // Cannot move Right
            if (i == 2 && curr_loc >= (env->rows - 1) * env->cols) continue; // Cannot move Down
            if (i == 3 && x == 0) continue;               // Cannot move Left

            // If it is NOT a wall, and no other robot's flood-fill has touched it yet
            if (env->map[next_loc] != 1 && source_robot[next_loc] == -1) 
            {
                source_robot[next_loc] = r; 
                
                // Did the flood-fill hit a task?
                if (!tasks_at_loc[next_loc].empty()) {
                    proposed_schedule[r] = tasks_at_loc[next_loc].back();
                    tasks_at_loc[next_loc].pop_back();
                    robot_assigned[r] = true;
                    available_task_count--;
                } else {
                    q.push(next_loc); // Keep flowing outward
                }
            }
        }
    }

    // =====================================================================
    // 4. THE FALLBACK (Manhattan Safety Net)
    // =====================================================================
    std::vector<int> leftover_tasks;
    for (int loc = 0; loc < env->rows * env->cols; ++loc) {
        for (int t_id : tasks_at_loc[loc]) {
            leftover_tasks.push_back(t_id);
        }
    }

    if (!leftover_tasks.empty()) 
    {
        for (int r : free_robots) {
            if (robot_assigned[r]) continue;
            
            int r_loc = env->curr_states[r].location;
            int ry = r_loc / env->cols;
            int rx = r_loc % env->cols;
            
            int best_task_idx = -1;
            int min_dist = 9999999;
            
            for (size_t j = 0; j < leftover_tasks.size(); ++j) {
                int t_id = leftover_tasks[j];
                if (t_id == -1) continue;
                
                int t_loc = env->task_pool[t_id].get_next_loc();
                int ty = t_loc / env->cols;
                int tx = t_loc % env->cols;
                
                int dist = std::abs(rx - tx) + std::abs(ry - ty);
                if (dist < min_dist) {
                    min_dist = dist;
                    best_task_idx = j;
                }
            }
            
            if (best_task_idx != -1) {
                proposed_schedule[r] = leftover_tasks[best_task_idx];
                leftover_tasks[best_task_idx] = -1; 
            }
        }
    }
}