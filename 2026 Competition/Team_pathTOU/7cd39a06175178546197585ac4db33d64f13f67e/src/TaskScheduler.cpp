#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include "heuristics.h"
#include <queue>
#include <set>
#include <algorithm>

namespace {
    std::mt19937 mt;
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
    bool is_start = true;
    std::set<int> assigned_agents;
    int maximum_number_of_planned_agents = 2200;
}

/**
 * Initializes the task scheduler with a given time limit for preprocessing.
 * 
 * This function prepares the task scheduler by allocating up to half of the given preprocessing time limit 
 * and adjust for a specified tolerance to account for potential timing errors. 
 * It ensures that initialization does not exceed the allocated time.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 *
 */
void TaskScheduler::initialize(int preprocess_time_limit)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    free_agents.clear();
    free_tasks.clear();
    DefaultPlanner::schedule_initialize(limit, env);
    DefaultPlanner::init_heuristics(env);
    
    is_start = true;
    assigned_agents.clear();
    
    // Initialize spatial hash grid based on map size
    // For sparse corridor maps, use larger grid cells to group nearby locations
    if (env->rows > 0 && env->cols > 0) {
        // Adaptive grid size: larger maps use bigger cells
        spatial_grid_size = std::max(8, std::min(32, static_cast<int>(std::sqrt(env->rows * env->cols) / 20)));
        spatial_rows = (env->rows + spatial_grid_size - 1) / spatial_grid_size;
        spatial_cols = (env->cols + spatial_grid_size - 1) / spatial_grid_size;
    } else {
        spatial_grid_size = 16;
        spatial_rows = 1;
        spatial_cols = 1;
    }
    
    cache_hits = 0;
    cache_misses = 0;
}

// Get spatial hash cell index for a given location
int TaskScheduler::get_spatial_hash_cell(int location) const {
    int row = location / env->cols;
    int col = location % env->cols;
    int grid_row = row / spatial_grid_size;
    int grid_col = col / spatial_grid_size;
    return grid_row * spatial_cols + grid_col;
}

// Build spatial hash for all free tasks
void TaskScheduler::build_spatial_hash() {
    clear_spatial_hash();
    
    for (int t_id : free_tasks) {
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end()) continue;
        
        const auto& task = it->second;
        if (task.locations.empty()) continue;
        
        // Insert first errand location into spatial hash
        int loc = task.locations.front();
        int cell = get_spatial_hash_cell(loc);
        spatial_grid[cell].push_back(t_id);
        
        // Also insert the last location for better coverage
        if (task.locations.size() > 1) {
            int last_loc = task.locations.back();
            int last_cell = get_spatial_hash_cell(last_loc);
            if (last_cell != cell) {
                spatial_grid[last_cell].push_back(t_id);
            }
        }
    }
}

// Clear spatial hash
void TaskScheduler::clear_spatial_hash() {
    spatial_grid.clear();
    task_to_cells.clear();
}

// Get cached heuristic value or compute and cache it
int TaskScheduler::get_heuristic_cached(int source, int target) {
    auto src_it = heuristic_cache.find(source);
    if (src_it != heuristic_cache.end()) {
        auto tgt_it = src_it->second.find(target);
        if (tgt_it != src_it->second.end()) {
            cache_hits++;
            return tgt_it->second;
        }
    }
    
    cache_misses++;
    int h = DefaultPlanner::get_h(env, source, target);
    
    // Add to cache with size limit
    if (heuristic_cache.size() < static_cast<size_t>(HEURISTIC_CACHE_SIZE / 10)) {
        heuristic_cache[source][target] = h;
    }
    
    return h;
}

// Get candidate tasks from nearby spatial hash cells
std::vector<int> TaskScheduler::get_nearby_task_candidates(int agent_loc, int search_radius) {
    std::vector<int> candidates;
    std::unordered_set<int> seen;
    
    int agent_cell = get_spatial_hash_cell(agent_loc);
    int agent_row = agent_cell / spatial_cols;
    int agent_col = agent_cell % spatial_cols;
    
    // Search in expanding rings around the agent
    for (int r = -search_radius; r <= search_radius; r++) {
        for (int c = -search_radius; c <= search_radius; c++) {
            int grid_row = agent_row + r;
            int grid_col = agent_col + c;
            
            if (grid_row < 0 || grid_row >= spatial_rows || 
                grid_col < 0 || grid_col >= spatial_cols) {
                continue;
            }
            
            int cell = grid_row * spatial_cols + grid_col;
            auto cell_it = spatial_grid.find(cell);
            if (cell_it != spatial_grid.end()) {
                for (int t_id : cell_it->second) {
                    if (seen.insert(t_id).second) {
                        candidates.push_back(t_id);
                    }
                }
            }
        }
    }
    
    return candidates;
}

/**
 * Plans a task schedule within a specified time limit.
 * 
 * This function schedules tasks using a batch assignment approach inspired by
 * the GameScheduler algorithm. It collects free agents and tasks, computes
 * a cost matrix, and performs greedy assignment with location repetition limits.
 * 
 * @param time_limit The total time limit allocated for scheduling (in milliseconds).
 * @param proposed_schedule A reference to a vector that will be populated with the proposed schedule (next task id for each agent).
 */

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Build spatial hash for fast task lookup
    build_spatial_hash();
    
    // Collect free agents and agents with initial tasks
    std::vector<int> free_agents_vec;
    std::set<int> agents_with_initial_task;
    
    if (is_start) {
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (env->curr_task_schedule[i] == -1) {
                if (free_agents.find(i) != free_agents.end()) {
                    free_agents_vec.push_back(i);
                }
            } else if (env->task_pool.count(env->curr_task_schedule[i]) && 
                       env->task_pool[env->curr_task_schedule[i]].idx_next_loc == 0) {
                agents_with_initial_task.insert(i);
            }
        }
    } else {
        for (int i : assigned_agents) {
            if (env->curr_task_schedule[i] == -1) {
                if (free_agents.find(i) != free_agents.end()) {
                    free_agents_vec.push_back(i);
                }
            } else if (env->task_pool.count(env->curr_task_schedule[i]) && 
                       env->task_pool[env->curr_task_schedule[i]].idx_next_loc == 0) {
                agents_with_initial_task.insert(i);
            }
        }
    }
    
    // Collect free tasks
    std::vector<int> free_tasks_vec;
    for (const auto& task : env->task_pool) {
        if (task.second.agent_assigned == -1 && free_tasks.find(task.first) != free_tasks.end()) {
            free_tasks_vec.push_back(task.first);
        }
    }
    
    // Compute location assignment statistics
    std::unordered_map<int, int> location_assignment_count;
    std::unordered_map<int, int> location_available_count;
    int max_location_reps = 0;
    
    for (auto& task : env->task_pool) {
        int location = task.second.get_next_loc();
        if (task.second.idx_next_loc == 0) {
            location_available_count[location]++;
            max_location_reps = std::max(max_location_reps, location_available_count[location]);
        }
        if (task.second.agent_assigned != -1) {
            location_assignment_count[location]++;
        }
    }
    
    // Organize free tasks by location
    std::unordered_map<int, std::vector<std::pair<int, int>>> location_to_tasks;
    int min_task_cost = INT_MAX;
    
    for (int task_id : free_tasks_vec) {
        const Task& task = env->task_pool[task_id];
        int location = task.locations[0];
        int cost = 0;
        for (size_t i = 0; i + 1 < task.locations.size(); ++i) {
            cost += DefaultPlanner::get_h(env, task.locations[i], task.locations[i+1]);
        }
        location_to_tasks[location].push_back({cost, task_id});
        min_task_cost = std::min(min_task_cost, cost);
    }
    
    for (auto& entry : location_to_tasks) {
        std::sort(entry.second.begin(), entry.second.end());
    }
    
    // Build candidate task location list with repetition limits
    std::vector<std::pair<int, int>> task_candidates; // (location, adjusted_cost)
    const int LIMIT = 7;
    int cost_divisor = (free_agents_vec.size() < 40) ? 5 : 20;
    
    for (auto& entry : location_to_tasks) {
        int location = entry.first;
        int allowed = LIMIT - location_assignment_count[location];
        for (int i = 0; i < std::min((int)entry.second.size(), std::max(0, allowed)); ++i) {
            int adjusted_cost = (entry.second[i].first - min_task_cost) / cost_divisor;
            task_candidates.push_back({location, adjusted_cost});
        }
    }
    
    // If not enough candidates, set all costs to 0
    if (task_candidates.size() < 1.2 * std::min(maximum_number_of_planned_agents, (int)free_agents_vec.size())) {
        for (auto& tc : task_candidates) {
            tc.second = 0;
        }
    }
    
    // Collect agent locations
    std::vector<int> agent_locations;
    for (int agent : free_agents_vec) {
        agent_locations.push_back(env->curr_states.at(agent).location);
    }
    
    // Greedy assignment
    std::vector<bool> task_used(task_candidates.size(), false);
    
    for (size_t i = 0; i < free_agents_vec.size(); ++i) {
        //keep assigning until timeout
        if (std::chrono::steady_clock::now() > endtime) {
            break;
        }
        
        int agent = free_agents_vec[i];
        int agent_loc = agent_locations[i];
        int best_task_idx = -1;
        int best_cost = INT_MAX;
        
        for (size_t j = 0; j < task_candidates.size(); ++j) {
            if (task_used[j]) continue;
            
            int task_loc = task_candidates[j].first;
            int dist = get_heuristic_cached(agent_loc, task_loc);
            int total_cost = dist + task_candidates[j].second;
            
            if (total_cost < best_cost) {
                best_cost = total_cost;
                best_task_idx = j;
            }
        }
        
        if (best_task_idx != -1) {
            task_used[best_task_idx] = true;
            int location = task_candidates[best_task_idx].first;
            
            // Find actual task at this location
            auto& tasks_at_loc = location_to_tasks[location];
            int assigned_task = -1;
            for (auto& [cost, task_id] : tasks_at_loc) {
                if (free_tasks.find(task_id) != free_tasks.end()) {
                    assigned_task = task_id;
                    break;
                }
            }
            
            if (assigned_task != -1) {
                if (is_start) {
                    if ((int)assigned_agents.size() < maximum_number_of_planned_agents) {
                        assigned_agents.insert(agent);
                        proposed_schedule[agent] = assigned_task;
                        free_tasks.erase(assigned_task);
                        free_agents.erase(agent);
                    } else {
                        proposed_schedule[agent] = -1;
                    }
                } else {
                    proposed_schedule[agent] = assigned_task;
                    free_tasks.erase(assigned_task);
                    free_agents.erase(agent);
                }
            } else {
                proposed_schedule[agent] = -1;
            }
        } else {
            proposed_schedule[agent] = -1;
        }
    }
    
    // Unassigned agents
    for (int agent : free_agents_vec) {
        if (free_agents.find(agent) != free_agents.end()) {
            proposed_schedule[agent] = -1;
        }
    }
    
    if ((int)assigned_agents.size() == maximum_number_of_planned_agents) {
        is_start = false;
    }
    
    // Periodically clear cache to prevent unbounded growth
    if (cache_misses > 10000) {
        heuristic_cache.clear();
        cache_hits = 0;
        cache_misses = 0;
    }
    
    return;
}
