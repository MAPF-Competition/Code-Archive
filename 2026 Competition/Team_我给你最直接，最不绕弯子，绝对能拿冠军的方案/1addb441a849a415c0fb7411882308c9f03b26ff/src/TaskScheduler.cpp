#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void TaskScheduler::computeZones()
{
    int rows = env->rows;
    int cols = env->cols;
    loc_to_zone.resize(rows * cols);
    for (int r = 0; r < rows; r++)
    {
        int rz = std::min(r * NUM_ROW_ZONES / rows, NUM_ROW_ZONES - 1);
        for (int c = 0; c < cols; c++)
        {
            int cz = std::min(c * NUM_COL_ZONES / cols, NUM_COL_ZONES - 1);
            loc_to_zone[r * cols + c] = rz * NUM_COL_ZONES + cz;
        }
    }
    zone_congestion.resize(NUM_ZONES, 1.0);
}

void TaskScheduler::updateZoneCongestion()
{
    std::vector<int> agent_count(NUM_ZONES, 0);
    std::vector<int> task_count(NUM_ZONES, 0);
    
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int zone = getZone(env->curr_states.at(i).location);
        agent_count[zone]++;
    }
    
    for (const auto& entry : env->task_pool)
    {
        if (!entry.second.locations.empty())
        {
            int zone = getZone(entry.second.locations[entry.second.idx_next_loc]);
            task_count[zone]++;
        }
    }
    
    for (int z = 0; z < NUM_ZONES; z++)
    {
        double density = (agent_count[z] + task_count[z]) / 6.0;
        zone_congestion[z] = 1.0 + density * 0.3 + density * density * 0.2;
    }
}

int TaskScheduler::getPrefixCongestedCost(int agent_loc, int task_id) const
{
    const auto& task = env->task_pool[task_id];
    int start_idx = task.idx_next_loc;
    int num_remaining = task.locations.size() - start_idx;
    if (num_remaining <= 0) return 0;

    int prefix_sum = 0;
    int cumulative_cost = 0;
    int c_loc = agent_loc;
    int current_zone = getZone(agent_loc);

    for (int i = start_idx; i < (int)task.locations.size(); i++)
    {
        int loc = task.locations[i];
        int segment_dist = DefaultPlanner::get_h(env, c_loc, loc);
        int target_zone = getZone(loc);

        if (current_zone != target_zone)
        {
            segment_dist += static_cast<int>(cross_zone_penalty);
        }

        double congestion_factor = (zone_congestion[current_zone] + zone_congestion[target_zone]) / 2.0;
        segment_dist = static_cast<int>(segment_dist * congestion_factor);

        cumulative_cost += segment_dist;
        prefix_sum += cumulative_cost;

        c_loc = loc;
        current_zone = target_zone;
    }

    return prefix_sum;
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    free_agents.clear();
    free_tasks.clear();
    computeZones();
    DefaultPlanner::schedule_initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    
    updateZoneCongestion();

    std::unordered_set<int>::iterator it = free_agents.begin();
    while (it != free_agents.end())
    {
        if (std::chrono::steady_clock::now() > endtime)
            break;

        int i = *it;
        assert(env->curr_task_schedule[i] == -1);

        int agent_loc = env->curr_states.at(i).location;
        int agent_zone = getZone(agent_loc);

        int min_task_i = -1;
        int min_task_cost = INT_MAX;
        int same_zone_best = -1;
        int same_zone_cost = INT_MAX;
        int adj_zone_best = -1;
        int adj_zone_cost = INT_MAX;
        int count = 0;

        for (int t_id : free_tasks)
        {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                break;

            int cost = getPrefixCongestedCost(agent_loc, t_id);

            if (cost < min_task_cost)
            {
                min_task_i = t_id;
                min_task_cost = cost;
            }

            int task_zone = getZone(env->task_pool[t_id].locations[env->task_pool[t_id].idx_next_loc]);
            if (task_zone == agent_zone && cost < same_zone_cost)
            {
                same_zone_best = t_id;
                same_zone_cost = cost;
            }
            else if (isAdjacentZone(agent_zone, task_zone) && cost < adj_zone_cost)
            {
                adj_zone_best = t_id;
                adj_zone_cost = cost;
            }
            count++;
        }

        if (min_task_i != -1)
        {
            int threshold = std::max(min_task_cost / 3, 20);
            int final_task = min_task_i;

            if (same_zone_best != -1 && same_zone_cost <= min_task_cost + threshold)
                final_task = same_zone_best;
            else if (adj_zone_best != -1 && adj_zone_cost <= min_task_cost + threshold)
                final_task = adj_zone_best;

            proposed_schedule[i] = final_task;
            it = free_agents.erase(it);
            free_tasks.erase(final_task);
        }
        else
        {
            proposed_schedule[i] = -1;
            it++;
        }
    }
    return;
}
