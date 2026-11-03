#include "TaskScheduler.h"
#include "scheduler.h"
#include "heuristics.h"
#include "const.h"

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/3 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);

    // Set region size based on map dimensions (larger maps = larger regions)
    int map_size = std::max(env->cols, env->rows);
    if (map_size > 200)
        region_size = 16;
    else if (map_size > 50)
        region_size = 8;
    else
        region_size = 4;
}

int TaskScheduler::get_region(int location)
{
    int x = location % env->cols;
    int y = location / env->cols;
    int rx = x / region_size;
    int ry = y / region_size;
    int rcols = (env->cols + region_size - 1) / region_size;
    return ry * rcols + rx;
}

int TaskScheduler::get_congestion_penalty(int task_id)
{
    // Sum load across all regions this task touches
    int penalty = 0;
    for (int loc : env->task_pool[task_id].locations)
    {
        int r = get_region(loc);
        auto it = region_load.find(r);
        if (it != region_load.end())
            penalty += it->second;
    }
    return penalty;
}

void TaskScheduler::update_region_load(int task_id, int delta)
{
    for (int loc : env->task_pool[task_id].locations)
    {
        int r = get_region(loc);
        region_load[r] += delta;
    }
}

int TaskScheduler::compute_task_cost(int agent_id, int task_id)
{
    int c_loc = env->system_states.at(agent_id).location;
    int dist = 0;
    for (int loc : env->task_pool[task_id].locations)
    {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }

    // Penalize delayed agents
    if (env->system_states[agent_id].delay.inDelay)
        dist += 10;

    return dist;
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    TimePoint endtime = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(time_limit/3 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    // Build region load from currently assigned agents (not free ones)
    region_load.clear();
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int tid = env->curr_task_schedule[i];
        if (tid != -1 && !free_agents.count(i))
            update_region_load(tid, 1);
    }

    // For each free agent, find its K-nearest tasks (avoid evaluating all pairs)
    struct Assignment {
        int agent;
        int task;
        int cost;  // combined cost: distance + congestion
    };

    std::vector<Assignment> candidates;
    int max_tasks_per_agent = std::min((int)free_tasks.size(), 50);
    candidates.reserve(free_agents.size() * max_tasks_per_agent);

    int eval_count = 0;
    bool timed_out = false;

    // Pre-compute agent locations for fast access
    std::vector<int> agent_locs(env->num_of_agents);
    for (int a : free_agents)
        agent_locs[a] = env->system_states[a].location;

    // Convert free_tasks to vector for random access
    std::vector<int> task_vec(free_tasks.begin(), free_tasks.end());

    for (int agent : free_agents)
    {
        if (timed_out) break;

        // Evaluate tasks and keep only the best K
        struct TaskCost { int task; int dist; };
        std::vector<TaskCost> agent_candidates;
        agent_candidates.reserve(task_vec.size());

        for (int task : task_vec)
        {
            if (++eval_count % 100 == 0 && std::chrono::steady_clock::now() > endtime)
            {
                timed_out = true;
                break;
            }
            int dist = compute_task_cost(agent, task);
            agent_candidates.push_back({task, dist});
        }

        // Keep top-K nearest tasks
        int K = std::min((int)agent_candidates.size(), max_tasks_per_agent);
        std::partial_sort(agent_candidates.begin(), agent_candidates.begin() + K,
                          agent_candidates.end(),
                          [](const TaskCost& a, const TaskCost& b) { return a.dist < b.dist; });

        // Add to global candidates with congestion penalty
        // Scale congestion weight: only meaningful with enough agents to cause jams
        int cong_weight = (env->num_of_agents >= 500) ? 3 : 0;

        for (int k = 0; k < K; k++)
        {
            int congestion = get_congestion_penalty(agent_candidates[k].task);
            int cong_cost = congestion * cong_weight;
            int total_cost = agent_candidates[k].dist + cong_cost;

            // Task age bonus: older tasks get priority (discount up to 20% of cost)
            int age = env->system_timestep - env->task_pool[agent_candidates[k].task].t_revealed;
            int age_discount = std::min(age / 50, agent_candidates[k].dist / 5);
            total_cost -= age_discount;

            candidates.push_back({agent, agent_candidates[k].task, total_cost});
        }
    }

    // Sort by combined cost
    std::sort(candidates.begin(), candidates.end(),
              [](const Assignment& a, const Assignment& b) { return a.cost < b.cost; });

    // Greedy assignment with congestion updates
    std::unordered_set<int> assigned_agents;
    std::unordered_set<int> assigned_tasks;

    for (const auto& c : candidates)
    {
        if (assigned_agents.count(c.agent) || assigned_tasks.count(c.task))
            continue;

        proposed_schedule[c.agent] = c.task;
        assigned_agents.insert(c.agent);
        assigned_tasks.insert(c.task);
        free_agents.erase(c.agent);
        free_tasks.erase(c.task);

        // Update congestion map so subsequent assignments avoid this area
        update_region_load(c.task, 1);

        if (free_agents.empty())
            break;
    }
}
