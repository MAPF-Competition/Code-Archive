#include "TaskScheduler.h"
#include "scheduler.h"
#include "heuristics.h"
#include "const.h"

void TaskScheduler::analyze_map()
{
    passable_cells = 0;
    int total_degree = 0;
    int map_total = env->rows * env->cols;

    for (int loc = 0; loc < map_total; loc++)
    {
        if (env->map[loc] != 0) continue;
        passable_cells++;

        int x = loc % env->cols;
        int y = loc / env->cols;
        if (x > 0 && env->map[loc - 1] == 0) total_degree++;
        if (x < env->cols - 1 && env->map[loc + 1] == 0) total_degree++;
        if (y > 0 && env->map[loc - env->cols] == 0) total_degree++;
        if (y < env->rows - 1 && env->map[loc + env->cols] == 0) total_degree++;
    }

    float avg_degree = passable_cells > 0 ? (float)total_degree / passable_cells : 4.0f;
    float density = (float)env->num_of_agents / std::max(passable_cells, 1);

    // Effective congestion = density amplified by narrow corridors
    // avg_degree ~2.0 for narrow corridors, ~3.5 for open maps
    // Scale factor: 4/avg_degree penalizes narrow maps
    float effective_density = density * (4.0f / avg_degree);
    this->effective_density = effective_density;

    if (effective_density > 0.15 && env->num_of_agents >= 500)
    {
        // Congested corridor map — mildly disable excess agents
        // Keep 80% of agents active to reduce congestion without losing too much workforce
        max_active_agents = (int)(env->num_of_agents * 0.80);
        disabling_active = true;
    }
    else
    {
        max_active_agents = env->num_of_agents;
        disabling_active = false;
    }

    std::cout << "[TaskScheduler] passable=" << passable_cells
              << " avg_degree=" << avg_degree
              << " density=" << density
              << " eff_density=" << effective_density
              << " agents=" << env->num_of_agents
              << " max_active=" << max_active_agents
              << " disabling=" << (disabling_active ? "ON" : "OFF") << std::endl;
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/3 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);

    analyze_map();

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
    // Sum load across remaining regions this task touches
    int penalty = 0;
    const auto& task = env->task_pool[task_id];
    for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++)
    {
        int r = get_region(task.locations[j]);
        auto it = region_load.find(r);
        if (it != region_load.end())
            penalty += it->second;
    }
    return penalty;
}

void TaskScheduler::update_region_load(int task_id, int delta)
{
    const auto& task = env->task_pool[task_id];
    for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++)
    {
        int r = get_region(task.locations[j]);
        region_load[r] += delta;
    }
}

int TaskScheduler::compute_task_cost(int agent_id, int task_id)
{
    int c_loc = env->system_states.at(agent_id).location;
    int dist = 0;
    const auto& task = env->task_pool[task_id];
    for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++)
    {
        dist += DefaultPlanner::get_h(env, c_loc, task.locations[j]);
        c_loc = task.locations[j];
    }

    // Penalize delayed agents
    if (env->system_states[agent_id].delay.inDelay)
        dist += 10;

    return dist;
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    // Scheduler time: 1/5 when disabling (fewer assignments), 1/3 otherwise
    int scheduler_divisor = disabling_active ? 5 : 3;
    TimePoint endtime = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(time_limit/scheduler_divisor - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    // Compute how many new assignments we can make
    int currently_working = env->num_of_agents - (int)free_agents.size();
    int max_new_assignments = std::max(0, max_active_agents - currently_working);
    if (max_new_assignments == 0)
        return;  // all active slots filled, park remaining free agents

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

    // Dynamic congestion weight scaled by effective density
    // warehouse(0.195)→3, random(0.157)→3, sortation(0.052)→1, brc/paris→0
    int cong_weight = std::max(0, (int)(effective_density * 20.0f));

    for (int agent : free_agents)
    {
        if (timed_out) break;

        // Evaluate tasks with congestion and age factored into ranking
        struct TaskCost { int task; int cost; };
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

            // Congestion penalty (included before top-K to avoid filtering good options)
            int congestion = get_congestion_penalty(task);
            int total = dist + congestion * cong_weight;

            // Age discount: older tasks get priority (up to 25% of distance)
            int age = env->system_timestep - env->task_pool[task].t_revealed;
            int age_discount = std::min(age / 30, std::max(dist / 4, 1));
            total -= age_discount;

            agent_candidates.push_back({task, total});
        }

        // Keep top-K best tasks (ranking now includes congestion + age)
        int K = std::min((int)agent_candidates.size(), max_tasks_per_agent);
        std::partial_sort(agent_candidates.begin(), agent_candidates.begin() + K,
                          agent_candidates.end(),
                          [](const TaskCost& a, const TaskCost& b) { return a.cost < b.cost; });

        for (int k = 0; k < K; k++)
        {
            candidates.push_back({agent, agent_candidates[k].task, agent_candidates[k].cost});
        }
    }

    // Sort by combined cost
    std::sort(candidates.begin(), candidates.end(),
              [](const Assignment& a, const Assignment& b) { return a.cost < b.cost; });

    // Greedy assignment with congestion updates and agent cap
    std::unordered_set<int> assigned_agents;
    std::unordered_set<int> assigned_tasks;

    for (const auto& c : candidates)
    {
        if (assigned_agents.count(c.agent) || assigned_tasks.count(c.task))
            continue;

        // Enforce agent disabling cap
        if ((int)assigned_agents.size() >= max_new_assignments)
            break;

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
