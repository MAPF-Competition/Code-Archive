// LoRR26 SmartScheduler V2: conservative, zero-error batch scheduling.
//
// This scheduler improves the default greedy baseline while respecting the
// asynchronous schedule handoff used by the LoRR start-kit. The key safety
// rule is: never clear the in-flight proposed_schedule. We clean invalid
// entries, preserve opened/accepted tasks, and only assign agents that are
// known to be free. This avoids duplicate assignments during the planner
// communication delay.

#include "scheduler.h"
#include "utils.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <queue>
#include <tuple>
#include <unordered_set>
#include <unordered_map>
#include <vector>

namespace DefaultPlanner{

std::mt19937 mt;
static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;
static std::vector<unsigned char> busy_agent;
static std::unordered_set<int> legacy_free_agents;
static std::unordered_set<int> legacy_free_tasks;

namespace {

struct TaskInfo
{
    int task_id;
    int first_loc;
    int tail_cost;
    int revealed;
};

struct Edge
{
    int cost;
    int agent;
    int task_index;
};

static inline bool task_done(const Task& t)
{
    return t.idx_next_loc >= static_cast<int>(t.locations.size()) || t.t_completed >= 0;
}

static inline int mdist(const SharedEnvironment* env, int a, int b)
{
    if (a < 0 || b < 0 || env->cols <= 0) return MAX_TIMESTEP/2;
    int ar = a / env->cols, ac = a % env->cols;
    int br = b / env->cols, bc = b % env->cols;
    return std::abs(ar - br) + std::abs(ac - bc);
}

static inline int agent_loc(const SharedEnvironment* env, int agent)
{
    if (agent >= 0 && agent < static_cast<int>(env->curr_states.size()) && env->curr_states[agent].location >= 0)
        return env->curr_states[agent].location;
    if (agent >= 0 && agent < static_cast<int>(env->system_states.size()) && env->system_states[agent].location >= 0)
        return env->system_states[agent].location;
    if (agent >= 0 && agent < static_cast<int>(env->start_states.size()) && env->start_states[agent].location >= 0)
        return env->start_states[agent].location;
    return -1;
}

static int tail_mdist(const SharedEnvironment* env, const Task& t)
{
    int c = 0;
    int start = std::max(0, t.idx_next_loc);
    for (int i = start; i + 1 < static_cast<int>(t.locations.size()); ++i)
    {
        c += mdist(env, t.locations[i], t.locations[i+1]);
        if (c >= MAX_TIMESTEP/4) return MAX_TIMESTEP/4;
    }
    return c;
}

static int turn_penalty(const SharedEnvironment* env, const State& s, int target)
{
    if (target < 0 || s.location < 0 || s.location == target || s.orientation < 0 || env->cols <= 0) return 0;
    int sr = s.location / env->cols, sc = s.location % env->cols;
    int tr = target / env->cols, tc = target % env->cols;
    int desired = (std::abs(tc - sc) >= std::abs(tr - sr)) ? ((tc >= sc) ? 0 : 2) : ((tr >= sr) ? 1 : 3);
    int diff = std::abs(desired - s.orientation);
    return std::min(diff, 4 - diff);
}

static int cheap_cost(const SharedEnvironment* env, int agent, const TaskInfo& t)
{
    int loc = agent_loc(env, agent);
    if (loc < 0 || t.first_loc < 0) return MAX_TIMESTEP/2;
    int c = mdist(env, loc, t.first_loc) + t.tail_cost;
    if (agent >= 0 && agent < static_cast<int>(env->curr_states.size()))
        c += 2 * turn_penalty(env, env->curr_states[agent], t.first_loc);
    // Small, bounded task-age bonus to avoid starvation without causing churn.
    int age = std::max(0, env->system_timestep - t.revealed);
    c -= std::min(24, age / 30);
    return std::max(0, c);
}

static int exactish_cost(SharedEnvironment* env, int agent, const TaskInfo& t, bool exact)
{
    int loc = agent_loc(env, agent);
    if (loc < 0 || t.first_loc < 0) return MAX_TIMESTEP/2;
    int d = exact ? get_h(env, loc, t.first_loc) : mdist(env, loc, t.first_loc);
    if (d >= MAX_TIMESTEP/4) return MAX_TIMESTEP/2;
    int c = d + t.tail_cost;
    if (agent >= 0 && agent < static_cast<int>(env->curr_states.size()))
        c += 2 * turn_penalty(env, env->curr_states[agent], t.first_loc);
    int age = std::max(0, env->system_timestep - t.revealed);
    c -= std::min(24, age / 30);
    return std::max(0, c);
}

static bool task_assignable(const SharedEnvironment* env, int tid)
{
    auto it = env->task_pool.find(tid);
    if (it == env->task_pool.end()) return false;
    const Task& t = it->second;
    if (task_done(t)) return false;
    if (t.idx_next_loc < 0 || t.idx_next_loc >= static_cast<int>(t.locations.size())) return false;
    // Opened tasks are not assignable to a different agent.
    if (t.idx_next_loc > 0 && t.agent_assigned < 0) return false;
    return true;
}

static void normalize_proposed(SharedEnvironment* env, std::vector<int>& proposed)
{
    const int n = env->num_of_agents;
    if (static_cast<int>(proposed.size()) != n) proposed.assign(n, -1);
    if (static_cast<int>(busy_agent.size()) != n) busy_agent.assign(n, 0);

    // 1) Overlay accepted current assignments, especially opened tasks.
    if (static_cast<int>(env->curr_task_schedule.size()) == n)
    {
        for (int a = 0; a < n; ++a)
        {
            int tid = env->curr_task_schedule[a];
            if (tid < 0) continue;
            auto it = env->task_pool.find(tid);
            if (it == env->task_pool.end()) continue;
            const Task& t = it->second;
            if (task_done(t)) continue;
            // If the task is opened, this agent must keep it.
            if (t.idx_next_loc > 0 && t.agent_assigned != a) continue;
            proposed[a] = tid;
        }
    }

    // 2) Remove invalid and duplicate proposed entries. For duplicates, keep
    //    the accepted/opened owner first, then the lowest-cost owner.
    std::unordered_map<int,int> owner;
    owner.reserve(n * 2 + 1);
    std::vector<int> duplicate_agents;

    for (int a = 0; a < n; ++a)
    {
        int tid = proposed[a];
        if (tid < 0) { busy_agent[a] = 0; continue; }
        auto it = env->task_pool.find(tid);
        if (it == env->task_pool.end() || task_done(it->second))
        {
            proposed[a] = -1;
            busy_agent[a] = 0;
            continue;
        }
        const Task& t = it->second;
        if (t.idx_next_loc > 0 && t.agent_assigned != a)
        {
            proposed[a] = -1;
            busy_agent[a] = 0;
            continue;
        }
        auto hit = owner.find(tid);
        if (hit == owner.end())
        {
            owner[tid] = a;
            busy_agent[a] = 1;
        }
        else
        {
            int old = hit->second;
            // Keep an accepted/opened owner if there is one.
            bool old_is_owner = (t.agent_assigned == old);
            bool new_is_owner = (t.agent_assigned == a);
            if (new_is_owner && !old_is_owner)
            {
                proposed[old] = -1;
                busy_agent[old] = 0;
                hit->second = a;
                busy_agent[a] = 1;
            }
            else
            {
                proposed[a] = -1;
                busy_agent[a] = 0;
            }
        }
    }
}

static void refresh_free_sets(SharedEnvironment* env, const std::vector<int>& proposed)
{
    const int n = env->num_of_agents;

    // Add newly free agents, but only if there is no accepted/proposed assignment.
    for (int a : env->new_freeagents)
    {
        if (a < 0 || a >= n) continue;
        int curr = (static_cast<int>(env->curr_task_schedule.size()) == n) ? env->curr_task_schedule[a] : -1;
        if (curr == -1 && proposed[a] == -1)
        {
            busy_agent[a] = 0;
            free_agents.insert(a);
        }
    }

    for (int tid : env->new_tasks)
        if (task_assignable(env, tid)) free_tasks.insert(tid);

    // Remove stale agents/tasks and anything already present in proposed.
    for (auto it = free_agents.begin(); it != free_agents.end(); )
    {
        int a = *it;
        int curr = (a >= 0 && a < static_cast<int>(env->curr_task_schedule.size())) ? env->curr_task_schedule[a] : -1;
        if (a < 0 || a >= n || busy_agent[a] || curr != -1 || proposed[a] != -1)
            it = free_agents.erase(it);
        else
            ++it;
    }

    std::unordered_set<int> proposed_tasks;
    proposed_tasks.reserve(n * 2 + 1);
    for (int a = 0; a < n; ++a)
        if (proposed[a] >= 0) proposed_tasks.insert(proposed[a]);

    for (auto it = free_tasks.begin(); it != free_tasks.end(); )
    {
        int tid = *it;
        if (!task_assignable(env, tid) || proposed_tasks.find(tid) != proposed_tasks.end())
            it = free_tasks.erase(it);
        else
            ++it;
    }
}

static std::vector<TaskInfo> make_task_infos(const SharedEnvironment* env)
{
    std::vector<TaskInfo> tasks;
    tasks.reserve(free_tasks.size());
    for (int tid : free_tasks)
    {
        auto it = env->task_pool.find(tid);
        if (it == env->task_pool.end()) continue;
        const Task& t = it->second;
        if (task_done(t) || t.agent_assigned != -1) continue;
        if (t.idx_next_loc < 0 || t.idx_next_loc >= static_cast<int>(t.locations.size())) continue;
        tasks.push_back(TaskInfo{tid, t.locations[t.idx_next_loc], tail_mdist(env, t), t.t_revealed});
    }
    std::sort(tasks.begin(), tasks.end(), [](const TaskInfo& a, const TaskInfo& b){
        if (a.revealed != b.revealed) return a.revealed < b.revealed;
        return a.task_id < b.task_id;
    });
    return tasks;
}

static std::vector<int> make_agent_list()
{
    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end());
    return agents;
}

static int candidate_k(const SharedEnvironment* env, int nA)
{
    if (env->num_of_agents <= 100) return std::min(nA, 32);
    if (env->num_of_agents <= 250) return std::min(nA, 24);
    if (env->num_of_agents <= 700) return std::min(nA, 16);
    if (env->num_of_agents <= 2500) return std::min(nA, 12);
    return std::min(nA, 8);
}

static void commit_assignment(SharedEnvironment* env, std::vector<int>& proposed, int agent, int task_id)
{
    if (agent < 0 || agent >= env->num_of_agents || task_id < 0) return;
    proposed[agent] = task_id;
    busy_agent[agent] = 1;
    free_agents.erase(agent);
    free_tasks.erase(task_id);
}

static void assign_global_candidates(SharedEnvironment* env,
                                     std::vector<int>& proposed,
                                     const std::vector<int>& agents,
                                     const std::vector<TaskInfo>& tasks,
                                     const TimePoint& deadline)
{
    if (agents.empty() || tasks.empty()) return;
    const bool exact = false; // scheduler uses fast turn-aware Manhattan; planner keeps exact/guided heuristics
    const int nA = static_cast<int>(agents.size());
    const int nT = static_cast<int>(tasks.size());
    const int K = candidate_k(env, nA);

    std::vector<Edge> edges;
    edges.reserve(static_cast<size_t>(std::min<long long>(static_cast<long long>(nT) * K, 250000LL)));

    for (int ti = 0; ti < nT; ++ti)
    {
        if ((ti & 7) == 0 && std::chrono::steady_clock::now() >= deadline) break;
        std::vector<Edge> best;
        best.reserve(K + 1);
        for (int ai = 0; ai < nA; ++ai)
        {
            if ((ai & 255) == 0 && std::chrono::steady_clock::now() >= deadline) break;
            int a = agents[ai];
            if (a < 0 || a >= env->num_of_agents || proposed[a] != -1) continue;
            int c0 = cheap_cost(env, a, tasks[ti]);
            int c = c0;
            if (exact && c0 < 250) c = exactish_cost(env, a, tasks[ti], true);
            Edge e{c, a, ti};
            if (static_cast<int>(best.size()) < K)
            {
                best.push_back(e);
                if (static_cast<int>(best.size()) == K)
                    std::make_heap(best.begin(), best.end(), [](const Edge& x, const Edge& y){ return x.cost < y.cost; });
            }
            else if (e.cost < best.front().cost)
            {
                std::pop_heap(best.begin(), best.end(), [](const Edge& x, const Edge& y){ return x.cost < y.cost; });
                best.back() = e;
                std::push_heap(best.begin(), best.end(), [](const Edge& x, const Edge& y){ return x.cost < y.cost; });
            }
        }
        edges.insert(edges.end(), best.begin(), best.end());
    }

    std::sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b){
        if (a.cost != b.cost) return a.cost < b.cost;
        if (a.task_index != b.task_index) return a.task_index < b.task_index;
        return a.agent < b.agent;
    });

    std::vector<unsigned char> agent_used(env->num_of_agents, 0);
    std::vector<unsigned char> task_used(tasks.size(), 0);
    for (const Edge& e : edges)
    {
        if (std::chrono::steady_clock::now() >= deadline) break;
        if (e.agent < 0 || e.agent >= env->num_of_agents) continue;
        if (proposed[e.agent] != -1 || agent_used[e.agent] || task_used[e.task_index]) continue;
        commit_assignment(env, proposed, e.agent, tasks[e.task_index].task_id);
        agent_used[e.agent] = 1;
        task_used[e.task_index] = 1;
    }
}

static void assign_spatial_buckets(SharedEnvironment* env,
                                   std::vector<int>& proposed,
                                   std::vector<int> agents,
                                   const std::vector<TaskInfo>& tasks,
                                   const TimePoint& deadline)
{
    if (agents.empty() || tasks.empty()) return;
    const int cells = std::max(1, env->rows * env->cols);
    const int bucket_size = (cells > 1000000) ? 64 : 32;
    const int brs = std::max(1, (env->rows + bucket_size - 1) / bucket_size);
    const int bcs = std::max(1, (env->cols + bucket_size - 1) / bucket_size);
    std::vector<std::vector<int>> buckets(brs * bcs);
    for (int ti = 0; ti < static_cast<int>(tasks.size()); ++ti)
    {
        int r = tasks[ti].first_loc / env->cols;
        int c = tasks[ti].first_loc % env->cols;
        int b = (r / bucket_size) * bcs + (c / bucket_size);
        if (b >= 0 && b < static_cast<int>(buckets.size())) buckets[b].push_back(ti);
    }

    std::shuffle(agents.begin(), agents.end(), mt);
    std::vector<unsigned char> task_used(tasks.size(), 0);
    int max_ring = std::max(brs, bcs);

    for (int a : agents)
    {
        if (std::chrono::steady_clock::now() >= deadline) break;
        if (a < 0 || a >= env->num_of_agents || proposed[a] != -1) continue;
        int loc = agent_loc(env, a);
        if (loc < 0) continue;
        int ar = loc / env->cols;
        int ac = loc % env->cols;
        int abr = ar / bucket_size;
        int abc = ac / bucket_size;

        int best_ti = -1;
        int best_cost = MAX_TIMESTEP/2;
        for (int ring = 0; ring <= max_ring; ++ring)
        {
            int r0 = std::max(0, abr - ring), r1 = std::min(brs - 1, abr + ring);
            int c0 = std::max(0, abc - ring), c1 = std::min(bcs - 1, abc + ring);
            for (int br = r0; br <= r1; ++br)
            {
                for (int bc = c0; bc <= c1; ++bc)
                {
                    if (ring > 0 && br != r0 && br != r1 && bc != c0 && bc != c1) continue;
                    int b = br * bcs + bc;
                    for (int ti : buckets[b])
                    {
                        if (task_used[ti]) continue;
                        int c = cheap_cost(env, a, tasks[ti]);
                        if (c < best_cost)
                        {
                            best_cost = c;
                            best_ti = ti;
                        }
                    }
                }
            }
            // If the best in the current ring is plausible, do not scan all of a huge map.
            if (best_ti >= 0 && best_cost <= (ring + 2) * bucket_size * 2 + 20) break;
        }
        if (best_ti >= 0)
        {
            commit_assignment(env, proposed, a, tasks[best_ti].task_id);
            task_used[best_ti] = 1;
        }
    }
}

// Tiny fallback used if global matching has too little time to generate edges.
static void assign_agent_greedy(SharedEnvironment* env,
                                std::vector<int>& proposed,
                                std::vector<int> agents,
                                const std::vector<TaskInfo>& tasks,
                                const TimePoint& deadline)
{
    if (agents.empty() || tasks.empty()) return;
    // Deterministic agent order is more reproducible and close to the default baseline.
    std::vector<unsigned char> task_used(tasks.size(), 0);
    for (int a : agents)
    {
        if (std::chrono::steady_clock::now() >= deadline) break;
        if (a < 0 || a >= env->num_of_agents || proposed[a] != -1) continue;
        int best = -1, best_cost = MAX_TIMESTEP/2;
        for (int ti = 0; ti < static_cast<int>(tasks.size()); ++ti)
        {
            if ((ti & 31) == 0 && std::chrono::steady_clock::now() >= deadline) break;
            if (task_used[ti]) continue;
            int c = cheap_cost(env, a, tasks[ti]);
            if (c < best_cost)
            {
                best_cost = c;
                best = ti;
            }
        }
        if (best >= 0)
        {
            commit_assignment(env, proposed, a, tasks[best].task_id);
            task_used[best] = 1;
        }
    }
}

} // namespace

static bool use_legacy_small_map(const SharedEnvironment* env)
{
    // The default exact-distance greedy scheduler is stronger on the public
    // maze/room examples, where exact doorway/corridor distances matter more
    // than global Manhattan balancing. Keep the fast SmartScheduler for the
    // large domains where it provides the large gains.
    return env && (env->map_name.find("maze") != std::string::npos ||
                   env->map_name.find("room") != std::string::npos);
}

static void legacy_default_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, time_limit));
    if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents)
        proposed_schedule.assign(env->num_of_agents, -1);

    legacy_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    legacy_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    for (auto it = legacy_free_agents.begin(); it != legacy_free_agents.end(); )
    {
        int a = *it;
        int curr = (a >= 0 && a < static_cast<int>(env->curr_task_schedule.size())) ? env->curr_task_schedule[a] : -1;
        if (a < 0 || a >= env->num_of_agents || curr != -1)
            it = legacy_free_agents.erase(it);
        else
            ++it;
    }

    for (auto it = legacy_free_tasks.begin(); it != legacy_free_tasks.end(); )
    {
        int tid = *it;
        auto kt = env->task_pool.find(tid);
        if (kt == env->task_pool.end() || task_done(kt->second) || kt->second.agent_assigned != -1)
            it = legacy_free_tasks.erase(it);
        else
            ++it;
    }

    auto it = legacy_free_agents.begin();
    while (it != legacy_free_agents.end())
    {
        if (std::chrono::steady_clock::now() > endtime) break;
        int a = *it;
        int best_task = -1;
        int best_cost = INT_MAX;
        int count = 0;
        for (int tid : legacy_free_tasks)
        {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) break;
            auto kt = env->task_pool.find(tid);
            if (kt == env->task_pool.end()) { count++; continue; }
            const Task& task = kt->second;
            int dist = 0;
            int c_loc = env->curr_states.at(a).location;
            for (int loc : task.locations)
            {
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
                if (dist >= best_cost) break;
            }
            if (dist < best_cost)
            {
                best_cost = dist;
                best_task = tid;
            }
            count++;
        }
        if (best_task != -1)
        {
            proposed_schedule[a] = best_task;
            it = legacy_free_agents.erase(it);
            legacy_free_tasks.erase(best_task);
        }
        else
        {
            proposed_schedule[a] = -1;
            ++it;
        }
    }
}

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    (void)preprocess_time_limit;
    mt.seed(0);
    free_agents.clear();
    free_tasks.clear();
    legacy_free_agents.clear();
    legacy_free_tasks.clear();
    busy_agent.assign(std::max(0, env->num_of_agents), 0);
    // Heuristic tables are initialized by the default planner after the scheduler
    // initialization step, matching the start-kit call order.
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule, SharedEnvironment* env)
{
    TimePoint deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, time_limit));

    if (use_legacy_small_map(env))
    {
        legacy_default_plan(time_limit, proposed_schedule, env);
        return;
    }

    normalize_proposed(env, proposed_schedule);
    refresh_free_sets(env, proposed_schedule);

    std::vector<int> agents = make_agent_list();
    std::vector<TaskInfo> tasks = make_task_infos(env);
    if (agents.empty() || tasks.empty()) return;

    const long long pairs = static_cast<long long>(agents.size()) * static_cast<long long>(tasks.size());
    // Global candidate matching improves local fairness, but sorting a large
    // edge list every communication cycle is too expensive. Use it only when
    // the candidate graph is genuinely small; otherwise use linear greedy or
    // spatial buckets.
    if (env->num_of_agents <= 700)
        assign_agent_greedy(env, proposed_schedule, agents, tasks, deadline);
    else if (pairs <= 60000LL)
        assign_global_candidates(env, proposed_schedule, agents, tasks, deadline);
    else if (env->num_of_agents >= 1000 || env->rows * env->cols > 120000)
        assign_spatial_buckets(env, proposed_schedule, agents, tasks, deadline);
    else
        assign_agent_greedy(env, proposed_schedule, agents, tasks, deadline);
}

} // namespace DefaultPlanner
