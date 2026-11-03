#include "TaskScheduler.h"

#include "scheduler.h"
#include "heuristics.h"
#include "const.h"
#include <climits>
#include <vector>
#include <algorithm>
#include <unordered_set>
#include <unordered_map>
#include <chrono>

// Persistent state across plan() calls and multi-call batches.
static std::unordered_set<int>     s_free_agents;
static std::unordered_set<int>     s_free_tasks;
static std::unordered_map<int,int> s_assignments; // agent -> task

// Total heuristic cost for agent at c_loc to complete remaining errands of task.
static inline long long task_cost(const Task& task, int c_loc, SharedEnvironment* env)
{
    long long dist = 0;
    int c = c_loc;
    for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++)
    {
        dist += DefaultPlanner::get_h(env, c, task.locations[j]);
        if (dist >= (long long)INT_MAX) return LLONG_MAX;
        c = task.locations[j];
    }
    return dist;
}

// Primary travel direction from agent_loc toward task's next errand.
// Returns: 0=east, 1=south, 2=west, 3=north, -1=stationary/none.
// Used for direction-conflict detection in 2-opt.
static inline int travel_dir(int agent_loc, const Task& task, int cols)
{
    if (task.idx_next_loc >= (int)task.locations.size()) return -1;
    int target = task.locations[task.idx_next_loc];
    int dr = (target / cols) - (agent_loc / cols);
    int dc = (target % cols) - (agent_loc % cols);
    if (dr == 0 && dc == 0) return -1;
    return (std::abs(dc) >= std::abs(dr)) ? (dc > 0 ? 0 : 2) : (dr > 0 ? 1 : 3);
}

// 7_scheduler improvements:
//
// 1. initialize(): full-map BFS precomputation.
//    schedule_initialize gets 50% of the preprocessing budget.
//    Remaining 35% is used to warm global_heuristictable for every passable
//    cell so that all plan()-time get_h() calls become O(1) hash lookups.
//    Final 15% is reserved for MAPFPlanner::initialize().
//    On small/medium maps this completes fully; on iron (~3.4M cells) it
//    covers as many cells as time permits.
//
// 2. plan(): three-tier assignment strategy.
//    Tier 1 (≤500 agents):    full regret-based — best for maze/room.
//    Tier 2 (501–4999 agents): partial-regret (3/8-budget pre-scan → regret
//                              sort → greedy fallback) — best for fulfill/orz.
//    Tier 3 (≥5000 agents):   pure greedy — recovers iron performance lost
//                              in 6_scheduler where partial-regret pre-scan
//                              exhausted the budget before any assignment.
//
// 3. 2-opt: direction-aware tiebreaker.
//    Standard 2-opt swaps when c_swap < c_orig.
//    Additionally swaps when cost is equal but the current assignment has
//    two agents travelling in opposite directions (head-on conflict) and the
//    swapped assignment eliminates the conflict.  Directions: east=0,
//    south=1, west=2, north=3; opposite iff (d1 XOR d2) == 2.

void TaskScheduler::initialize(int preprocess_time_limit)
{
    using namespace std::chrono;

    DefaultPlanner::init_heuristics(env);

    // Give schedule_initialize the full budget (same as 5/6_scheduler).
    // Cutting this budget degraded small-map performance significantly.
    int limit = preprocess_time_limit - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);

    // BFS precomputation: use any time that schedule_initialize did not consume,
    // stopping at 85% of total budget to leave headroom for MAPFPlanner::initialize().
    // In production (30-min preprocessing), this can fully warm global_heuristictable
    // for small/medium maps; on iron (~3.4M cells) it warms as many as time allows.
    auto bfs_deadline = env->plan_start_time
                        + milliseconds(preprocess_time_limit * 17 / 20);
    int map_size = (int)env->map.size();
    for (int cell = 0; cell < map_size; cell++) {
        if (steady_clock::now() >= bfs_deadline) break;
        if (env->map[cell] == 0)
            DefaultPlanner::get_h(env, 0, cell);
    }
}

void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    using namespace std::chrono;
    auto start   = steady_clock::now();
    int  budget  = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    auto endtime = start + milliseconds(budget);

    for (int a : env->new_freeagents) {
        s_free_agents.insert(a);
        s_assignments.erase(a);
    }
    s_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    for (auto& [a, t] : s_assignments)
        proposed_schedule[a] = t;

    if (s_free_agents.empty() || s_free_tasks.empty()) return;

    // Phase 1: warm BFS cache for newly revealed task errand locations.
    auto warm_deadline = start + milliseconds(budget / 4);
    for (int t : s_free_tasks) {
        if (steady_clock::now() >= warm_deadline) break;
        const Task& task = env->task_pool[t];
        for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++) {
            if (steady_clock::now() >= warm_deadline) break;
            DefaultPlanner::get_h(env, 0, task.locations[j]);
        }
    }

    // Phase 2 & 3: task assignment — three-tier strategy.
    std::vector<std::pair<int,int>> new_assigns;
    int n_agents = (int)s_free_agents.size();

    struct AgentRank {
        int agent; int best_task; long long best_cost; long long regret;
    };

    if (n_agents <= 500) {
        // --- Tier 1: Full regret-based ---
        std::vector<AgentRank> ranks;
        ranks.reserve(n_agents);
        auto assign_start = start + milliseconds(budget * 5 / 8);

        for (int agent : s_free_agents) {
            if (steady_clock::now() > assign_start) break;
            int loc = env->curr_states[agent].location;
            int best_task = -1; long long best_cost = LLONG_MAX, second_cost = LLONG_MAX;
            int count = 0;
            for (int t : s_free_tasks) {
                if (count % 10 == 0 && steady_clock::now() > assign_start) break;
                long long cost = task_cost(env->task_pool[t], loc, env);
                if (cost < best_cost) { second_cost = best_cost; best_cost = cost; best_task = t; }
                else if (cost < second_cost) { second_cost = cost; }
                ++count;
            }
            if (best_task == -1) continue;
            long long regret = (second_cost == LLONG_MAX) ? 0LL : second_cost - best_cost;
            ranks.push_back({agent, best_task, best_cost, regret});
        }

        std::sort(ranks.begin(), ranks.end(),
                  [](const AgentRank& a, const AgentRank& b) { return a.regret > b.regret; });

        for (auto& r : ranks) {
            if (steady_clock::now() > endtime) break;
            int task = -1; long long best_cost = LLONG_MAX;
            if (s_free_tasks.count(r.best_task)) {
                task = r.best_task;
            } else {
                int loc = env->curr_states[r.agent].location; int count = 0;
                for (int t : s_free_tasks) {
                    if (count % 10 == 0 && steady_clock::now() > endtime) break;
                    long long c = task_cost(env->task_pool[t], loc, env);
                    if (c < best_cost) { best_cost = c; task = t; }
                    ++count;
                }
            }
            if (task == -1) continue;
            proposed_schedule[r.agent] = task;
            s_assignments[r.agent]     = task;
            new_assigns.emplace_back(r.agent, task);
            s_free_agents.erase(r.agent);
            s_free_tasks.erase(task);
        }

    } else if (n_agents < 5000) {
        // --- Tier 2: Partial-regret (501–4999 agents) ---
        std::vector<AgentRank> ranks;
        auto partial_deadline = start + milliseconds(budget * 3 / 8);

        for (int agent : s_free_agents) {
            if (steady_clock::now() > partial_deadline) break;
            int loc = env->curr_states[agent].location;
            int best_task = -1; long long best_cost = LLONG_MAX, second_cost = LLONG_MAX;
            int count = 0;
            for (int t : s_free_tasks) {
                if (count % 10 == 0 && steady_clock::now() > partial_deadline) break;
                long long cost = task_cost(env->task_pool[t], loc, env);
                if (cost < best_cost) { second_cost = best_cost; best_cost = cost; best_task = t; }
                else if (cost < second_cost) { second_cost = cost; }
                ++count;
            }
            if (best_task == -1) continue;
            long long regret = (second_cost == LLONG_MAX) ? 0LL : second_cost - best_cost;
            ranks.push_back({agent, best_task, best_cost, regret});
        }

        std::sort(ranks.begin(), ranks.end(),
                  [](const AgentRank& a, const AgentRank& b) { return a.regret > b.regret; });

        for (auto& r : ranks) {
            if (steady_clock::now() > endtime) break;
            if (!s_free_tasks.count(r.best_task)) {
                int loc = env->curr_states[r.agent].location;
                int task = -1; long long bc = LLONG_MAX; int cnt = 0;
                for (int t : s_free_tasks) {
                    if (cnt % 10 == 0 && steady_clock::now() > endtime) break;
                    long long c = task_cost(env->task_pool[t], loc, env);
                    if (c < bc) { bc = c; task = t; }
                    ++cnt;
                }
                if (task == -1) continue;
                proposed_schedule[r.agent] = task; s_assignments[r.agent] = task;
                new_assigns.emplace_back(r.agent, task);
                s_free_agents.erase(r.agent); s_free_tasks.erase(task);
            } else {
                proposed_schedule[r.agent] = r.best_task; s_assignments[r.agent] = r.best_task;
                new_assigns.emplace_back(r.agent, r.best_task);
                s_free_agents.erase(r.agent); s_free_tasks.erase(r.best_task);
            }
        }

        auto it = s_free_agents.begin();
        while (it != s_free_agents.end()) {
            if (steady_clock::now() > endtime) break;
            int agent = *it;
            int loc = env->curr_states[agent].location;
            int best_task = -1; long long best_cost = LLONG_MAX; int count = 0;
            for (int t : s_free_tasks) {
                if (count % 10 == 0 && steady_clock::now() > endtime) break;
                long long cost = task_cost(env->task_pool[t], loc, env);
                if (cost < best_cost) { best_cost = cost; best_task = t; }
                ++count;
            }
            if (best_task != -1) {
                proposed_schedule[agent] = best_task; s_assignments[agent] = best_task;
                new_assigns.emplace_back(agent, best_task);
                it = s_free_agents.erase(it); s_free_tasks.erase(best_task);
            } else { ++it; }
        }

    } else {
        // --- Tier 3: Pure greedy (≥5000 agents, e.g. iron=10000) ---
        // Partial-regret pre-scan exhausts the budget on instances this large
        // before any assignment can begin. Pure greedy guarantees O(n) progress.
        auto it = s_free_agents.begin();
        while (it != s_free_agents.end()) {
            if (steady_clock::now() > endtime) break;
            int agent = *it;
            int loc = env->curr_states[agent].location;
            int best_task = -1; long long best_cost = LLONG_MAX; int count = 0;
            for (int t : s_free_tasks) {
                if (count % 10 == 0 && steady_clock::now() > endtime) break;
                long long cost = task_cost(env->task_pool[t], loc, env);
                if (cost < best_cost) { best_cost = cost; best_task = t; }
                ++count;
            }
            if (best_task != -1) {
                proposed_schedule[agent] = best_task; s_assignments[agent] = best_task;
                new_assigns.emplace_back(agent, best_task);
                it = s_free_agents.erase(it); s_free_tasks.erase(best_task);
            } else { ++it; }
        }
    }

    // Phase 4: Direction-aware 2-opt swap (small instances only, ≤500 pairs).
    //
    // Primary criterion: swap if c_swap < c_orig (standard cost improvement).
    // Tiebreaker: swap if c_swap == c_orig and the current assignment has the
    // two agents heading in opposite directions (head-on conflict) while the
    // swapped assignment does not.  This is the scheduler-level approximation
    // of "one-way flow" control: by ensuring pairs of agents move in compatible
    // directions we reduce the probability of head-on collisions in corridors,
    // which PIBT resolves by forcing one agent to wait.
    int n = (int)new_assigns.size();
    if (n >= 2 && n <= 500) {
        bool improved = true;
        while (improved && steady_clock::now() <= endtime) {
            improved = false;
            for (int i = 0; i < n && !improved; i++) {
                if (i % 4 == 0 && steady_clock::now() > endtime) break;
                for (int j = i + 1; j < n; j++) {
                    auto [a1, t1] = new_assigns[i];
                    auto [a2, t2] = new_assigns[j];
                    int loc1 = env->curr_states[a1].location;
                    int loc2 = env->curr_states[a2].location;
                    long long c_orig = task_cost(env->task_pool[t1], loc1, env)
                                     + task_cost(env->task_pool[t2], loc2, env);
                    long long c_swap = task_cost(env->task_pool[t2], loc1, env)
                                     + task_cost(env->task_pool[t1], loc2, env);

                    bool do_swap = (c_swap < c_orig);
                    if (!do_swap && c_swap == c_orig) {
                        int d1  = travel_dir(loc1, env->task_pool[t1], env->cols);
                        int d2  = travel_dir(loc2, env->task_pool[t2], env->cols);
                        int d1s = travel_dir(loc1, env->task_pool[t2], env->cols);
                        int d2s = travel_dir(loc2, env->task_pool[t1], env->cols);
                        bool conflict_before = (d1 != -1 && d2 != -1 && (d1 ^ d2) == 2);
                        bool conflict_after  = (d1s != -1 && d2s != -1 && (d1s ^ d2s) == 2);
                        do_swap = (conflict_before && !conflict_after);
                    }

                    if (do_swap) {
                        proposed_schedule[a1] = t2; s_assignments[a1] = t2;
                        proposed_schedule[a2] = t1; s_assignments[a2] = t1;
                        new_assigns[i].second = t2;
                        new_assigns[j].second = t1;
                        improved = true;
                        break;
                    }
                }
            }
        }
    }
}
