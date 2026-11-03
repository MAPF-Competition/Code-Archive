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

void TaskScheduler::initialize(int preprocess_time_limit)
{
    // Pre-build the BFS neighbor graph so that lazy per-target BFS calls
    // (get_h) during plan() do not pay the one-time setup cost.
    DefaultPlanner::init_heuristics(env);
    // Use the full preprocessing budget (evaluation server gives 30 min, not counted in score).
    int limit = preprocess_time_limit - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);
}

// Regret-based greedy scheduler.
//
// Per-step analysis of actual simulation output revealed that task cycle time
// has very high variance on congested maps (min=10, max=310 steps on maze).
// This indicates that standard greedy (arbitrary agent iteration order) causes
// some agents to "steal" the only nearby task from others, forcing them into
// distant alternatives.  The result is poor load-balancing and high variance
// in per-agent throughput.
//
// Fix — regret-based ordering:
//   For each free agent compute the top-2 cheapest tasks and the regret:
//     regret = cost(2nd-best) - cost(best)
//   High regret means the agent has no good fallback and must get its best
//   task.  Sorting agents by regret (descending) before assignment ensures
//   that "trapped" agents are served first, reducing variance and improving
//   total throughput.
//
// Additional phases (unchanged from 4_scheduler):
//   - BFS cache warmup (budget/4)
//   - 2-opt swap improvement for small maps (≤500 pairs)
//   - Persistent assignments for multi-call coherence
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

    // Phase 1: BFS cache warmup.
    auto warm_deadline = start + milliseconds(budget / 4);
    for (int t : s_free_tasks) {
        if (steady_clock::now() >= warm_deadline) break;
        const Task& task = env->task_pool[t];
        for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++) {
            if (steady_clock::now() >= warm_deadline) break;
            DefaultPlanner::get_h(env, 0, task.locations[j]);
        }
    }

    // Phase 2 & 3: task assignment.
    //
    // Small maps (≤500 free agents): regret-based ordering.
    //   Scan all agents first to get (best_task, regret), sort by regret
    //   descending, then assign.  Agents with no good fallback go first.
    //   Per-step analysis: task cycle time ranges 10–310 steps on maze,
    //   indicating greedy lets lucky agents "steal" good tasks.  Regret-
    //   based reduces this variance.
    //
    // Large maps (>500 free agents): standard greedy.
    //   Regret-based requires a full pre-scan before any assignment.
    //   On large instances this exhausts the time budget before Phase 3
    //   can run, causing 0 assignments.  Greedy assigns during the scan,
    //   guaranteeing progress even if time runs out early.
    std::vector<std::pair<int,int>> new_assigns;

    if ((int)s_free_agents.size() <= 500) {
        // --- Regret-based path ---
        struct AgentRank {
            int       agent;
            int       best_task;
            long long best_cost;
            long long regret;
        };

        std::vector<AgentRank> ranks;
        ranks.reserve(s_free_agents.size());

        // Reserve half the remaining budget for the assignment phase.
        auto assign_start = start + milliseconds(budget * 5 / 8);

        for (int agent : s_free_agents) {
            if (steady_clock::now() > assign_start) break;

            int       loc         = env->curr_states[agent].location;
            int       best_task   = -1;
            long long best_cost   = LLONG_MAX;
            long long second_cost = LLONG_MAX;
            int       count       = 0;

            for (int t : s_free_tasks) {
                if (count % 10 == 0 && steady_clock::now() > assign_start) break;
                long long cost = task_cost(env->task_pool[t], loc, env);
                if (cost < best_cost) {
                    second_cost = best_cost;
                    best_cost   = cost;
                    best_task   = t;
                } else if (cost < second_cost) {
                    second_cost = cost;
                }
                ++count;
            }

            if (best_task == -1) continue;
            long long regret = (second_cost == LLONG_MAX) ? 0LL : second_cost - best_cost;
            ranks.push_back({agent, best_task, best_cost, regret});
        }

        std::sort(ranks.begin(), ranks.end(),
                  [](const AgentRank& a, const AgentRank& b) {
                      return a.regret > b.regret;
                  });

        for (auto& r : ranks) {
            if (steady_clock::now() > endtime) break;

            int       task      = -1;
            long long best_cost = LLONG_MAX;

            if (s_free_tasks.count(r.best_task)) {
                task = r.best_task;
            } else {
                int loc   = env->curr_states[r.agent].location;
                int count = 0;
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
    } else {
        // --- Adaptive partial-regret path (large maps) ---
        //
        // Pure greedy assigns during scan but ignores task-theft ordering.
        // Partial regret: scan as many agents as fit in the first 3/8 of budget,
        // sort those by regret, assign in regret order, then greedy for the rest.
        // This gives some regret-ordering benefit without exhausting the budget.
        struct AgentRank {
            int agent; int best_task; long long best_cost; long long regret;
        };
        std::vector<AgentRank> ranks;
        auto partial_deadline = start + milliseconds(budget * 3 / 8);

        for (int agent : s_free_agents) {
            if (steady_clock::now() > partial_deadline) break;
            int loc = env->curr_states[agent].location;
            int best_task = -1;
            long long best_cost = LLONG_MAX, second_cost = LLONG_MAX;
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

        // Assign scanned agents in regret-descending order.
        std::sort(ranks.begin(), ranks.end(),
                  [](const AgentRank& a, const AgentRank& b){ return a.regret > b.regret; });
        for (auto& r : ranks) {
            if (steady_clock::now() > endtime) break;
            if (!s_free_tasks.count(r.best_task)) {
                // Best task taken — rescan cheaply.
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

        // Greedy fallback for agents not covered by the partial scan.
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

    // Phase 4: 2-opt swap improvement (small instances only).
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
                    int       loc1   = env->curr_states[a1].location;
                    int       loc2   = env->curr_states[a2].location;
                    long long c_orig = task_cost(env->task_pool[t1], loc1, env)
                                     + task_cost(env->task_pool[t2], loc2, env);
                    long long c_swap = task_cost(env->task_pool[t2], loc1, env)
                                     + task_cost(env->task_pool[t1], loc2, env);
                    if (c_swap < c_orig) {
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
