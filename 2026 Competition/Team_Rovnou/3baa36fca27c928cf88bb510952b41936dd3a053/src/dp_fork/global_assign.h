#pragma once
// ============================================================================
// HEAP-GREEDY GLOBAL TASK ASSIGNMENT (LORR_GLOBAL_ASSIGN, default OFF — R3).
//
// The L5 scheduler bench (tools/bench_sched.cpp) measured what the default
// custom scheduler leaves on the table: it visits free agents in an
// ARBITRARY (unordered_set iteration) order, each greedily taking its
// cheapest still-free task. Because the order is arbitrary, an early agent
// can grab a task a later agent needed far more, leaving 8.8-11.2% total
// assignment-cost REGRET versus the Hungarian optimum. Heap-greedy global
// order — pop the globally-cheapest (agent,task) edge, assign iff both
// endpoints still free — recovers ~70% of that gap at near-zero cost (a
// dependency-free greedy, no augmenting paths). The bench verdict was BUILD.
//
// Cost model (matches the bench's exact-makespan model, R1): cost(agent,task)
// = full-errand-chain makespan = get_h(env, agent_loc, errand_0)
// + sum_{w>=1} get_h(errand_{w-1}, errand_w). The chain-internal sum
// (errand_0 -> errand_1 -> ...) is AGENT-INDEPENDENT, so it is computed ONCE
// per task-id and cached in a local map; only the first leg
// (agent_loc -> errand_0) is per-(agent,task). This is the same factoring
// the bench's build_cost uses.
//
// Sort vs heap (design note): the bench prototype used a min-heap (it
// interleaves construction with the determinism checksum). Here we build a
// flat vector of (cost, agent, task) edges and std::sort ascending once,
// then sweep. For a one-shot full assignment a single O(E log E) sort beats
// E push/pop heap operations (better cache behaviour, no per-pop branch
// misprediction) and gives the SAME global-greedy result. Tie-break is
// (cost, agent_id, task_id) for bit-stable determinism (R5).
//
// Determinism (R5): pure integer arithmetic over get_h and a deterministic
// sort. No RNG. The wall clock is read ONLY for the episode-deadline break,
// never as a decision input.
//
// Burst guard (t=0): at the first episode every agent is free and every task
// fresh, so free_agents * free_tasks can be enormous (millions of edges).
// Building and sorting that many edges could blow the scheduler budget. When
// the pair count exceeds kBurstPairCap we FALL BACK to the same per-agent
// cheapest-task greedy the default custom path runs (agent-id order, deadline
// break) — identical work to today, no regression, and the global-order win
// returns next episode once the free sets shrink to steady-state size.
//
// Header-only pure logic over the env (duck-typed: needs map size via get_h,
// curr_states[i].location, task_pool[id].locations). The wiring lives in
// src/TaskScheduler.cpp behind enabled().
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "../../default_planner/heuristics.h"  // DefaultPlanner::get_h
#include "sched_extras.h"  // SchedExtras: COST-SHAPE + PER-CELL CAP composition

namespace DPFork {
namespace GlobalAssign {

// THE single gate (R2): three-state env override, cached once per process
// (R5: read at first call). Same strict token convention as every other fork
// gate (restart_racing.h / congestion.h): on/1 -> true, off/0 -> false,
// unset -> the per-map default set at init. No production map ships true after
// the 2026-06-30 density evidence, but env on/off still wins for controlled
// A/Bs. The banner calls this AFTER init so it prints the EFFECTIVE state.
inline bool& map_default() { static bool d = false; return d; }
inline bool enabled() {
    const char* p = std::getenv("LORR_GLOBAL_ASSIGN");
    if (p != nullptr) {
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return true;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return false;
    }
    return map_default();
}

// Beyond this many candidate edges the t=0 burst would dominate the
// scheduler budget; fall back to per-agent greedy (see header comment).
constexpr long long kBurstPairCap = 2000000;

// One candidate (agent,task) edge. Sorted ascending by (cost, agent, task)
// for a deterministic global-greedy sweep (R5). `cell` is the task's first-
// pickup cell, carried so the optional PER-CELL CAP check in the sweep is O(1)
// (it never affects the sort order — tie-break stays (cost, agent, task)).
struct Edge {
    long long cost;
    int agent;
    int task;
    int cell;
    bool operator<(const Edge& o) const {
        if (cost != o.cost) return cost < o.cost;
        if (agent != o.agent) return agent < o.agent;
        return task < o.task;
    }
};

// Agent-independent internal chain cost of a task: sum of get_h between
// consecutive errands (errand_0 -> errand_1 -> ...). Cached per task-id by
// the caller (it never changes across agents). A 0/1-errand task has 0
// internal cost. Empty-location tasks are guarded by the caller.
template <class Env>
inline long long task_internal_cost(Env* env, const std::vector<int>& locs) {
    long long c = 0;
    for (std::size_t w = 1; w < locs.size(); ++w) {
        c += DefaultPlanner::get_h(env, locs[w - 1], locs[w]);
    }
    return c;
}

// Heap-greedy global assignment over the free (agent, task) pairs.
//
//   env                 SharedEnvironment (curr_states, task_pool, map).
//   proposed_schedule   per-agent assignment to fill (sched[agent] = task_id
//                       or -1); only free agents are written.
//   free_agents/free_tasks  the scheduler's live free sets (MUTATED: assigned
//                       agents/tasks are erased, mirroring the default path).
//   endtime             scheduler-budget deadline.
//
// Returns the number of (agent,task) pairs assigned. Pure global-greedy: pop
// the globally cheapest edge, assign iff both endpoints still free, repeat
// until free agents are exhausted (R5: deterministic, no RNG).
template <class Env>
inline int assign(Env* env, std::vector<int>& proposed_schedule,
                  std::unordered_set<int>& free_agents,
                  std::unordered_set<int>& free_tasks,
                  std::chrono::steady_clock::time_point endtime) {
    // Snapshot the free sets into deterministic id order (the unordered_set
    // iteration order is arbitrary; sorting makes the burst-fallback's
    // agent-id sweep and the edge tie-break reproducible — R5).
    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
    std::sort(agents.begin(), agents.end());
    std::sort(tasks.begin(), tasks.end());
    if (agents.empty() || tasks.empty()) return 0;

    // Per-task: first-errand cell + cached agent-independent internal chain
    // cost. Tasks with empty location lists are skipped (no valid pickup).
    std::vector<int> task_first(tasks.size());
    std::vector<long long> task_internal(tasks.size());
    std::vector<int> task_revealed(tasks.size(), -1);
    std::vector<char> task_valid(tasks.size(), 0);
    std::unordered_map<int, long long> internal_cache;
    internal_cache.reserve(tasks.size() * 2);
    for (std::size_t j = 0; j < tasks.size(); ++j) {
        const auto& t = env->task_pool[tasks[j]];
        if (t.locations.empty()) continue;
        task_valid[j] = 1;
        task_first[j] = t.locations[0];
        task_revealed[j] = t.t_revealed;
        auto it = internal_cache.find(tasks[j]);
        if (it == internal_cache.end()) {
            const long long ic = task_internal_cost(env, t.locations);
            internal_cache.emplace(tasks[j], ic);
            task_internal[j] = ic;
        } else {
            task_internal[j] = it->second;
        }
    }

    std::vector<int> agent_loc(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) {
        agent_loc[i] = env->curr_states.at(agents[i]).location;
    }

    // COST-SHAPE (LORR_COST_SHAPE, default makespan) + PER-CELL CAP
    // (LORR_PERCELL_CAP, default 0=off): both compose with this sweep. The
    // shape reweights the per-edge cost from (pickup_leg + internal_chain);
    // the cap is a round-local counter that skips a candidate whose first-
    // pickup cell already hit N this round. Both default to no-ops, so the
    // unshaped/uncapped path below is byte-identical to before (R3).
    const SchedExtras::CostShape shape = SchedExtras::cost_shape();
    const int cost_k = SchedExtras::cost_k();
    const int age_w = SchedExtras::task_age_w();
    SchedExtras::CellCap cell_cap(SchedExtras::percell_cap());
    const SchedExtras::PickupPressure pickup_pressure =
        SchedExtras::scheduler_congestion_enabled()
            ? SchedExtras::make_pickup_pressure(env, 1)
            : SchedExtras::PickupPressure();

    // Burst guard (t=0): too many edges to sort within the budget — fall back
    // to per-agent cheapest-task greedy in agent-id order (same work as the
    // default custom path), with the deadline break.
    const long long pair_count =
        static_cast<long long>(agents.size()) *
        static_cast<long long>(tasks.size());
    if (pair_count > kBurstPairCap) {
        std::vector<char> task_taken(tasks.size(), 0);
        int assigned = 0;
        for (std::size_t i = 0; i < agents.size(); ++i) {
            if (std::chrono::steady_clock::now() > endtime) break;
            int best_j = -1;
            long long best_c = -1;
            for (std::size_t j = 0; j < tasks.size(); ++j) {
                if (task_taken[j] || !task_valid[j]) continue;
                // PER-CELL CAP: when a cell is already full this round, every
                // remaining task in it is ineligible (a no-op when off).
                if (cell_cap.count(task_first[j]) >=
                        SchedExtras::percell_cap() &&
                    SchedExtras::percell_cap_enabled()) {
                    continue;
                }
                const long long pickup_leg =
                    DefaultPlanner::get_h(env, agent_loc[i], task_first[j]);
                const long long c = SchedExtras::apply_task_age(
                    SchedExtras::shaped_cost(shape, cost_k, pickup_leg,
                                             task_internal[j]) +
                        SchedExtras::assignment_pickup_bias(env,
                                                            pickup_pressure,
                                                            task_first[j]),
                    env->curr_timestep, task_revealed[j], age_w);
                if (best_j < 0 || c < best_c) {
                    best_c = c;
                    best_j = static_cast<int>(j);
                }
            }
            if (best_j >= 0) {
                proposed_schedule[agents[i]] = tasks[best_j];
                task_taken[best_j] = 1;
                cell_cap.take(task_first[best_j]);  // count toward the cap
                free_agents.erase(agents[i]);
                free_tasks.erase(tasks[best_j]);
                ++assigned;
            }
        }
        return assigned;
    }

    // Build all candidate edges (deadline-checked every 256 builds: a cold
    // get_h can expand a full-component BFS, so an unchecked build loop could
    // steal wall-clock from the path planner's flow budget).
    std::vector<Edge> edges;
    edges.reserve(static_cast<std::size_t>(pair_count));
    long long built = 0;
    for (std::size_t i = 0; i < agents.size(); ++i) {
        for (std::size_t j = 0; j < tasks.size(); ++j) {
            if (!task_valid[j]) continue;
            if ((++built & 255) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                // Out of budget mid-build: assign whatever edges exist so
                // far (a partial global order still beats no assignment).
                break;
            }
            const long long pickup_leg =
                DefaultPlanner::get_h(env, agent_loc[i], task_first[j]);
            const long long c = SchedExtras::apply_task_age(
                SchedExtras::shaped_cost(shape, cost_k, pickup_leg,
                                         task_internal[j]) +
                    SchedExtras::assignment_pickup_bias(env, pickup_pressure,
                                                        task_first[j]),
                env->curr_timestep, task_revealed[j], age_w);
            edges.push_back(Edge{c, agents[static_cast<std::size_t>(i)],
                                 tasks[static_cast<std::size_t>(j)],
                                 task_first[j]});
        }
        if (std::chrono::steady_clock::now() > endtime) break;
    }

    std::sort(edges.begin(), edges.end());

    // Global-greedy sweep: cheapest edge first, assign iff both still free.
    std::unordered_set<int> used_agents, used_tasks;
    used_agents.reserve(agents.size() * 2);
    used_tasks.reserve(tasks.size() * 2);
    int assigned = 0;
    const int target = static_cast<int>(std::min(agents.size(), tasks.size()));
    for (const Edge& e : edges) {
        if (assigned >= target) break;
        if (used_agents.count(e.agent) || used_tasks.count(e.task)) continue;
        // PER-CELL CAP: skip this edge when its first-pickup cell already hit
        // the round cap (take() also counts the assignment). A no-op when the
        // cap is off (take() returns true unconditionally for cap <= 0).
        if (!cell_cap.take(e.cell)) continue;
        proposed_schedule[e.agent] = e.task;
        used_agents.insert(e.agent);
        used_tasks.insert(e.task);
        free_agents.erase(e.agent);
        free_tasks.erase(e.task);
        ++assigned;
    }
    return assigned;
}

}  // namespace GlobalAssign
}  // namespace DPFork
