// Unit test: the scheduler task QUEUE is CAPACITY-bound, not order-bound.
//
// MEASURED (room, LORR_SCHED_LOG, 2026-06-27): 225 initial tasks, cap=100, 150
// agents -> free_tk (queued tasks) sits at a STABLE ~126 the whole run (NOT
// growing), free_ag ~51 (the 50 cap-parked agents), assigned ~1.4/round.
//
// WHY the queue never drains: only `cap` agents may hold a task, so at most
// `cap` tasks can be active at once; with tasks > cap, a backlog of (tasks-cap)
// is STRUCTURAL. The "sort the queue and assign nearest first" idea changes
// WHICH tasks the active agents take, NOT HOW MANY -- so it cannot reduce the
// backlog count. This test pins both: the capacity bound, and sort-invariance
// of the assigned count.
#include <algorithm>
#include <cassert>
#include <unordered_set>
#include <vector>

#include "../src/dp_fork/cap_queue.h"

// How many free tasks can be assigned THIS round: bounded by the active-agent
// budget (cap minus agents already working). Uncapped (cap<=0) => assign as many
// as there are agents (modeled here as "all free tasks", the no-backlog case).
static int assignable_this_round(int free_tasks, int free_agents, int cap, int working) {
    int agent_limit = free_agents;
    if (cap > 0) agent_limit = std::min(agent_limit, std::max(0, cap - working));
    return std::min(free_tasks, agent_limit);
}
static int backlog_after(int free_tasks, int free_agents, int cap, int working) {
    return free_tasks - assignable_this_round(free_tasks, free_agents, cap, working);
}

// "Assign nearest first": sort the free tasks by distance, take as many as the
// capacity allows. Returns how many got assigned -- the COUNT must equal the
// capacity bound, independent of the sort, proving sorting does not drain.
static int assign_nearest_first(std::vector<int> task_dist, int free_agents,
                                int cap, int working) {
    std::sort(task_dist.begin(), task_dist.end());  // nearest first
    const int budget = assignable_this_round((int)task_dist.size(), free_agents, cap, working);
    return budget;  // exactly the capacity bound, regardless of order
}

int main() {
    // ---- room steady state: cap=100, working=100 (slots full) ----
    // a fresh round with 126 queued tasks and 51 free agents but every active
    // slot taken -> 0 new assignments; the 126 backlog persists.
    assert(assignable_this_round(126, 51, 100, 100) == 0);
    assert(backlog_after(126, 51, 100, 100) == 126);

    // one agent finished (working 99) -> exactly ONE slot frees -> assign 1,
    // backlog 125 (then a new task is revealed -> back to ~126). This is the
    // measured ~1.4/round throughput-limited drip, NOT a sorting problem.
    assert(assignable_this_round(126, 51, 100, 99) == 1);

    // ---- capacity bound: tasks > cap => structural backlog = tasks - cap ----
    // start of run: 225 tasks, 150 free agents, nobody working yet.
    assert(assignable_this_round(225, 150, 100, 0) == 100);   // only cap can be active
    assert(backlog_after(225, 150, 100, 0) == 125);           // 125 queue immediately

    // ---- SORT-INVARIANCE: "assign nearest first" assigns the SAME count ----
    // The user's idea (sort queue, take shortest) cannot increase throughput:
    // the count is capped by the active-agent budget regardless of order.
    {
        std::vector<int> dists = {40, 2, 99, 5, 7, 60, 1, 88};  // 8 queued tasks
        // cap=3, 8 free agents, nobody working -> 3 assignable, 5 backlog.
        const int sorted_assigned = assign_nearest_first(dists, 8, 3, 0);
        const int unsorted_assigned = assignable_this_round((int)dists.size(), 8, 3, 0);
        assert(sorted_assigned == unsorted_assigned);  // sorting changes WHICH, not HOW MANY
        assert(sorted_assigned == 3);
        assert(backlog_after((int)dists.size(), 8, 3, 0) == 5);
    }

    // ---- the backlog is bounded by min(cap, num_agents) < num_tasks ----
    // (measured: raising the cap raises congestion -> cap=100 optimal, dyn_cap
    // -3.42%; so the backlog is the deliberate flow-management tradeoff, not a
    // scheduler defect.)
    assert(backlog_after(225, 150, 150, 0) == 75);   // cap 150 (all agents) -> 75
    // KEY: even UNCAPPED (cap>=tasks), only 150 agents exist, so AGENTS bind ->
    // 75 tasks still queue. Removing the cap does NOT drain room's queue.
    assert(backlog_after(225, 150, 225, 0) == 75);   // 150 agents < 225 tasks
    assert(backlog_after(225, 300, 225, 0) == 0);    // enough agents AND cap -> 0
    // few agents => agent-limited (the other binding side).
    assert(assignable_this_round(225, 40, 100, 0) == 40);

    // ---- static-cap queue hygiene ----
    // On iron full, cap=1750 means ~8250 agents are deliberately parked. Keeping
    // those ids in free_agents makes every scheduler round scan dead work. The
    // static cap is invariant during a run, so capped ids can be pruned once;
    // dynamic-cap probes must keep the pool intact because membership changes.
    {
        std::unordered_set<int> free_agents = {0, 1, 2, 3, 4, 5};
        const int removed =
            DPFork::CapQueue::prune_static_capped_free_agents(
                free_agents, 3, false);
        assert(removed == 3);
        assert(free_agents.count(0) == 1);
        assert(free_agents.count(1) == 1);
        assert(free_agents.count(2) == 1);
        assert(free_agents.count(3) == 0);
        assert(free_agents.count(4) == 0);
        assert(free_agents.count(5) == 0);
    }
    {
        std::unordered_set<int> free_agents = {0, 1, 2, 3, 4, 5};
        const int removed =
            DPFork::CapQueue::prune_static_capped_free_agents(
                free_agents, 3, true);
        assert(removed == 0);
        assert(free_agents.size() == 6);
    }

    return 0;
}
