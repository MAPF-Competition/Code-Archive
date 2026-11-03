// Custom Frank-Wolfe / update_traj that calls custom_astar with per-corridor penalty.
// Based on default_planner/flow.cpp — only update_traj and frank_wolfe are replaced.
//
// CRITICAL: NO heavy operations (hash lookups, entry tracking) inside FW loop.
// Diagnostic showed: record_traj_entries in FW loop caused 6x FW iteration reduction
// on warehouse (154K vs 919K on random). Every ns matters in the FW hot loop.

#include "custom_flow.h"
#include "flow.h"
#include <iostream>

namespace CustomPlanner {

using namespace DefaultPlanner;

// Corridor map pointer (set during initialization)
static const std::vector<int>* g_cell_to_corridor = nullptr;

// Global entry tracker (updated only during initial guide path computation, NOT in FW)
CorridorEntryTracker g_entry_tracker;

void set_corridor_map(const std::vector<int>* cell_to_corridor) {
    g_cell_to_corridor = cell_to_corridor;
}

// Record corridor entries for a trajectory (used only in initial guide path setup).
void record_traj_entries(const Traj& traj, bool add) {
    if (traj.size() <= 1) return;
    if (!g_corridor_registry.is_active()) return;

    for (size_t j = 1; j < traj.size(); j++) {
        int prev = traj[j - 1];
        int curr = traj[j];
        int cor_id = g_corridor_registry.check_entering(prev, curr);
        if (cor_id < 0) continue;
        int side = g_corridor_registry.entry_direction(prev, curr);
        if (side < 0) continue;

        if (add)
            g_entry_tracker.add_entry(cor_id, side);
        else
            g_entry_tracker.remove_entry(cor_id, side);
    }
}

void custom_update_traj(TrajLNS& lns, int i) {
    int start = lns.env->curr_states[i].location;
    int goal = lns.tasks[i];
    lns.goal_nodes[i] = custom_astar(
        lns.env, lns.flow, lns.heuristics[goal],
        lns.trajs[i], lns.mem, start, goal, &(lns.neighbors),
        g_cell_to_corridor);
    add_traj(lns, i);
    update_dist_2_path(lns, i);
}

// FW diagnostic counters
static long long g_fw_total_iters = 0;
static long long g_fw_total_calls = 0;

void custom_frank_wolfe(TrajLNS& lns, std::unordered_set<int>& updated,
                        TimePoint timelimit) {
    update_fw_metrics(lns);
    std::vector<FW_Metric> replan_order = lns.fw_metrics;
    assert(replan_order.size() == static_cast<size_t>(lns.env->num_of_agents));

    std::sort(replan_order.begin(), replan_order.end(),
        [](FW_Metric& a, FW_Metric& b) {
            if (a.deviation > b.deviation)
                return true;
            else if (a.deviation < b.deviation)
                return false;

            if (a.last_replan_t < b.last_replan_t)
                return true;
            else if (a.last_replan_t > b.last_replan_t)
                return false;

            return a.rand > b.rand;
        });

    // HOT LOOP: no hash lookups, no entry tracking, no allocations.
    // Only remove_traj (flow decrement) + custom_astar + add_traj (flow increment).
    int count = 0;
    int a, index;
    while (std::chrono::steady_clock::now() < timelimit) {
        index = count % lns.env->num_of_agents;
        a = replan_order[index].id;
        count++;
        if (lns.traj_dists[a].empty() || lns.trajs[a].empty()) {
            continue;
        }
        remove_traj(lns, a);
        custom_update_traj(lns, a);
    }

    g_fw_total_iters += count;
    g_fw_total_calls++;
    if (g_fw_total_calls % 100 == 0) {
        std::cerr << "[FW_Diag] calls=" << g_fw_total_calls
                  << " total_iters=" << g_fw_total_iters
                  << " avg_iters=" << (g_fw_total_iters / g_fw_total_calls)
                  << " this_call=" << count
                  << std::endl;
    }
}

} // namespace CustomPlanner
