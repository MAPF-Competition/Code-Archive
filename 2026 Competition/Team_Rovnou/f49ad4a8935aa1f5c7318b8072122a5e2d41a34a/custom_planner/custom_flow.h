#pragma once
// Custom Frank-Wolfe that calls custom_astar instead of DefaultPlanner::astar.
// Reuses DefaultPlanner::remove_traj, add_traj, update_fw_metrics, update_dist_2_path.
//
// Entry balance tracking is updated ONLY during initial guide path computation,
// NOT inside the FW hot loop (hash lookups there caused 6x iteration reduction).

#include "TrajLNS.h"
#include "custom_search.h"
#include "CorridorRegistry.h"
#include <unordered_set>
#include <array>
#include <algorithm>

namespace CustomPlanner {

// Corridor entry balance tracker.
struct CorridorEntryTracker {
    std::vector<std::array<int, 2>> entry_counts;
    int num_corridors = 0;

    void init(int n_corridors) {
        num_corridors = n_corridors;
        entry_counts.assign(n_corridors, {0, 0});
    }

    void add_entry(int corridor_id, int side) {
        if (corridor_id < 0 || corridor_id >= num_corridors) return;
        if (side != 0 && side != 1) return;
        entry_counts[corridor_id][side]++;
    }

    void remove_entry(int corridor_id, int side) {
        if (corridor_id < 0 || corridor_id >= num_corridors) return;
        if (side != 0 && side != 1) return;
        entry_counts[corridor_id][side] =
            std::max(0, entry_counts[corridor_id][side] - 1);
    }

    int balance_penalty(int corridor_id, int side, float ws_balance,
                        int capacity_threshold) const {
        if (ws_balance <= 0.0f) return 0;
        if (corridor_id < 0 || corridor_id >= num_corridors) return 0;
        if (side != 0 && side != 1) return 0;
        int total = entry_counts[corridor_id][0] + entry_counts[corridor_id][1];
        if (total < capacity_threshold) return 0;
        int my_count = entry_counts[corridor_id][side];
        int other_count = entry_counts[corridor_id][1 - side];
        if (my_count <= other_count) return 0;
        int excess = my_count - other_count;
        return static_cast<int>(ws_balance * static_cast<float>(excess) + 0.5f);
    }
};

extern CorridorEntryTracker g_entry_tracker;

void set_corridor_map(const std::vector<int>* cell_to_corridor);

// Record corridor entries for initial guide path setup (NOT in FW loop)
void record_traj_entries(const DefaultPlanner::Traj& traj, bool add);

void custom_update_traj(DefaultPlanner::TrajLNS& lns, int i);

void custom_frank_wolfe(DefaultPlanner::TrajLNS& lns,
                        std::unordered_set<int>& updated,
                        TimePoint timelimit);

} // namespace CustomPlanner
