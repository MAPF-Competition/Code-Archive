#pragma once
// Phase 1: Serving Window Controller (v2).
// Assigns each narrow corridor a serving direction and schedules switches.
//
// v2 changes from v1 (which caused -30.3% regression):
//   - Per-corridor min_green = max(10, length * 10), not global 30
//   - Only enabled on selected bottleneck corridors (enabled flag)
//   - Per-corridor instrumentation for diagnostics
//
// Safety invariant: direction switch ONLY when in_body == 0. No exceptions.

#include "serving_schedule.h"  // for ServingSchedule base class
#include <vector>
#include <array>
#include <cassert>
#include <iostream>
#include <algorithm>

// Per-corridor statistics for diagnostics
struct CorridorStats {
    int rejected_by_serving = 0;   // admits() returned false (direction mismatch)
    int idle_at_mouth = 0;         // agent-ticks spent waiting at mouth (queued * elapsed)
    int drain_ticks = 0;           // ticks spent in drain_mode
    int tasks_crossing = 0;        // corridor traversals completed (body→exit)
    int switches = 0;              // direction switches
};

struct ServingWindow {
    int corridor_id = -1;
    int current_dir = 0;         // 0 = a→b, 1 = b→a
    int remaining_green = 0;     // ticks remaining in current phase
    int min_green = 10;          // minimum ticks before switch allowed
    int total_hold = 0;          // ticks held since last switch
    int max_hold = 20;           // if exceeded, enter drain mode
    int queued_a = 0;            // agents with entry intent at hub_a
    int queued_b = 0;            // agents with entry intent at hub_b
    int in_body = 0;             // agents currently inside corridor body
    bool drain_mode = false;     // true = stop admitting, wait for body to empty
    bool enabled = false;        // false = this corridor is uncontrolled (always admit)
    int corridor_length = 1;     // body cell count

    bool can_switch() const {
        return remaining_green <= 0 && in_body == 0;
    }

    bool admits_new_entry() const {
        return !drain_mode;
    }

    // Returns true if this corridor admits entry from the given direction.
    bool admits_direction(int direction) const {
        if (!enabled) return true;  // uncontrolled corridors always admit
        if (drain_mode) return false;
        return direction == current_dir;
    }
};

struct ServingWindowController : public ServingSchedule {
    std::vector<ServingWindow> windows;
    std::vector<CorridorStats> stats;

    // Initialize with per-corridor parameters.
    // corridor_lengths: body cell count per corridor
    // enabled_mask: which corridors have serving windows (others are free-flow)
    void init(int num_corridors,
              const std::vector<int>& corridor_lengths,
              const std::vector<bool>& enabled_mask) {
        windows.resize(num_corridors);
        stats.assign(num_corridors, CorridorStats{});
        for (int i = 0; i < num_corridors; i++) {
            auto& w = windows[i];
            w.corridor_id = i;
            w.current_dir = 0;
            w.corridor_length = (i < static_cast<int>(corridor_lengths.size()))
                                ? std::max(1, corridor_lengths[i]) : 1;
            w.enabled = (i < static_cast<int>(enabled_mask.size())) && enabled_mask[i];

            // Corridor-specific timing: min_green = max(10, length * 10)
            w.min_green = std::max(10, w.corridor_length * 10);
            w.max_hold = 2 * w.min_green;
            w.remaining_green = w.min_green;
            w.total_hold = 0;
            w.drain_mode = false;
        }
    }

    // Simple init for testing (all enabled with uniform params)
    void init(int num_corridors, int min_green, int max_hold) {
        std::vector<int> lengths(num_corridors, 1);
        std::vector<bool> mask(num_corridors, true);
        init(num_corridors, lengths, mask);
        // Override with uniform params for tests
        for (auto& w : windows) {
            w.min_green = min_green;
            w.max_hold = max_hold;
            w.remaining_green = min_green;
        }
    }

    // Update serving windows with current mouth-queue and body counts.
    void update(
        int elapsed_ticks,
        const std::vector<int>& corridor_in_body,
        const std::vector<std::array<int, 2>>& corridor_mouth_queue
    ) {
        int nc = static_cast<int>(windows.size());
        for (int c = 0; c < nc; c++) {
            auto& w = windows[c];
            if (!w.enabled) continue;  // skip uncontrolled corridors

            // Sync observed state
            if (c < static_cast<int>(corridor_in_body.size()))
                w.in_body = corridor_in_body[c];
            if (c < static_cast<int>(corridor_mouth_queue.size())) {
                w.queued_a = corridor_mouth_queue[c][0];
                w.queued_b = corridor_mouth_queue[c][1];
            }

            // Accumulate idle_at_mouth: agents waiting * elapsed
            int blocked_queue = (w.current_dir == 0) ? w.queued_b : w.queued_a;
            stats[c].idle_at_mouth += blocked_queue * elapsed_ticks;

            // Tick timers
            w.remaining_green -= elapsed_ticks;
            w.total_hold += elapsed_ticks;

            // Drain mode stats
            if (w.drain_mode) {
                stats[c].drain_ticks += elapsed_ticks;
            }

            // Step 3: check drain mode trigger
            if (w.total_hold > w.max_hold && w.in_body > 0) {
                w.drain_mode = true;
                continue;
            }

            // Step 4: check if can switch
            if (w.can_switch()) {
                int queued_opposite = (w.current_dir == 0) ? w.queued_b : w.queued_a;
                int queued_current = (w.current_dir == 0) ? w.queued_a : w.queued_b;

                if (queued_opposite > 0) {
                    w.current_dir = 1 - w.current_dir;
                    w.remaining_green = w.min_green;
                    w.total_hold = 0;
                    w.drain_mode = false;
                    stats[c].switches++;
                } else if (queued_current > 0) {
                    w.remaining_green = w.min_green;
                    w.total_hold = 0;
                    w.drain_mode = false;
                } else {
                    w.total_hold = 0;
                    w.drain_mode = false;
                }
            }

            // Step 4b: drain_mode + body drained → switch
            if (w.drain_mode && w.in_body == 0) {
                int queued_opposite = (w.current_dir == 0) ? w.queued_b : w.queued_a;
                if (queued_opposite > 0) {
                    w.current_dir = 1 - w.current_dir;
                    w.remaining_green = w.min_green;
                    w.total_hold = 0;
                    w.drain_mode = false;
                    stats[c].switches++;
                } else {
                    w.drain_mode = false;
                    w.total_hold = 0;
                }
            }
        }
    }

    // Record a corridor traversal completion
    void record_crossing(int corridor_id) {
        if (corridor_id >= 0 && corridor_id < static_cast<int>(stats.size()))
            stats[corridor_id].tasks_crossing++;
    }

    // ServingSchedule interface for forkedPIBT
    bool admits(int /*agent_id*/, int corridor_id, int direction) const override {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(windows.size()))
            return true;
        bool result = windows[corridor_id].admits_direction(direction);
        if (!result) {
            // const_cast for stats tracking (stats are mutable diagnostics)
            const_cast<CorridorStats&>(stats[corridor_id]).rejected_by_serving++;
        }
        return result;
    }

    // Log per-corridor stats (called every 100 ticks)
    void log_stats(int timestep) const {
        int nc = static_cast<int>(windows.size());
        int total_enabled = 0, total_rejected = 0, total_idle = 0;
        int total_drain = 0, total_crossing = 0, total_switches = 0;
        for (int c = 0; c < nc; c++) {
            if (!windows[c].enabled) continue;
            total_enabled++;
            total_rejected += stats[c].rejected_by_serving;
            total_idle += stats[c].idle_at_mouth;
            total_drain += stats[c].drain_ticks;
            total_crossing += stats[c].tasks_crossing;
            total_switches += stats[c].switches;
        }
        std::cerr << "[ServingWindow] ts=" << timestep
                  << " enabled=" << total_enabled << "/" << nc
                  << " rejected=" << total_rejected
                  << " idle_mouth=" << total_idle
                  << " drain_ticks=" << total_drain
                  << " crossings=" << total_crossing
                  << " switches=" << total_switches
                  << std::endl;

        // Top 5 most rejected corridors
        std::vector<std::pair<int,int>> sorted_rej;
        for (int c = 0; c < nc; c++) {
            if (stats[c].rejected_by_serving > 0)
                sorted_rej.push_back({stats[c].rejected_by_serving, c});
        }
        std::sort(sorted_rej.rbegin(), sorted_rej.rend());
        if (!sorted_rej.empty()) {
            std::cerr << "[ServingWindow] top_rejected:";
            for (int i = 0; i < std::min(5, static_cast<int>(sorted_rej.size())); i++) {
                auto [rej, cid] = sorted_rej[i];
                std::cerr << " c" << cid << "(len=" << windows[cid].corridor_length
                          << ",rej=" << rej
                          << ",idle=" << stats[cid].idle_at_mouth
                          << ",cross=" << stats[cid].tasks_crossing << ")";
            }
            std::cerr << std::endl;
        }
    }

    // Reset cumulative stats (for periodic reporting)
    void reset_stats() {
        for (auto& s : stats) s = CorridorStats{};
    }
};
