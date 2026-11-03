#pragma once
// AdmissionController: token-based corridor entry control.
// Agents must request_entry() before entering a corridor body.
// Supports rollback_entry() for PIBT backtracking.

#include <vector>
#include <cassert>

struct AdmissionController {
    // Per corridor: remaining entry slots this green phase
    std::vector<int> remaining_slots;
    // Per corridor: capacity (max agents that fit in body)
    std::vector<int> capacity;

    void init(int num_corridors, const std::vector<int>& corridor_capacities) {
        capacity = corridor_capacities;
        remaining_slots.resize(num_corridors);
        for (int i = 0; i < num_corridors; i++) {
            remaining_slots[i] = capacity[i];
        }
    }

    // Refresh slots from current in_body counts.
    // remaining_slots[c] = capacity[c] - in_body[c]
    void refresh(const std::vector<int>& in_body) {
        for (int i = 0; i < static_cast<int>(capacity.size()); i++) {
            remaining_slots[i] = capacity[i] - in_body[i];
            if (remaining_slots[i] < 0) remaining_slots[i] = 0;
        }
    }

    // Called from forkedPIBT successor loop.
    // Returns true if agent may enter. Decrements remaining_slots.
    bool request_entry(int /*agent_id*/, int corridor_id, int /*direction*/) {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(remaining_slots.size()))
            return false;
        if (remaining_slots[corridor_id] <= 0)
            return false;
        remaining_slots[corridor_id]--;
        return true;
    }

    // Called when PIBT backtracks: undo a granted request_entry().
    // Restores the consumed slot so it is available for the next successor.
    void rollback_entry(int /*agent_id*/, int corridor_id) {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(remaining_slots.size()))
            return;
        remaining_slots[corridor_id]++;
        // Never exceed capacity (safety bound)
        if (remaining_slots[corridor_id] > capacity[corridor_id]) {
            remaining_slots[corridor_id] = capacity[corridor_id];
        }
    }

    // Called when agent exits corridor body to junction.
    void release(int /*agent_id*/, int corridor_id) {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(remaining_slots.size()))
            return;
        remaining_slots[corridor_id]++;
        if (remaining_slots[corridor_id] > capacity[corridor_id]) {
            remaining_slots[corridor_id] = capacity[corridor_id];
        }
    }
};
