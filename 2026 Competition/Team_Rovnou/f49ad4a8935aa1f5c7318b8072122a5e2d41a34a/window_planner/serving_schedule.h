#pragma once
// ServingSchedule: abstract interface for corridor admission decisions.
// Used by forkedPIBT to check if an agent can enter a corridor.

struct ServingSchedule {
    // Returns true if corridor cor_id admits entry from direction dir.
    // Stub: always returns true when not configured.
    virtual bool admits(int agent_id, int corridor_id, int direction) const {
        (void)agent_id; (void)corridor_id; (void)direction;
        return true;
    }
    virtual ~ServingSchedule() = default;
};
