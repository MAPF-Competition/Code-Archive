#pragma once
#include "SharedEnv.h"
#include <vector>

// Fast location→agent lookup. Rebuilt each tick in O(N).
// Replaces O(N) linear scan per blocker query with O(1) lookup.

class OccupancyMap {
public:
    void rebuild(SharedEnvironment* env)
    {
        if (cell_agent.size() != env->map.size())
            cell_agent.assign(env->map.size(), -1);
        else
            std::fill(cell_agent.begin(), cell_agent.end(), -1);

        for (int i = 0; i < env->num_of_agents; i++)
            cell_agent[env->system_states[i].location] = i;
    }

    // Returns agent at location, or -1 if empty
    int agent_at(int loc) const
    {
        if (loc < 0 || loc >= (int)cell_agent.size()) return -1;
        return cell_agent[loc];
    }

private:
    std::vector<int> cell_agent;
};
