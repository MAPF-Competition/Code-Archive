#pragma once
// Phase 3: Hotspot Repair (LNS-style 1-step local re-planning).
// After PIBT step, scans for junction cells where 2+ agents conflict,
// then re-assigns 1-step actions by priority to reduce waits.

#include <vector>
#include <algorithm>
#include <unordered_map>
#include <cassert>
#include <functional>

struct HotspotRepairResult {
    int conflicts_found = 0;     // number of conflict clusters found
    int agents_rerouted = 0;     // agents whose action was changed
    int conflicts_resolved = 0;  // clusters fully resolved
};

// Detect and repair conflicts after PIBT.
// next_locations[agent_id] = planned next location (from PIBT)
// priorities[agent_id] = agent priority (higher = keep, lower = reroute)
// neighbors_fn: given a location, returns valid neighbor locations
// occupied_fn: given a location, returns true if it's a wall
//
// Modifies next_locations in-place for rerouted agents.
inline HotspotRepairResult hotspot_repair(
    std::vector<int>& next_locations,
    const std::vector<int>& curr_locations,
    const std::vector<double>& priorities,
    int num_agents,
    const std::function<std::vector<int>(int)>& neighbors_fn,
    int max_clusters = 20
) {
    HotspotRepairResult result;

    // Step 1: Find cells claimed by multiple agents (vertex conflicts)
    std::unordered_map<int, std::vector<int>> cell_claims;
    for (int i = 0; i < num_agents; i++) {
        if (next_locations[i] >= 0) {
            cell_claims[next_locations[i]].push_back(i);
        }
    }

    // Collect conflict clusters (cells with 2+ claimants)
    struct Cluster {
        int cell;
        std::vector<int> agents;
    };
    std::vector<Cluster> clusters;
    for (auto& [cell, agents] : cell_claims) {
        if (static_cast<int>(agents.size()) >= 2) {
            clusters.push_back({cell, agents});
        }
    }

    // Sort by cluster size (largest first) for priority
    std::sort(clusters.begin(), clusters.end(),
        [](const Cluster& a, const Cluster& b) {
            return a.agents.size() > b.agents.size();
        });

    if (static_cast<int>(clusters.size()) > max_clusters) {
        clusters.resize(max_clusters);
    }

    result.conflicts_found = static_cast<int>(clusters.size());

    // Step 2: For each cluster, keep highest-priority agent, reroute others
    // Build a set of all currently claimed cells for conflict checking
    std::unordered_map<int, int> final_claims; // cell → agent_id
    for (int i = 0; i < num_agents; i++) {
        // Only non-conflicting agents are finalized initially
        if (next_locations[i] >= 0 &&
            cell_claims[next_locations[i]].size() == 1) {
            final_claims[next_locations[i]] = i;
        }
    }

    for (auto& cluster : clusters) {
        // Sort agents in this cluster by priority (highest first)
        std::sort(cluster.agents.begin(), cluster.agents.end(),
            [&priorities](int a, int b) {
                return priorities[a] > priorities[b];
            });

        bool resolved = true;

        // First agent (highest priority) keeps the cell
        int keeper = cluster.agents[0];
        final_claims[cluster.cell] = keeper;

        // Remaining agents try to find alternatives
        for (int idx = 1; idx < static_cast<int>(cluster.agents.size()); idx++) {
            int agent = cluster.agents[idx];
            int curr_loc = curr_locations[agent];

            bool found_alt = false;
            auto nbs = neighbors_fn(curr_loc);

            for (int nb : nbs) {
                if (nb == cluster.cell) continue;  // skip the contested cell
                if (final_claims.count(nb)) continue;  // already taken

                // Found a free alternative
                next_locations[agent] = nb;
                final_claims[nb] = agent;
                result.agents_rerouted++;
                found_alt = true;
                break;
            }

            if (!found_alt) {
                // Fall back to wait in place
                int wait_loc = curr_loc;
                if (!final_claims.count(wait_loc) || final_claims[wait_loc] == agent) {
                    next_locations[agent] = wait_loc;
                    final_claims[wait_loc] = agent;
                } else {
                    // Even current location is taken — keep original (conflict persists)
                    resolved = false;
                }
            }
        }

        if (resolved) result.conflicts_resolved++;
    }

    return result;
}
