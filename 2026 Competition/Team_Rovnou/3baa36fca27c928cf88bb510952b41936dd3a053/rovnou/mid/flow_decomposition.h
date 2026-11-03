#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <utility>
#include <vector>

#include "../core/fleet_state.h"
#include "../static/region_graph.h"

namespace rovnou {

struct FlowArc {
    int from_region = -1;
    int to_region = -1;
    std::uint32_t demand = 0;
    std::uint32_t admitted = 0;
    float capacity = 0.0F;
};

struct FlowDecomposition {
    std::vector<FlowArc> arcs;

    std::uint32_t total_demand() const {
        std::uint32_t total = 0;
        for (const FlowArc& arc : arcs) total += arc.demand;
        return total;
    }

    std::uint32_t total_admitted() const {
        std::uint32_t total = 0;
        for (const FlowArc& arc : arcs) total += arc.admitted;
        return total;
    }
};

// Conservation-respecting region flow: units of demand routed along the CSR
// region graph through portals of bounded width. Flow is per DIRECTED EDGE
// (parallel to regions.adj), so it conserves BY CONSTRUCTION -- every routed
// unit follows a connected origin->destination path, hence in==out at every
// transit region. Portal width is the edge capacity; a saturated cut leaves the
// residual demand unroutable (recorded, never overflowed). This is the mid-layer
// deliverable the earlier greedy destination-cap decompose lacked (plan §1.1).
struct RegionFlow {
    std::vector<float> edge_flow;      // parallel to regions.adj (directed edges)
    std::uint32_t routed = 0;          // units that reached their destination
    std::uint32_t unroutable = 0;      // units with no residual-capacity path

    // Max absolute conservation imbalance over TRANSIT regions (net-demand 0).
    // ~0 == conserving. `net[r]` = originating - terminating at region r.
    float max_transit_imbalance(const RegionGraph& regions,
                                const std::vector<int>& net) const {
        const int R = region_count(regions);
        std::vector<float> in(static_cast<size_t>(R), 0.0F);
        std::vector<float> out(static_cast<size_t>(R), 0.0F);
        for (int u = 0; u < R; ++u) {
            for (int k = regions.adj_offsets[static_cast<size_t>(u)];
                 k < regions.adj_offsets[static_cast<size_t>(u) + 1]; ++k) {
                const float f = edge_flow[static_cast<size_t>(k)];
                out[static_cast<size_t>(u)] += f;
                in[static_cast<size_t>(regions.adj[static_cast<size_t>(k)])] += f;
            }
        }
        float worst = 0.0F;
        for (int r = 0; r < R; ++r) {
            if (r < static_cast<int>(net.size()) && net[static_cast<size_t>(r)] != 0)
                continue;  // source/sink region, imbalance is expected
            worst = std::max(worst, std::abs(in[static_cast<size_t>(r)] -
                                             out[static_cast<size_t>(r)]));
        }
        return worst;
    }

    static int region_count(const RegionGraph& regions) {
        if (regions.R > 0) return regions.R;
        return regions.adj_offsets.empty()
                   ? 0
                   : static_cast<int>(regions.adj_offsets.size()) - 1;
    }
};

class FlowDecomposer {
  public:
    // Route the fleet's region OD demand as a capacity-respecting flow.
    static RegionFlow route(const RegionGraph& regions,
                            const FleetState& fleet) {
        const int R = RegionFlow::region_count(regions);
        RegionFlow rf;
        rf.edge_flow.assign(regions.adj.size(), 0.0F);
        if (R <= 0 || regions.adj_offsets.size() <
                          static_cast<size_t>(R) + 1) {
            return rf;
        }

        std::map<std::pair<int, int>, std::uint32_t> od;
        for (AgentId a = 0; a < static_cast<AgentId>(fleet.loc.size()); ++a) {
            const size_t ai = static_cast<size_t>(a);
            if (fleet.admit_state[ai] != AdmitState::kActive) continue;
            const int s = regions.region_of(fleet.loc[ai]);
            const int t = regions.region_of(fleet.goal_cell[ai]);
            if (s < 0 || t < 0 || s >= R || t >= R) continue;
            od[{s, t}] += 1;
        }

        for (const auto& entry : od) {
            const int s = entry.first.first;
            const int t = entry.first.second;
            std::uint32_t remaining = entry.second;
            if (s == t) {
                rf.routed += remaining;  // intra-region: no edge crossing
                continue;
            }
            while (remaining > 0) {
                std::vector<int> parent_edge(static_cast<size_t>(R), -1);
                std::vector<int> parent_node(static_cast<size_t>(R), -1);
                std::vector<char> seen(static_cast<size_t>(R), 0);
                std::deque<int> q;
                q.push_back(s);
                seen[static_cast<size_t>(s)] = 1;
                bool found = false;
                while (!q.empty()) {
                    const int u = q.front();
                    q.pop_front();
                    if (u == t) { found = true; break; }
                    for (int k = regions.adj_offsets[static_cast<size_t>(u)];
                         k < regions.adj_offsets[static_cast<size_t>(u) + 1];
                         ++k) {
                        const int v = regions.adj[static_cast<size_t>(k)];
                        if (v < 0 || v >= R || seen[static_cast<size_t>(v)])
                            continue;
                        if (residual(regions, rf, k) <= 0.0F) continue;
                        seen[static_cast<size_t>(v)] = 1;
                        parent_edge[static_cast<size_t>(v)] = k;
                        parent_node[static_cast<size_t>(v)] = u;
                        q.push_back(v);
                    }
                }
                if (!found) { rf.unroutable += remaining; break; }
                float bottleneck = static_cast<float>(remaining);
                for (int v = t; v != s; v = parent_node[static_cast<size_t>(v)]) {
                    bottleneck = std::min(
                        bottleneck,
                        residual(regions, rf,
                                 parent_edge[static_cast<size_t>(v)]));
                }
                const std::uint32_t push =
                    static_cast<std::uint32_t>(std::floor(bottleneck));
                if (push == 0) { rf.unroutable += remaining; break; }
                const std::uint32_t moved = std::min(push, remaining);
                for (int v = t; v != s; v = parent_node[static_cast<size_t>(v)]) {
                    rf.edge_flow[static_cast<size_t>(
                        parent_edge[static_cast<size_t>(v)])] +=
                        static_cast<float>(moved);
                }
                rf.routed += moved;
                remaining -= moved;
            }
        }
        return rf;
    }

    static FlowDecomposition decompose(const RegionGraph& regions,
                                       const FleetState& fleet) {
        std::map<std::pair<int, int>, std::uint32_t> demand;
        for (AgentId agent = 0;
             agent < static_cast<AgentId>(fleet.loc.size()); ++agent) {
            const size_t index = static_cast<size_t>(agent);
            if (fleet.admit_state[index] != AdmitState::kActive) continue;
            const int from = regions.region_of(fleet.loc[index]);
            const int to = regions.region_of(fleet.goal_cell[index]);
            if (from < 0 || to < 0) continue;
            demand[{from, to}] += 1;
        }

        const std::vector<float> quota = regions.capacity_quota();
        std::vector<float> used(quota.size(), 0.0F);
        FlowDecomposition result;
        for (const auto& entry : demand) {
            const int to = entry.first.second;
            const float capacity =
                to >= 0 && static_cast<size_t>(to) < quota.size()
                    ? quota[static_cast<size_t>(to)]
                    : 0.0F;
            const float already_used =
                to >= 0 && static_cast<size_t>(to) < used.size()
                    ? used[static_cast<size_t>(to)]
                    : 0.0F;
            const float remaining =
                std::max(0.0F, capacity - already_used);
            const std::uint32_t admitted = static_cast<std::uint32_t>(
                std::min<float>(static_cast<float>(entry.second), remaining));
            if (to >= 0 && static_cast<size_t>(to) < used.size()) {
                used[static_cast<size_t>(to)] += static_cast<float>(admitted);
            }
            result.arcs.push_back(FlowArc{entry.first.first, to, entry.second,
                                          admitted, capacity});
        }
        return result;
    }

  private:
    // Residual capacity of directed edge index k (portal width minus flow); an
    // absent/zero portal width means "unconstrained" (large sentinel).
    static float residual(const RegionGraph& regions, const RegionFlow& rf,
                          int k) {
        const size_t e = static_cast<size_t>(k);
        const float cap = e < regions.portal_width.size() &&
                                  regions.portal_width[e] > 0
                              ? static_cast<float>(regions.portal_width[e])
                              : 1e9F;
        return cap - rf.edge_flow[e];
    }
};

}  // namespace rovnou
