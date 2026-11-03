#pragma once
// ============================================================================
// src/dp_fork/offline_guidance.h -- OFFLINE, MAP-SPECIFIC static highway weights.
//
// map_weights.h::make_highway_weights is a GENERIC alternating one-way pattern
// (East on even rows, West on odd, ...) that ignores the map's real corridor
// structure -- on warehouse it forces agents against walls and was measured to be
// NEUTRAL-to-HARMFUL. make_offline_weights is DATA-DRIVEN: it routes many shortest
// paths over the grid, accumulates per-(cell,direction) edge USAGE, and makes the
// LESS-used direction of each busy axis the penalised COUNTER-LANE -- so the
// one-way lanes follow the map's ACTUAL traffic. This is the winners' offline
// guidance (NMS graph_guidance Sum-usage^2 SA / set_warehouse; RAPID hand
// gen_weight), FW-INDEPENDENT, computed ONCE per map and frozen. It feeds BOTH the
// cost-to-go heuristic (weighted_dist) AND the A* repair edge cost (the congestion
// callback), exactly where the winners bake congestion. LORR_WLNS_OFFLINE.
// ============================================================================
#include <cstdint>
#include <random>
#include <vector>

#include "lacam_grid.h"
#include "map_weights.h"

namespace DPFork {
namespace Lacam {

// `samples` random shortest paths drive the usage estimate (one Frank-Wolfe pass);
// `penalty` is the counter-lane cost (>1). Deterministic given `seed`.
inline MapWeights make_offline_weights(const Grid& g, int samples = 4000,
                                       int penalty = 5,
                                       std::uint32_t seed = 0x9e3779b9u) {
    const int C = g.cells();
    if (penalty < 1) penalty = 1;
    if (samples < 1) samples = 1;

    std::vector<int> freecells;
    freecells.reserve(static_cast<std::size_t>(C));
    for (int c = 0; c < C; ++c)
        if (g.is_free(c)) freecells.push_back(c);
    if (freecells.size() < 2) return make_uniform_weights(g);

    std::vector<long long> usage(static_cast<std::size_t>(C) * 4, 0);
    std::vector<int> par(static_cast<std::size_t>(C), -1);
    std::vector<int> dirto(static_cast<std::size_t>(C), -1);
    std::vector<int> gen(static_cast<std::size_t>(C), -1);  // BFS visit stamp
    std::vector<int> q;
    q.reserve(static_cast<std::size_t>(C));
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> pick(
        0, static_cast<int>(freecells.size()) - 1);

    for (int s = 0; s < samples; ++s) {
        const int src = freecells[pick(rng)];
        const int dst = freecells[pick(rng)];
        if (src == dst) continue;
        // BFS from src (stamp `s` avoids re-clearing the visited arrays).
        q.clear();
        q.push_back(src);
        gen[src] = s;
        par[src] = -1;
        bool found = false;
        for (std::size_t qi = 0; qi < q.size() && !found; ++qi) {
            const int c = q[qi];
            for (int d = 0; d < 4; ++d) {
                const int nc = g.forward_cell(c, d);
                if (nc < 0 || gen[nc] == s) continue;
                gen[nc] = s;
                par[nc] = c;
                dirto[nc] = d;
                if (nc == dst) { found = true; break; }
                q.push_back(nc);
            }
        }
        if (!found) continue;
        // Backtrack dst->src, crediting each traversed directed edge.
        for (int c = dst; par[c] >= 0; c = par[c])
            ++usage[static_cast<std::size_t>(par[c]) * 4 + dirto[c]];
    }

    // Build one-way lanes from the measured net flow: penalise the LESS-used
    // direction of each axis (0=E/2=W, 1=S/3=N). Untraversed cells stay uniform.
    MapWeights w;
    w.move_w.assign(static_cast<std::size_t>(C) * 4, 1);
    for (int c = 0; c < C; ++c) {
        if (!g.is_free(c)) continue;
        const long long e = usage[static_cast<std::size_t>(c) * 4 + 0];
        const long long we = usage[static_cast<std::size_t>(c) * 4 + 2];
        const long long so = usage[static_cast<std::size_t>(c) * 4 + 1];
        const long long no = usage[static_cast<std::size_t>(c) * 4 + 3];
        if (e > we) w.move_w[c * 4 + 2] = penalty;        // prefer E, penalise W
        else if (we > e) w.move_w[c * 4 + 0] = penalty;   // prefer W, penalise E
        if (so > no) w.move_w[c * 4 + 3] = penalty;       // prefer S, penalise N
        else if (no > so) w.move_w[c * 4 + 1] = penalty;  // prefer N, penalise S
    }
    return w;
}

}  // namespace Lacam
}  // namespace DPFork
