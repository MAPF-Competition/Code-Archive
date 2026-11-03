#pragma once
// ============================================================================
// src/dp_fork/map_weights.h -- STATIC per-(cell,direction) congestion weights,
// the winners' (RAPID/SYSU/NMS) anti-gridlock mechanism. Unlike runtime
// frank_wolfe (dynamic, eats the episode budget) this is a fixed cost-of-moving
// field, baked once into the weighted cost-to-go (weighted_dist.h) so the LNS
// objective and PIBT init route AROUND congested / counter-flow edges. A move
// FW from `cell` in heading `ori` costs move_w[cell*4+ori] (>= 1); a rotation /
// wait costs wait_w. Uniform (all 1) reproduces raw shortest-path routing.
//
// The warehouse highway (make_highway_weights) mirrors NMS GraphGuidance::
// set_warehouse: alternate the preferred horizontal lane by row and the
// preferred vertical lane by column, penalising the counter-direction so the
// fleet self-organises one-way aisles -- breaking the head-on congestion that
// makes raw routing gridlock at 2500 agents. Header-only, std-only.
// ============================================================================

#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "lacam_grid.h"

namespace DPFork {
namespace Lacam {

struct MapWeights {
    std::vector<int> move_w;  // [cell*4 + ori] = cost of a FW from cell heading ori
    int wait_w = 1;           // cost of a rotation / wait (unit time, no traversal)

    bool active() const { return !move_w.empty(); }
    int move(int cell, int ori) const {
        return move_w.empty() ? 1 : move_w[cell * 4 + (ori & 3)];
    }

    void save(const std::string& path, const Grid& grid) const {
        const std::size_t expected = static_cast<std::size_t>(grid.cells()) * 4;
        if (move_w.size() != expected) {
            throw std::runtime_error("MapWeights::save: move_w size does not match grid");
        }
        std::ofstream out(path);
        if (!out) throw std::runtime_error("MapWeights::save: cannot open " + path);
        out << "LORR_MAP_WEIGHTS_V1\n";
        out << grid.rows << " " << grid.cols << " " << grid.cells() << " "
            << wait_w << "\n";
        for (int cell = 0; cell < grid.cells(); ++cell) {
            out << move_w[static_cast<std::size_t>(cell) * 4 + 0] << " "
                << move_w[static_cast<std::size_t>(cell) * 4 + 1] << " "
                << move_w[static_cast<std::size_t>(cell) * 4 + 2] << " "
                << move_w[static_cast<std::size_t>(cell) * 4 + 3] << "\n";
        }
        if (!out) throw std::runtime_error("MapWeights::save: write failed " + path);
    }

    static MapWeights load(const std::string& path, const Grid& grid) {
        std::ifstream in(path);
        if (!in) throw std::runtime_error("MapWeights::load: cannot open " + path);
        std::string magic;
        in >> magic;
        if (magic != "LORR_MAP_WEIGHTS_V1") {
            throw std::runtime_error("MapWeights::load: bad magic in " + path);
        }
        int rows = 0, cols = 0, cells = 0, wait = 1;
        in >> rows >> cols >> cells >> wait;
        if (!in || rows != grid.rows || cols != grid.cols || cells != grid.cells()) {
            throw std::runtime_error("MapWeights::load: grid shape mismatch for " + path);
        }
        if (wait < 1) throw std::runtime_error("MapWeights::load: wait_w must be >= 1");
        MapWeights w;
        w.wait_w = wait;
        w.move_w.assign(static_cast<std::size_t>(cells) * 4, 1);
        for (int cell = 0; cell < cells; ++cell) {
            for (int dir = 0; dir < 4; ++dir) {
                int v = 0;
                in >> v;
                if (!in || v < 1) {
                    throw std::runtime_error(
                        "MapWeights::load: invalid move weight in " + path);
                }
                w.move_w[static_cast<std::size_t>(cell) * 4 + dir] = v;
            }
        }
        return w;
    }
};

// All-one weights: weighting disabled, identical to raw unit-cost routing.
inline MapWeights make_uniform_weights(const Grid& g) {
    MapWeights w;
    w.move_w.assign(static_cast<std::size_t>(g.cells()) * 4, 1);
    return w;
}

// Directional-highway weights for warehouse-like maps. Each cell gets a preferred
// horizontal direction (East on even rows, West on odd) and a preferred vertical
// direction (South on even cols, North on odd); the COUNTER-direction of each
// axis is charged `penalty` (>1) so a shortest-weighted path prefers to stay in
// lane. This converts the open floor into soft one-way aisles -- the static
// guidance the top teams hand-design (NMS PENALTY=200/OK=20 ~ 10x; we default 5x).
inline MapWeights make_highway_weights(const Grid& g, int penalty = 5) {
    MapWeights w;
    w.move_w.assign(static_cast<std::size_t>(g.cells()) * 4, 1);
    if (penalty < 1) penalty = 1;
    for (int loc = 0; loc < g.cells(); ++loc) {
        if (!g.is_free(loc)) continue;
        const int r = loc / g.cols, c = loc % g.cols;
        const int pref_h = (r & 1) ? 2 : 0;  // 0=E, 2=W
        const int pref_v = (c & 1) ? 3 : 1;  // 1=S, 3=N
        w.move_w[loc * 4 + (pref_h ^ 2)] = penalty;  // counter-horizontal
        w.move_w[loc * 4 + (pref_v ^ 2)] = penalty;  // counter-vertical
    }
    return w;
}

// Convert an already-built lane field into the MapWeights format consumed by the
// winner LNS. Duck-typed on `field.weight(cell, dir)` so map_weights.h stays
// independent of lane_field.h.
template <class LaneLike>
inline MapWeights make_lane_field_weights(const Grid& g, const LaneLike& field) {
    MapWeights w;
    w.move_w.assign(static_cast<std::size_t>(g.cells()) * 4, 1);
    for (int loc = 0; loc < g.cells(); ++loc) {
        if (!g.is_free(loc)) continue;
        for (int dir = 0; dir < 4; ++dir) {
            int cost = field.weight(loc, dir);
            if (cost < 1) cost = 1;
            w.move_w[static_cast<std::size_t>(loc) * 4 + dir] = cost;
        }
    }
    return w;
}

}  // namespace Lacam
}  // namespace DPFork
