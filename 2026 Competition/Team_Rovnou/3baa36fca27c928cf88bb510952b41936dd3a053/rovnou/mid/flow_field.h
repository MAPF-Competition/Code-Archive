#pragma once
// Per-directed-edge intended-flow field (input to congestion pricing). Kept in
// its own header so the goal heuristic can depend on it without a cycle through
// flow_pricing.h (which depends on the heuristic to BUILD the field).
#include <cstdint>
#include <vector>

#include "../core/types.h"

namespace rovnou {

struct FlowField {
    std::vector<std::uint16_t> out;  // out[cell*4 + dir] = agents at cell heading dir
    bool empty() const { return out.empty(); }

    // Counter-flow into the edge (.. -> to) with direction `d`: agents sitting
    // at `to` and heading the OPPOSITE way (back toward the mover / head-on).
    int counter(Cell to, int d) const {
        if (out.empty() || to < 0) return 0;
        const std::size_t idx = (static_cast<std::size_t>(to) << 2) |
                                static_cast<std::size_t>((d + 2) & 3);
        return idx < out.size() ? out[idx] : 0;
    }
};

}  // namespace rovnou
