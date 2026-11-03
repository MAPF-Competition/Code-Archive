#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

namespace DPFork::Op5 {

using CellDistance = std::function<int(int from, int to)>;

// Sum the still-unexecuted errand chain, matching NMS RobotHandler::update.
// Invalid or unreachable legs saturate instead of overflowing the power rank.
inline std::int64_t remaining_task_distance(
        int current_cell, const std::vector<int>& locations, int next_index,
        const CellDistance& distance) {
    if (next_index < 0 || next_index >= static_cast<int>(locations.size())) {
        return 0;
    }
    constexpr std::int64_t kSaturatedDistance =
        std::numeric_limits<std::int64_t>::max() / 8;
    std::int64_t total = 0;
    int from = current_cell;
    for (int index = next_index; index < static_cast<int>(locations.size());
         ++index) {
        const int to = locations[static_cast<std::size_t>(index)];
        const int leg = distance(from, to);
        if (leg < 0 || total > kSaturatedDistance - leg) {
            return kSaturatedDistance;
        }
        total += leg;
        from = to;
    }
    return total;
}

}  // namespace DPFork::Op5
