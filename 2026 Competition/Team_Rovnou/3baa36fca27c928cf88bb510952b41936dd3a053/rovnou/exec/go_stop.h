#pragma once
#include <algorithm>
#include <string>
#include <vector>

#include "../core/types.h"

namespace rovnou {

enum class StopReason : std::int8_t {
    kGo,
    kDelay,
    kSafety,
    kOrder,
    kQueueEmpty,
};

struct GoStopMask {
    std::vector<bool> go;
    std::vector<StopReason> reason;
};

struct GoStopArbiter {
    static GoStopMask arbitrate(const std::vector<Cell>& current,
                                const std::vector<Cell>& next,
                                const std::vector<std::int16_t>& delay_left) {
        GoStopMask mask;
        mask.go.assign(current.size(), true);
        mask.reason.assign(current.size(), StopReason::kGo);
        for (size_t i = 0; i < current.size(); ++i) {
            if (i < delay_left.size() && delay_left[i] > 0) {
                mask.go[i] = false;
                mask.reason[i] = StopReason::kDelay;
            } else if (i >= next.size() || next[i] == kNoCell) {
                mask.go[i] = false;
                mask.reason[i] = StopReason::kQueueEmpty;
            }
        }
        stop_static_occupancy_conflicts(current, next, mask);
        stop_same_target_conflicts(next, mask);
        stop_swap_conflicts(current, next, mask);
        return mask;
    }

  private:
    static void stop_static_occupancy_conflicts(const std::vector<Cell>& current,
                                                const std::vector<Cell>& next,
                                                GoStopMask& mask) {
        for (size_t i = 0; i < current.size(); ++i) {
            if (!mask.go[i] || i >= next.size() || next[i] == current[i]) {
                continue;
            }
            for (size_t j = 0; j < current.size(); ++j) {
                if (i == j) continue;
                const bool occupant_leaves =
                    j < next.size() && mask.go[j] && next[j] != current[j];
                if (next[i] == current[j] && !occupant_leaves) {
                    mask.go[i] = false;
                    mask.reason[i] = StopReason::kSafety;
                    break;
                }
            }
        }
    }

    static void stop_same_target_conflicts(const std::vector<Cell>& next,
                                           GoStopMask& mask) {
        for (size_t i = 0; i < next.size(); ++i) {
            if (!mask.go[i]) continue;
            for (size_t j = i + 1; j < next.size(); ++j) {
                if (!mask.go[j] || next[i] != next[j]) continue;
                const size_t loser = std::max(i, j);
                mask.go[loser] = false;
                mask.reason[loser] = StopReason::kOrder;
            }
        }
    }

    static void stop_swap_conflicts(const std::vector<Cell>& current,
                                    const std::vector<Cell>& next,
                                    GoStopMask& mask) {
        for (size_t i = 0; i < current.size(); ++i) {
            if (!mask.go[i] || i >= next.size()) continue;
            for (size_t j = i + 1; j < current.size(); ++j) {
                if (!mask.go[j] || j >= next.size()) continue;
                const bool swap = next[i] == current[j] &&
                                  next[j] == current[i] &&
                                  current[i] != current[j];
                if (!swap) continue;
                mask.go[j] = false;
                mask.reason[j] = StopReason::kSafety;
            }
        }
    }
};

}  // namespace rovnou
