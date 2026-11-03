#pragma once
#include <vector>

#include "types.h"

namespace rovnou {

struct PredictedState {
    Cell loc = kNoCell;
    Orientation orientation = Orientation::kEast;
    ActionKind action = ActionKind::kWait;
};

inline PredictedState predict_after(const PredictedState& current,
                                    const std::vector<Cell>& staged,
                                    Tick horizon) {
    PredictedState next = current;
    const Tick steps = std::max<Tick>(0, horizon);
    for (Tick i = 0; i < steps && i < static_cast<Tick>(staged.size()); ++i) {
        next.loc = staged[static_cast<size_t>(i)];
        next.action = next.loc == current.loc ? ActionKind::kWait
                                              : ActionKind::kForward;
    }
    return next;
}

}  // namespace rovnou
