#pragma once
#include <vector>

#include "../exec/go_stop.h"
#include "../core/fleet_state.h"

namespace rovnou {

class ExecutorBridge {
  public:
    static GoStopMask arbitrate(const FleetState& fleet,
                                const std::vector<Cell>& next_cells) {
        return GoStopArbiter::arbitrate(fleet.loc, next_cells,
                                        fleet.delay_ticks_left);
    }
};

}  // namespace rovnou
