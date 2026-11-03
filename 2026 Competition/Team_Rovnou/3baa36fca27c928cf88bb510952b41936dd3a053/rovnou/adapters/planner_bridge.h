#pragma once

#include "rovnou_entry.h"

namespace rovnou {

class PlannerBridge {
  public:
    static RovnouPlanOutput plan_shadow(const EpisodeConfig& config,
                                        const StaticData& data,
                                        const FleetState& fleet) {
        return RovnouRuntime(config).shadow_plan_with_static(data, fleet);
    }
};

}  // namespace rovnou
