#pragma once
#include <vector>

#include "../mid/demand_shaper.h"
#include "../static/static_data.h"

namespace rovnou {

class SchedulerBridge {
  public:
    static DemandShape shape_tasks(const StaticData& data,
                                   const std::vector<TaskChain>& tasks,
                                   size_t max_tasks) {
        return DemandShaper::shape(data.regions(), tasks, max_tasks);
    }
};

}  // namespace rovnou
