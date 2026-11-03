#pragma once

#include "../EPIBT/EPIBTPlanner.h"

namespace optsvr {

// Random-domain ablation planner: rebuild every guide path on each planning
// call, inserting paths in ascending distance-to-next-errand order.
class RandomShortFirstEPIBTPlanner {
public:
    RandomShortFirstEPIBTPlanner();

    void initialize(int preprocess_time_limit, SharedEnvironment* env);
    void plan(int time_limit, std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env, int num_steps);

private:
    EPIBTPlanner epibt_;
};

} // namespace optsvr
