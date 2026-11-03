#pragma once

#include "../EPIBT/EPIBTPlanner.h"

namespace optsvr {

// Random-domain submit line: EPIBT with FlowDecay guide-flow vertex congestion.
// Tuned weights are supplied by MapTuner/RuntimeConfig so FlowDecay mode 1
// remains a clean baseline.
class RandomFlowEPIBTPlanner {
public:
    explicit RandomFlowEPIBTPlanner(double turn_cost_mult_override = -1.0)
        : turn_cost_mult_override_(turn_cost_mult_override) {}

    void initialize(int preprocess_time_limit, SharedEnvironment* env);
    void plan(int time_limit, std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env, int num_steps);

private:
    EPIBTPlanner epibt_;
    double turn_cost_mult_override_ = -1.0;
};

} // namespace optsvr
