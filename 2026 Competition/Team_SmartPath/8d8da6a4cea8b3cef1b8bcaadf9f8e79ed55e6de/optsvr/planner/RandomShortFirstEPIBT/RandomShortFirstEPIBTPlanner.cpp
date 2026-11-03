#include "RandomShortFirstEPIBTPlanner.h"

#include <iostream>

namespace optsvr {

RandomShortFirstEPIBTPlanner::RandomShortFirstEPIBTPlanner()
    : epibt_(false, EPIBTPlanner::GuidePathPolicy::ResetAllShortestFirst) {}

void RandomShortFirstEPIBTPlanner::initialize(int preprocess_time_limit,
                                               SharedEnvironment* env) {
    std::cerr << "[RandomShortFirstEPIBT] initialized\n";
    epibt_.initialize(preprocess_time_limit, env);
}

void RandomShortFirstEPIBTPlanner::plan(int time_limit,
                                        std::vector<std::vector<Action>>& actions,
                                        SharedEnvironment* env, int num_steps) {
    epibt_.plan(time_limit, actions, env, num_steps);
}

} // namespace optsvr
