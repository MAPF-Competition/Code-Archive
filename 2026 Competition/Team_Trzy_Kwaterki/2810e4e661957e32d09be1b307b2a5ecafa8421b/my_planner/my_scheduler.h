#ifndef MY_SCHEDULER_H
#define MY_SCHEDULER_H

#include "SharedEnv.h"
#include "heuristics.h"
#include <vector>
#include <unordered_set>

namespace MyScheduler {

void initialize(int preprocess_time_limit, SharedEnvironment* env);
void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env);

}

#endif
