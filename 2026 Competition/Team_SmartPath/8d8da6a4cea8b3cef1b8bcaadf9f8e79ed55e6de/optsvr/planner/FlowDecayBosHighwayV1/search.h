
#ifndef OPTPLAN_BOS_HIGHWAY_V1_search_hpp
#define OPTPLAN_BOS_HIGHWAY_V1_search_hpp

#include "Types.h"
#include "utils.h"
#include "Memory.h"
#include "heap.h"
#include "search_node.h"
#include "heuristics.h"

#include <array>

namespace OptPlanBosHighwayV1{
//a astar minimized the opposide traffic flow with existing traffic flow

s_node astar(SharedEnvironment* env, const std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns, const TimePoint* deadline = nullptr,
    const std::vector<std::vector<int>>* extra_weights = nullptr,
    int start_orientation = -1,
    const std::vector<std::array<unsigned char, 4>>* forbidden_dirs = nullptr);
}

#endif
