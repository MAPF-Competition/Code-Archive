#pragma once

#include "flow.h"
#include "search.h"

#include <unordered_set>
#include <vector>

namespace HighwayPlanner
{

DefaultPlanner::s_node astar(SharedEnvironment* env,
                             std::vector<DefaultPlanner::Int4>& flow,
                             DefaultPlanner::HeuristicTable& ht,
                             DefaultPlanner::Traj& traj,
                             const std::vector<std::vector<int>>& extra_weights,
                             DefaultPlanner::MemoryPool& mem,
                             int start,
                             int goal,
                             DefaultPlanner::Neighbors* ns,
                             const TimePoint* deadline = nullptr);

bool update_traj(DefaultPlanner::TrajLNS& lns,
                 const std::vector<std::vector<int>>& extra_weights,
                 int i,
                 const TimePoint* deadline = nullptr);

void frank_wolfe(DefaultPlanner::TrajLNS& lns,
                 const std::vector<std::vector<int>>& extra_weights,
                 std::unordered_set<int>& updated,
                 TimePoint timelimit);

}
