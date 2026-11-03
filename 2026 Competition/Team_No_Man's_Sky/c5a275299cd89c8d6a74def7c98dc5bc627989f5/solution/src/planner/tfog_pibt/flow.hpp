#pragma once

#include <environment/environment.hpp>
#include <planner/tfog_pibt/node_pool.hpp>
#include <planner/tfog_pibt/path_distance.hpp>
#include <planner/tfog_pibt/types.hpp>
#include <utils/time.hpp>

#include <random>


namespace straple {

namespace tfog_pibt {

void remove_flow_for_path(std::vector<EdgeFlow> &flow, const Path &path, int cols);

void add_flow_for_path(std::vector<EdgeFlow> &flow, const Path &path, int cols);

bool replan_one_agent(const Environment *env, const AdjacencyList &adjacency,
                      std::vector<EdgeFlow> &flow, NodePool &pool,
                      int start, int goal, Path &path, PathDistanceTable &path_dist);

void run_frank_wolfe(const Environment *env, const AdjacencyList &adjacency,
                     std::vector<EdgeFlow> &flow,
                     std::vector<Path> &trajectories,
                     std::vector<PathDistanceTable> &path_dists,
                     std::vector<DeviationMetric> &metrics,
                     std::vector<int> &tasks,
                     NodePool &pool,
                     std::mt19937 &rng,
                     TimePoint deadline);

}// namespace tfog_pibt

}// namespace straple
