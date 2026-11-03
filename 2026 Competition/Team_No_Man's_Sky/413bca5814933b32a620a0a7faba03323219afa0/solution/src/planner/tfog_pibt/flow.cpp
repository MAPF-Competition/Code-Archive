#include <planner/tfog_pibt/flow.hpp>

#include <planner/tfog_pibt/grid.hpp>
#include <planner/tfog_pibt/search.hpp>

#include <algorithm>


namespace straple {

namespace tfog_pibt {

void remove_flow_for_path(std::vector<EdgeFlow> &flow, const Path &path, int cols) {
    if (path.size() <= 1) {
        return;
    }
    for (size_t idx = 1; idx < path.size(); idx++) {
        const int prev = path[idx - 1];
        const int curr = path[idx];
        const int direction = direction_of(prev, curr, cols);
        if (direction < 0) {
            continue;
        }
        flow[static_cast<size_t>(prev)].counts[direction] -= 1;
    }
}

void add_flow_for_path(std::vector<EdgeFlow> &flow, const Path &path, int cols) {
    if (path.size() <= 1) {
        return;
    }
    for (size_t idx = 1; idx < path.size(); idx++) {
        const int prev = path[idx - 1];
        const int curr = path[idx];
        const int direction = direction_of(prev, curr, cols);
        if (direction < 0) {
            continue;
        }
        flow[static_cast<size_t>(prev)].counts[direction] += 1;
    }
}

bool replan_one_agent(const Environment *env, const AdjacencyList &adjacency,
                      std::vector<EdgeFlow> &flow, NodePool &pool,
                      int start, int goal, Path &path, PathDistanceTable &path_dist) {
    Path next_path;
    if (!find_traffic_aware_path(env, adjacency, flow, pool, start, goal, next_path)) {
        return false;
    }
    path = std::move(next_path);
    add_flow_for_path(flow, path, env->cols);
    path_dist.rebuild_from_path(env, path);
    return true;
}

namespace {

void update_deviations(const Environment *env, const AdjacencyList &adjacency,
                       std::vector<DeviationMetric> &metrics,
                       std::vector<PathDistanceTable> &path_dists,
                       const std::vector<Path> &trajectories,
                       std::mt19937 &rng) {
    for (int agent = 0; agent < env->num_of_agents; agent++) {
        DeviationMetric &metric = metrics[static_cast<size_t>(agent)];
        metric.agent_id = agent;
        metric.random_key = rng();
        metric.deviation = 0;
        if (trajectories[static_cast<size_t>(agent)].empty()) {
            continue;
        }
        if (path_dists[static_cast<size_t>(agent)].empty()) {
            continue;
        }
        const int location = env->curr_states[static_cast<size_t>(agent)].location;
        const std::pair<int, int> parts = path_dists[static_cast<size_t>(agent)].probe(adjacency, location);
        metric.deviation = parts.first;
    }
}

}// namespace

void run_frank_wolfe(const Environment *env, const AdjacencyList &adjacency,
                     std::vector<EdgeFlow> &flow,
                     std::vector<Path> &trajectories,
                     std::vector<PathDistanceTable> &path_dists,
                     std::vector<DeviationMetric> &metrics,
                     std::vector<int> &tasks,
                     NodePool &pool,
                     std::mt19937 &rng,
                     TimePoint deadline) {
    update_deviations(env, adjacency, metrics, path_dists, trajectories, rng);

    std::vector<DeviationMetric> order = metrics;
    std::sort(order.begin(), order.end(),
              [](const DeviationMetric &lhs, const DeviationMetric &rhs) {
                  if (lhs.deviation != rhs.deviation) {
                      return lhs.deviation > rhs.deviation;
                  }
                  if (lhs.last_replan_t != rhs.last_replan_t) {
                      return lhs.last_replan_t < rhs.last_replan_t;
                  }
                  return lhs.random_key > rhs.random_key;
              });

    if (order.empty()) {
        return;
    }
    int iterations = 0;
    const int total = static_cast<int>(order.size());
    while (std::chrono::steady_clock::now() < deadline) {
        const int agent = order[static_cast<size_t>(iterations % total)].agent_id;
        iterations += 1;
        Path &path = trajectories[static_cast<size_t>(agent)];
        if (path.empty()) {
            continue;
        }
        const int start = env->curr_states[static_cast<size_t>(agent)].location;
        const int goal = tasks[static_cast<size_t>(agent)];
        Path snapshot = path;
        remove_flow_for_path(flow, path, env->cols);
        if (!replan_one_agent(env, adjacency, flow, pool, start, goal, path,
                              path_dists[static_cast<size_t>(agent)])) {
            path = snapshot;
            add_flow_for_path(flow, path, env->cols);
            break;
        }
        metrics[static_cast<size_t>(agent)].last_replan_t = env->curr_timestep;
    }
}

}// namespace tfog_pibt

}// namespace straple
