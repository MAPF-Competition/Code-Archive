#include <Objects/Environment/environment.hpp>

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace {
struct EnvironmentCache {
    bool initialized = false;
    int rows = -1;
    int cols = -1;
    int num_agents = -1;
    std::string map_name;
    std::size_t map_hash = 0;
    int prev_timestep_updated = -1;
};

EnvironmentCache &cache() {
    static EnvironmentCache value;
    return value;
}

std::size_t hash_map(const std::vector<int> &map) {
    std::size_t seed = map.size();
    for (int cell : map) {
        seed ^= static_cast<std::size_t>(cell + 0x9e3779b9U) + (seed << 6U) + (seed >> 2U);
    }
    return seed;
}

bool needs_rebuild(const SharedEnvironment &env) {
    auto &state = cache();
    if (!state.initialized) {
        return true;
    }
    return state.rows != env.rows ||
           state.cols != env.cols ||
           state.num_agents != env.num_of_agents ||
           state.map_name != env.map_name ||
           state.map_hash != hash_map(env.map);
}

void refresh_signature(const SharedEnvironment &env) {
    auto &state = cache();
    state.initialized = true;
    state.rows = env.rows;
    state.cols = env.cols;
    state.num_agents = env.num_of_agents;
    state.map_name = env.map_name;
    state.map_hash = hash_map(env.map);
    state.prev_timestep_updated = -1;
}
}

void init_environment(SharedEnvironment &env) {
    if (!needs_rebuild(env)) {
        return;
    }

    refresh_signature(env);

    get_map() = Map(env);
    get_gg() = GraphGuidance(env);
    get_graph() = Graph(get_map(), get_gg());
    get_hm() = HeuristicMatrix(get_graph());
    init_operations();
    get_omap() = OperationsMap(get_graph(), get_operations());
    get_robots_handler() = RobotsHandler(env.num_of_agents);
}

void update_environment(SharedEnvironment &env) {
    if (needs_rebuild(env)) {
        init_environment(env);
    }

    auto &state = cache();
    if (state.prev_timestep_updated == -1 || get_robots_handler().size() != static_cast<uint32_t>(env.num_of_agents)) {
        get_robots_handler() = RobotsHandler(env.num_of_agents);
    }

    get_robots_handler().update(env);

    if (state.prev_timestep_updated == env.curr_timestep) {
        return;
    }
    state.prev_timestep_updated = env.curr_timestep;
}
