#include "combined_track_guidance.h"

#include "combined_track_profile.h"
#include "Profile.h"
#include "nlohmann/json.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <queue>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace CombinedTrackGuidance {
namespace {

struct RuntimeState
{
    bool initialized = false;
    bool from_asset = false;
    int rows = 0;
    int cols = 0;
    std::string map_name;
    std::vector<int> map_cells;
    std::vector<int> edge_offsets;
    std::vector<int> edge_to;
    std::vector<int> edge_penalty;
    std::vector<int> reverse_edge_offsets;
    std::vector<int> reverse_edge_from;
    std::vector<int> reverse_edge_penalty;
    std::vector<int> directional_penalty;
    std::unordered_map<std::uint64_t, int> pair_cost_cache;
    std::unordered_map<int, std::vector<int>> goal_distance_cache;
    std::string source;
};

RuntimeState runtime_state;
std::recursive_mutex runtime_mutex;

bool guidance_debug_markers_enabled()
{
    const char* value = std::getenv("LORR_DEBUG_DIAGNOSTICS");
    if (value != nullptr && value[0] != '\0')
        return std::string(value) != "0";
    value = std::getenv("LORR_CUDA_DEBUG_MARKERS");
    if (value == nullptr || value[0] == '\0')
        return false;
    return std::string(value) != "0";
}

void guidance_debug_marker(const char* stage)
{
    if (!guidance_debug_markers_enabled())
        return;
    std::cerr << "[LORR_GUIDANCE_MARK] " << stage << std::endl;
}

constexpr int kGuidanceInf = std::numeric_limits<int>::max() / 4;

std::uint64_t map_signature(const SharedEnvironment& env)
{
    std::uint64_t hash = 1469598103934665603ull;
    hash ^= static_cast<std::uint64_t>(env.rows + 17);
    hash *= 1099511628211ull;
    hash ^= static_cast<std::uint64_t>(env.cols + 29);
    hash *= 1099511628211ull;
    for (int cell : env.map)
    {
        hash ^= static_cast<std::uint64_t>(cell + 3);
        hash *= 1099511628211ull;
    }
    return hash;
}

bool same_map(const SharedEnvironment& env)
{
    return runtime_state.initialized &&
           runtime_state.rows == env.rows &&
           runtime_state.cols == env.cols &&
           runtime_state.map_name == env.map_name &&
           runtime_state.map_cells == env.map;
}

bool traversable(const SharedEnvironment& env, int cell)
{
    return cell >= 0 &&
           cell < static_cast<int>(env.map.size()) &&
           env.map[cell] == 0;
}

std::vector<int> neighbors(const SharedEnvironment& env, int cell)
{
    std::vector<int> out;
    if (!traversable(env, cell))
        return out;

    const int row = cell / env.cols;
    const int col = cell % env.cols;
    const int deltas[4] = {-env.cols, env.cols, -1, 1};
    for (int direction = 0; direction < 4; ++direction)
    {
        const int next = cell + deltas[direction];
        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= env.rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= env.cols)
            continue;
        if (!traversable(env, next))
            continue;
        out.push_back(next);
    }
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<int> compute_degrees(const SharedEnvironment& env)
{
    std::vector<int> degree(env.map.size(), 0);
    for (int cell = 0; cell < static_cast<int>(env.map.size()); ++cell)
    {
        if (!traversable(env, cell))
            continue;
        degree[cell] = static_cast<int>(neighbors(env, cell).size());
    }
    return degree;
}

int topology_penalty_for_edge(const std::vector<int>& degree, int from, int to)
{
    int penalty = 0;
    const int from_degree = degree[from];
    const int to_degree = degree[to];

    if (to_degree <= 1)
        penalty += 1;
    if (to_degree >= 3)
        penalty += 1;
    if (from_degree >= 3 && to_degree >= 3)
        penalty += 1;

    return penalty;
}

void reset_runtime()
{
    runtime_state = RuntimeState{};
}

void build_runtime_from_penalties(
    const SharedEnvironment& env,
    const std::unordered_map<std::uint64_t, int>& penalties,
    bool from_asset,
    std::string source)
{
    runtime_state = RuntimeState{};
    runtime_state.initialized = true;
    runtime_state.from_asset = from_asset;
    runtime_state.rows = env.rows;
    runtime_state.cols = env.cols;
    runtime_state.map_name = env.map_name;
    runtime_state.map_cells = env.map;
    runtime_state.source = std::move(source);
    runtime_state.edge_offsets.resize(env.map.size() + 1, 0);
    runtime_state.directional_penalty.assign(env.map.size() * 4, 0);

    int edge_count = 0;
    for (int cell = 0; cell < static_cast<int>(env.map.size()); ++cell)
    {
        runtime_state.edge_offsets[cell] = edge_count;
        if (!traversable(env, cell))
            continue;

        std::vector<int> next_cells = neighbors(env, cell);
        for (int next : next_cells)
        {
            runtime_state.edge_to.push_back(next);
            const std::uint64_t key =
                (static_cast<std::uint64_t>(cell) << 32) | static_cast<std::uint32_t>(next);
            auto it = penalties.find(key);
            const int penalty = it == penalties.end() ? 0 : std::max(0, it->second);
            runtime_state.edge_penalty.push_back(penalty);
            const int delta = next - cell;
            int direction = -1;
            if (delta == -env.cols)
                direction = 0;
            else if (delta == env.cols)
                direction = 1;
            else if (delta == -1)
                direction = 2;
            else if (delta == 1)
                direction = 3;
            if (direction >= 0)
            {
                runtime_state.directional_penalty[cell * 4 + direction] = penalty;
            }
            ++edge_count;
        }
    }
    runtime_state.edge_offsets[env.map.size()] = edge_count;
    runtime_state.reverse_edge_offsets.assign(env.map.size() + 1, 0);
    for (int from = 0; from < static_cast<int>(env.map.size()); ++from)
    {
        for (int edge_index = runtime_state.edge_offsets[from];
             edge_index < runtime_state.edge_offsets[from + 1];
             ++edge_index)
        {
            const int to = runtime_state.edge_to[edge_index];
            if (to >= 0 && to < static_cast<int>(env.map.size()))
                runtime_state.reverse_edge_offsets[to + 1] += 1;
        }
    }
    for (int cell = 1; cell <= static_cast<int>(env.map.size()); ++cell)
        runtime_state.reverse_edge_offsets[cell] +=
            runtime_state.reverse_edge_offsets[cell - 1];
    runtime_state.reverse_edge_from.assign(edge_count, -1);
    runtime_state.reverse_edge_penalty.assign(edge_count, 0);
    std::vector<int> reverse_cursor = runtime_state.reverse_edge_offsets;
    for (int from = 0; from < static_cast<int>(env.map.size()); ++from)
    {
        for (int edge_index = runtime_state.edge_offsets[from];
             edge_index < runtime_state.edge_offsets[from + 1];
             ++edge_index)
        {
            const int to = runtime_state.edge_to[edge_index];
            if (to < 0 || to >= static_cast<int>(env.map.size()))
                continue;
            const int reverse_index = reverse_cursor[to]++;
            runtime_state.reverse_edge_from[reverse_index] = from;
            runtime_state.reverse_edge_penalty[reverse_index] =
                runtime_state.edge_penalty[edge_index];
        }
    }
    runtime_state.pair_cost_cache.clear();
    runtime_state.goal_distance_cache.clear();
}

std::unordered_map<std::uint64_t, int> build_topology_penalties(const SharedEnvironment& env)
{
    std::unordered_map<std::uint64_t, int> penalties;
    const std::vector<int> degree = compute_degrees(env);

    for (int cell = 0; cell < static_cast<int>(env.map.size()); ++cell)
    {
        if (!traversable(env, cell))
            continue;

        for (int next : neighbors(env, cell))
        {
            const std::uint64_t key =
                (static_cast<std::uint64_t>(cell) << 32) | static_cast<std::uint32_t>(next);
            penalties.emplace(key, topology_penalty_for_edge(degree, cell, next));
        }
    }
    return penalties;
}

std::filesystem::path find_asset_path(const std::string& map_name)
{
    namespace fs = std::filesystem;

    const fs::path base = fs::path("assets") / "guidance";
    if (!fs::exists(base))
        return {};

    const fs::path map_filename(map_name);
    const std::string exact_name = map_filename.filename().string() + ".json";
    const std::string stem_name = map_filename.stem().string() + ".json";

    for (const auto& entry : fs::recursive_directory_iterator(base))
    {
        if (!entry.is_regular_file())
            continue;
        const std::string candidate = entry.path().filename().string();
        if (candidate == exact_name || candidate == stem_name)
            return entry.path();
    }
    return {};
}

std::unordered_map<std::uint64_t, int> load_asset_penalties(
    const SharedEnvironment& env,
    const std::filesystem::path& path)
{
    std::ifstream in(path);
    if (!in)
        throw std::runtime_error("failed to open guidance asset: " + path.string());

    nlohmann::json data;
    in >> data;

    const int rows = data.value("rows", -1);
    const int cols = data.value("cols", -1);
    if (rows != env.rows || cols != env.cols)
    {
        throw std::runtime_error(
            "guidance asset dimensions do not match current map: " + path.string());
    }

    std::unordered_map<std::uint64_t, int> penalties;
    for (const auto& edge : data.at("edges"))
    {
        const int from = edge.at("from").get<int>();
        const int to = edge.at("to").get<int>();
        const int penalty = edge.at("penalty").get<int>();
        if (!traversable(env, from) || !traversable(env, to))
            continue;

        const std::uint64_t key =
            (static_cast<std::uint64_t>(from) << 32) | static_cast<std::uint32_t>(to);
        penalties[key] = std::max(0, penalty);
    }
    return penalties;
}

int dijkstra_shortest_path_cost(int start, int goal)
{
    if (start == goal)
        return 0;
    if (!available())
        return kGuidanceInf;
    if (start < 0 || goal < 0 || start >= static_cast<int>(runtime_state.map_cells.size()) ||
        goal >= static_cast<int>(runtime_state.map_cells.size()) ||
        runtime_state.map_cells[start] != 0 || runtime_state.map_cells[goal] != 0)
    {
        return kGuidanceInf;
    }

    const std::uint64_t key =
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(start)) << 32) |
        static_cast<std::uint32_t>(goal);
    auto cached = runtime_state.pair_cost_cache.find(key);
    if (cached != runtime_state.pair_cost_cache.end())
        return cached->second;

    std::vector<int> dist(runtime_state.map_cells.size(), kGuidanceInf);
    using QueueItem = std::pair<int, int>;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> pq;
    dist[start] = 0;
    pq.emplace(0, start);

    while (!pq.empty())
    {
        const auto [cost, cell] = pq.top();
        pq.pop();
        if (cost != dist[cell])
            continue;
        if (cell == goal)
            break;

        const int begin = runtime_state.edge_offsets[cell];
        const int end = runtime_state.edge_offsets[cell + 1];
        for (int edge_index = begin; edge_index < end; ++edge_index)
        {
            const int next = runtime_state.edge_to[edge_index];
            const int next_cost = cost + 1 + runtime_state.edge_penalty[edge_index];
            if (next_cost < dist[next])
            {
                dist[next] = next_cost;
                pq.emplace(next_cost, next);
            }
        }
    }

    runtime_state.pair_cost_cache.emplace(key, dist[goal]);
    return dist[goal];
}

int goal_distance_cache_limit()
{
    const CombinedTrackProfile::SceneProfile profile =
        CombinedTrackProfile::classify_map_name(runtime_state.map_name);
    const bool iron_harvest_profile =
        profile == CombinedTrackProfile::SceneProfile::IronHarvest;
    const bool warehouse_profile =
        profile == CombinedTrackProfile::SceneProfile::Warehouse;

    const int default_value =
        (iron_harvest_profile || !warehouse_profile) ? 16 : 4;
    int value = default_value;
    if (const char* raw = std::getenv("LORR_GUIDANCE_GOAL_DISTANCE_CACHE_LIMIT"))
    {
        try
        {
            value = std::stoi(raw);
        }
        catch (...)
        {
            value = default_value;
        }
    }
    return std::max(0, std::min(64, value));
}

const std::vector<int>& cached_goal_distances_for(int goal)
{
    const auto cached = runtime_state.goal_distance_cache.find(goal);
    if (cached != runtime_state.goal_distance_cache.end())
        return cached->second;

    const int cache_limit = goal_distance_cache_limit();
    if (cache_limit <= 0)
    {
        static const std::vector<int> empty;
        return empty;
    }
    if (static_cast<int>(runtime_state.goal_distance_cache.size()) >= cache_limit)
        runtime_state.goal_distance_cache.clear();

    std::vector<int> dist(runtime_state.map_cells.size(), kGuidanceInf);
    using QueueItem = std::pair<int, int>;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> pq;
    dist[goal] = 0;
    pq.emplace(0, goal);

    while (!pq.empty())
    {
        const auto [cost, cell] = pq.top();
        pq.pop();
        if (cost != dist[cell])
            continue;

        const int begin = runtime_state.reverse_edge_offsets[cell];
        const int end = runtime_state.reverse_edge_offsets[cell + 1];
        for (int edge_index = begin; edge_index < end; ++edge_index)
        {
            const int prev = runtime_state.reverse_edge_from[edge_index];
            const int next_cost =
                cost + 1 + runtime_state.reverse_edge_penalty[edge_index];
            if (prev >= 0 && next_cost < dist[prev])
            {
                dist[prev] = next_cost;
                pq.emplace(next_cost, prev);
            }
        }
    }

    auto [it, _] =
        runtime_state.goal_distance_cache.emplace(goal, std::move(dist));
    return it->second;
}

} // namespace

void initialize(const SharedEnvironment& env)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.guidance.initialize");
    guidance_debug_marker("initialize.begin");
    if (same_map(env))
    {
        guidance_debug_marker("initialize.same_map");
        return;
    }

    const std::filesystem::path asset_path = find_asset_path(env.map_name);
    guidance_debug_marker("initialize.after_find_asset");
    if (!asset_path.empty())
    {
        guidance_debug_marker("initialize.before_asset_load");
        build_runtime_from_penalties(
            env,
            load_asset_penalties(env, asset_path),
            true,
            asset_path.string());
        guidance_debug_marker("initialize.after_asset_load");
        return;
    }

    guidance_debug_marker("initialize.before_topology_build");
    build_runtime_from_penalties(
        env,
        build_topology_penalties(env),
        false,
        "topology-only");
    guidance_debug_marker("initialize.after_topology_build");
}

void reset_for_testing()
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    reset_runtime();
}

bool available()
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    return runtime_state.initialized;
}

bool loaded_from_asset()
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    return runtime_state.initialized && runtime_state.from_asset;
}

std::string source_description()
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    return runtime_state.source;
}

int transition_penalty(int from, int to)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    if (!available() || from < 0 || from + 1 >= static_cast<int>(runtime_state.edge_offsets.size()))
        return 0;

    for (int edge_index = runtime_state.edge_offsets[from];
         edge_index < runtime_state.edge_offsets[from + 1];
         ++edge_index)
    {
        if (runtime_state.edge_to[edge_index] == to)
            return runtime_state.edge_penalty[edge_index];
    }
    return 0;
}

int shortest_path_cost(const SharedEnvironment& env, int start, int goal)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    if (!same_map(env))
        initialize(env);
    return dijkstra_shortest_path_cost(start, goal);
}

int cached_goal_distance(const SharedEnvironment& env, int start, int goal)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    if (!same_map(env))
        initialize(env);
    if (!available())
        return kGuidanceInf;
    if (start == goal)
        return 0;
    if (start < 0 || goal < 0 ||
        start >= static_cast<int>(runtime_state.map_cells.size()) ||
        goal >= static_cast<int>(runtime_state.map_cells.size()) ||
        runtime_state.map_cells[start] != 0 ||
        runtime_state.map_cells[goal] != 0)
    {
        return kGuidanceInf;
    }

    const std::vector<int>& distances = cached_goal_distances_for(goal);
    if (distances.empty() ||
        start >= static_cast<int>(distances.size()))
    {
        return dijkstra_shortest_path_cost(start, goal);
    }
    return distances[start];
}

int sequence_cost(const SharedEnvironment& env, const std::vector<int>& locations)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    if (locations.empty())
        return 0;

    if (!same_map(env))
        initialize(env);

    int total = 0;
    for (std::size_t i = 0; i + 1 < locations.size(); ++i)
    {
        const int segment = dijkstra_shortest_path_cost(locations[i], locations[i + 1]);
        if (segment >= kGuidanceInf)
            return kGuidanceInf;
        total += segment;
    }
    return total;
}

std::vector<EdgePenalty> export_edge_penalties()
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    std::vector<EdgePenalty> edges;
    if (!available())
        return edges;

    edges.reserve(runtime_state.edge_to.size());
    for (int cell = 0; cell < runtime_state.rows * runtime_state.cols; ++cell)
    {
        const int begin = runtime_state.edge_offsets[cell];
        const int end = runtime_state.edge_offsets[cell + 1];
        for (int edge_index = begin; edge_index < end; ++edge_index)
        {
            EdgePenalty edge;
            edge.from = cell;
            edge.to = runtime_state.edge_to[edge_index];
            edge.penalty = runtime_state.edge_penalty[edge_index];
            edges.push_back(edge);
        }
    }
    return edges;
}

std::vector<int> export_directional_penalties()
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    return runtime_state.directional_penalty;
}

} // namespace CombinedTrackGuidance
