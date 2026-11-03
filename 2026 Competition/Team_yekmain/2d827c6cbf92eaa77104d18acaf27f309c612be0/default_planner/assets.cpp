#include "assets.h"

#include "runtime.h"
#include "utils.h"
#include "nlohmann/json.hpp"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <unordered_map>
#include <vector>

using json = nlohmann::json;

namespace DefaultPlanner
{
namespace
{

struct AssetStore
{
    bool initialized = false;
    bool loaded = false;
    std::string directory;
    std::string map_hash;
    int node_count = 0;
    std::vector<std::uint16_t> cell_penalty;
    std::vector<std::uint16_t> directional_bias;
    std::vector<int> hot_endpoints;
    std::unordered_map<int, int> hot_endpoint_index;
    std::vector<std::uint16_t> hot_endpoint_distances;
};

AssetStore g_assets;

std::string strip_extension(const std::string& map_name)
{
    const size_t dot = map_name.find_last_of('.');
    if (dot == std::string::npos)
    {
        return map_name;
    }
    return map_name.substr(0, dot);
}

bool read_u16_file(const std::filesystem::path& path, std::vector<std::uint16_t>& out)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
    {
        return false;
    }

    std::uint32_t count = 0;
    in.read(reinterpret_cast<char*>(&count), sizeof(count));
    if (!in)
    {
        return false;
    }

    out.resize(count);
    in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(count * sizeof(std::uint16_t)));
    return static_cast<bool>(in);
}

bool read_hot_distance_file(const std::filesystem::path& path, AssetStore& store)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
    {
        return false;
    }

    std::uint32_t endpoint_count = 0;
    std::uint32_t node_count = 0;
    in.read(reinterpret_cast<char*>(&endpoint_count), sizeof(endpoint_count));
    in.read(reinterpret_cast<char*>(&node_count), sizeof(node_count));
    if (!in || static_cast<int>(node_count) != store.node_count)
    {
        return false;
    }

    store.hot_endpoints.resize(endpoint_count);
    store.hot_endpoint_distances.resize(static_cast<size_t>(endpoint_count) * node_count);
    for (std::uint32_t idx = 0; idx < endpoint_count; idx++)
    {
        int endpoint = -1;
        in.read(reinterpret_cast<char*>(&endpoint), sizeof(endpoint));
        if (!in)
        {
            return false;
        }
        store.hot_endpoints[idx] = endpoint;
        store.hot_endpoint_index[endpoint] = static_cast<int>(idx);
        auto* row = store.hot_endpoint_distances.data() + static_cast<size_t>(idx) * node_count;
        in.read(reinterpret_cast<char*>(row), static_cast<std::streamsize>(node_count * sizeof(std::uint16_t)));
        if (!in)
        {
            return false;
        }
    }
    return true;
}

int turn_penalty(const State& state, int target, const SharedEnvironment* env)
{
    if (state.location == target)
    {
        return 0;
    }

    const int curr_row = state.location / env->cols;
    const int curr_col = state.location % env->cols;
    const int target_row = target / env->cols;
    const int target_col = target % env->cols;

    std::vector<int> preferred_dirs;
    if (target_col > curr_col)
    {
        preferred_dirs.push_back(0);
    }
    else if (target_col < curr_col)
    {
        preferred_dirs.push_back(2);
    }
    if (target_row > curr_row)
    {
        preferred_dirs.push_back(1);
    }
    else if (target_row < curr_row)
    {
        preferred_dirs.push_back(3);
    }

    if (preferred_dirs.empty())
    {
        return 0;
    }

    int best_turns = std::numeric_limits<int>::max();
    for (const int dir : preferred_dirs)
    {
        const int clockwise = (dir - state.orientation + 4) % 4;
        const int counter_clockwise = (state.orientation - dir + 4) % 4;
        best_turns = std::min(best_turns, std::min(clockwise, counter_clockwise));
    }
    return best_turns;
}

} // namespace

std::string asset_directory(const SharedEnvironment* env)
{
    if (env == nullptr || env->file_storage_path.empty())
    {
        return "";
    }

    std::filesystem::path root(env->file_storage_path);
    root /= strip_extension(env->map_name);
    root /= get_map_hash(env);
    return root.string();
}

void initialize_assets(SharedEnvironment* env)
{
    initialize_runtime(env);
    if (env == nullptr || !get_runtime_config(env).use_assets)
    {
        return;
    }

    const std::string& map_hash = get_map_hash(env);
    if (g_assets.initialized && g_assets.map_hash == map_hash)
    {
        return;
    }

    g_assets = AssetStore();
    g_assets.initialized = true;
    g_assets.map_hash = map_hash;
    g_assets.node_count = static_cast<int>(env->map.size());
    g_assets.directory = asset_directory(env);

    if (g_assets.directory.empty())
    {
        return;
    }

    const std::filesystem::path manifest_path = std::filesystem::path(g_assets.directory) / "manifest.json";
    if (!std::filesystem::exists(manifest_path))
    {
        return;
    }

    std::ifstream manifest_stream(manifest_path);
    if (!manifest_stream)
    {
        return;
    }

    json manifest = json::parse(manifest_stream, nullptr, false);
    if (manifest.is_discarded())
    {
        return;
    }

    const int node_count = manifest.value("nodeCount", -1);
    if (node_count != g_assets.node_count)
    {
        return;
    }

    const std::string penalty_file = manifest.value("cellPenaltyFile", "");
    const std::string directional_file = manifest.value("directionalBiasFile", "");
    const std::string hot_file = manifest.value("hotDistanceFile", "");

    bool ok = true;
    if (!penalty_file.empty())
    {
        ok = read_u16_file(std::filesystem::path(g_assets.directory) / penalty_file, g_assets.cell_penalty);
    }
    if (ok && !directional_file.empty())
    {
        ok = read_u16_file(std::filesystem::path(g_assets.directory) / directional_file, g_assets.directional_bias);
    }
    if (ok && !hot_file.empty())
    {
        ok = read_hot_distance_file(std::filesystem::path(g_assets.directory) / hot_file, g_assets);
    }

    g_assets.loaded = ok;
}

bool assets_loaded()
{
    return g_assets.loaded;
}

int estimate_location_distance(const SharedEnvironment* env, int source, int target)
{
    if (source == target)
    {
        return 0;
    }

    if (g_assets.loaded)
    {
        const auto found = g_assets.hot_endpoint_index.find(target);
        if (found != g_assets.hot_endpoint_index.end())
        {
            const size_t offset = static_cast<size_t>(found->second) * g_assets.node_count + source;
            if (offset < g_assets.hot_endpoint_distances.size())
            {
                const int dist = g_assets.hot_endpoint_distances[offset];
                if (dist < std::numeric_limits<std::uint16_t>::max())
                {
                    return dist;
                }
            }
        }
    }

    return manhattanDistance(source, target, env);
}

int estimate_assignment_eta(const SharedEnvironment* env, const State& state, int target)
{
    return estimate_location_distance(env, state.location, target) + turn_penalty(state, target, env);
}

int get_location_penalty(int location)
{
    if (!g_assets.loaded || location < 0 || location >= static_cast<int>(g_assets.cell_penalty.size()))
    {
        return 0;
    }
    return static_cast<int>(g_assets.cell_penalty[location]);
}

int get_directional_penalty(int location, int direction)
{
    if (!g_assets.loaded || direction < 0 || direction >= 4)
    {
        return 0;
    }
    const size_t offset = static_cast<size_t>(location) * 4 + direction;
    if (offset >= g_assets.directional_bias.size())
    {
        return 0;
    }
    return static_cast<int>(g_assets.directional_bias[offset]);
}

} // namespace DefaultPlanner
