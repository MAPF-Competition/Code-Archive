#include "PrecomputedHeuristicTable.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <vector>

#include <omp.h>

namespace PrecomputedHeuristicTable {
namespace {

constexpr int kThreadCount = 32;
constexpr int kBlockedDistance = -1;
constexpr char kCacheMagic[8] = {'P', 'H', 'E', 'U', 'R', 'V', '1', '\0'};
constexpr char kDefaultCacheDir[] = "precomputed";

struct CacheHeader {
    char magic[8];
    int rows;
    int cols;
    long long free_cells;
};

std::string initialized_map_name;
std::vector<int> free_cell_id_by_location;
std::vector<int> location_by_free_cell_id;
std::vector<std::vector<int>> neighbors_by_free_cell_id;
std::vector<int16_t> distances_between_cells;
long long number_of_free_cells = 0;
bool initialized = false;

size_t triangle_index(long long cell1, long long cell2)
{
    if (cell1 > cell2) {
        std::swap(cell1, cell2);
    }
    return static_cast<size_t>(cell1 * number_of_free_cells - (cell1 * (cell1 - 1) / 2) + cell2 - cell1);
}

void ensure_cache_directory(SharedEnvironment* env)
{
    if (env->file_storage_path.empty()) {
        env->file_storage_path = kDefaultCacheDir;
    }

    std::error_code ec;
    std::filesystem::create_directories(env->file_storage_path, ec);
    if (ec) {
        std::cerr << "Couldn't create heuristic cache directory: "
                  << env->file_storage_path << " (" << ec.message() << ")\n";
    }
}

std::string cache_path(const SharedEnvironment* env)
{
    if (env->file_storage_path.empty()) {
        return "";
    }
    return env->file_storage_path + "/" + env->map_name + "_get_h_v1.bin";
}

void build_graph(const SharedEnvironment* env)
{
    free_cell_id_by_location.assign(env->map.size(), -1);
    location_by_free_cell_id.clear();
    location_by_free_cell_id.reserve(env->map.size());

    for (int location = 0; location < static_cast<int>(env->map.size()); ++location) {
        if (env->map[location] != 0) {
            continue;
        }
        free_cell_id_by_location[location] = static_cast<int>(location_by_free_cell_id.size());
        location_by_free_cell_id.push_back(location);
    }

    number_of_free_cells = static_cast<long long>(location_by_free_cell_id.size());
    neighbors_by_free_cell_id.assign(static_cast<size_t>(number_of_free_cells), {});

    for (long long free_id = 0; free_id < number_of_free_cells; ++free_id) {
        const int location = location_by_free_cell_id[static_cast<size_t>(free_id)];
        const int row = location / env->cols;
        const int col = location % env->cols;

        const int candidates[4] = {
            (row > 0) ? location - env->cols : -1,
            (row + 1 < env->rows) ? location + env->cols : -1,
            (col > 0) ? location - 1 : -1,
            (col + 1 < env->cols) ? location + 1 : -1,
        };

        for (int next_location : candidates) {
            if (next_location < 0) {
                continue;
            }
            const int next_id = free_cell_id_by_location[next_location];
            if (next_id != -1) {
                neighbors_by_free_cell_id[static_cast<size_t>(free_id)].push_back(next_id);
            }
        }
    }
}

void write_cache(const SharedEnvironment* env)
{
    const std::string path = cache_path(env);
    if (path.empty()) {
        return;
    }

    std::ofstream out(path, std::ios::binary);
    if (!out.good()) {
        std::cerr << "Couldn't write get_h cache: " << path << "\n";
        return;
    }

    CacheHeader header{};
    std::memcpy(header.magic, kCacheMagic, sizeof(kCacheMagic));
    header.rows = env->rows;
    header.cols = env->cols;
    header.free_cells = number_of_free_cells;

    out.write(reinterpret_cast<const char*>(&header), sizeof(header));
    out.write(reinterpret_cast<const char*>(distances_between_cells.data()),
              static_cast<std::streamsize>(distances_between_cells.size() * sizeof(int16_t)));
    std::cerr << "get_h cache saved to: " << path << "\n";
}

bool read_cache(const SharedEnvironment* env)
{
    const std::string path = cache_path(env);
    if (path.empty()) {
        return false;
    }

    std::ifstream in(path, std::ios::binary);
    if (!in.good()) {
        return false;
    }

    CacheHeader header{};
    in.read(reinterpret_cast<char*>(&header), sizeof(header));
    if (in.fail()) {
        return false;
    }

    if (std::memcmp(header.magic, kCacheMagic, sizeof(kCacheMagic)) != 0 ||
        header.rows != env->rows ||
        header.cols != env->cols ||
        header.free_cells != number_of_free_cells) {
        return false;
    }

    const size_t expected_size = static_cast<size_t>(number_of_free_cells * (number_of_free_cells + 1) / 2);
    distances_between_cells.resize(expected_size);
    in.read(reinterpret_cast<char*>(distances_between_cells.data()),
            static_cast<std::streamsize>(distances_between_cells.size() * sizeof(int16_t)));
    if (in.fail()) {
        distances_between_cells.clear();
        return false;
    }

    std::cerr << "get_h cache loaded from: " << path << "\n";
    return true;
}

void compute_all_pairs(const SharedEnvironment* env)
{
    const size_t table_size = static_cast<size_t>(number_of_free_cells * (number_of_free_cells + 1) / 2);
    distances_between_cells.assign(table_size, static_cast<int16_t>(kBlockedDistance));

#pragma omp parallel num_threads(kThreadCount)
    {
        std::vector<int> dist(static_cast<size_t>(number_of_free_cells), kBlockedDistance);
        std::queue<int> open;

#pragma omp for schedule(dynamic, 1)
        for (long long source_id = 0; source_id < number_of_free_cells; ++source_id) {
            std::fill(dist.begin(), dist.end(), kBlockedDistance);
            while (!open.empty()) {
                open.pop();
            }

            dist[static_cast<size_t>(source_id)] = 0;
            open.push(static_cast<int>(source_id));

            while (!open.empty()) {
                const int current_id = open.front();
                open.pop();
                const int current_dist = dist[static_cast<size_t>(current_id)];

                if (current_id >= source_id) {
                    distances_between_cells[triangle_index(source_id, current_id)] =
                        static_cast<int16_t>(current_dist);
                }

                for (int next_id : neighbors_by_free_cell_id[static_cast<size_t>(current_id)]) {
                    if (dist[static_cast<size_t>(next_id)] != kBlockedDistance) {
                        continue;
                    }
                    dist[static_cast<size_t>(next_id)] = current_dist + 1;
                    open.push(next_id);
                }
            }
        }
    }
}

}  // namespace

void initialize(SharedEnvironment* env)
{
    if (initialized && initialized_map_name == env->map_name) {
        return;
    }

    ensure_cache_directory(env);
    build_graph(env);

    if (!read_cache(env)) {
        std::cerr << "Computing precomputed get_h table for map: "
                  << env->map_name << " using " << kThreadCount << " threads.\n";
        compute_all_pairs(env);
        write_cache(env);
    }

    initialized_map_name = env->map_name;
    initialized = true;
}

bool available()
{
    return initialized && !distances_between_cells.empty();
}

int get_distance(int source, int target)
{
    if (!available()) {
        return std::numeric_limits<int>::max();
    }
    if (source == target) {
        return 0;
    }
    if (source < 0 || target < 0 ||
        source >= static_cast<int>(free_cell_id_by_location.size()) ||
        target >= static_cast<int>(free_cell_id_by_location.size())) {
        return std::numeric_limits<int>::max();
    }

    const int source_id = free_cell_id_by_location[source];
    const int target_id = free_cell_id_by_location[target];
    if (source_id == -1 || target_id == -1) {
        return std::numeric_limits<int>::max();
    }

    return distances_between_cells[triangle_index(source_id, target_id)];
}

}  // namespace PrecomputedHeuristicTable
