#include "SchedulerUtils.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <queue>
#include <unordered_set>

namespace SchedulerUtils {

LocationBucket::LocationBucket() = default;

void LocationBucket::add_task(int task_id, int task_cost)
{
    ++free_task_count;
    task_ids.push_back(task_id);
    task_costs.push_back(task_cost);
}

void LocationBucket::finalize()
{
    std::vector<int> order(task_ids.size());
    for (size_t i = 0; i < order.size(); ++i)
    {
        order[i] = static_cast<int>(i);
    }
    std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
        if (task_costs[lhs] != task_costs[rhs])
        {
            return task_costs[lhs] < task_costs[rhs];
        }
        return task_ids[lhs] < task_ids[rhs];
    });

    std::vector<int> sorted_ids;
    std::vector<int> sorted_costs;
    sorted_ids.reserve(task_ids.size());
    sorted_costs.reserve(task_costs.size());
    for (int idx : order)
    {
        sorted_ids.push_back(task_ids[idx]);
        sorted_costs.push_back(task_costs[idx]);
    }
    task_ids.swap(sorted_ids);
    task_costs.swap(sorted_costs);
}

int select_tile_size(const SharedEnvironment* env)
{
    const int max_dim = std::max(env->rows, env->cols);
    const int map_cells = env->rows * env->cols;

    int tile_size = 8;
    if (max_dim <= 64)
    {
        tile_size = 8;
    }
    else if (max_dim <= 256)
    {
        tile_size = 12;
    }
    else if (max_dim <= 800)
    {
        tile_size = 16;
    }
    else if (max_dim <= 1600)
    {
        tile_size = 24;
    }
    else
    {
        tile_size = 28;
    }

    if (map_cells <= 5000)
    {
        tile_size = std::min(tile_size, 8);
    }
    return tile_size;
}

static inline bool valid_cell(const SharedEnvironment* env, int row, int col)
{
    return row >= 0 && row < env->rows && col >= 0 && col < env->cols;
}


static MapKind classify_map_kind(const std::string& map_name)
{
    std::string lower = map_name;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (lower.find("fulfill") != std::string::npos || lower.find("warehouse") != std::string::npos)
    {
        return MapKind::Warehouse;
    }
    if (lower.find("maze") != std::string::npos)
    {
        return MapKind::Maze;
    }
    if (lower.find("room") != std::string::npos)
    {
        return MapKind::Room;
    }
    if (lower.find("random") != std::string::npos)
    {
        return MapKind::Random;
    }
    if (lower.find("boston") != std::string::npos || lower.find("bos") != std::string::npos || lower.find("city") != std::string::npos)
    {
        return MapKind::City;
    }
    if (lower.find("orz") != std::string::npos || lower.find("game") != std::string::npos)
    {
        return MapKind::Game;
    }
    if (lower.find("iron") != std::string::npos || lower.find("scene_mp") != std::string::npos)
    {
        return MapKind::Iron;
    }
    return MapKind::Generic;
}

static void compute_degrees(const SharedEnvironment* env, std::vector<uint8_t>& degree)
{
    const int rows = env->rows;
    const int cols = env->cols;
    degree.assign(env->map.size(), 0);
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const int loc = r * cols + c;
            if (env->map[loc] != 0)
            {
                continue;
            }
            uint8_t deg = 0;
            if (r > 0 && env->map[loc - cols] == 0) ++deg;
            if (r + 1 < rows && env->map[loc + cols] == 0) ++deg;
            if (c > 0 && env->map[loc - 1] == 0) ++deg;
            if (c + 1 < cols && env->map[loc + 1] == 0) ++deg;
            degree[loc] = deg;
        }
    }
}

static void compute_components(const SharedEnvironment* env,
                               std::vector<int>& component_id)
{
    const int rows = env->rows;
    const int cols = env->cols;
    const int map_cells = rows * cols;
    component_id.assign(map_cells, -1);
    std::queue<int> q;
    int next_component = 0;

    for (int start = 0; start < map_cells; ++start)
    {
        if (env->map[start] != 0 || component_id[start] != -1)
        {
            continue;
        }
        component_id[start] = next_component;
        q.push(start);
        while (!q.empty())
        {
            const int loc = q.front();
            q.pop();
            const int r = loc / cols;
            const int c = loc % cols;
            const int neighbors[4][2] = {{r - 1, c}, {r + 1, c}, {r, c - 1}, {r, c + 1}};
            for (const auto& nb : neighbors)
            {
                if (!valid_cell(env, nb[0], nb[1]))
                {
                    continue;
                }
                const int nxt = nb[0] * cols + nb[1];
                if (env->map[nxt] != 0 || component_id[nxt] != -1)
                {
                    continue;
                }
                component_id[nxt] = next_component;
                q.push(nxt);
            }
        }
        ++next_component;
    }
}

static void compute_corridor_depth(const SharedEnvironment* env,
                                   const std::vector<uint8_t>& degree,
                                   std::vector<uint8_t>& corridor_depth)
{
    const int rows = env->rows;
    const int cols = env->cols;
    const int map_cells = rows * cols;
    corridor_depth.assign(map_cells, static_cast<uint8_t>(255));
    std::queue<int> q;

    for (int loc = 0; loc < map_cells; ++loc)
    {
        if (env->map[loc] != 0)
        {
            corridor_depth[loc] = 0;
            continue;
        }
        if (degree[loc] != 2)
        {
            corridor_depth[loc] = 0;
            q.push(loc);
        }
    }

    while (!q.empty())
    {
        const int loc = q.front();
        q.pop();
        const int r = loc / cols;
        const int c = loc % cols;
        const int base = corridor_depth[loc];
        const int neighbors[4][2] = {{r - 1, c}, {r + 1, c}, {r, c - 1}, {r, c + 1}};
        for (const auto& nb : neighbors)
        {
            if (!valid_cell(env, nb[0], nb[1]))
            {
                continue;
            }
            const int nxt = nb[0] * cols + nb[1];
            if (env->map[nxt] != 0)
            {
                continue;
            }
            if (corridor_depth[nxt] <= base + 1)
            {
                continue;
            }
            corridor_depth[nxt] = static_cast<uint8_t>(std::min<int>(255, base + 1));
            q.push(nxt);
        }
    }

    for (int loc = 0; loc < map_cells; ++loc)
    {
        if (env->map[loc] == 0 && corridor_depth[loc] == static_cast<uint8_t>(255))
        {
            corridor_depth[loc] = 0;
        }
    }
}

static int find_nearest_free(const SharedEnvironment* env, int row, int col)
{
    if (row >= 0 && row < env->rows && col >= 0 && col < env->cols)
    {
        const int seed = row * env->cols + col;
        if (env->map[seed] == 0)
        {
            return seed;
        }
    }

    const int max_radius = std::max(env->rows, env->cols);
    for (int radius = 1; radius < max_radius; ++radius)
    {
        for (int dr = -radius; dr <= radius; ++dr)
        {
            const int dc1 = -radius;
            const int dc2 = radius;
            const int r = row + dr;
            if (r < 0 || r >= env->rows) continue;
            int c = col + dc1;
            if (c >= 0 && c < env->cols)
            {
                int loc = r * env->cols + c;
                if (env->map[loc] == 0) return loc;
            }
            c = col + dc2;
            if (c >= 0 && c < env->cols)
            {
                int loc = r * env->cols + c;
                if (env->map[loc] == 0) return loc;
            }
        }
        for (int dc = -radius + 1; dc <= radius - 1; ++dc)
        {
            const int dr1 = -radius;
            const int dr2 = radius;
            int r = row + dr1;
            int c = col + dc;
            if (r >= 0 && r < env->rows && c >= 0 && c < env->cols)
            {
                int loc = r * env->cols + c;
                if (env->map[loc] == 0) return loc;
            }
            r = row + dr2;
            if (r >= 0 && r < env->rows && c >= 0 && c < env->cols)
            {
                int loc = r * env->cols + c;
                if (env->map[loc] == 0) return loc;
            }
        }
    }
    return -1;
}

static std::vector<uint16_t> bfs_distances(const SharedEnvironment* env, int start)
{
    std::vector<uint16_t> dist(env->map.size(), INF16);
    if (start < 0 || start >= static_cast<int>(env->map.size()) || env->map[start] != 0)
    {
        return dist;
    }

    std::queue<int> q;
    dist[start] = 0;
    q.push(start);
    const int rows = env->rows;
    const int cols = env->cols;

    while (!q.empty())
    {
        const int loc = q.front();
        q.pop();
        const int r = loc / cols;
        const int c = loc % cols;
        const uint16_t nextd = static_cast<uint16_t>(dist[loc] + 1);
        const int neighbors[4][2] = {{r - 1, c}, {r + 1, c}, {r, c - 1}, {r, c + 1}};
        for (const auto& nb : neighbors)
        {
            if (!valid_cell(env, nb[0], nb[1]))
            {
                continue;
            }
            const int nxt = nb[0] * cols + nb[1];
            if (env->map[nxt] != 0 || dist[nxt] <= nextd)
            {
                continue;
            }
            dist[nxt] = nextd;
            q.push(nxt);
        }
    }
    return dist;
}

static void build_tile_infos(const SharedEnvironment* env,
                             SchedulerMapAnalysis& analysis)
{
    analysis.tiles.assign(analysis.tile_rows * analysis.tile_cols, TileInfo());
    for (int tr = 0; tr < analysis.tile_rows; ++tr)
    {
        for (int tc = 0; tc < analysis.tile_cols; ++tc)
        {
            const int tid = tr * analysis.tile_cols + tc;
            TileInfo& tile = analysis.tiles[tid];
            tile.id = tid;
            tile.tile_row = tr;
            tile.tile_col = tc;
            const int r0 = tr * analysis.tile_size;
            const int c0 = tc * analysis.tile_size;
            const int r1 = std::min(env->rows, r0 + analysis.tile_size);
            const int c1 = std::min(env->cols, c0 + analysis.tile_size);
            for (int r = r0; r < r1; ++r)
            {
                for (int c = c0; c < c1; ++c)
                {
                    const int loc = r * env->cols + c;
                    if (env->map[loc] == 0)
                    {
                        ++tile.free_cells;
                        if (tile.seed_loc == -1)
                        {
                            tile.seed_loc = loc;
                        }
                        if (analysis.degree[loc] <= 2)
                        {
                            ++tile.corridor_cells;
                        }
                    }
                    else
                    {
                        ++tile.obstacle_cells;
                    }
                }
            }
            tile.effective_capacity = std::max(1.0, static_cast<double>(tile.free_cells) - 0.6 * tile.corridor_cells);
        }
    }

    std::vector<std::unordered_set<int>> neighbor_sets(analysis.tiles.size());
    for (int loc = 0; loc < analysis.map_cells; ++loc)
    {
        if (env->map[loc] != 0)
        {
            continue;
        }
        const int r = loc / env->cols;
        const int c = loc % env->cols;
        const int here_tile = analysis.tile_id_from_loc(loc);
        const int neighbors[2][2] = {{r + 1, c}, {r, c + 1}};
        for (const auto& nb : neighbors)
        {
            if (!valid_cell(env, nb[0], nb[1]))
            {
                continue;
            }
            const int nxt = nb[0] * env->cols + nb[1];
            if (env->map[nxt] != 0)
            {
                continue;
            }
            const int next_tile = analysis.tile_id_from_loc(nxt);
            if (next_tile == here_tile || next_tile < 0)
            {
                continue;
            }
            neighbor_sets[here_tile].insert(next_tile);
            neighbor_sets[next_tile].insert(here_tile);
        }
    }

    for (size_t tid = 0; tid < analysis.tiles.size(); ++tid)
    {
        auto& nbs = analysis.tiles[tid].neighbor_tiles;
        nbs.assign(neighbor_sets[tid].begin(), neighbor_sets[tid].end());
        std::sort(nbs.begin(), nbs.end());
    }
}

static void build_nearby_tiles(SchedulerMapAnalysis& analysis)
{
    const int num_tiles = static_cast<int>(analysis.tiles.size());
    analysis.nearby_tiles.assign(num_tiles, {});

    std::vector<int> dist(num_tiles, -1);
    std::queue<int> q;
    for (int start = 0; start < num_tiles; ++start)
    {
        if (analysis.tiles[start].free_cells == 0)
        {
            continue;
        }

        std::fill(dist.begin(), dist.end(), -1);
        while (!q.empty()) q.pop();
        dist[start] = 0;
        q.push(start);

        auto& order = analysis.nearby_tiles[start];
        order.reserve(MAX_NEARBY_TILES);
        while (!q.empty() && static_cast<int>(order.size()) < MAX_NEARBY_TILES)
        {
            const int tid = q.front();
            q.pop();
            if (analysis.tiles[tid].free_cells > 0)
            {
                order.push_back(tid);
            }
            std::vector<int> neighbors = analysis.tiles[tid].neighbor_tiles;
            std::sort(neighbors.begin(), neighbors.end(), [&](int lhs, int rhs) {
                if (analysis.tiles[lhs].free_cells != analysis.tiles[rhs].free_cells)
                {
                    return analysis.tiles[lhs].free_cells > analysis.tiles[rhs].free_cells;
                }
                return lhs < rhs;
            });
            for (int nb : neighbors)
            {
                if (dist[nb] != -1)
                {
                    continue;
                }
                dist[nb] = dist[tid] + 1;
                q.push(nb);
            }
        }
    }
}

static void build_exact_distances(const SharedEnvironment* env, SchedulerMapAnalysis& analysis)
{
    analysis.has_exact_distances = false;
    analysis.exact_distances.clear();
    analysis.free_index_of_loc.assign(analysis.map_cells, -1);
    analysis.free_locations.clear();

    if (analysis.free_cells > 5000)
    {
        return;
    }

    analysis.free_locations.reserve(analysis.free_cells);
    for (int loc = 0; loc < analysis.map_cells; ++loc)
    {
        if (env->map[loc] == 0)
        {
            analysis.free_index_of_loc[loc] = static_cast<int>(analysis.free_locations.size());
            analysis.free_locations.push_back(loc);
        }
    }

    const size_t n = analysis.free_locations.size();
    analysis.exact_distances.assign(n * n, INF16);
    for (size_t src_idx = 0; src_idx < n; ++src_idx)
    {
        const int src = analysis.free_locations[src_idx];
        auto dist = bfs_distances(env, src);
        const size_t offset = src_idx * n;
        for (size_t dst_idx = 0; dst_idx < n; ++dst_idx)
        {
            analysis.exact_distances[offset + dst_idx] = dist[analysis.free_locations[dst_idx]];
        }
    }
    analysis.has_exact_distances = true;
}


static int target_landmark_count(const SchedulerMapAnalysis& analysis)
{
    if (analysis.has_exact_distances || analysis.free_cells <= 0)
    {
        return 0;
    }

    // Portfolio rule: extra landmarks are useful on Boston and warehouses,
    // but the extra-large game maps need the lean v1/v2 memory/runtime profile.
    switch (analysis.map_kind)
    {
    case MapKind::City:
        return 12;
    case MapKind::Warehouse:
        return 8;
    case MapKind::Game:
    case MapKind::Iron:
        return 4;
    default:
        return 4;
    }
}

static void build_landmarks(const SharedEnvironment* env, SchedulerMapAnalysis& analysis)
{
    analysis.landmark_distances.clear();
    analysis.has_landmarks = false;
    if (analysis.has_exact_distances)
    {
        return;
    }

    const int target_count = target_landmark_count(analysis);
    if (target_count <= 0)
    {
        return;
    }

    std::vector<int> candidate_seeds;
    candidate_seeds.reserve(target_count + 12);
    const std::vector<std::pair<int, int>> anchor_points = {
        {0, 0},
        {0, env->cols - 1},
        {env->rows - 1, 0},
        {env->rows - 1, env->cols - 1},
        {env->rows / 2, env->cols / 2},
        {0, env->cols / 2},
        {env->rows / 2, 0},
        {env->rows - 1, env->cols / 2},
        {env->rows / 2, env->cols - 1}
    };

    auto append_unique_seed = [&](int loc) {
        if (loc >= 0 && loc < analysis.map_cells && env->map[loc] == 0 &&
            std::find(candidate_seeds.begin(), candidate_seeds.end(), loc) == candidate_seeds.end())
        {
            candidate_seeds.push_back(loc);
        }
    };

    for (const auto& [r, c] : anchor_points)
    {
        append_unique_seed(find_nearest_free(env, r, c));
    }
    if (candidate_seeds.empty())
    {
        for (int loc = 0; loc < analysis.map_cells; ++loc)
        {
            if (env->map[loc] == 0)
            {
                candidate_seeds.push_back(loc);
                break;
            }
        }
    }

    std::vector<uint16_t> min_landmark_distance(analysis.map_cells, INF16);
    std::unordered_set<int> selected;
    selected.reserve(target_count * 2 + 1);

    auto add_landmark = [&](int seed) -> bool {
        if (seed < 0 || seed >= analysis.map_cells || env->map[seed] != 0 || selected.find(seed) != selected.end())
        {
            return false;
        }
        auto dist = bfs_distances(env, seed);
        selected.insert(seed);
        for (int loc = 0; loc < analysis.map_cells; ++loc)
        {
            if (env->map[loc] == 0 && dist[loc] < min_landmark_distance[loc])
            {
                min_landmark_distance[loc] = dist[loc];
            }
        }
        analysis.landmark_distances.emplace_back(std::move(dist));
        return true;
    };

    for (int seed : candidate_seeds)
    {
        if (static_cast<int>(analysis.landmark_distances.size()) >= std::min(4, target_count))
        {
            break;
        }
        add_landmark(seed);
    }

    while (static_cast<int>(analysis.landmark_distances.size()) < target_count)
    {
        int best_loc = -1;
        int best_score = -1;
        for (int loc = 0; loc < analysis.map_cells; ++loc)
        {
            if (env->map[loc] != 0 || selected.find(loc) != selected.end())
            {
                continue;
            }
            const int score = (min_landmark_distance[loc] == INF16)
                                  ? INF_COST
                                  : static_cast<int>(min_landmark_distance[loc]);
            if (score > best_score)
            {
                best_score = score;
                best_loc = loc;
                if (score >= INF_COST)
                {
                    break;
                }
            }
        }
        if (best_loc < 0 || !add_landmark(best_loc))
        {
            break;
        }
        if (best_score <= 0)
        {
            break;
        }
    }

    analysis.has_landmarks = !analysis.landmark_distances.empty();
}

void SchedulerMapAnalysis::initialize(const SharedEnvironment* env, int tile_size_hint)
{
    rows = env->rows;
    cols = env->cols;
    map_name = env->map_name;
    map_kind = classify_map_kind(map_name);
    map_cells = rows * cols;
    is_large_map = map_cells > 90000;
    tile_size = tile_size_hint > 0 ? tile_size_hint : select_tile_size(env);
    tile_rows = (rows + tile_size - 1) / tile_size;
    tile_cols = (cols + tile_size - 1) / tile_size;

    tile_of_loc.assign(map_cells, -1);
    for (int loc = 0; loc < map_cells; ++loc)
    {
        const int r = loc / cols;
        const int c = loc % cols;
        tile_of_loc[loc] = tile_id_from_row_col(r / tile_size, c / tile_size);
    }

    compute_degrees(env, degree);
    compute_components(env, component_id);
    compute_corridor_depth(env, degree, corridor_depth);

    free_cells = 0;
    int corridor_cells = 0;
    for (int loc = 0; loc < map_cells; ++loc)
    {
        if (env->map[loc] == 0)
        {
            ++free_cells;
            if (degree[loc] <= 2)
            {
                ++corridor_cells;
            }
        }
    }
    corridor_ratio = free_cells > 0 ? static_cast<double>(corridor_cells) / free_cells : 0.0;

    build_tile_infos(env, *this);
    build_nearby_tiles(*this);
    build_exact_distances(env, *this);
    build_landmarks(env, *this);
}

int SchedulerMapAnalysis::manhattan(int a, int b) const
{
    const int ar = a / cols;
    const int ac = a % cols;
    const int br = b / cols;
    const int bc = b % cols;
    return std::abs(ar - br) + std::abs(ac - bc);
}

int SchedulerMapAnalysis::approx_distance(int a, int b) const
{
    if (a < 0 || b < 0 || a >= map_cells || b >= map_cells)
    {
        return INF_COST;
    }
    if (component_id[a] == -1 || component_id[b] == -1 || component_id[a] != component_id[b])
    {
        return INF_COST;
    }

    if (has_exact_distances)
    {
        const int ai = free_index_of_loc[a];
        const int bi = free_index_of_loc[b];
        if (ai >= 0 && bi >= 0)
        {
            const uint16_t exact = exact_distances[static_cast<size_t>(ai) * free_locations.size() + bi];
            return exact == INF16 ? INF_COST : static_cast<int>(exact);
        }
    }

    int lower_bound = manhattan(a, b);
    if (has_landmarks)
    {
        for (const auto& lm : landmark_distances)
        {
            const uint16_t da = lm[a];
            const uint16_t db = lm[b];
            if (da == INF16 || db == INF16)
            {
                continue;
            }
            lower_bound = std::max(lower_bound, std::abs(static_cast<int>(da) - static_cast<int>(db)));
        }
    }
    return lower_bound;
}

int SchedulerMapAnalysis::tile_distance_lb(int tile_a, int tile_b) const
{
    const int ra = tile_a / tile_cols;
    const int ca = tile_a % tile_cols;
    const int rb = tile_b / tile_cols;
    const int cb = tile_b % tile_cols;
    const int dr = std::abs(ra - rb);
    const int dc = std::abs(ca - cb);
    return (dr + dc) * tile_size;
}

int SchedulerMapAnalysis::tile_id_from_row_col(int row, int col) const
{
    if (row < 0 || row >= tile_rows || col < 0 || col >= tile_cols)
    {
        return -1;
    }
    return row * tile_cols + col;
}

int SchedulerMapAnalysis::tile_id_from_loc(int loc) const
{
    if (loc < 0 || loc >= map_cells)
    {
        return -1;
    }
    return tile_of_loc[loc];
}

void smooth_counts(const SchedulerMapAnalysis& analysis,
                   const std::vector<int>& input,
                   std::vector<double>& output)
{
    output.assign(input.size(), 0.0);
    for (size_t tid = 0; tid < input.size(); ++tid)
    {
        const TileInfo& tile = analysis.tiles[tid];
        double total = static_cast<double>(input[tid]);
        double weight = 1.0;
        for (int nb : tile.neighbor_tiles)
        {
            total += 0.55 * input[nb];
            weight += 0.55;
        }
        output[tid] = total / weight;
    }
}

int orientation_turns_heuristic(const SharedEnvironment* env,
                                int source,
                                int orientation,
                                int target)
{
    if (source < 0 || target < 0 || orientation < 0 || orientation > 3 || source == target)
    {
        return 0;
    }

    const int sr = source / env->cols;
    const int sc = source % env->cols;
    const int tr = target / env->cols;
    const int tc = target % env->cols;
    const int dr = tr - sr;
    const int dc = tc - sc;

    std::vector<int> desired_orientations;
    desired_orientations.reserve(2);
    if (dc > 0) desired_orientations.push_back(0);
    if (dr > 0) desired_orientations.push_back(1);
    if (dc < 0) desired_orientations.push_back(2);
    if (dr < 0) desired_orientations.push_back(3);
    if (desired_orientations.empty())
    {
        return 0;
    }

    int best = 2;
    for (int desired : desired_orientations)
    {
        const int diff = std::abs(desired - orientation);
        best = std::min(best, std::min(diff, 4 - diff));
    }
    return best;
}


uint64_t hash_task_locations(const std::vector<int>& locations)
{
    uint64_t h = 1469598103934665603ull;
    for (int loc : locations)
    {
        const uint64_t x = static_cast<uint64_t>(static_cast<uint32_t>(loc + 0x9e3779b9));
        h ^= x + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
        h *= 1099511628211ull;
    }
    h ^= static_cast<uint64_t>(locations.size()) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
    return h;
}

} // namespace SchedulerUtils

