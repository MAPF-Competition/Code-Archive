#include "SchedulerUtils.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <queue>
#include <string>
#include <system_error>

namespace
{

std::vector<int> bfs_distances(const SharedEnvironment* env, int source)
{
    std::vector<int> dist(env->map.size(), SchedulerUtils::INF_COST);
    if (source < 0 || source >= static_cast<int>(env->map.size()) || env->map[source] != 0)
    {
        return dist;
    }

    std::queue<int> open;
    dist[source] = 0;
    open.push(source);

    while (!open.empty())
    {
        const int loc = open.front();
        open.pop();
        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int next_cost = dist[loc] + 1;

        auto relax = [&](int next_loc) {
            if (env->map[next_loc] != 0 || dist[next_loc] <= next_cost)
            {
                return;
            }
            dist[next_loc] = next_cost;
            open.push(next_loc);
        };

        if (row > 0) relax(loc - env->cols);
        if (row + 1 < env->rows) relax(loc + env->cols);
        if (col > 0) relax(loc - 1);
        if (col + 1 < env->cols) relax(loc + 1);
    }

    return dist;
}

bool parse_special_cells_from_map_file(const std::filesystem::path& map_path,
                                       int expected_rows,
                                       int expected_cols,
                                       std::vector<int>& special_cell_type)
{
    std::ifstream map_file(map_path);
    if (!map_file.is_open())
    {
        return false;
    }

    std::string line;
    if (!std::getline(map_file, line))
    {
        return false;
    }

    int rows = 0;
    int cols = 0;
    if (!line.empty() && line[0] == 't')
    {
        if (!std::getline(map_file, line)) return false;
        rows = std::stoi(line.substr(line.find_last_of(' ') + 1));
        if (!std::getline(map_file, line)) return false;
        cols = std::stoi(line.substr(line.find_last_of(' ') + 1));
        if (!std::getline(map_file, line)) return false; // skip "map"
    }
    else
    {
        const size_t comma = line.find(',');
        if (comma == std::string::npos)
        {
            return false;
        }
        rows = std::stoi(line.substr(0, comma));
        cols = std::stoi(line.substr(comma + 1));
    }

    if (rows != expected_rows || cols != expected_cols)
    {
        return false;
    }

    for (int r = 0; r < rows; ++r)
    {
        if (!std::getline(map_file, line))
        {
            return false;
        }
        if (static_cast<int>(line.size()) < cols)
        {
            return false;
        }

        for (int c = 0; c < cols; ++c)
        {
            const int loc = r * cols + c;
            if (line[c] == 'S')
            {
                special_cell_type[loc] = 1;
            }
            else if (line[c] == 'E')
            {
                special_cell_type[loc] = 2;
            }
        }
    }

    return true;
}

void try_load_special_cells(const SharedEnvironment* env, std::vector<int>& special_cell_type)
{
    namespace fs = std::filesystem;

    std::error_code ec;
    const std::string target_name = env->map_name;
    const fs::path root = fs::current_path(ec);
    if (ec)
    {
        return;
    }

    for (fs::recursive_directory_iterator it(root, fs::directory_options::skip_permission_denied, ec), end;
         it != end;
         it.increment(ec))
    {
        if (ec)
        {
            ec.clear();
            continue;
        }
        if (!it->is_regular_file(ec))
        {
            if (ec)
            {
                ec.clear();
            }
            continue;
        }
        if (it->path().filename().string() != target_name)
        {
            continue;
        }
        if (parse_special_cells_from_map_file(it->path(), env->rows, env->cols, special_cell_type))
        {
            return;
        }
    }
}

} // namespace

namespace SchedulerUtils
{

void GridInfo::initialize(const SharedEnvironment* env)
{
    if (initialized)
    {
        return;
    }

    rows = env->rows;
    cols = env->cols;
    const int num_cells = rows * cols;
    row_of.resize(num_cells);
    col_of.resize(num_cells);
    degree.assign(num_cells, 0);
    traversable_cells.clear();
    traversable_cells.reserve(num_cells);
    local_open_area.assign(num_cells, 0);
    junction_distance.assign(num_cells, INF_COST);
    special_cell_type.assign(num_cells, 0);

    try_load_special_cells(env, special_cell_type);

    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const int loc = r * cols + c;
            row_of[loc] = r;
            col_of[loc] = c;

            if (env->map[loc] != 0)
            {
                continue;
            }

            traversable_cells.push_back(loc);
            int cell_degree = 0;
            if (r > 0 && env->map[loc - cols] == 0) ++cell_degree;
            if (r + 1 < rows && env->map[loc + cols] == 0) ++cell_degree;
            if (c > 0 && env->map[loc - 1] == 0) ++cell_degree;
            if (c + 1 < cols && env->map[loc + 1] == 0) ++cell_degree;
            degree[loc] = cell_degree;
        }
    }

    for (int loc : traversable_cells)
    {
        const int r = row_of[loc];
        const int c = col_of[loc];
        int open_area = 0;
        for (int dr = -2; dr <= 2; ++dr)
        {
            for (int dc = -2; dc <= 2; ++dc)
            {
                if (std::abs(dr) + std::abs(dc) > 2)
                {
                    continue;
                }
                const int rr = r + dr;
                const int cc = c + dc;
                if (rr < 0 || rr >= rows || cc < 0 || cc >= cols)
                {
                    continue;
                }
                const int nloc = rr * cols + cc;
                if (env->map[nloc] == 0)
                {
                    ++open_area;
                }
            }
        }
        local_open_area[loc] = open_area;
    }

    std::queue<int> open;
    for (int loc : traversable_cells)
    {
        if (degree[loc] != 2)
        {
            junction_distance[loc] = 0;
            open.push(loc);
        }
    }
    if (!open.empty())
    {
        while (!open.empty())
        {
            const int loc = open.front();
            open.pop();
            const int row = row_of[loc];
            const int col = col_of[loc];
            const int next_cost = junction_distance[loc] + 1;

            auto relax = [&](int next_loc) {
                if (env->map[next_loc] != 0 || junction_distance[next_loc] <= next_cost)
                {
                    return;
                }
                junction_distance[next_loc] = next_cost;
                open.push(next_loc);
            };

            if (row > 0) relax(loc - cols);
            if (row + 1 < rows) relax(loc + cols);
            if (col > 0) relax(loc - 1);
            if (col + 1 < cols) relax(loc + 1);
        }
    }
    else
    {
        std::fill(junction_distance.begin(), junction_distance.end(), 0);
    }

    landmark_distances.clear();
    if (!traversable_cells.empty())
    {
        const int desired_landmarks = std::min<int>(8, traversable_cells.size());
        std::vector<int> min_distance(num_cells, INF_COST);

        int next_landmark = traversable_cells.front();
        {
            const std::vector<int> seed_distances = bfs_distances(env, next_landmark);
            int farthest_distance = -1;
            for (int loc : traversable_cells)
            {
                if (seed_distances[loc] < INF_COST && seed_distances[loc] > farthest_distance)
                {
                    farthest_distance = seed_distances[loc];
                    next_landmark = loc;
                }
            }
        }

        for (int landmark_id = 0; landmark_id < desired_landmarks; ++landmark_id)
        {
            std::vector<int> distances = bfs_distances(env, next_landmark);
            landmark_distances.push_back(std::move(distances));

            int best_candidate = -1;
            int best_spread = -1;
            for (int loc : traversable_cells)
            {
                const int dist = landmark_distances.back()[loc];
                if (dist >= INF_COST)
                {
                    continue;
                }
                min_distance[loc] = std::min(min_distance[loc], dist);
                if (min_distance[loc] > best_spread)
                {
                    best_spread = min_distance[loc];
                    best_candidate = loc;
                }
            }

            if (best_candidate < 0 || best_spread <= 1)
            {
                break;
            }
            next_landmark = best_candidate;
        }
    }

    initialized = true;
}

int GridInfo::turn_lower_bound(const State& state, int target_loc) const
{
    if (target_loc < 0 || target_loc >= static_cast<int>(row_of.size()) || state.location < 0 || state.location >= static_cast<int>(row_of.size()))
    {
        return 0;
    }

    if (state.location == target_loc)
    {
        return 0;
    }

    const int sr = row_of[state.location];
    const int sc = col_of[state.location];
    const int tr = row_of[target_loc];
    const int tc = col_of[target_loc];

    int best = 2;
    auto consider_dir = [&](int dir) {
        int diff = std::abs(state.orientation - dir);
        diff = std::min(diff, 4 - diff);
        best = std::min(best, diff);
    };

    if (tc > sc) consider_dir(0); // east
    if (tr > sr) consider_dir(1); // south
    if (tc < sc) consider_dir(2); // west
    if (tr < sr) consider_dir(3); // north

    return best;
}

int GridInfo::approx_distance(int loc_a, int loc_b) const
{
    if (loc_a < 0 || loc_b < 0 || loc_a >= static_cast<int>(row_of.size()) || loc_b >= static_cast<int>(row_of.size()))
    {
        return INF_COST;
    }

    int best = manhattan(loc_a, loc_b);
    for (const auto& landmark : landmark_distances)
    {
        const int da = landmark[loc_a];
        const int db = landmark[loc_b];
        if (da >= INF_COST || db >= INF_COST)
        {
            continue;
        }
        best = std::max(best, std::abs(da - db));
    }
    return best;
}

void SpatialTaskIndex::build(const GridInfo& grid, int desired_bin_size, const std::vector<TaskDescriptor>& tasks)
{
    grid_ = &grid;
    bin_size_ = std::max(2, desired_bin_size);
    bin_rows_ = std::max(1, (grid.rows + bin_size_ - 1) / bin_size_);
    bin_cols_ = std::max(1, (grid.cols + bin_size_ - 1) / bin_size_);
    bins_.clear();
    bins_.resize(bin_rows_ * bin_cols_);

    for (int idx = 0; idx < static_cast<int>(tasks.size()); ++idx)
    {
        const int id = bin_id_from_loc(tasks[idx].next_loc);
        bins_[id].push_back(idx);
    }
}

std::vector<int> SpatialTaskIndex::query_candidate_tasks(int location,
                                                         int desired_count,
                                                         const std::vector<uint8_t>* active,
                                                         int exclude_task_index) const
{
    std::vector<int> result;
    if (grid_ == nullptr || bins_.empty() || desired_count <= 0 || location < 0)
    {
        return result;
    }

    const int origin_bin_row = grid_->row_of[location] / bin_size_;
    const int origin_bin_col = grid_->col_of[location] / bin_size_;
    const int max_ring = std::max(bin_rows_, bin_cols_);
    const int reserve_hint = std::max(desired_count * 3, desired_count + 8);
    result.reserve(reserve_hint);

    for (int ring = 0; ring <= max_ring; ++ring)
    {
        collect_ring(origin_bin_row, origin_bin_col, ring, result, active, exclude_task_index);
        if (static_cast<int>(result.size()) >= reserve_hint)
        {
            break;
        }
    }

    return result;
}

int SpatialTaskIndex::nearest_task_distance(int location,
                                            const std::vector<TaskDescriptor>& tasks,
                                            const std::vector<uint8_t>* active,
                                            int exclude_task_index) const
{
    const std::vector<int> nearby = query_candidate_tasks(location, 3, active, exclude_task_index);
    if (nearby.empty() || grid_ == nullptr)
    {
        return 0;
    }

    int best = INF_COST;
    for (int task_index : nearby)
    {
        const int dist = grid_->approx_distance(location, tasks[task_index].next_loc);
        if (dist < best)
        {
            best = dist;
        }
    }
    return (best == INF_COST) ? 0 : best;
}

int SpatialTaskIndex::bin_id_from_loc(int location) const
{
    const int bin_row = grid_->row_of[location] / bin_size_;
    const int bin_col = grid_->col_of[location] / bin_size_;
    return bin_id(bin_row, bin_col);
}

int SpatialTaskIndex::bin_id(int bin_row, int bin_col) const
{
    return bin_row * bin_cols_ + bin_col;
}

void SpatialTaskIndex::collect_ring(int origin_bin_row,
                                    int origin_bin_col,
                                    int ring,
                                    std::vector<int>& output,
                                    const std::vector<uint8_t>* active,
                                    int exclude_task_index) const
{
    const int min_row = std::max(0, origin_bin_row - ring);
    const int max_row = std::min(bin_rows_ - 1, origin_bin_row + ring);
    const int min_col = std::max(0, origin_bin_col - ring);
    const int max_col = std::min(bin_cols_ - 1, origin_bin_col + ring);

    auto append_bin = [&](int br, int bc) {
        const auto& bucket = bins_[bin_id(br, bc)];
        for (int task_index : bucket)
        {
            if (task_index == exclude_task_index)
            {
                continue;
            }
            if (active != nullptr && !active->at(task_index))
            {
                continue;
            }
            output.push_back(task_index);
        }
    };

    if (ring == 0)
    {
        append_bin(origin_bin_row, origin_bin_col);
        return;
    }

    for (int bc = min_col; bc <= max_col; ++bc)
    {
        append_bin(min_row, bc);
        if (max_row != min_row)
        {
            append_bin(max_row, bc);
        }
    }
    for (int br = min_row + 1; br < max_row; ++br)
    {
        append_bin(br, min_col);
        if (max_col != min_col)
        {
            append_bin(br, max_col);
        }
    }
}

AssignmentSolution solve_rectangular_assignment(const std::vector<std::vector<int>>& costs)
{
    AssignmentSolution solution;
    if (costs.empty())
    {
        solution.solved = true;
        return solution;
    }

    const int rows = static_cast<int>(costs.size());
    int cols = 0;
    for (const auto& row : costs)
    {
        cols = std::max(cols, static_cast<int>(row.size()));
    }
    cols = std::max(cols, rows);

    std::vector<long long> u(rows + 1, 0);
    std::vector<long long> v(cols + 1, 0);
    std::vector<int> p(cols + 1, 0);
    std::vector<int> way(cols + 1, 0);

    auto get_cost = [&](int row, int col) -> long long {
        if (col < static_cast<int>(costs[row].size()))
        {
            return static_cast<long long>(costs[row][col]);
        }
        return static_cast<long long>(INF_COST);
    };

    for (int i = 1; i <= rows; ++i)
    {
        p[0] = i;
        int j0 = 0;
        std::vector<long long> minv(cols + 1, std::numeric_limits<long long>::max());
        std::vector<uint8_t> used(cols + 1, 0);

        do
        {
            used[j0] = 1;
            const int i0 = p[j0];
            long long delta = std::numeric_limits<long long>::max();
            int j1 = 0;
            for (int j = 1; j <= cols; ++j)
            {
                if (used[j])
                {
                    continue;
                }
                const long long cur = get_cost(i0 - 1, j - 1) - u[i0] - v[j];
                if (cur < minv[j])
                {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if (minv[j] < delta)
                {
                    delta = minv[j];
                    j1 = j;
                }
            }
            for (int j = 0; j <= cols; ++j)
            {
                if (used[j])
                {
                    u[p[j]] += delta;
                    v[j] -= delta;
                }
                else
                {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        }
        while (p[j0] != 0);

        do
        {
            const int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        }
        while (j0 != 0);
    }

    solution.column_for_row.assign(rows, -1);
    solution.total_cost = 0;
    for (int j = 1; j <= cols; ++j)
    {
        if (p[j] <= 0 || p[j] > rows)
        {
            continue;
        }
        solution.column_for_row[p[j] - 1] = j - 1;
        solution.total_cost += get_cost(p[j] - 1, j - 1);
    }
    solution.solved = true;
    return solution;
}

int estimate_remaining_tail_cost(const GridInfo& grid, const Task& task)
{
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()) - 1)
    {
        return 0;
    }

    int total = 0;
    for (int idx = task.idx_next_loc; idx + 1 < static_cast<int>(task.locations.size()); ++idx)
    {
        total += grid.approx_distance(task.locations[idx], task.locations[idx + 1]);
    }
    return total;
}

} // namespace SchedulerUtils
