#include "LorrPreprocess.h"

#include "heuristics.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <mutex>
#include <numeric>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace DefaultPlanner {
extern std::unordered_map<int, HeuristicTable> global_heuristictable;
extern bool global_heuristics_initialized;
extern Neighbors global_neighbors;
}

namespace LORR {
namespace {

using Clock = std::chrono::steady_clock;
constexpr int INF = 1000000000;
constexpr uint16_t INF16 = std::numeric_limits<uint16_t>::max();

struct Deadline {
    Clock::time_point end;
    explicit Deadline(int ms)
        : end(Clock::now() + std::chrono::milliseconds(std::max(0, ms))) {}
    bool expired() const { return Clock::now() >= end; }
    int remaining_ms() const {
        auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(end - Clock::now()).count();
        return static_cast<int>(std::max<long long>(0, rem));
    }
};

static std::string lower_copy(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return s;
}

static int manhattan_raw(int a, int b, int cols)
{
    const int ar = a / cols, ac = a % cols;
    const int br = b / cols, bc = b % cols;
    return std::abs(ar - br) + std::abs(ac - bc);
}


const std::string& scheduler_variant()
{
    static const std::string variant = []() {
        const char* raw = std::getenv("LORR_SCHED_VARIANT");
        return raw ? lower_copy(std::string(raw)) : std::string("smart");
    }();
    return variant;
}

bool variant_is(const char* name)
{
    return scheduler_variant() == name;
}

bool variant_has_token(const char* token)
{
    return scheduler_variant().find(token) != std::string::npos;
}


std::string executor_variant()
{
    const char* raw = std::getenv("LORR_EXEC_VARIANT");
    return raw ? lower_copy(std::string(raw)) : std::string("default");
}

bool executor_variant_has_token(const char* token)
{
    return executor_variant().find(token) != std::string::npos;
}

bool use_executor_resources()
{
    const std::string v = executor_variant();
    return v.find("gate") != std::string::npos || v.find("resource") != std::string::npos ||
           v.find("bottleneck") != std::string::npos;
}

bool use_system_state_for_assignment()
{
    return !variant_has_token("no_physical") && !variant_has_token("predicted_only");
}

bool use_task_internal_cost()
{
    return !variant_has_token("first_only") && !variant_has_token("no_internal") && !variant_has_token("distance_only");
}

bool use_orientation_cost()
{
    return !variant_has_token("no_orientation") && !variant_has_token("distance_only");
}

bool use_delay_cost()
{
    return !variant_has_token("no_delay") && !variant_has_token("distance_only");
}

bool use_map_penalty_cost()
{
    return !variant_has_token("no_map") && !variant_has_token("distance_only");
}

bool use_region_penalty_cost()
{
    return !variant_has_token("no_region") && !variant_has_token("distance_only");
}

bool use_bottleneck_cost()
{
    return variant_has_token("bottleneck") && !variant_has_token("no_bottleneck") && !variant_has_token("no_flowrisk") && !variant_has_token("distance_only");
}

bool use_regret_assignment()
{
    return variant_is("regret") || variant_has_token("regret");
}

bool use_auction_assignment()
{
    return variant_is("auction") || variant_has_token("auction");
}

struct Edge {
    long long key = 0;
    int cost = 0;
    int agent = -1;
    int task_id = -1;
};

struct CachedTask {
    int idx = -2;
    int first = -1;
    int last = -1;
    int component = -1;
    int first_region = -1;
    int last_region = -1;
    int internal_cost = 0;
    int internal_safe_cost = 0;
    int endpoint_risk = 0;
};

class PreprocessData {
public:
    void initialize(SharedEnvironment* env, int time_limit_ms)
    {
        if (env == nullptr || env->rows <= 0 || env->cols <= 0 || env->map.empty())
            return;

        const std::string signature = env->map_name + ":" + std::to_string(env->rows) + "x" + std::to_string(env->cols);
        if (initialized_ && signature == signature_)
            return;

        clear();
        signature_ = signature;
        rows_ = env->rows;
        cols_ = env->cols;
        map_name_ = env->map_name;
        kind_ = detect_kind(env);
        Deadline deadline(std::max(1, time_limit_ms));

        build_graph(env);
        build_components(deadline);
        if (!deadline.expired() && (use_bottleneck_cost() || use_executor_resources())) {
            build_separator_risk(deadline, use_bottleneck_cost());
        }
        build_regions();
        build_resource_regions();
        build_open_highways();

        if (!deadline.expired()) {
            if (free_locs_.size() <= 5000) {
                build_exact_all_pairs(deadline);
            }
        }

        if (!deadline.expired() && exact_complete_ && use_bottleneck_cost()) {
            build_sampled_flow_risk(deadline);
        }

        if (!deadline.expired() && exact_complete_ && use_bottleneck_cost()) {
            build_safe_all_pairs(deadline);
        }

        if (!deadline.expired() && !exact_complete_ && should_build_landmarks() &&
            deadline.remaining_ms() >= landmark_min_budget_ms()) {
            build_landmarks(deadline);
        }

        initialized_ = true;
    }

    bool ready() const { return initialized_; }
    MapKind kind() const { return kind_; }
    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int free_count() const { return static_cast<int>(free_locs_.size()); }
    int region_count() const { return region_count_; }

    int component(int loc) const
    {
        if (loc < 0 || loc >= static_cast<int>(component_of_loc_.size()))
            return -1;
        return component_of_loc_[loc];
    }

    int region(int loc) const
    {
        if (loc < 0 || loc >= static_cast<int>(region_of_loc_.size()))
            return -1;
        return region_of_loc_[loc];
    }

    int degree(int loc) const
    {
        if (loc < 0 || loc >= static_cast<int>(degree_.size()))
            return -1;
        return degree_[loc];
    }

    int resource(int loc) const
    {
        if (loc < 0 || loc >= static_cast<int>(resource_of_loc_.size()))
            return -1;
        return resource_of_loc_[loc];
    }

    int resource_size(int resource_id) const
    {
        if (resource_id < 0 || resource_id >= static_cast<int>(resource_sizes_.size()))
            return 0;
        return resource_sizes_[resource_id];
    }

    int risk(int loc) const
    {
        if (loc < 0 || loc >= static_cast<int>(cell_risk_.size()))
            return 0;
        return cell_risk_[loc];
    }

    bool exact_ready() const { return exact_complete_; }

    int distance(int a, int b) const
    {
        if (!initialized_)
            return INF;
        if (a == b)
            return 0;
        if (a < 0 || b < 0 || a >= rows_ * cols_ || b >= rows_ * cols_)
            return INF;
        int va = loc_to_vid_[a];
        int vb = loc_to_vid_[b];
        if (va < 0 || vb < 0)
            return INF;
        int ca = component_of_loc_[a];
        int cb = component_of_loc_[b];
        if (ca < 0 || cb < 0 || ca != cb)
            return INF;

        if (exact_complete_) {
            const uint16_t d = exact_dist_[static_cast<size_t>(va) * free_locs_.size() + vb];
            return d == INF16 ? INF : static_cast<int>(d);
        }

        auto ca_it = source_cache_.find(a);
        if (ca_it != source_cache_.end()) {
            const uint16_t d = ca_it->second[vb];
            if (d != INF16) return static_cast<int>(d);
        }
        auto cb_it = source_cache_.find(b);
        if (cb_it != source_cache_.end()) {
            const uint16_t d = cb_it->second[va];
            if (d != INF16) return static_cast<int>(d);
        }

        int estimate = manhattan_raw(a, b, cols_);

        for (const auto& lm : landmark_dist_) {
            const uint16_t da = lm[va];
            const uint16_t db = lm[vb];
            if (da != INF16 && db != INF16) {
                estimate = std::max(estimate, std::abs(static_cast<int>(da) - static_cast<int>(db)));
            }
        }

        if (kind_ == MapKind::Warehouse) {
            estimate = std::max(estimate, warehouse_distance_estimate(a, b));
        }

        return estimate;
    }

    int task_internal_cost(const Task& task) const
    {
        if (task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size()))
            return 0;
        int cost = 0;
        for (int i = task.idx_next_loc; i + 1 < static_cast<int>(task.locations.size()); i++) {
            int d = distance(task.locations[i], task.locations[i + 1]);
            if (d >= INF / 2)
                d = manhattan_raw(task.locations[i], task.locations[i + 1], cols_);
            cost += d;
        }
        return cost;
    }

    int safe_distance(int a, int b) const
    {
        int d = distance(a, b);
        if (!safe_complete_ || d >= INF / 2)
            return d;
        int va = loc_to_vid_[a];
        int vb = loc_to_vid_[b];
        if (va < 0 || vb < 0)
            return d;
        const uint16_t sd = safe_dist_[static_cast<size_t>(va) * free_locs_.size() + vb];
        return sd == INF16 ? d : static_cast<int>(sd);
    }

    int task_internal_safe_cost(const Task& task) const
    {
        if (task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size()))
            return 0;
        int cost = 0;
        for (int i = task.idx_next_loc; i + 1 < static_cast<int>(task.locations.size()); i++) {
            int d = safe_distance(task.locations[i], task.locations[i + 1]);
            if (d >= INF / 2)
                d = manhattan_raw(task.locations[i], task.locations[i + 1], cols_);
            cost += d;
        }
        return cost;
    }

    void prime_sources_for_tasks(const SharedEnvironment* env,
                                  const std::vector<int>& task_ids,
                                  const Deadline& deadline)
    {
        prime_task_sources(env, task_ids, deadline);
    }

    const std::vector<int>& free_locs() const { return free_locs_; }

private:
    void clear()
    {
        initialized_ = false;
        signature_.clear();
        rows_ = cols_ = 0;
        map_name_.clear();
        kind_ = MapKind::Generic;
        free_locs_.clear();
        loc_to_vid_.clear();
        neighbors_.clear();
        degree_.clear();
        cell_risk_.clear();
        component_of_loc_.clear();
        component_sizes_.clear();
        largest_component_ = -1;
        region_of_loc_.clear();
        region_count_ = 0;
        region_rows_ = region_cols_ = 1;
        resource_of_loc_.clear();
        resource_sizes_.clear();
        exact_dist_.clear();
        exact_complete_ = false;
        safe_dist_.clear();
        safe_complete_ = false;
        separator_risk_.clear();
        flow_risk_.clear();
        landmark_vids_.clear();
        landmark_dist_.clear();
        source_cache_.clear();
        source_cache_order_.clear();
        open_rows_.clear();
        open_cols_.clear();
    }

    MapKind detect_kind(const SharedEnvironment* env) const
    {
        MapKind by_name = classify_map_kind(env->map_name);
        if (by_name != MapKind::Generic)
            return by_name;

        // Robust fallback for local/debug instances whose map_name may be shortened
        // or absent.  Server/evaluation maps should normally be classified by name.
        if (env->rows == 32 && env->cols == 32) return MapKind::Maze;
        if (env->rows == 64 && env->cols == 64) return MapKind::Random;
        if (env->rows == 140 && env->cols == 500) return MapKind::Warehouse;
        if (env->rows == 256 && env->cols == 256) return MapKind::City;
        if ((env->rows == 1491 && env->cols == 656) || (env->rows == 656 && env->cols == 1491)) return MapKind::Game;
        if ((env->rows == 1800 && env->cols == 1912) || (env->rows == 1912 && env->cols == 1800)) return MapKind::Iron;
        return MapKind::Generic;
    }

    void build_graph(const SharedEnvironment* env)
    {
        const int nloc = rows_ * cols_;
        loc_to_vid_.assign(nloc, -1);
        degree_.assign(nloc, 0);
        cell_risk_.assign(nloc, 0);

        free_locs_.reserve(nloc);
        for (int loc = 0; loc < nloc; loc++) {
            if (env->map[loc] == 0) {
                loc_to_vid_[loc] = static_cast<int>(free_locs_.size());
                free_locs_.push_back(loc);
            }
        }

        neighbors_.assign(free_locs_.size(), std::array<int, 4>{-1, -1, -1, -1});
        for (int vid = 0; vid < static_cast<int>(free_locs_.size()); vid++) {
            const int loc = free_locs_[vid];
            const int r = loc / cols_;
            const int c = loc % cols_;
            int deg = 0;
            auto add = [&](int dir, int nloc) {
                int nvid = loc_to_vid_[nloc];
                if (nvid >= 0) {
                    neighbors_[vid][dir] = nvid;
                    deg++;
                }
            };
            if (c + 1 < cols_) add(0, loc + 1);
            if (r + 1 < rows_) add(1, loc + cols_);
            if (c > 0) add(2, loc - 1);
            if (r > 0) add(3, loc - cols_);
            degree_[loc] = deg;
            if (deg <= 1)
                cell_risk_[loc] = 8;
            else if (deg == 2)
                cell_risk_[loc] = 2;
        }
    }

    void build_components(const Deadline& deadline)
    {
        component_of_loc_.assign(rows_ * cols_, -1);
        component_sizes_.clear();

        std::deque<int> q;
        (void)deadline;
        for (int start_vid = 0; start_vid < static_cast<int>(free_locs_.size()); start_vid++) {
            const int start_loc = free_locs_[start_vid];
            if (component_of_loc_[start_loc] >= 0)
                continue;
            const int cid = static_cast<int>(component_sizes_.size());
            int count = 0;
            component_of_loc_[start_loc] = cid;
            q.push_back(start_vid);
            while (!q.empty()) {
                int v = q.front();
                q.pop_front();
                count++;
                for (int nb : neighbors_[v]) {
                    if (nb < 0) continue;
                    int nloc = free_locs_[nb];
                    if (component_of_loc_[nloc] < 0) {
                        component_of_loc_[nloc] = cid;
                        q.push_back(nb);
                    }
                }
            }
            component_sizes_.push_back(count);
        }

        largest_component_ = -1;
        int best = -1;
        for (int cid = 0; cid < static_cast<int>(component_sizes_.size()); cid++) {
            if (component_sizes_[cid] > best) {
                best = component_sizes_[cid];
                largest_component_ = cid;
            }
        }
    }

    int separator_penalty_from_size(int separated, int component_size) const
    {
        if (separated <= 0 || component_size <= 1)
            return 0;
        const double frac = static_cast<double>(std::min(separated, component_size - separated)) /
                            static_cast<double>(component_size);
        return 5 + std::min(40, static_cast<int>(60.0 * std::sqrt(std::max(0.0, frac))));
    }

    void build_separator_risk(const Deadline& deadline, bool apply_to_scheduler_risk)
    {
        const int n = static_cast<int>(free_locs_.size());
        separator_risk_.assign(rows_ * cols_, 0);
        if (n <= 0 || n > 150000)
            return;

        std::vector<int> disc(n, -1), low(n, 0), parent(n, -1), child_count(n, 0), subtree(n, 1);
        std::vector<int> art_score(n, 0), bridge_score(n, 0);
        struct Frame { int v; int next; };
        std::vector<Frame> stack;
        stack.reserve(4096);
        int timer = 0;

        for (int root = 0; root < n; root++) {
            if (disc[root] >= 0)
                continue;
            if ((root & 1023) == 0 && deadline.expired())
                break;

            disc[root] = low[root] = timer++;
            parent[root] = -1;
            child_count[root] = 0;
            subtree[root] = 1;
            stack.push_back({root, 0});

            while (!stack.empty()) {
                Frame& fr = stack.back();
                const int v = fr.v;
                if (fr.next < 4) {
                    const int nb = neighbors_[v][fr.next++];
                    if (nb < 0)
                        continue;
                    if (disc[nb] < 0) {
                        parent[nb] = v;
                        child_count[v]++;
                        disc[nb] = low[nb] = timer++;
                        child_count[nb] = 0;
                        subtree[nb] = 1;
                        stack.push_back({nb, 0});
                    } else if (nb != parent[v]) {
                        low[v] = std::min(low[v], disc[nb]);
                    }
                } else {
                    stack.pop_back();
                    const int p = parent[v];
                    if (p >= 0) {
                        low[p] = std::min(low[p], low[v]);
                        subtree[p] += subtree[v];
                        const int loc_p = free_locs_[p];
                        const int comp = component_of_loc_[loc_p];
                        const int comp_size = (comp >= 0 && comp < static_cast<int>(component_sizes_.size())) ?
                                              component_sizes_[comp] : n;
                        if (low[v] >= disc[p] && parent[p] >= 0) {
                            art_score[p] += separator_penalty_from_size(subtree[v], comp_size);
                        }
                        if (low[v] > disc[p]) {
                            bridge_score[v] += 18;
                            bridge_score[p] += 18;
                        }
                    }
                }
            }

            if (child_count[root] > 1) {
                art_score[root] += 20 + 4 * child_count[root];
            }
        }

        for (int vid = 0; vid < n; vid++) {
            const int loc = free_locs_[vid];
            int bonus = std::min(80, art_score[vid]) + std::min(40, bridge_score[vid]);
            if (bonus > 0) {
                separator_risk_[loc] = bonus;
                if (apply_to_scheduler_risk)
                    cell_risk_[loc] = std::min(255, cell_risk_[loc] + bonus);
            }
        }
    }

    void build_regions()
    {
        int block_h = 32;
        int block_w = 32;
        switch (kind_) {
            case MapKind::Maze: block_h = 8; block_w = 8; break;
            case MapKind::Room: block_h = 16; block_w = 16; break;
            case MapKind::Random: block_h = 16; block_w = 16; break;
            case MapKind::Warehouse: block_h = 10; block_w = 25; break;
            case MapKind::City: block_h = 32; block_w = 32; break;
            case MapKind::Game: block_h = 64; block_w = 64; break;
            case MapKind::Iron: block_h = 96; block_w = 96; break;
            default: block_h = 32; block_w = 32; break;
        }
        region_rows_ = (rows_ + block_h - 1) / block_h;
        region_cols_ = (cols_ + block_w - 1) / block_w;
        region_count_ = region_rows_ * region_cols_;
        region_of_loc_.assign(rows_ * cols_, -1);
        for (int loc : free_locs_) {
            int r = loc / cols_;
            int c = loc % cols_;
            int rr = std::min(region_rows_ - 1, r / block_h);
            int rc = std::min(region_cols_ - 1, c / block_w);
            region_of_loc_[loc] = rr * region_cols_ + rc;
        }
    }


    bool is_resource_cell(int loc) const
    {
        if (loc < 0 || loc >= rows_ * cols_ || loc_to_vid_[loc] < 0)
            return false;
        const int deg = degree_[loc];
        const int sep = (loc < static_cast<int>(separator_risk_.size())) ? separator_risk_[loc] : 0;
        switch (kind_) {
            case MapKind::Maze:
                // In a maze, most useful resources are maximal degree-2 corridors.
                return deg <= 2 || sep >= 18;
            case MapKind::Room:
                // Prefer true separators/doorways; serialising all room-floor cells is too costly.
                return sep >= 12 || deg <= 1;
            case MapKind::Random:
                return sep >= 28 || deg <= 1;
            case MapKind::City:
                return sep >= 35;
            case MapKind::Game:
                return sep >= 30 || deg <= 1;
            case MapKind::Warehouse:
                // Warehouse lanes need a stronger lane policy; the generic gate over-serialises aisles.
                return false;
            case MapKind::Iron:
                return false;
            default:
                return sep >= 35 || deg <= 1;
        }
    }

    void build_resource_regions()
    {
        resource_of_loc_.assign(rows_ * cols_, -1);
        resource_sizes_.clear();
        if (free_locs_.empty())
            return;

        std::deque<int> q;
        for (int loc : free_locs_) {
            if (resource_of_loc_[loc] >= 0 || !is_resource_cell(loc))
                continue;
            const int rid = static_cast<int>(resource_sizes_.size());
            int count = 0;
            resource_of_loc_[loc] = rid;
            q.push_back(loc_to_vid_[loc]);
            while (!q.empty()) {
                int v = q.front();
                q.pop_front();
                count++;
                for (int nb : neighbors_[v]) {
                    if (nb < 0) continue;
                    int nloc = free_locs_[nb];
                    if (resource_of_loc_[nloc] < 0 && is_resource_cell(nloc)) {
                        resource_of_loc_[nloc] = rid;
                        q.push_back(nb);
                    }
                }
            }
            resource_sizes_.push_back(count);
        }
    }

    void build_open_highways()
    {
        std::vector<int> row_free(rows_, 0), col_free(cols_, 0);
        for (int loc : free_locs_) {
            row_free[loc / cols_]++;
            col_free[loc % cols_]++;
        }

        const int row_threshold = std::max(1, cols_ * 80 / 100);
        const int col_threshold = std::max(1, rows_ * 80 / 100);

        for (int r = 0; r < rows_; r++) {
            if (row_free[r] >= row_threshold)
                open_rows_.push_back(r);
        }
        for (int c = 0; c < cols_; c++) {
            if (col_free[c] >= col_threshold)
                open_cols_.push_back(c);
        }

        if (open_rows_.empty()) {
            for (int r = 0; r < rows_; r++) {
                if (row_free[r] >= std::max(1, cols_ / 2))
                    open_rows_.push_back(r);
            }
        }
        if (open_cols_.empty()) {
            for (int c = 0; c < cols_; c++) {
                if (col_free[c] >= std::max(1, rows_ / 2))
                    open_cols_.push_back(c);
            }
        }
    }

    void bfs_from_vid(int src_vid, std::vector<uint16_t>& dist) const
    {
        dist.assign(free_locs_.size(), INF16);
        if (src_vid < 0 || src_vid >= static_cast<int>(free_locs_.size()))
            return;
        std::deque<int> q;
        dist[src_vid] = 0;
        q.push_back(src_vid);
        while (!q.empty()) {
            int v = q.front();
            q.pop_front();
            const uint16_t nd = static_cast<uint16_t>(dist[v] + 1);
            for (int nb : neighbors_[v]) {
                if (nb >= 0 && dist[nb] == INF16) {
                    dist[nb] = nd;
                    q.push_back(nb);
                }
            }
        }
    }

    void build_exact_all_pairs(const Deadline& deadline)
    {
        const size_t n = free_locs_.size();
        if (n == 0)
            return;
        const size_t cells = n * n;
        exact_dist_.assign(cells, INF16);

        std::deque<int> q;
        for (int src = 0; src < static_cast<int>(n); src++) {
            if ((src & 15) == 0 && deadline.expired()) {
                exact_dist_.clear();
                exact_complete_ = false;
                return;
            }
            uint16_t* row = exact_dist_.data() + static_cast<size_t>(src) * n;
            row[src] = 0;
            q.clear();
            q.push_back(src);
            while (!q.empty()) {
                int v = q.front();
                q.pop_front();
                const uint16_t nd = static_cast<uint16_t>(row[v] + 1);
                for (int nb : neighbors_[v]) {
                    if (nb >= 0 && row[nb] == INF16) {
                        row[nb] = nd;
                        q.push_back(nb);
                    }
                }
            }
        }
        exact_complete_ = true;
    }

    uint32_t deterministic_mix(uint32_t x) const
    {
        x ^= x >> 16;
        x *= 0x7feb352du;
        x ^= x >> 15;
        x *= 0x846ca68bu;
        x ^= x >> 16;
        return x;
    }

    void build_sampled_flow_risk(const Deadline& deadline)
    {
        if (!exact_complete_ || free_locs_.empty())
            return;
        const int n = static_cast<int>(free_locs_.size());
        flow_risk_.assign(rows_ * cols_, 0);

        int samples = 0;
        switch (kind_) {
            case MapKind::Maze: samples = 1800; break;
            case MapKind::Room: samples = 2600; break;
            case MapKind::Random: samples = 1800; break;
            default: samples = std::min(1600, n / 3); break;
        }
        samples = std::min(samples, std::max(0, n * 2));
        if (samples <= 0)
            return;

        int max_seen = 0;
        for (int sidx = 0; sidx < samples; sidx++) {
            if ((sidx & 31) == 0 && deadline.expired())
                break;
            int sv = static_cast<int>(deterministic_mix(static_cast<uint32_t>(sidx * 2 + 17)) % n);
            int tv = static_cast<int>(deterministic_mix(static_cast<uint32_t>(sidx * 2 + 991)) % n);
            if (sv == tv)
                continue;
            const int sloc = free_locs_[sv];
            const int tloc = free_locs_[tv];
            if (component_of_loc_[sloc] != component_of_loc_[tloc])
                continue;
            uint16_t d = exact_dist_[static_cast<size_t>(sv) * n + tv];
            if (d == INF16 || d == 0)
                continue;

            int v = sv;
            int guard = static_cast<int>(d) + 2;
            while (v != tv && guard-- > 0) {
                const uint16_t curd = exact_dist_[static_cast<size_t>(v) * n + tv];
                int best = -1;
                int best_tie = INF;
                for (int nb : neighbors_[v]) {
                    if (nb < 0)
                        continue;
                    const uint16_t nd = exact_dist_[static_cast<size_t>(nb) * n + tv];
                    if (nd + 1 == curd) {
                        const int loc = free_locs_[nb];
                        const int tie = cell_risk_[loc] * 8 + manhattan_raw(loc, tloc, cols_);
                        if (tie < best_tie) {
                            best_tie = tie;
                            best = nb;
                        }
                    }
                }
                if (best < 0)
                    break;
                v = best;
                if (v != tv) {
                    const int loc = free_locs_[v];
                    int val = ++flow_risk_[loc];
                    if (val > max_seen)
                        max_seen = val;
                }
            }
        }

        if (max_seen <= 0)
            return;
        for (int loc : free_locs_) {
            const int f = flow_risk_[loc];
            if (f <= 0)
                continue;
            const int bonus = std::min(45, static_cast<int>(45.0 * std::sqrt(static_cast<double>(f) / max_seen)));
            cell_risk_[loc] = std::min(255, cell_risk_[loc] + bonus);
        }
    }

    int safe_entry_penalty(int loc) const
    {
        if (loc < 0 || loc >= static_cast<int>(cell_risk_.size()))
            return 0;
        return std::min(18, cell_risk_[loc] / 12);
    }

    void build_safe_all_pairs(const Deadline& deadline)
    {
        if (!exact_complete_)
            return;
        const size_t n = free_locs_.size();
        if (n == 0)
            return;
        const bool small_enough_now = (n <= 1000);
        const bool enough_time_for_rooms = (n <= 5000 && deadline.remaining_ms() > 5000);
        if (!small_enough_now && !enough_time_for_rooms)
            return;

        safe_dist_.assign(n * n, INF16);
        using Item = std::pair<int, int>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
        std::vector<int> dist(n, INF);

        for (int src = 0; src < static_cast<int>(n); src++) {
            if ((src & 7) == 0 && deadline.expired()) {
                safe_dist_.clear();
                safe_complete_ = false;
                return;
            }
            std::fill(dist.begin(), dist.end(), INF);
            while (!pq.empty()) pq.pop();
            dist[src] = 0;
            pq.push({0, src});
            while (!pq.empty()) {
                auto item = pq.top();
                pq.pop();
                const int dv = item.first;
                const int v = item.second;
                if (dv != dist[v])
                    continue;
                for (int nb : neighbors_[v]) {
                    if (nb < 0)
                        continue;
                    const int nd = dv + 1 + safe_entry_penalty(free_locs_[nb]);
                    if (nd < dist[nb]) {
                        dist[nb] = nd;
                        pq.push({nd, nb});
                    }
                }
            }
            uint16_t* row = safe_dist_.data() + static_cast<size_t>(src) * n;
            for (int i = 0; i < static_cast<int>(n); i++) {
                row[i] = dist[i] >= static_cast<int>(INF16) ? INF16 : static_cast<uint16_t>(dist[i]);
            }
        }
        safe_complete_ = true;
    }

    bool should_build_landmarks() const
    {
        if (variant_has_token("no_landmarks"))
            return false;
        switch (kind_) {
            case MapKind::Game:
                return variant_has_token("landmarks_orz") || variant_has_token("landmarks_game") || variant_has_token("force_landmarks");
            case MapKind::Iron:
                return variant_has_token("landmarks_iron") || variant_has_token("force_landmarks");
            default:
                return true;
        }
    }

    int landmark_min_budget_ms() const
    {
        switch (kind_) {
            case MapKind::City: return 900;
            case MapKind::Warehouse: return 600;
            case MapKind::Game: return 900;
            case MapKind::Iron: return 2500;
            default: return 250;
        }
    }

    int target_landmark_count() const
    {
        switch (kind_) {
            case MapKind::Warehouse: return 96;
            case MapKind::City: return 96;
            case MapKind::Game: return 96;
            case MapKind::Iron: return 24;
            default:
                if (free_locs_.size() > 1000000) return 16;
                if (free_locs_.size() > 100000) return 64;
                return 48;
        }
    }

    void build_landmarks(const Deadline& deadline)
    {
        if (free_locs_.empty() || largest_component_ < 0)
            return;
        const int target = target_landmark_count();
        std::vector<uint16_t> best_to_lm(free_locs_.size(), INF16);
        std::vector<uint16_t> dist;

        int src = -1;
        // Start from the first vertex in the largest component that is reasonably central.
        int best_center_score = INF;
        const int center_loc = (rows_ / 2) * cols_ + cols_ / 2;
        for (int vid = 0; vid < static_cast<int>(free_locs_.size()); vid++) {
            const int loc = free_locs_[vid];
            if (component_of_loc_[loc] == largest_component_) {
                int m = manhattan_raw(loc, center_loc, cols_);
                if (m < best_center_score) {
                    best_center_score = m;
                    src = vid;
                }
            }
        }
        if (src < 0)
            src = 0;

        for (int k = 0; k < target; k++) {
            if (deadline.expired())
                break;
            bfs_from_vid(src, dist);
            landmark_vids_.push_back(src);
            landmark_dist_.push_back(dist);

            int farthest = -1;
            int farthest_score = -1;
            for (int vid = 0; vid < static_cast<int>(free_locs_.size()); vid++) {
                const int loc = free_locs_[vid];
                if (component_of_loc_[loc] != largest_component_)
                    continue;
                if (dist[vid] != INF16 && dist[vid] < best_to_lm[vid])
                    best_to_lm[vid] = dist[vid];
                const int score = best_to_lm[vid] == INF16 ? INF : static_cast<int>(best_to_lm[vid]);
                if (score > farthest_score) {
                    farthest_score = score;
                    farthest = vid;
                }
            }

            if (farthest < 0 || farthest == src || farthest_score <= 0)
                break;
            src = farthest;
        }
    }


    int max_source_cache_size() const
    {
        switch (kind_) {
            case MapKind::Warehouse: return 512;
            case MapKind::City: return 128;
            case MapKind::Game: return 128;
            case MapKind::Iron: return 32;
            default: return 64;
        }
    }

    bool should_prime_sources() const
    {
        if (exact_complete_ || free_locs_.empty())
            return false;
        if (variant_has_token("no_sourcecache"))
            return false;
        switch (kind_) {
            case MapKind::City:
                // Re-evaluated with paired seeds: exact online BFS source caches improve the
                // surrogate distance but cost enough scheduler/planner wall time to reduce
                // completed tasks on the example.  Keep it as an explicit ablation only.
                return variant_has_token("sourcecache_boston") || variant_has_token("sourcecache_city") || variant_has_token("force_sourcecache");
            case MapKind::Warehouse:
                // Exact source BFS is informative but expensive on the long-corridor warehouse.
                // Paired tests showed that spending online budget on these BFS tables is not
                // consistently better than letting the anytime planner use the saved time.
                return variant_has_token("sourcecache_warehouse") || variant_has_token("force_sourcecache");
            case MapKind::Game:
                return variant_has_token("sourcecache_orz") || variant_has_token("sourcecache_game") || variant_has_token("force_sourcecache");
            case MapKind::Iron:
                return variant_has_token("force_sourcecache") && free_locs_.size() < 500000;
            default:
                return false;
        }
    }

    bool is_source_cached(int loc) const
    {
        return source_cache_.find(loc) != source_cache_.end();
    }

    bool ensure_source_cached(int loc, const Deadline& deadline)
    {
        if (!should_prime_sources() || loc < 0 || loc >= rows_ * cols_ || deadline.expired())
            return false;
        if (source_cache_.find(loc) != source_cache_.end())
            return false;
        int vid = loc_to_vid_[loc];
        if (vid < 0)
            return false;
        while (source_cache_.size() >= static_cast<size_t>(max_source_cache_size()) && !source_cache_order_.empty()) {
            const int old = source_cache_order_.front();
            source_cache_order_.erase(source_cache_order_.begin());
            source_cache_.erase(old);
        }
        if (source_cache_.size() >= static_cast<size_t>(max_source_cache_size()))
            return false;
        std::vector<uint16_t> dist;
        bfs_from_vid(vid, dist);
        source_cache_.emplace(loc, std::move(dist));
        source_cache_order_.push_back(loc);
        return true;
    }

    void prime_task_sources(const SharedEnvironment* env,
                            const std::vector<int>& task_ids,
                            const Deadline& deadline)
    {
        if (env == nullptr || !should_prime_sources())
            return;

        std::unordered_map<int, int> source_score;
        source_score.reserve(std::min<size_t>(task_ids.size() * 3 + 16, 2048));

        auto add_source = [&](int loc, int score) {
            if (loc < 0 || loc >= rows_ * cols_ || loc_to_vid_[loc] < 0)
                return;
            source_score[loc] += score;
        };

        // Regional demand proxy: endpoints in regions that currently contain many robots
        // are more likely to be queried repeatedly by the sparse matcher. This turns the
        // bounded cache into a task/agent-aware oracle instead of a sorted-cell-id oracle.
        std::vector<int> agent_region_count(std::max(1, region_count_), 0);
        const auto& states = use_system_state_for_assignment() && !env->system_states.empty() ?
                             env->system_states : env->curr_states;
        for (const State& s : states) {
            if (s.location < 0) continue;
            int r = region(s.location);
            if (r >= 0 && r < static_cast<int>(agent_region_count.size()))
                agent_region_count[r]++;
        }

        for (int task_id : task_ids) {
            if ((source_score.size() & 31u) == 0u && deadline.expired())
                break;
            auto it = env->task_pool.find(task_id);
            if (it == env->task_pool.end())
                continue;
            const Task& t = it->second;
            if (t.idx_next_loc < 0 || t.idx_next_loc >= static_cast<int>(t.locations.size()))
                continue;

            const int age = std::max(0, env->curr_timestep - t.t_revealed);
            const int age_bonus = std::min(40, age / 25);
            for (int i = t.idx_next_loc; i < static_cast<int>(t.locations.size()); i++) {
                const int loc = t.locations[i];
                int score = age_bonus;
                if (i == t.idx_next_loc)
                    score += 130;               // robot-to-first queries dominate matching.
                else if (i + 1 == static_cast<int>(t.locations.size()))
                    score += (kind_ == MapKind::Warehouse ? 115 : 70);
                else
                    score += (kind_ == MapKind::Warehouse ? 45 : 30);

                int rr = region(loc);
                if (rr >= 0 && rr < static_cast<int>(agent_region_count.size()))
                    score += std::min(80, agent_region_count[rr] / 3);
                add_source(loc, score);
            }
        }

        std::vector<std::pair<int, int>> ranked;
        ranked.reserve(source_score.size());
        for (const auto& kv : source_score)
            ranked.push_back({kv.first, kv.second});

        if (variant_has_token("sourcecache_sorted")) {
            std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
                return a.first < b.first;
            });
        } else {
            std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
                if (a.second != b.second) return a.second > b.second;
                return a.first < b.first;
            });
        }

        int limit = 0;
        switch (kind_) {
            case MapKind::Warehouse: limit = 28; break;
            case MapKind::City: limit = 18; break;
            case MapKind::Game: limit = 12; break;
            default: limit = 8; break;
        }
        if (variant_has_token("sourcecache_more"))
            limit *= 2;
        else if (variant_has_token("sourcecache_less"))
            limit = std::max(4, limit / 2);

        for (const auto& item : ranked) {
            if (limit <= 0 || deadline.expired())
                break;
            if (is_source_cached(item.first))
                continue;
            if (ensure_source_cached(item.first, deadline))
                --limit;
        }
    }

    int warehouse_distance_estimate(int a, int b) const
    {
        const int r1 = a / cols_, c1 = a % cols_;
        const int r2 = b / cols_, c2 = b % cols_;
        int best = std::abs(r1 - r2) + std::abs(c1 - c2);

        for (int r : open_rows_) {
            best = std::min(best, std::abs(r1 - r) + std::abs(r2 - r) + std::abs(c1 - c2));
        }
        for (int c : open_cols_) {
            best = std::min(best, std::abs(c1 - c) + std::abs(c2 - c) + std::abs(r1 - r2));
        }
        return best;
    }

    bool initialized_ = false;
    std::string signature_;
    int rows_ = 0;
    int cols_ = 0;
    std::string map_name_;
    MapKind kind_ = MapKind::Generic;

    std::vector<int> free_locs_;
    std::vector<int> loc_to_vid_;
    std::vector<std::array<int, 4>> neighbors_;
    std::vector<int> degree_;
    std::vector<int> cell_risk_;

    std::vector<int> component_of_loc_;
    std::vector<int> component_sizes_;
    int largest_component_ = -1;

    std::vector<int> region_of_loc_;
    int region_count_ = 0;
    int region_rows_ = 1;
    int region_cols_ = 1;

    std::vector<int> resource_of_loc_;
    std::vector<int> resource_sizes_;

    std::vector<uint16_t> exact_dist_;
    bool exact_complete_ = false;
    std::vector<uint16_t> safe_dist_;
    bool safe_complete_ = false;
    std::vector<int> separator_risk_;
    std::vector<int> flow_risk_;

    std::vector<int> landmark_vids_;
    std::vector<std::vector<uint16_t>> landmark_dist_;
    std::unordered_map<int, std::vector<uint16_t>> source_cache_;
    std::vector<int> source_cache_order_;

    std::vector<int> open_rows_;
    std::vector<int> open_cols_;
};

PreprocessData g_data;
std::mutex g_mutex;

struct SchedulerMemory {
    std::unordered_map<int, CachedTask> task_cache;
    std::string signature;
};

SchedulerMemory g_sched;

CachedTask make_task_cache(const Task& task)
{
    CachedTask c;
    c.idx = task.idx_next_loc;
    if (task.idx_next_loc >= 0 && task.idx_next_loc < static_cast<int>(task.locations.size())) {
        c.first = task.locations[task.idx_next_loc];
        c.last = task.locations.back();
        c.component = g_data.component(c.first);
        c.first_region = g_data.region(c.first);
        c.last_region = g_data.region(c.last);
        c.internal_cost = g_data.task_internal_cost(task);
        c.internal_safe_cost = g_data.task_internal_safe_cost(task);
        c.endpoint_risk = g_data.risk(c.first) + g_data.risk(c.last);
    }
    return c;
}

const CachedTask& get_task_cache(const Task& task)
{
    auto it = g_sched.task_cache.find(task.task_id);
    if (it == g_sched.task_cache.end() || it->second.idx != task.idx_next_loc) {
        CachedTask c = make_task_cache(task);
        auto res = g_sched.task_cache.insert_or_assign(task.task_id, c);
        return res.first->second;
    }
    return it->second;
}

int orientation_penalty_to_first(const State& s, int first, const SharedEnvironment* env)
{
    if (first < 0 || s.location < 0 || s.location == first || env == nullptr)
        return 0;
    const int r1 = s.location / env->cols, c1 = s.location % env->cols;
    const int r2 = first / env->cols, c2 = first % env->cols;
    int desired = s.orientation;
    if (std::abs(c2 - c1) >= std::abs(r2 - r1)) {
        desired = (c2 >= c1) ? 0 : 2;
    } else {
        desired = (r2 >= r1) ? 1 : 3;
    }
    int diff = std::abs(s.orientation - desired);
    diff = std::min(diff, 4 - diff);
    return diff;
}

const State& usable_agent_state(const SharedEnvironment* env, int agent)
{
    if (use_system_state_for_assignment() &&
        env->system_states.size() > static_cast<size_t>(agent) &&
        env->system_states[agent].location >= 0)
        return env->system_states[agent];
    return env->curr_states[agent];
}

int base_score_agent_task(const SharedEnvironment* env, int agent, const Task& task)
{
    if (env == nullptr || agent < 0 || agent >= env->num_of_agents)
        return INF;
    if (task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size()))
        return INF;

    const CachedTask& tc = get_task_cache(task);
    const State& s = usable_agent_state(env, agent);
    if (s.location < 0 || tc.first < 0)
        return INF;

    int d0 = g_data.distance(s.location, tc.first);
    if (d0 >= INF / 2)
        return INF;

    int score = d0;
    if (use_bottleneck_cost()) {
        const int sd0 = g_data.safe_distance(s.location, tc.first);
        if (sd0 < INF / 2 && sd0 > d0) {
            int extra = sd0 - d0;
            switch (g_data.kind()) {
                case MapKind::Maze: score += std::min(120, extra); break;
                case MapKind::Room: score += std::min(80, extra / 2); break;
                case MapKind::Random: score += std::min(30, extra / 4); break;
                default: score += std::min(40, extra / 3); break;
            }
        }
    }

    if (use_task_internal_cost()) {
        score += tc.internal_cost;
        if (use_bottleneck_cost() && tc.internal_safe_cost > tc.internal_cost) {
            const int extra = tc.internal_safe_cost - tc.internal_cost;
            switch (g_data.kind()) {
                case MapKind::Maze: score += std::min(100, extra); break;
                case MapKind::Room: score += std::min(60, extra / 2); break;
                case MapKind::Random: score += std::min(20, extra / 5); break;
                default: score += std::min(30, extra / 4); break;
            }
        }
    }

    // Turn actions are real actions; add a small but useful orientation correction.
    bool apply_orientation = use_orientation_cost();
    if (scheduler_variant() == "smart" && g_data.kind() == MapKind::Random)
        apply_orientation = false;
    if (apply_orientation)
        score += orientation_penalty_to_first(s, tc.first, env);

    // If the planner prediction is ahead of physical execution, avoid making
    // already-lagging robots attractive for new tasks.
    if (use_delay_cost() && env->curr_states.size() > static_cast<size_t>(agent) && env->curr_states[agent].location >= 0 &&
        env->curr_states[agent].location != s.location) {
        int lag = g_data.distance(s.location, env->curr_states[agent].location);
        if (lag >= INF / 2)
            lag = manhattan_raw(s.location, env->curr_states[agent].location, env->cols);
        score += std::min(50, lag);
    }

    if (use_delay_cost() && s.delay.inDelay) {
        const int denom = std::max(1, env->max_counter);
        const int max_delay = std::max(0, s.delay.maxDelay);
        score += 3 + max_delay / denom;
    }

    return score;
}

int map_specific_penalty(const SharedEnvironment* env,
                         int agent,
                         const Task& task,
                         const CachedTask& tc,
                         const std::vector<int>& region_load)
{
    int penalty = 0;
    if (!use_map_penalty_cost())
        return penalty;
    const MapKind k = g_data.kind();
    const int nfree = std::max(1, g_data.free_count());
    const int density_milli = env ? (env->num_of_agents * 1000 / nfree) : 0;

    switch (k) {
        case MapKind::Maze:
            penalty += (use_bottleneck_cost() ? 4 : 3) * tc.endpoint_risk;
            if (use_region_penalty_cost() && tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                penalty += region_load[tc.first_region] * (2 + density_milli / 10);
            break;
        case MapKind::Room:
            penalty += use_bottleneck_cost() ? (tc.endpoint_risk * 3) / 2 : tc.endpoint_risk;
            if (use_region_penalty_cost() && tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                penalty += region_load[tc.first_region] * (1 + density_milli / 20);
            break;
        case MapKind::Warehouse:
            if (tc.first >= 0 && env != nullptr && agent >= 0) {
                const State& s = usable_agent_state(env, agent);
                const int c1 = s.location % env->cols;
                const int c2 = tc.first % env->cols;
                // Discourage gratuitous cross-warehouse jumps when many local tasks exist.
                penalty += std::abs(c1 - c2) / 25;
            }
            if (use_region_penalty_cost() && tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                penalty += region_load[tc.first_region] / 3;
            break;
        case MapKind::City:
        case MapKind::Game:
            penalty += tc.endpoint_risk;
            if (use_region_penalty_cost() && tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                penalty += region_load[tc.first_region] / 2;
            break;
        case MapKind::Iron:
            if (use_region_penalty_cost() && tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                penalty += region_load[tc.first_region] / 4;
            break;
        default:
            break;
    }

    if (task.agent_assigned >= 0 && task.agent_assigned != agent)
        penalty += 4; // stealing an unopened task is allowed, but avoid churn.
    return penalty;
}

int choose_bin_size(MapKind k)
{
    switch (k) {
        case MapKind::Maze: return 8;
        case MapKind::Room: return 16;
        case MapKind::Random: return 16;
        case MapKind::Warehouse: return 25;
        case MapKind::City: return 32;
        case MapKind::Game: return 64;
        case MapKind::Iron: return 96;
        default: return 32;
    }
}

long long edge_key(int cost, int agent, int task_id)
{
    const uint32_t h = static_cast<uint32_t>(agent * 73856093u) ^ static_cast<uint32_t>(task_id * 19349663u);
    return static_cast<long long>(std::max(0, cost)) * 1024LL + static_cast<int>(h & 1023u);
}

void keep_top_k(std::vector<Edge>& local, int k)
{
    if (static_cast<int>(local.size()) <= k) {
        std::sort(local.begin(), local.end(), [](const Edge& a, const Edge& b){ return a.key < b.key; });
        return;
    }
    std::nth_element(local.begin(), local.begin() + k, local.end(),
                     [](const Edge& a, const Edge& b){ return a.key < b.key; });
    local.resize(k);
    std::sort(local.begin(), local.end(), [](const Edge& a, const Edge& b){ return a.key < b.key; });
}

} // namespace

MapKind classify_map_kind(const std::string& map_name)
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

const char* map_kind_name(MapKind kind)
{
    switch (kind) {
        case MapKind::Maze: return "maze";
        case MapKind::Room: return "room";
        case MapKind::Random: return "random";
        case MapKind::City: return "city";
        case MapKind::Warehouse: return "warehouse";
        case MapKind::Game: return "game";
        case MapKind::Iron: return "iron";
        default: return "generic";
    }
}

void initialize_preprocessing(SharedEnvironment* env, int time_limit_ms)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    g_data.initialize(env, std::max(1, time_limit_ms));
    if (env != nullptr) {
        const std::string sig = env->map_name + ":" + std::to_string(env->rows) + "x" + std::to_string(env->cols);
        if (g_sched.signature != sig) {
            g_sched.task_cache.clear();
            g_sched.signature = sig;
        }
    }
}

bool preprocessing_ready()
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.ready();
}

MapKind map_kind()
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.kind();
}

int map_distance(int source, int target)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.distance(source, target);
}

int map_component(int location)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.component(location);
}

int map_region(int location)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.region(location);
}

int map_degree(int location)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.degree(location);
}

int map_risk(int location)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.risk(location);
}

int map_resource(int location)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.resource(location);
}

int map_resource_size(int resource_id)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.resource_size(resource_id);
}

int remaining_task_cost(const Task& task)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_data.task_internal_cost(task);
}

int score_agent_task(const SharedEnvironment* env, int agent, const Task& task)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return base_score_agent_task(env, agent, task);
}

bool smart_schedule_plan(int time_limit_ms,
                         std::vector<int>& proposed_schedule,
                         SharedEnvironment* env,
                         SchedulerStats* stats)
{
    if (env == nullptr || env->num_of_agents <= 0)
        return false;

    initialize_preprocessing(env, std::max(1, std::min(time_limit_ms, 100)));
    Deadline deadline(std::max(1, time_limit_ms));

    const int n = env->num_of_agents;
    if (proposed_schedule.size() != static_cast<size_t>(n))
        proposed_schedule.assign(n, -1);

    std::vector<char> fixed_agent(n, 0);
    std::vector<char> candidate_agent(n, 0);
    std::unordered_set<int> used_tasks;
    used_tasks.reserve(env->task_pool.size() * 2 + 16);

    std::vector<int> region_load(std::max(1, g_data.region_count()), 0);

    for (int a = 0; a < n; a++) {
        int cur = -1;
        if (env->curr_task_schedule.size() > static_cast<size_t>(a))
            cur = env->curr_task_schedule[a];

        // Important: planning runs concurrently with execution/task updates.
        // For agents that already have an assignment, preserve the shared
        // schedule entry instead of rewriting it from the stale planning
        // snapshot. This mirrors the starter scheduler and avoids re-proposing
        // tasks that may finish while this planning call is still running.
        if (cur >= 0) {
            auto it = env->task_pool.find(cur);
            if (it != env->task_pool.end()) {
                fixed_agent[a] = 1;
                used_tasks.insert(cur);
                const CachedTask& tc = get_task_cache(it->second);
                if (tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                    region_load[tc.first_region]++;
                continue;
            }
        }

        proposed_schedule[a] = -1;
        candidate_agent[a] = 1;
    }

    std::vector<int> candidate_agents;
    candidate_agents.reserve(n);
    for (int a = 0; a < n; a++) {
        if (candidate_agent[a])
            candidate_agents.push_back(a);
    }

    std::vector<int> tasks;
    tasks.reserve(env->task_pool.size());
    for (const auto& kv : env->task_pool) {
        const Task& t = kv.second;
        if (used_tasks.find(t.task_id) != used_tasks.end())
            continue;
        if (t.idx_next_loc < 0 || t.idx_next_loc >= static_cast<int>(t.locations.size()))
            continue;
        // Only tasks that are not currently assigned are offered to free agents.
        // Reassignment of unopened tasks is legal, but unsafe with the current
        // asynchronous planner/simulator data race unless we add a stronger
        // commit protocol; keep this first patch conservative.
        if (t.idx_next_loc > 0 || t.agent_assigned >= 0)
            continue;
        const CachedTask& tc = get_task_cache(t);
        if (tc.first < 0 || tc.component < 0)
            continue;
        tasks.push_back(t.task_id);
    }

    if (!tasks.empty() && !deadline.expired()) {
        const size_t old_cache_size = g_sched.task_cache.size();
        g_data.prime_sources_for_tasks(env, tasks, deadline);
        // Task internal costs may have been computed before source-specific exact BFS tables existed.
        // Recompute them so warehouse/city/orz assignment uses the improved oracle immediately.
        if (g_sched.task_cache.size() != old_cache_size || g_data.kind() == MapKind::Warehouse ||
            g_data.kind() == MapKind::City || g_data.kind() == MapKind::Game) {
            g_sched.task_cache.clear();
        }
    }

    if (stats) {
        stats->candidate_agents = static_cast<int>(candidate_agents.size());
        stats->candidate_tasks = static_cast<int>(tasks.size());
    }

    if (candidate_agents.empty() || tasks.empty())
        return true;

    const long long pair_count = static_cast<long long>(candidate_agents.size()) * static_cast<long long>(tasks.size());
    const bool exact_or_small = g_data.exact_ready() || pair_count <= 2500000LL;
    int K = 24;
    switch (g_data.kind()) {
        case MapKind::Maze:
        case MapKind::Room:
        case MapKind::Random:
            K = 48;
            break;
        case MapKind::Warehouse:
        case MapKind::City:
        case MapKind::Game:
            K = 32;
            break;
        case MapKind::Iron:
            K = 20;
            break;
        default:
            K = 24;
            break;
    }

    // Empirical tuning: small/open maps often prefer a smaller candidate set, because
    // the saved time goes directly to the anytime planner and avoids many near-tie
    // assignment swaps.  Keep this as the default for smart mode, while exposing
    // large_k/small_k tokens for ablation.
    if (variant_is("smart")) {
        if (g_data.kind() == MapKind::Maze || g_data.kind() == MapKind::Random)
            K = std::max(8, K / 2);
    }

    if (variant_has_token("small_k") || variant_has_token("smallk"))
        K = std::max(8, K / 2);
    else if (variant_has_token("large_k") || variant_has_token("largek"))
        K = std::min(96, K * 2);

    std::vector<Edge> edges;
    edges.reserve(std::min<long long>(pair_count, static_cast<long long>(candidate_agents.size()) * K));

    auto score_edge = [&](int agent, int task_id) -> Edge {
        Edge e;
        e.agent = agent;
        e.task_id = task_id;
        auto it = env->task_pool.find(task_id);
        if (it == env->task_pool.end()) {
            e.cost = INF;
            e.key = edge_key(INF, agent, task_id);
            return e;
        }
        const Task& task = it->second;
        const CachedTask& tc = get_task_cache(task);
        int score = base_score_agent_task(env, agent, task);
        if (score < INF / 2) {
            score += map_specific_penalty(env, agent, task, tc, region_load);
            int cur = (env->curr_task_schedule.size() > static_cast<size_t>(agent)) ? env->curr_task_schedule[agent] : -1;
            if (cur == task_id)
                score = std::max(0, score - 8); // keep good unfinished assignments stable.
        }
        e.cost = score;
        e.key = edge_key(score, agent, task_id);
        return e;
    };

    if (exact_or_small) {
        int processed = 0;
        for (int agent : candidate_agents) {
            if ((processed++ & 15) == 0 && deadline.expired())
                break;
            std::vector<Edge> local;
            local.reserve(std::min<int>(static_cast<int>(tasks.size()), K * 4));
            for (int task_id : tasks) {
                Edge e = score_edge(agent, task_id);
                if (e.cost < INF / 2)
                    local.push_back(e);
            }
            keep_top_k(local, K);
            edges.insert(edges.end(), local.begin(), local.end());
        }
    } else {
        const int bin_size = choose_bin_size(g_data.kind());
        const int bin_rows = (env->rows + bin_size - 1) / bin_size;
        const int bin_cols = (env->cols + bin_size - 1) / bin_size;
        std::vector<std::vector<int>> bins(static_cast<size_t>(bin_rows) * bin_cols);
        for (int task_id : tasks) {
            const Task& t = env->task_pool.at(task_id);
            const CachedTask& tc = get_task_cache(t);
            if (tc.first < 0)
                continue;
            int br = std::min(bin_rows - 1, (tc.first / env->cols) / bin_size);
            int bc = std::min(bin_cols - 1, (tc.first % env->cols) / bin_size);
            bins[static_cast<size_t>(br) * bin_cols + bc].push_back(task_id);
        }

        int processed = 0;
        for (int agent : candidate_agents) {
            if ((processed++ & 31) == 0 && deadline.expired())
                break;

            const State& s = usable_agent_state(env, agent);
            if (s.location < 0)
                continue;
            int ar = std::min(bin_rows - 1, (s.location / env->cols) / bin_size);
            int ac = std::min(bin_cols - 1, (s.location % env->cols) / bin_size);
            std::vector<Edge> local;
            local.reserve(K * 4);

            auto add_task = [&](int task_id) {
                Edge e = score_edge(agent, task_id);
                if (e.cost < INF / 2)
                    local.push_back(e);
            };

            // Always include current unopened task as a candidate to prevent churn.
            int cur = (env->curr_task_schedule.size() > static_cast<size_t>(agent)) ? env->curr_task_schedule[agent] : -1;
            if (cur >= 0) {
                auto it = env->task_pool.find(cur);
                if (it != env->task_pool.end() && it->second.idx_next_loc == 0)
                    add_task(cur);
            }

            const int max_radius = std::max(bin_rows, bin_cols);
            for (int rad = 0; rad <= max_radius && static_cast<int>(local.size()) < K * 4; rad++) {
                int rmin = std::max(0, ar - rad), rmax = std::min(bin_rows - 1, ar + rad);
                int cmin = std::max(0, ac - rad), cmax = std::min(bin_cols - 1, ac + rad);
                for (int br = rmin; br <= rmax; br++) {
                    for (int bc = cmin; bc <= cmax; bc++) {
                        if (rad > 0 && std::max(std::abs(br - ar), std::abs(bc - ac)) != rad)
                            continue;
                        for (int task_id : bins[static_cast<size_t>(br) * bin_cols + bc]) {
                            add_task(task_id);
                        }
                    }
                }
            }

            keep_top_k(local, K);
            edges.insert(edges.end(), local.begin(), local.end());
        }
    }

    if (stats)
        stats->generated_edges = static_cast<int>(edges.size());

    if (edges.empty())
        return true;

    std::sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) {
        if (a.key != b.key) return a.key < b.key;
        if (a.agent != b.agent) return a.agent < b.agent;
        return a.task_id < b.task_id;
    });

    std::vector<char> agent_done(n, 0);
    for (int a = 0; a < n; a++)
        agent_done[a] = fixed_agent[a];

    auto commit_edge = [&](const Edge& e, int& assigned) {
        if (e.cost >= INF / 2)
            return false;
        if (e.agent < 0 || e.agent >= n || agent_done[e.agent])
            return false;
        if (used_tasks.find(e.task_id) != used_tasks.end())
            return false;

        proposed_schedule[e.agent] = e.task_id;
        agent_done[e.agent] = 1;
        used_tasks.insert(e.task_id);
        assigned++;

        auto it = env->task_pool.find(e.task_id);
        if (it != env->task_pool.end()) {
            const CachedTask& tc = get_task_cache(it->second);
            if (tc.first_region >= 0 && tc.first_region < static_cast<int>(region_load.size()))
                region_load[tc.first_region]++;
        }
        return true;
    };

    int assigned = 0;
    if (use_auction_assignment()) {
        std::vector<std::vector<Edge>> by_agent(n);
        std::unordered_map<int, int> task_to_idx;
        task_to_idx.reserve(tasks.size() * 2 + 1);
        std::vector<int> idx_to_task;
        idx_to_task.reserve(tasks.size());
        for (int task_id : tasks) {
            if (used_tasks.find(task_id) != used_tasks.end())
                continue;
            int idx = static_cast<int>(idx_to_task.size());
            task_to_idx.emplace(task_id, idx);
            idx_to_task.push_back(task_id);
        }

        for (const Edge& e : edges) {
            if (e.agent < 0 || e.agent >= n || e.cost >= INF / 2 || agent_done[e.agent])
                continue;
            auto it = task_to_idx.find(e.task_id);
            if (it == task_to_idx.end())
                continue;
            by_agent[e.agent].push_back(e);
        }
        for (int a : candidate_agents) {
            auto& local = by_agent[a];
            if (!local.empty()) {
                std::sort(local.begin(), local.end(), [](const Edge& x, const Edge& y) {
                    if (x.cost != y.cost) return x.cost < y.cost;
                    return x.key < y.key;
                });
                if (static_cast<int>(local.size()) > K)
                    local.resize(K);
            }
        }

        const int m = static_cast<int>(idx_to_task.size());
        std::vector<long long> price(m, 0);
        std::vector<int> task_owner(m, -1);
        std::vector<int> agent_task(n, -1);
        std::deque<int> active;
        std::vector<char> in_active(n, 0);
        for (int a : candidate_agents) {
            if (!agent_done[a] && !by_agent[a].empty()) {
                active.push_back(a);
                in_active[a] = 1;
            }
        }

        const int max_rounds = std::max(1, static_cast<int>(active.size()) * std::max(3, std::min(12, K / 4)));
        int rounds = 0;
        while (!active.empty() && rounds++ < max_rounds && !deadline.expired()) {
            int a = active.front();
            active.pop_front();
            in_active[a] = 0;
            if (agent_done[a] || by_agent[a].empty())
                continue;

            long long best = std::numeric_limits<long long>::max();
            long long second = std::numeric_limits<long long>::max();
            int best_task_idx = -1;
            Edge best_edge;
            for (const Edge& e : by_agent[a]) {
                auto it = task_to_idx.find(e.task_id);
                if (it == task_to_idx.end())
                    continue;
                int tidx = it->second;
                long long adjusted = static_cast<long long>(e.cost) + price[tidx];
                if (adjusted < best || (adjusted == best && e.key < best_edge.key)) {
                    second = best;
                    best = adjusted;
                    best_task_idx = tidx;
                    best_edge = e;
                } else if (adjusted < second) {
                    second = adjusted;
                }
            }
            if (best_task_idx < 0)
                continue;
            if (second == std::numeric_limits<long long>::max())
                second = best + 1000;
            long long bid = std::max<long long>(1, second - best + 1);
            price[best_task_idx] += bid;

            int displaced = task_owner[best_task_idx];
            if (displaced >= 0 && displaced != a) {
                agent_task[displaced] = -1;
                if (!in_active[displaced] && !agent_done[displaced]) {
                    active.push_back(displaced);
                    in_active[displaced] = 1;
                }
            }
            task_owner[best_task_idx] = a;
            agent_task[a] = best_task_idx;
        }

        // Commit auction winners in increasing original cost so partial auctions stay conservative.
        std::vector<Edge> winners;
        winners.reserve(candidate_agents.size());
        for (int a : candidate_agents) {
            int tidx = (a >= 0 && a < n) ? agent_task[a] : -1;
            if (tidx < 0 || tidx >= m)
                continue;
            if (task_owner[tidx] != a)
                continue;
            int task_id = idx_to_task[tidx];
            const auto& local = by_agent[a];
            auto it = std::find_if(local.begin(), local.end(), [&](const Edge& e){ return e.task_id == task_id; });
            if (it != local.end())
                winners.push_back(*it);
        }
        std::sort(winners.begin(), winners.end(), [](const Edge& x, const Edge& y) {
            if (x.cost != y.cost) return x.cost < y.cost;
            if (x.agent != y.agent) return x.agent < y.agent;
            return x.task_id < y.task_id;
        });
        for (const Edge& e : winners)
            commit_edge(e, assigned);
    } else if (use_regret_assignment()) {
        std::vector<std::vector<Edge>> by_agent(n);
        for (const Edge& e : edges) {
            if (e.agent >= 0 && e.agent < n && e.cost < INF / 2)
                by_agent[e.agent].push_back(e);
        }
        struct AgentOrder {
            int agent = -1;
            int regret = -1;
            int best_cost = INF;
        };
        std::vector<AgentOrder> order;
        order.reserve(candidate_agents.size());
        for (int a : candidate_agents) {
            auto& local = by_agent[a];
            if (local.empty())
                continue;
            std::sort(local.begin(), local.end(), [](const Edge& x, const Edge& y) {
                if (x.cost != y.cost) return x.cost < y.cost;
                return x.key < y.key;
            });
            const int best = local[0].cost;
            const int second = local.size() >= 2 ? local[1].cost : best + 100000;
            order.push_back({a, std::min(100000, second - best), best});
        }
        std::sort(order.begin(), order.end(), [](const AgentOrder& x, const AgentOrder& y) {
            if (x.regret != y.regret) return x.regret > y.regret;
            if (x.best_cost != y.best_cost) return x.best_cost < y.best_cost;
            return x.agent < y.agent;
        });
        for (const AgentOrder& ao : order) {
            if (deadline.expired())
                break;
            if (ao.agent < 0 || ao.agent >= n || agent_done[ao.agent])
                continue;
            for (const Edge& e : by_agent[ao.agent]) {
                if (commit_edge(e, assigned))
                    break;
            }
        }
    } else {
        for (const Edge& e : edges) {
            commit_edge(e, assigned);
        }
    }

    if (stats)
        stats->assigned_agents = assigned;

    return true;
}

void warm_default_planner_heuristics(SharedEnvironment* env, int time_limit_ms)
{
    if (env == nullptr || time_limit_ms <= 0)
        return;

    std::lock_guard<std::mutex> lock(g_mutex);
    if (!g_data.ready() || !g_data.exact_ready())
        return;

    Deadline deadline(time_limit_ms);
    std::unordered_set<int> goals;
    goals.reserve(env->goal_locations.size() * 2 + 16);
    for (const auto& gls : env->goal_locations) {
        if (!gls.empty()) {
            int g = gls.front().first;
            if (g >= 0)
                goals.insert(g);
        }
    }

    for (int goal : goals) {
        if (deadline.expired())
            break;
        if (DefaultPlanner::global_heuristictable.find(goal) != DefaultPlanner::global_heuristictable.end() &&
            !DefaultPlanner::global_heuristictable[goal].empty()) {
            continue;
        }

        int goal_vid = -1;
        const auto& free_locs = g_data.free_locs();
        // Small maps only, so a linear lookup is acceptable and avoids exposing internals.
        for (int vid = 0; vid < static_cast<int>(free_locs.size()); vid++) {
            if (free_locs[vid] == goal) {
                goal_vid = vid;
                break;
            }
        }
        if (goal_vid < 0)
            continue;

        DefaultPlanner::HeuristicTable ht;
        ht.htable.reserve(free_locs.size() * 2);
        bool complete = true;
        for (int loc : free_locs) {
            if ((ht.htable.size() & 255u) == 0u && deadline.expired()) {
                complete = false;
                break;
            }
            int d = g_data.distance(goal, loc);
            if (d < INF / 2)
                ht.htable.emplace(loc, d);
        }

        if (complete) {
            DefaultPlanner::global_heuristictable.insert_or_assign(goal, std::move(ht));
        }
    }
}

} // namespace LORR
