// Efficiency measurement: corridor-load-aware scheduling on REAL warehouse map.
// Compares greedy (no corridor penalty) vs corridor-load-aware assignment.
// Measures: max corridor load, corridor load distribution, assignment distance.
//
// Build: g++ -std=c++17 -O2 -o corridor_load_realmap_efficiency_test \
//        tests/corridor_load_realmap_efficiency_test.cpp
// Run:   ./corridor_load_realmap_efficiency_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <random>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <chrono>

struct Grid {
    int rows = 0, cols = 0;
    std::vector<int> map;
    std::vector<int> cell_corridor;
    int num_corridors = 0;

    bool load_map(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line);
        std::getline(f, line); rows = std::stoi(line.substr(7));
        std::getline(f, line); cols = std::stoi(line.substr(6));
        std::getline(f, line);
        map.assign(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < static_cast<int>(line.size()); c++)
                map[r * cols + c] = (line[c] == '.' || line[c] == 'G') ? 0 : 1;
        }
        return true;
    }

    std::vector<int> neighbors(int loc) const {
        std::vector<int> nbs;
        int r = loc / cols, c = loc % cols;
        if (r > 0 && map[(r-1)*cols+c] == 0) nbs.push_back((r-1)*cols+c);
        if (r < rows-1 && map[(r+1)*cols+c] == 0) nbs.push_back((r+1)*cols+c);
        if (c > 0 && map[r*cols+c-1] == 0) nbs.push_back(r*cols+c-1);
        if (c < cols-1 && map[r*cols+c+1] == 0) nbs.push_back(r*cols+c+1);
        return nbs;
    }

    int degree(int loc) const { return static_cast<int>(neighbors(loc).size()); }

    void extract_corridors() {
        cell_corridor.assign(rows * cols, -1);
        std::vector<bool> visited(rows * cols, false);
        int cid = 0;
        for (int i = 0; i < rows * cols; i++) {
            if (map[i] == 1 || visited[i] || degree(i) != 2) continue;
            std::queue<int> q; q.push(i); visited[i] = true;
            while (!q.empty()) {
                int cur = q.front(); q.pop();
                cell_corridor[cur] = cid;
                for (int nb : neighbors(cur))
                    if (!visited[nb] && map[nb] == 0 && degree(nb) == 2)
                        { visited[nb] = true; q.push(nb); }
            }
            cid++;
        }
        num_corridors = cid;
    }

    int bfs_dist(int s, int g) const {
        if (s == g) return 0;
        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q; q.push(s); dist[s] = 0;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == g) return dist[g];
            for (int nb : neighbors(cur))
                if (dist[nb] < 0) { dist[nb] = dist[cur] + 1; q.push(nb); }
        }
        return dist[g];
    }

    std::vector<int> passable_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++)
            if (map[i] == 0) cells.push_back(i);
        return cells;
    }

    std::vector<int> endpoint_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++) {
            if (map[i] != 0) continue;
            int r = i / cols, c = i % cols;
            bool adj = false;
            if (r > 0 && map[(r-1)*cols+c] == 1) adj = true;
            if (r < rows-1 && map[(r+1)*cols+c] == 1) adj = true;
            if (c > 0 && map[r*cols+c-1] == 1) adj = true;
            if (c < cols-1 && map[r*cols+c+1] == 1) adj = true;
            if (adj) cells.push_back(i);
        }
        return cells;
    }

    // Corridors adjacent to a cell
    std::vector<int> corridors_near(int loc) const {
        std::vector<int> cors;
        if (cell_corridor[loc] >= 0) cors.push_back(cell_corridor[loc]);
        for (int nb : neighbors(loc)) {
            int c = cell_corridor[nb];
            if (c >= 0) {
                bool dup = false;
                for (int e : cors) if (e == c) { dup = true; break; }
                if (!dup) cors.push_back(c);
            }
        }
        return cors;
    }
};

// Corridor load tracker (same as in TaskScheduler.cpp)
struct CorridorLoadTracker {
    std::vector<int> committed;
    int n = 0;
    void init(int num) { n = num; committed.assign(num, 0); }
    void reset() { std::fill(committed.begin(), committed.end(), 0); }
    void commit(int c) { if (c >= 0 && c < n) committed[c]++; }
    int load(int c) const { return (c >= 0 && c < n) ? committed[c] : 0; }
};

static float cor_penalty(const CorridorLoadTracker& t, const std::vector<int>& cors,
                          float w, int cap, float mx) {
    if (w <= 0.0f) return 0.0f;
    float p = 0.0f;
    for (int c : cors) {
        int l = t.load(c);
        if (l > cap) p += std::sqrt(static_cast<float>(l - cap));
    }
    return std::min(w * p, mx);
}

struct Result {
    float avg_dist;
    int max_corridor_load;
    float avg_corridor_load;
    int overloaded_corridors; // load > 5
    std::map<int, int> load_hist;
};

struct ChosenAssignment {
    int agent_loc;
    int task_loc;
};

struct ProxyVsPathResult {
    float avg_path_corridors = 0.0f;
    float avg_proxy_corridors = 0.0f;
    float avg_recall = 0.0f;
    int assignments_using_corridors = 0;
    int proxy_missed_all = 0;
    int max_actual_load = 0;
    int max_proxy_load = 0;
};

// Corridors on BFS path from agent to task
static std::unordered_set<int> corridors_on_path(const Grid& grid, int agent_loc, int task_loc) {
    std::unordered_set<int> cors;
    if (agent_loc == task_loc) return cors;
    // BFS path
    std::vector<int> parent(grid.rows * grid.cols, -1);
    std::queue<int> q; q.push(agent_loc); parent[agent_loc] = agent_loc;
    while (!q.empty()) {
        int cur = q.front(); q.pop();
        if (cur == task_loc) break;
        for (int nb : grid.neighbors(cur))
            if (parent[nb] < 0) { parent[nb] = cur; q.push(nb); }
    }
    if (parent[task_loc] < 0) return cors;
    for (int c = task_loc; c != agent_loc; c = parent[c]) {
        int cor = grid.cell_corridor[c];
        if (cor >= 0) cors.insert(cor);
    }
    return cors;
}

static std::vector<ChosenAssignment> choose_assignments(
    const Grid& grid,
    const std::vector<int>& agent_locs,
    const std::vector<int>& task_locs,
    bool use_penalty,
    float weight = 3.0f,
    int cap = 2,
    float max_pen = 10.0f) {
    CorridorLoadTracker tracker;
    tracker.init(grid.num_corridors);

    std::vector<bool> taken(task_locs.size(), false);
    std::vector<ChosenAssignment> assignments;
    assignments.reserve(agent_locs.size());

    for (size_t a = 0; a < agent_locs.size(); a++) {
        int best = -1;
        float best_score = 1e9f;

        for (size_t t = 0; t < task_locs.size(); t++) {
            if (taken[t]) continue;
            int d = grid.bfs_dist(agent_locs[a], task_locs[t]);
            if (d < 0) continue;
            float score = static_cast<float>(d);
            if (use_penalty) {
                auto cors = corridors_on_path(grid, agent_locs[a], task_locs[t]);
                std::vector<int> cors_vec(cors.begin(), cors.end());
                score += cor_penalty(tracker, cors_vec, weight, cap, max_pen);
            }
            if (score < best_score) {
                best_score = score;
                best = static_cast<int>(t);
            }
        }

        if (best < 0) continue;

        taken[best] = true;
        assignments.push_back({agent_locs[a], task_locs[best]});

        if (use_penalty) {
            auto cors = corridors_on_path(grid, agent_locs[a], task_locs[best]);
            for (int c : cors) tracker.commit(c);
        }
    }

    return assignments;
}

static ProxyVsPathResult analyze_proxy_vs_path(
    const Grid& grid,
    const std::vector<ChosenAssignment>& assignments) {
    ProxyVsPathResult result;
    CorridorLoadTracker actual;
    CorridorLoadTracker proxy;
    actual.init(grid.num_corridors);
    proxy.init(grid.num_corridors);

    for (const auto& assignment : assignments) {
        auto path_corridors = corridors_on_path(grid, assignment.agent_loc, assignment.task_loc);
        auto proxy_corridors = grid.corridors_near(assignment.task_loc);
        std::unordered_set<int> proxy_set(proxy_corridors.begin(), proxy_corridors.end());

        if (!path_corridors.empty()) {
            result.assignments_using_corridors++;
            result.avg_path_corridors += static_cast<float>(path_corridors.size());
            result.avg_proxy_corridors += static_cast<float>(proxy_corridors.size());

            int overlap = 0;
            for (int corridor : path_corridors) {
                if (proxy_set.count(corridor) > 0) overlap++;
                actual.commit(corridor);
            }

            result.avg_recall += static_cast<float>(overlap) /
                                 static_cast<float>(path_corridors.size());
            if (overlap == 0) result.proxy_missed_all++;
        }

        for (int corridor : proxy_corridors) proxy.commit(corridor);
    }

    if (result.assignments_using_corridors > 0) {
        result.avg_path_corridors /= static_cast<float>(result.assignments_using_corridors);
        result.avg_proxy_corridors /= static_cast<float>(result.assignments_using_corridors);
        result.avg_recall /= static_cast<float>(result.assignments_using_corridors);
    }

    for (int c = 0; c < grid.num_corridors; c++) {
        result.max_actual_load = std::max(result.max_actual_load, actual.load(c));
        result.max_proxy_load = std::max(result.max_proxy_load, proxy.load(c));
    }

    return result;
}

static Result run_assignment(const Grid& grid, const std::vector<int>& agent_locs,
                             const std::vector<int>& task_locs, bool use_penalty,
                             float weight = 3.0f, int cap = 2, float max_pen = 10.0f) {
    auto assignments = choose_assignments(
        grid, agent_locs, task_locs, use_penalty, weight, cap, max_pen);
    float total_dist = 0.0f;
    for (const auto& assignment : assignments)
        total_dist += static_cast<float>(grid.bfs_dist(assignment.agent_loc, assignment.task_loc));

    Result r;
    r.avg_dist = total_dist / std::max(1, static_cast<int>(assignments.size()));
    r.max_corridor_load = 0;
    float sum = 0;
    int used = 0;
    r.overloaded_corridors = 0;

    // Count actual corridor usage from BFS paths
    CorridorLoadTracker actual;
    actual.init(grid.num_corridors);
    for (const auto& assignment : assignments) {
        auto cors = corridors_on_path(grid, assignment.agent_loc, assignment.task_loc);
        for (int c : cors) actual.commit(c);
    }

    for (int c = 0; c < grid.num_corridors; c++) {
        int l = actual.load(c);
        if (l > 0) { used++; sum += l; }
        if (l > r.max_corridor_load) r.max_corridor_load = l;
        if (l > 5) r.overloaded_corridors++;
        int bucket;
        if (l == 0) continue;
        else if (l <= 2) bucket = 2;
        else if (l <= 5) bucket = 5;
        else if (l <= 10) bucket = 10;
        else bucket = 20;
        r.load_hist[bucket]++;
    }
    r.avg_corridor_load = used > 0 ? sum / used : 0;
    return r;
}

int main() {
    std::cout << "=== Corridor Load Efficiency Test (Real Warehouse Map) ===" << std::endl;

    Grid grid;
    if (!grid.load_map("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map!" << std::endl;
        return 1;
    }
    grid.extract_corridors();
    auto passable = grid.passable_cells();
    auto endpoints = grid.endpoint_cells();

    std::cout << "  Map: " << grid.rows << "x" << grid.cols
              << " corridors=" << grid.num_corridors
              << " endpoints=" << endpoints.size() << std::endl;

    // Run 5 trials with different random seeds
    int trials = 5;
    int n_agents = 200;

    float greedy_sum_max = 0, penalty_sum_max = 0;
    float greedy_sum_dist = 0, penalty_sum_dist = 0;
    float greedy_sum_overloaded = 0, penalty_sum_overloaded = 0;
    float proxy_sum_recall = 0.0f;
    float proxy_sum_miss_rate = 0.0f;
    float proxy_sum_actual_max = 0.0f;
    float proxy_sum_proxy_max = 0.0f;

    for (int trial = 0; trial < trials; trial++) {
        std::mt19937 rng(42 + trial);
        std::vector<int> agent_locs, task_locs;
        for (int i = 0; i < n_agents; i++)
            agent_locs.push_back(passable[rng() % passable.size()]);
        for (int i = 0; i < n_agents; i++)
            task_locs.push_back(endpoints[rng() % endpoints.size()]);

        auto greedy_assignments = choose_assignments(grid, agent_locs, task_locs, false);
        auto greedy = run_assignment(grid, agent_locs, task_locs, false);
        auto penalty = run_assignment(grid, agent_locs, task_locs, true, 3.0f, 2, 10.0f);
        auto proxy = analyze_proxy_vs_path(grid, greedy_assignments);

        greedy_sum_max += greedy.max_corridor_load;
        penalty_sum_max += penalty.max_corridor_load;
        greedy_sum_dist += greedy.avg_dist;
        penalty_sum_dist += penalty.avg_dist;
        greedy_sum_overloaded += greedy.overloaded_corridors;
        penalty_sum_overloaded += penalty.overloaded_corridors;
        proxy_sum_recall += proxy.avg_recall;
        proxy_sum_actual_max += static_cast<float>(proxy.max_actual_load);
        proxy_sum_proxy_max += static_cast<float>(proxy.max_proxy_load);
        if (proxy.assignments_using_corridors > 0) {
            proxy_sum_miss_rate += static_cast<float>(proxy.proxy_missed_all) /
                                   static_cast<float>(proxy.assignments_using_corridors);
        }

        if (trial == 0) {
            std::cout << std::endl << "  Trial 0 detail:" << std::endl;
            std::cout << "    Greedy: max_load=" << greedy.max_corridor_load
                      << " avg_load=" << std::setprecision(1) << greedy.avg_corridor_load
                      << " overloaded=" << greedy.overloaded_corridors
                      << " avg_dist=" << std::setprecision(1) << greedy.avg_dist << std::endl;
            std::cout << "    Penalty: max_load=" << penalty.max_corridor_load
                      << " avg_load=" << std::setprecision(1) << penalty.avg_corridor_load
                      << " overloaded=" << penalty.overloaded_corridors
                      << " avg_dist=" << std::setprecision(1) << penalty.avg_dist << std::endl;

            std::cout << "    Greedy histogram: ";
            for (auto& [b, c] : greedy.load_hist) std::cout << "≤" << b << ":" << c << " ";
            std::cout << std::endl;
            std::cout << "    Penalty histogram: ";
            for (auto& [b, c] : penalty.load_hist) std::cout << "≤" << b << ":" << c << " ";
            std::cout << std::endl;

            std::cout << "    Proxy vs path: avg_recall=" << std::setprecision(2)
                      << proxy.avg_recall
                      << " missed_all=" << proxy.proxy_missed_all
                      << "/" << proxy.assignments_using_corridors
                      << " max_proxy_load=" << proxy.max_proxy_load
                      << " max_actual_load=" << proxy.max_actual_load
                      << std::endl;
        }
    }

    std::cout << std::endl << "=== Average over " << trials << " trials (200 agents) ===" << std::endl;
    std::cout << std::fixed;
    std::cout << "  Greedy:  max_corridor_load=" << std::setprecision(1) << (greedy_sum_max / trials)
              << "  avg_dist=" << std::setprecision(1) << (greedy_sum_dist / trials)
              << "  overloaded=" << std::setprecision(1) << (greedy_sum_overloaded / trials)
              << std::endl;
    std::cout << "  Penalty: max_corridor_load=" << std::setprecision(1) << (penalty_sum_max / trials)
              << "  avg_dist=" << std::setprecision(1) << (penalty_sum_dist / trials)
              << "  overloaded=" << std::setprecision(1) << (penalty_sum_overloaded / trials)
              << std::endl;

    float load_reduction = (greedy_sum_max - penalty_sum_max) / std::max(1.0f, greedy_sum_max) * 100.0f;
    float dist_increase = (penalty_sum_dist - greedy_sum_dist) / std::max(1.0f, greedy_sum_dist) * 100.0f;

    std::cout << std::endl;
    std::cout << "  Max corridor load reduction: " << std::setprecision(0)
              << load_reduction << "%" << std::endl;
    std::cout << "  Distance increase: " << std::setprecision(1)
              << dist_increase << "%" << std::endl;
    std::cout << "  Proxy recall vs path corridors: " << std::setprecision(2)
              << (proxy_sum_recall / trials) << std::endl;
    std::cout << "  Proxy missed-all rate: " << std::setprecision(0)
              << (100.0f * proxy_sum_miss_rate / trials) << "%" << std::endl;
    std::cout << "  Proxy max load vs actual: "
              << std::setprecision(1) << (proxy_sum_proxy_max / trials)
              << " vs " << std::setprecision(1) << (proxy_sum_actual_max / trials)
              << std::endl;

    assert((proxy_sum_miss_rate / trials) > 0.2f);
    assert((proxy_sum_proxy_max / trials) < (proxy_sum_actual_max / trials));

    if (load_reduction > 10.0f) {
        std::cout << "  >>> SUCCESS: Corridor load significantly reduced" << std::endl;
        std::cout << "  >>> Expected STOP_TPG improvement: ~"
                  << std::setprecision(0) << (load_reduction * 0.3f) << "%" << std::endl;
    }

    return 0;
}
