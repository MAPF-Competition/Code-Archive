// Root cause diagnosis using the ACTUAL warehouse_small.map file.
// Reads the real map and measures structural constraints + scheduler behavior.
//
// Build: g++ -std=c++17 -O2 -o warehouse_realmap_diagnosis_test \
//        tests/warehouse_realmap_diagnosis_test.cpp
// Run:   ./warehouse_realmap_diagnosis_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <random>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>

struct Grid {
    int rows = 0, cols = 0;
    std::vector<int> map;  // 0=passable, 1=wall
    std::vector<int> cell_corridor;
    int num_corridors = 0;

    bool load_map(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line); // "type octile"
        std::getline(f, line); // "height N"
        rows = std::stoi(line.substr(7));
        std::getline(f, line); // "width N"
        cols = std::stoi(line.substr(6));
        std::getline(f, line); // "map"
        map.assign(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < static_cast<int>(line.size()); c++) {
                map[r * cols + c] = (line[c] == '.' || line[c] == 'G') ? 0 : 1;
            }
        }
        return true;
    }

    std::vector<int> get_neighbors(int loc) const {
        std::vector<int> nbs;
        int r = loc / cols, c = loc % cols;
        if (r > 0 && map[(r-1)*cols+c] == 0) nbs.push_back((r-1)*cols+c);
        if (r < rows-1 && map[(r+1)*cols+c] == 0) nbs.push_back((r+1)*cols+c);
        if (c > 0 && map[r*cols+c-1] == 0) nbs.push_back(r*cols+c-1);
        if (c < cols-1 && map[r*cols+c+1] == 0) nbs.push_back(r*cols+c+1);
        return nbs;
    }

    int degree(int loc) const {
        return static_cast<int>(get_neighbors(loc).size());
    }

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
                for (int nb : get_neighbors(cur)) {
                    if (!visited[nb] && map[nb] == 0 && degree(nb) == 2) {
                        visited[nb] = true; q.push(nb);
                    }
                }
            }
            cid++;
        }
        num_corridors = cid;
    }

    std::vector<int> bfs_path(int s, int g) const {
        if (s == g) return {s};
        std::vector<int> parent(rows * cols, -1);
        std::queue<int> q; q.push(s); parent[s] = s;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == g) break;
            for (int nb : get_neighbors(cur)) {
                if (parent[nb] < 0) { parent[nb] = cur; q.push(nb); }
            }
        }
        if (parent[g] < 0) return {};
        std::vector<int> path;
        for (int c = g; c != s; c = parent[c]) path.push_back(c);
        path.push_back(s);
        std::reverse(path.begin(), path.end());
        return path;
    }

    std::vector<int> passable_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++)
            if (map[i] == 0) cells.push_back(i);
        return cells;
    }

    // Endpoint cells: passable cells adjacent to a wall (shelf access points)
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
};

int main() {
    std::cout << "=== Warehouse Real-Map Congestion Diagnosis ===" << std::endl;

    Grid grid;
    if (!grid.load_map("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map!" << std::endl;
        return 1;
    }
    grid.extract_corridors();

    auto passable = grid.passable_cells();
    auto endpoints = grid.endpoint_cells();
    int corridor_cells = 0;
    for (int i = 0; i < grid.rows * grid.cols; i++)
        if (grid.cell_corridor[i] >= 0) corridor_cells++;

    std::cout << std::endl << "--- Map Structure ---" << std::endl;
    std::cout << "  size=" << grid.rows << "x" << grid.cols
              << " passable=" << passable.size()
              << " corridor_cells=" << corridor_cells
              << " (" << std::fixed << std::setprecision(1)
              << (100.0f * corridor_cells / passable.size()) << "%)"
              << " corridors=" << grid.num_corridors
              << " endpoints=" << endpoints.size() << std::endl;

    // Corridor length distribution
    std::unordered_map<int, int> cor_size;
    for (int i = 0; i < grid.rows * grid.cols; i++) {
        int c = grid.cell_corridor[i];
        if (c >= 0) cor_size[c]++;
    }
    float avg_cor_len = 0; int min_cor = INT_MAX, max_cor = 0;
    for (auto& [c, sz] : cor_size) {
        avg_cor_len += sz;
        if (sz < min_cor) min_cor = sz;
        if (sz > max_cor) max_cor = sz;
    }
    avg_cor_len /= std::max(1, static_cast<int>(cor_size.size()));
    std::cout << "  corridor_length: min=" << min_cor
              << " avg=" << std::setprecision(1) << avg_cor_len
              << " max=" << max_cor << std::endl;

    // ============================================================
    // Diagnosis 1: 200 agents random → random endpoint assignment
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 1: Corridor Load (200 agents) ---" << std::endl;

    std::mt19937 rng(42);
    int n_agents = 200;
    std::vector<int> agent_locs, task_locs;
    for (int i = 0; i < n_agents; i++)
        agent_locs.push_back(passable[rng() % passable.size()]);
    for (int i = 0; i < n_agents; i++)
        task_locs.push_back(endpoints[rng() % endpoints.size()]);

    std::unordered_map<int, int> corridor_load;
    int paths_thru_corridor = 0;
    float total_path_len = 0, total_cor_frac = 0;

    for (int i = 0; i < n_agents; i++) {
        auto path = grid.bfs_path(agent_locs[i], task_locs[i]);
        if (path.empty()) continue;
        total_path_len += path.size() - 1;

        std::unordered_set<int> cors_used;
        int cor_cells_on_path = 0;
        for (int cell : path) {
            int c = grid.cell_corridor[cell];
            if (c >= 0) { cors_used.insert(c); cor_cells_on_path++; }
        }
        if (!cors_used.empty()) paths_thru_corridor++;
        total_cor_frac += static_cast<float>(cor_cells_on_path) / std::max(1, static_cast<int>(path.size()) - 1);
        for (int c : cors_used) corridor_load[c]++;
    }

    std::cout << "  paths_thru_corridor=" << paths_thru_corridor
              << "/" << n_agents << " ("
              << std::setprecision(0) << (100.0f * paths_thru_corridor / n_agents) << "%)" << std::endl;
    std::cout << "  avg_path_length=" << std::setprecision(1) << (total_path_len / n_agents)
              << " avg_corridor_fraction=" << std::setprecision(2) << (total_cor_frac / n_agents) << std::endl;

    // Load distribution
    int max_load = 0; float sum_load = 0;
    for (auto& [c, load] : corridor_load) {
        if (load > max_load) max_load = load;
        sum_load += load;
    }
    float avg_load = corridor_load.empty() ? 0 : sum_load / corridor_load.size();
    int overloaded = 0;
    for (auto& [c, load] : corridor_load) if (load > 5) overloaded++;

    std::cout << "  corridors_used=" << corridor_load.size() << "/" << grid.num_corridors
              << " max_load=" << max_load
              << " avg_load=" << std::setprecision(1) << avg_load
              << " overloaded(>5)=" << overloaded << std::endl;

    // Load histogram
    std::map<int, int> hist;
    for (auto& [c, load] : corridor_load) {
        int bucket;
        if (load <= 2) bucket = 2;
        else if (load <= 5) bucket = 5;
        else if (load <= 10) bucket = 10;
        else if (load <= 20) bucket = 20;
        else bucket = 50;
        hist[bucket]++;
    }
    std::cout << "  load histogram: ";
    for (auto& [bucket, cnt] : hist) std::cout << "≤" << bucket << ":" << cnt << " ";
    std::cout << std::endl;

    // Top 10 hottest corridors
    std::vector<std::pair<int,int>> sorted_load(corridor_load.begin(), corridor_load.end());
    std::sort(sorted_load.begin(), sorted_load.end(),
              [](auto& a, auto& b) { return a.second > b.second; });
    std::cout << "  Top 10 hottest corridors: ";
    for (int i = 0; i < std::min(10, static_cast<int>(sorted_load.size())); i++)
        std::cout << "c" << sorted_load[i].first << "(" << sorted_load[i].second
                  << ",len=" << cor_size[sorted_load[i].first] << ") ";
    std::cout << std::endl;

    // ============================================================
    // Diagnosis 2: Theoretical capacity
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 2: Capacity Analysis ---" << std::endl;

    float agents_per_corridor = static_cast<float>(n_agents) / grid.num_corridors;
    float capacity_ratio = agents_per_corridor / std::max(1.0f, avg_cor_len);
    std::cout << "  agents/corridor=" << std::setprecision(1) << agents_per_corridor
              << " demand/capacity=" << std::setprecision(2) << capacity_ratio << std::endl;

    // ============================================================
    // Diagnosis 3: Temporal pressure on hottest corridor
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 3: Temporal Pressure ---" << std::endl;

    if (!sorted_load.empty()) {
        int hot_cor = sorted_load[0].first;
        int hot_load = sorted_load[0].second;
        int hot_len = cor_size[hot_cor];

        std::vector<int> arrival_times;
        for (int i = 0; i < n_agents; i++) {
            auto path = grid.bfs_path(agent_locs[i], task_locs[i]);
            for (size_t j = 0; j < path.size(); j++) {
                if (grid.cell_corridor[path[j]] == hot_cor) {
                    arrival_times.push_back(static_cast<int>(j));
                    break;
                }
            }
        }
        std::sort(arrival_times.begin(), arrival_times.end());

        std::cout << "  Hottest corridor " << hot_cor << ": load=" << hot_load
                  << " length=" << hot_len << " cells" << std::endl;

        if (!arrival_times.empty()) {
            std::cout << "  Arrival times (first 30): ";
            for (size_t i = 0; i < std::min(static_cast<size_t>(30), arrival_times.size()); i++)
                std::cout << arrival_times[i] << " ";
            std::cout << std::endl;

            // Concurrent arrivals in 5-tick and 10-tick windows
            for (int window : {5, 10, 20}) {
                int max_concurrent = 0;
                for (size_t i = 0; i < arrival_times.size(); i++) {
                    int cnt = 0;
                    for (size_t j = i; j < arrival_times.size() && arrival_times[j] - arrival_times[i] < window; j++)
                        cnt++;
                    if (cnt > max_concurrent) max_concurrent = cnt;
                }
                float throughput = static_cast<float>(hot_len);  // agents that can pass simultaneously
                std::cout << "  " << window << "-tick window: max_concurrent=" << max_concurrent
                          << " capacity=" << std::setprecision(0) << throughput << std::endl;
            }
        }
    }

    // ============================================================
    // Diagnosis 4: Endpoint clustering
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 4: Endpoint Spatial Distribution ---" << std::endl;

    // How many endpoints are near each corridor?
    std::unordered_map<int, int> eps_near_corridor;
    for (int ep : endpoints) {
        // Find nearest corridor
        for (int nb : grid.get_neighbors(ep)) {
            int c = grid.cell_corridor[nb];
            if (c >= 0) { eps_near_corridor[c]++; break; }
            for (int nb2 : grid.get_neighbors(nb)) {
                int c2 = grid.cell_corridor[nb2];
                if (c2 >= 0) { eps_near_corridor[c2]++; break; }
            }
        }
    }

    int max_eps = 0;
    for (auto& [c, cnt] : eps_near_corridor) if (cnt > max_eps) max_eps = cnt;
    std::cout << "  max_endpoints_near_corridor=" << max_eps << std::endl;

    // Top corridors by endpoint adjacency
    std::vector<std::pair<int,int>> sorted_eps(eps_near_corridor.begin(), eps_near_corridor.end());
    std::sort(sorted_eps.begin(), sorted_eps.end(),
              [](auto& a, auto& b) { return a.second > b.second; });
    std::cout << "  Top corridors by endpoint proximity: ";
    for (int i = 0; i < std::min(10, static_cast<int>(sorted_eps.size())); i++)
        std::cout << "c" << sorted_eps[i].first << ":" << sorted_eps[i].second << "eps ";
    std::cout << std::endl;

    // ============================================================
    // Summary
    // ============================================================
    std::cout << std::endl << "=== ROOT CAUSE SUMMARY ===" << std::endl;
    std::cout << "  Corridor cells = " << std::setprecision(1)
              << (100.0f * corridor_cells / passable.size()) << "% of map" << std::endl;
    std::cout << "  Paths through corridors = " << std::setprecision(0)
              << (100.0f * paths_thru_corridor / n_agents) << "%" << std::endl;
    std::cout << "  Max corridor load = " << max_load << " agents" << std::endl;
    std::cout << "  Avg corridor length = " << std::setprecision(1) << avg_cor_len << " cells" << std::endl;

    if (max_load > 10) {
        std::cout << std::endl;
        std::cout << "  BOTTLENECK TYPE: ";
        if (max_load > 20)
            std::cout << "SEVERE — scheduler assigns " << max_load << " agents through same corridor" << std::endl;
        else
            std::cout << "MODERATE — " << max_load << " agents share corridor" << std::endl;

        std::cout << "  RECOMMENDED FIX:" << std::endl;
        std::cout << "    1. Scheduler: Add corridor-load-aware cost term" << std::endl;
        std::cout << "       (penalize tasks whose shortest path uses overloaded corridors)" << std::endl;
        std::cout << "    2. Scheduler: Temporal staggering" << std::endl;
        std::cout << "       (don't assign all tasks in same corridor area simultaneously)" << std::endl;
        std::cout << "    3. Planner: Already improved with V6 + balance penalty" << std::endl;
    } else {
        std::cout << "  Corridor load is moderate. Issue may be in planner path quality." << std::endl;
    }

    return 0;
}
