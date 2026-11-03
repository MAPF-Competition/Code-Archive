// Root cause diagnosis: WHY is STOP_TPG 45% on warehouse?
//
// Real warehouse structure: 500x140 or 33x57 with
//   - Shelf columns (walls) every 3 cols
//   - Aisle rows every 5 rows
//   - Corridors: the 1-cell-wide passages between shelf columns
//
// This test uses the EXACT shelf pattern from warehouse_small (33x57)
// to measure structural constraints and scheduler behavior.
//
// Build: g++ -std=c++17 -O2 -o warehouse_congestion_diagnosis_test \
//        tests/warehouse_congestion_diagnosis_test.cpp
// Run:   ./warehouse_congestion_diagnosis_test

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <random>
#include <algorithm>
#include <cmath>
#include <iomanip>

// ============================================================
// Realistic warehouse grid (matches warehouse_small.map pattern)
// ============================================================

struct Grid {
    int rows, cols;
    std::vector<int> map;  // 0=passable, 1=wall
    std::vector<int> cell_corridor; // -1 if not corridor
    int num_corridors = 0;

    // Build warehouse_small pattern:
    // Shelf rows: row%5 in {2,3,4} (3 rows of shelves, 2 rows of aisle)
    // Shelf cols: starting at col 2, every 3rd col is a shelf (wall)
    //   col 2,5,8,11,... are walls in shelf rows
    void build_warehouse(int r, int c) {
        rows = r; cols = c;
        map.assign(r * c, 0);
        cell_corridor.assign(r * c, -1);

        for (int row = 0; row < rows; row++) {
            bool shelf_row = (row >= 2 && row < rows - 2 && (row - 2) % 5 < 3);
            if (!shelf_row) continue;
            for (int col = 2; col < cols - 1; col += 3) {
                map[row * cols + col] = 1;
            }
        }

        // Extract corridors (deg-2 cells)
        auto get_neighbors = [&](int loc) -> std::vector<int> {
            std::vector<int> nbs;
            int r2 = loc / cols, c2 = loc % cols;
            if (r2 > 0 && map[(r2-1)*cols+c2] == 0) nbs.push_back((r2-1)*cols+c2);
            if (r2 < rows-1 && map[(r2+1)*cols+c2] == 0) nbs.push_back((r2+1)*cols+c2);
            if (c2 > 0 && map[r2*cols+c2-1] == 0) nbs.push_back(r2*cols+c2-1);
            if (c2 < cols-1 && map[r2*cols+c2+1] == 0) nbs.push_back(r2*cols+c2+1);
            return nbs;
        };

        auto degree = [&](int loc) -> int {
            return static_cast<int>(get_neighbors(loc).size());
        };

        std::vector<bool> visited(r * c, false);
        int cid = 0;
        for (int i = 0; i < r * c; i++) {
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

    int bfs_dist(int s, int g) const {
        if (s == g) return 0;
        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q; q.push(s); dist[s] = 0;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == g) return dist[g];
            int r2 = cur / cols, c2 = cur % cols;
            auto try_nb = [&](int nb) {
                if (nb >= 0 && nb < rows*cols && map[nb] == 0 && dist[nb] < 0) {
                    dist[nb] = dist[cur] + 1; q.push(nb);
                }
            };
            if (r2 > 0) try_nb(cur - cols);
            if (r2 < rows-1) try_nb(cur + cols);
            if (c2 > 0) try_nb(cur - 1);
            if (c2 < cols-1) try_nb(cur + 1);
        }
        return dist[g];
    }

    // BFS shortest path
    std::vector<int> bfs_path(int s, int g) const {
        if (s == g) return {s};
        std::vector<int> parent(rows * cols, -1);
        std::queue<int> q; q.push(s); parent[s] = s;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == g) break;
            int r2 = cur / cols, c2 = cur % cols;
            auto try_nb = [&](int nb) {
                if (nb >= 0 && nb < rows*cols && map[nb] == 0 && parent[nb] < 0) {
                    parent[nb] = cur; q.push(nb);
                }
            };
            if (r2 > 0) try_nb(cur - cols);
            if (r2 < rows-1) try_nb(cur + cols);
            if (c2 > 0) try_nb(cur - 1);
            if (c2 < cols-1) try_nb(cur + 1);
        }
        if (parent[g] < 0) return {};
        std::vector<int> path;
        for (int c = g; c != s; c = parent[c]) path.push_back(c);
        path.push_back(s);
        std::reverse(path.begin(), path.end());
        return path;
    }

    // Cells adjacent to shelves (task pickup/delivery locations)
    std::vector<int> endpoint_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++) {
            if (map[i] != 0) continue;
            int r2 = i / cols, c2 = i % cols;
            bool adj_wall = false;
            if (r2 > 0 && map[(r2-1)*cols+c2] == 1) adj_wall = true;
            if (r2 < rows-1 && map[(r2+1)*cols+c2] == 1) adj_wall = true;
            if (c2 > 0 && map[r2*cols+c2-1] == 1) adj_wall = true;
            if (c2 < cols-1 && map[r2*cols+c2+1] == 1) adj_wall = true;
            if (adj_wall) cells.push_back(i);
        }
        return cells;
    }
};

// ============================================================
// Main diagnostic
// ============================================================

int main() {
    std::cout << "=== Warehouse Congestion Root Cause Diagnosis ===" << std::endl;

    Grid grid;
    grid.build_warehouse(57, 33);  // warehouse_small dimensions

    int passable = 0, corridor = 0;
    for (int i = 0; i < grid.rows * grid.cols; i++) {
        if (grid.map[i] == 0) {
            passable++;
            if (grid.cell_corridor[i] >= 0) corridor++;
        }
    }
    auto endpoints = grid.endpoint_cells();

    std::cout << std::endl << "--- Map Structure ---" << std::endl;
    std::cout << "  size=" << grid.rows << "x" << grid.cols
              << " passable=" << passable
              << " corridor=" << corridor
              << " (" << std::fixed << std::setprecision(1)
              << (100.0f * corridor / passable) << "%)"
              << " num_corridors=" << grid.num_corridors
              << " endpoints=" << endpoints.size()
              << std::endl;

    // ============================================================
    // Diagnosis 1: How many agents must share corridors?
    // With 200 agents, how many corridors does each agent need?
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 1: Corridor Sharing Pressure ---" << std::endl;

    std::mt19937 rng(42);
    int n_agents = 200;
    std::vector<int> agent_locs;
    std::vector<int> passable_list;
    for (int i = 0; i < grid.rows * grid.cols; i++)
        if (grid.map[i] == 0) passable_list.push_back(i);

    for (int i = 0; i < n_agents; i++)
        agent_locs.push_back(passable_list[rng() % passable_list.size()]);

    // Assign each agent a random endpoint task
    std::vector<int> task_locs;
    for (int i = 0; i < n_agents; i++)
        task_locs.push_back(endpoints[rng() % endpoints.size()]);

    // Compute paths and corridor usage
    std::unordered_map<int, int> corridor_agent_count;
    int total_paths_thru_corridor = 0;
    float total_corridor_cells_on_path = 0;
    float total_path_length = 0;

    for (int i = 0; i < n_agents; i++) {
        auto path = grid.bfs_path(agent_locs[i], task_locs[i]);
        if (path.empty()) continue;
        total_path_length += static_cast<float>(path.size() - 1);

        std::unordered_set<int> corridors_on_path;
        int cor_cells = 0;
        for (int cell : path) {
            int c = grid.cell_corridor[cell];
            if (c >= 0) { corridors_on_path.insert(c); cor_cells++; }
        }
        total_corridor_cells_on_path += static_cast<float>(cor_cells);
        if (!corridors_on_path.empty()) total_paths_thru_corridor++;
        for (int c : corridors_on_path) corridor_agent_count[c]++;
    }

    float corridor_path_pct = 100.0f * total_paths_thru_corridor / n_agents;
    float avg_corridor_frac = total_corridor_cells_on_path / std::max(1.0f, total_path_length);
    float avg_path_len = total_path_length / n_agents;

    std::cout << "  paths_thru_corridor=" << total_paths_thru_corridor << "/" << n_agents
              << " (" << std::setprecision(0) << corridor_path_pct << "%)" << std::endl;
    std::cout << "  avg_path_length=" << std::setprecision(1) << avg_path_len
              << " avg_corridor_fraction=" << std::setprecision(2) << avg_corridor_frac << std::endl;

    // Corridor load distribution
    int max_load = 0;
    float sum_load = 0;
    std::unordered_map<int, int> load_hist;
    for (auto& [cor, cnt] : corridor_agent_count) {
        if (cnt > max_load) max_load = cnt;
        sum_load += cnt;
        int bucket = (cnt <= 3) ? cnt : ((cnt <= 10) ? 10 : 20);
        load_hist[bucket]++;
    }
    float avg_load = corridor_agent_count.empty() ? 0.0f
        : sum_load / static_cast<float>(corridor_agent_count.size());

    std::cout << "  corridors_used=" << corridor_agent_count.size() << "/" << grid.num_corridors
              << " max_load=" << max_load
              << " avg_load=" << std::setprecision(1) << avg_load << std::endl;
    std::cout << "  load buckets: ";
    for (auto& [bucket, cnt] : load_hist)
        std::cout << "≤" << bucket << "→" << cnt << " ";
    std::cout << std::endl;

    if (max_load > n_agents / grid.num_corridors * 3) {
        std::cout << "  >>> HOT CORRIDOR: max_load=" << max_load
                  << " is " << std::setprecision(1)
                  << (static_cast<float>(max_load) / avg_load)
                  << "x the average" << std::endl;
    }

    // ============================================================
    // Diagnosis 2: Agents per corridor if ALL go to shelf area
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 2: Theoretical Corridor Capacity ---" << std::endl;

    float agents_per_corridor = static_cast<float>(n_agents) / std::max(1, grid.num_corridors);
    std::cout << "  200 agents / " << grid.num_corridors << " corridors = "
              << std::setprecision(1) << agents_per_corridor << " agents/corridor" << std::endl;

    // Average corridor length
    std::unordered_map<int, int> cor_size;
    for (int i = 0; i < grid.rows * grid.cols; i++) {
        int c = grid.cell_corridor[i];
        if (c >= 0) cor_size[c]++;
    }
    float avg_cor_len = 0;
    int min_cor_len = INT_MAX, max_cor_len = 0;
    for (auto& [c, sz] : cor_size) {
        avg_cor_len += sz;
        if (sz < min_cor_len) min_cor_len = sz;
        if (sz > max_cor_len) max_cor_len = sz;
    }
    avg_cor_len /= std::max(1, static_cast<int>(cor_size.size()));

    std::cout << "  corridor_length: min=" << min_cor_len
              << " avg=" << std::setprecision(1) << avg_cor_len
              << " max=" << max_cor_len << std::endl;

    // Throughput capacity: a corridor of length L can handle ~L agents
    // simultaneously (each at a different position). If L=3 and 10 agents
    // need it, 7 must wait → STOP_TPG.
    float capacity_ratio = agents_per_corridor / std::max(1.0f, avg_cor_len);
    std::cout << "  demand/capacity ratio=" << std::setprecision(2) << capacity_ratio
              << " (>1.0 = structural bottleneck)" << std::endl;

    if (capacity_ratio > 0.5f) {
        std::cout << "  >>> STRUCTURAL BOTTLENECK: demand/capacity=" << std::setprecision(2)
                  << capacity_ratio << std::endl;
        std::cout << "  >>> Even perfect scheduling cannot eliminate waiting." << std::endl;
        std::cout << "  >>> Must stagger corridor usage over TIME, not just space." << std::endl;
    }

    // ============================================================
    // Diagnosis 3: Greedy vs Zone-spread assignment
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 3: Scheduler Spatial Spread ---" << std::endl;

    int n_zones = 6;
    auto zone_of = [&](int loc) -> int {
        int r = loc / grid.cols;
        int c2 = loc % grid.cols;
        int gr = r * n_zones / grid.rows;
        int gc = c2 * n_zones / grid.cols;
        if (gr >= n_zones) gr = n_zones - 1;
        if (gc >= n_zones) gc = n_zones - 1;
        return gr * n_zones + gc;
    };

    // Greedy: nearest task
    std::vector<bool> taken(n_agents, false);
    std::unordered_map<int, int> greedy_zone_count;
    float greedy_total_dist = 0;
    for (int a = 0; a < n_agents; a++) {
        int best = -1; int best_d = INT_MAX;
        for (int t = 0; t < n_agents; t++) {
            if (taken[t]) continue;
            int d = grid.bfs_dist(agent_locs[a], task_locs[t]);
            if (d >= 0 && d < best_d) { best_d = d; best = t; }
        }
        if (best >= 0) {
            taken[best] = true;
            greedy_zone_count[zone_of(task_locs[best])]++;
            greedy_total_dist += best_d;
        }
    }

    // Measure zone distribution
    int greedy_max_zone = 0;
    for (auto& [z, cnt] : greedy_zone_count)
        if (cnt > greedy_max_zone) greedy_max_zone = cnt;

    std::cout << "  Greedy: avg_dist=" << std::setprecision(1) << (greedy_total_dist / n_agents)
              << " max_agents_in_zone=" << greedy_max_zone
              << " zones_used=" << greedy_zone_count.size() << std::endl;

    // Zone distribution
    std::cout << "  Zone distribution: ";
    std::vector<std::pair<int,int>> sorted_zones(greedy_zone_count.begin(), greedy_zone_count.end());
    std::sort(sorted_zones.begin(), sorted_zones.end(),
              [](auto& a, auto& b) { return a.second > b.second; });
    for (int i = 0; i < std::min(10, static_cast<int>(sorted_zones.size())); i++)
        std::cout << "z" << sorted_zones[i].first << ":" << sorted_zones[i].second << " ";
    std::cout << std::endl;

    // Gini coefficient (inequality measure)
    std::vector<float> zone_fracs;
    for (auto& [z, cnt] : greedy_zone_count)
        zone_fracs.push_back(static_cast<float>(cnt) / n_agents);
    std::sort(zone_fracs.begin(), zone_fracs.end());
    float gini = 0;
    int nz = static_cast<int>(zone_fracs.size());
    for (int i = 0; i < nz; i++)
        gini += (2.0f * (i + 1) - nz - 1) * zone_fracs[i];
    gini /= std::max(1, nz);
    std::cout << "  Gini coefficient=" << std::setprecision(2) << gini
              << " (0=perfect equality, 1=total inequality)" << std::endl;

    // ============================================================
    // Diagnosis 4: Time-based corridor pressure
    // If 10 agents need corridor X in the next 5 timesteps,
    // how many can actually pass? (throughput = 1 agent/timestep per direction)
    // ============================================================
    std::cout << std::endl << "--- Diagnosis 4: Temporal Corridor Pressure ---" << std::endl;

    // For the hottest corridor, estimate arrival times
    int hottest_cor = -1;
    int hottest_load = 0;
    for (auto& [cor, cnt] : corridor_agent_count) {
        if (cnt > hottest_load) { hottest_load = cnt; hottest_cor = cor; }
    }

    if (hottest_cor >= 0) {
        // Estimate arrival time: path_length to first cell of corridor
        std::vector<int> arrival_times;
        for (int i = 0; i < n_agents; i++) {
            auto path = grid.bfs_path(agent_locs[i], task_locs[i]);
            for (size_t j = 0; j < path.size(); j++) {
                if (grid.cell_corridor[path[j]] == hottest_cor) {
                    arrival_times.push_back(static_cast<int>(j));
                    break;
                }
            }
        }
        std::sort(arrival_times.begin(), arrival_times.end());

        std::cout << "  Hottest corridor " << hottest_cor << ": " << hottest_load << " agents" << std::endl;
        if (!arrival_times.empty()) {
            std::cout << "  Arrival times: ";
            for (size_t i = 0; i < std::min(static_cast<size_t>(20), arrival_times.size()); i++)
                std::cout << arrival_times[i] << " ";
            std::cout << std::endl;

            // Count agents arriving within same 5-tick window
            int max_concurrent = 0;
            for (size_t i = 0; i < arrival_times.size(); i++) {
                int count = 0;
                for (size_t j = i; j < arrival_times.size() && arrival_times[j] - arrival_times[i] < 5; j++)
                    count++;
                if (count > max_concurrent) max_concurrent = count;
            }
            std::cout << "  Max concurrent in 5-tick window: " << max_concurrent << std::endl;
            std::cout << "  Corridor can handle: ~1 agent/tick/direction = ~5 in 5 ticks" << std::endl;

            if (max_concurrent > 5) {
                std::cout << "  >>> TEMPORAL BOTTLENECK: " << max_concurrent
                          << " agents competing for corridor in 5 ticks" << std::endl;
                std::cout << "  >>> This causes STOP_TPG: agents queue waiting for corridor access" << std::endl;
                std::cout << "  >>> FIX: Scheduler should stagger task assignments temporally" << std::endl;
            }
        }
    }

    // ============================================================
    // Summary
    // ============================================================
    std::cout << std::endl << "=== SUMMARY ===" << std::endl;
    std::cout << "  1. " << std::setprecision(0) << corridor_path_pct
              << "% of paths go through corridors" << std::endl;
    std::cout << "  2. demand/capacity ratio = " << std::setprecision(2) << capacity_ratio << std::endl;
    std::cout << "  3. Max corridor load = " << max_load << " agents" << std::endl;
    std::cout << "  4. Scheduler Gini = " << std::setprecision(2) << gini << std::endl;
    std::cout << std::endl;

    if (capacity_ratio > 0.5f && corridor_path_pct > 50.0f) {
        std::cout << "  ROOT CAUSE: STRUCTURAL + SCHEDULER" << std::endl;
        std::cout << "  - Warehouse corridors are narrow (avg " << std::setprecision(0)
                  << avg_cor_len << " cells)" << std::endl;
        std::cout << "  - 200 agents / " << grid.num_corridors << " corridors → queueing is INEVITABLE" << std::endl;
        std::cout << "  - Planner can diversify paths but cannot create new corridors" << std::endl;
        std::cout << "  - BIGGEST LEVER: Scheduler must stagger corridor usage over time" << std::endl;
        std::cout << "    (assign tasks to different shelf areas in different timesteps)" << std::endl;
    }

    return 0;
}
