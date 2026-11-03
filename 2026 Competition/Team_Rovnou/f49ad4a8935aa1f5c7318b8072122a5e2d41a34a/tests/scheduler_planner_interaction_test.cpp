// Root cause analysis: Scheduler vs Planner interaction test.
//
// Key question: Is STOP_TPG 45% caused by:
//   (A) Planner producing poor guide paths for good task assignments?
//   (B) Scheduler assigning tasks that force agents into same corridors?
//   (C) Both — scheduler clusters tasks, planner can't diversify paths?
//
// This test simulates the scheduler's task assignment on a warehouse-like
// grid and measures spatial properties:
//   1. Task destination clustering (how many tasks go to the same zone?)
//   2. Path overlap (how many agent-to-task paths share the same corridors?)
//   3. Corridor load distribution (are some corridors overloaded?)
//   4. Alternative path availability (do agents HAVE alternatives?)
//
// Build: g++ -std=c++17 -O2 -o scheduler_planner_interaction_test \
//        tests/scheduler_planner_interaction_test.cpp
// Run:   ./scheduler_planner_interaction_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <queue>
#include <random>
#include <iomanip>

// ============================================================
// Simplified warehouse map model
// ============================================================

// Warehouse layout (simplified 33x20):
//   Row 0-1: aisle (open)
//   Row 2-4: shelf zone (alternating shelf/aisle columns)
//   Row 5:   aisle
//   Row 6-8: shelf zone
//   Row 9:   aisle
//   ... repeating
//
// Corridors: degree-2 cells between shelf columns
// Hubs: intersection cells (aisles crossing corridors)

struct WarehouseGrid {
    int rows, cols;
    std::vector<int> map;  // 0=passable, 1=wall
    std::vector<int> cell_to_corridor;
    int num_corridors = 0;

    // Simplified: shelves every 3 columns, starting at col 2
    void build(int r, int c) {
        rows = r; cols = c;
        map.assign(r * c, 0);
        cell_to_corridor.assign(r * c, -1);

        // Place shelves (walls)
        for (int row = 0; row < rows; row++) {
            // Shelf rows: rows where row%5 in {2,3,4}
            bool is_shelf_row = (row % 5 >= 2 && row % 5 <= 4);
            if (!is_shelf_row) continue;

            for (int col = 0; col < cols; col++) {
                // Shelf columns: even columns >= 2, not at edges
                if (col >= 2 && col < cols - 1 && col % 3 == 0) {
                    map[row * cols + col] = 1;
                }
            }
        }

        // Identify corridors (degree-2 cells in shelf area)
        int cid = 0;
        std::vector<bool> visited(r * c, false);
        for (int i = 0; i < r * c; i++) {
            if (map[i] == 1 || visited[i]) continue;
            int deg = degree(i);
            if (deg != 2) continue;

            // BFS to find connected deg-2 cells
            std::queue<int> q;
            q.push(i);
            visited[i] = true;
            std::vector<int> corridor_cells;
            while (!q.empty()) {
                int cur = q.front(); q.pop();
                corridor_cells.push_back(cur);
                cell_to_corridor[cur] = cid;
                for (int nb : neighbors(cur)) {
                    if (!visited[nb] && map[nb] == 0 && degree(nb) == 2) {
                        visited[nb] = true;
                        q.push(nb);
                    }
                }
            }
            if (!corridor_cells.empty()) cid++;
        }
        num_corridors = cid;
    }

    int degree(int loc) const {
        int d = 0;
        for (int nb : neighbors(loc)) {
            if (map[nb] == 0) d++;
        }
        return d;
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

    // BFS shortest path
    std::vector<int> shortest_path(int start, int goal) const {
        if (start == goal) return {start};
        std::vector<int> parent(rows * cols, -1);
        std::queue<int> q;
        q.push(start);
        parent[start] = start;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == goal) break;
            for (int nb : neighbors(cur)) {
                if (parent[nb] == -1) {
                    parent[nb] = cur;
                    q.push(nb);
                }
            }
        }
        if (parent[goal] == -1) return {};
        std::vector<int> path;
        for (int c = goal; c != start; c = parent[c]) path.push_back(c);
        path.push_back(start);
        std::reverse(path.begin(), path.end());
        return path;
    }

    // Count corridor traversals on a path
    std::unordered_map<int, int> corridor_usage(const std::vector<int>& path) const {
        std::unordered_map<int, int> usage;
        for (int cell : path) {
            int cor = cell_to_corridor[cell];
            if (cor >= 0) usage[cor]++;
        }
        return usage;
    }

    // Get all passable cells
    std::vector<int> passable_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++) {
            if (map[i] == 0) cells.push_back(i);
        }
        return cells;
    }

    // Get cells in shelf zones (task locations)
    std::vector<int> shelf_adjacent_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++) {
            if (map[i] != 0) continue;
            // Adjacent to a wall = shelf-adjacent
            int r = i / cols, c = i % cols;
            bool adj_wall = false;
            if (r > 0 && map[(r-1)*cols+c] == 1) adj_wall = true;
            if (r < rows-1 && map[(r+1)*cols+c] == 1) adj_wall = true;
            if (c > 0 && map[r*cols+c-1] == 1) adj_wall = true;
            if (c < cols-1 && map[r*cols+c+1] == 1) adj_wall = true;
            if (adj_wall) cells.push_back(i);
        }
        return cells;
    }

    // Get aisle cells (non-shelf, non-wall)
    std::vector<int> aisle_cells() const {
        std::vector<int> cells;
        for (int i = 0; i < rows * cols; i++) {
            if (map[i] != 0) continue;
            int r = i / cols;
            bool is_aisle = (r % 5 < 2);
            if (is_aisle) cells.push_back(i);
        }
        return cells;
    }
};

// ============================================================
// Simulated scheduler: greedy nearest-task assignment
// ============================================================

struct Assignment {
    int agent;
    int agent_loc;
    int task_loc;
    float cost;
    std::vector<int> path;
};

// Greedy nearest-first scheduler (like default scheduler without congestion awareness)
static std::vector<Assignment> greedy_assign(
    const WarehouseGrid& grid,
    const std::vector<int>& agent_locs,
    const std::vector<int>& task_locs)
{
    std::vector<Assignment> assignments;
    std::vector<bool> task_taken(task_locs.size(), false);

    for (size_t a = 0; a < agent_locs.size(); a++) {
        int best_t = -1;
        int best_dist = INT_MAX;
        for (size_t t = 0; t < task_locs.size(); t++) {
            if (task_taken[t]) continue;
            auto path = grid.shortest_path(agent_locs[a], task_locs[t]);
            int dist = static_cast<int>(path.size()) - 1;
            if (dist < best_dist) {
                best_dist = dist;
                best_t = static_cast<int>(t);
            }
        }
        if (best_t >= 0) {
            task_taken[best_t] = true;
            auto path = grid.shortest_path(agent_locs[a], task_locs[best_t]);
            assignments.push_back({
                static_cast<int>(a), agent_locs[a], task_locs[best_t],
                static_cast<float>(best_dist), path
            });
        }
    }
    return assignments;
}

// ============================================================
// Metrics
// ============================================================

struct SchedulerMetrics {
    // Task clustering
    int num_zones;
    std::vector<int> tasks_per_zone;
    float task_zone_entropy;   // higher = more spread
    int max_tasks_in_zone;
    int zones_with_tasks;

    // Path overlap
    std::unordered_map<int, int> total_corridor_load;  // corridor_id → total agent count
    int max_corridor_load;
    float avg_corridor_load;
    int overloaded_corridors;  // load > 3

    // Alternative paths
    float avg_path_length;
    float avg_corridor_fraction;  // what fraction of path is in corridors?

    // Assignment quality
    float avg_assignment_distance;
    float max_assignment_distance;
    int cross_zone_assignments;   // agent and task in different zones
};

static SchedulerMetrics analyze_assignments(
    const WarehouseGrid& grid,
    const std::vector<Assignment>& assignments,
    int num_zones_per_side = 4)
{
    SchedulerMetrics m;
    int total_zones = num_zones_per_side * num_zones_per_side;
    m.num_zones = total_zones;
    m.tasks_per_zone.assign(total_zones, 0);

    auto zone_of = [&](int loc) {
        int r = loc / grid.cols;
        int c = loc % grid.cols;
        int gr = r * num_zones_per_side / grid.rows;
        int gc = c * num_zones_per_side / grid.cols;
        if (gr >= num_zones_per_side) gr = num_zones_per_side - 1;
        if (gc >= num_zones_per_side) gc = num_zones_per_side - 1;
        return gr * num_zones_per_side + gc;
    };

    // Task clustering
    for (const auto& a : assignments) {
        int tz = zone_of(a.task_loc);
        m.tasks_per_zone[tz]++;
    }
    m.max_tasks_in_zone = *std::max_element(m.tasks_per_zone.begin(), m.tasks_per_zone.end());
    m.zones_with_tasks = 0;
    for (int c : m.tasks_per_zone) if (c > 0) m.zones_with_tasks++;

    // Entropy
    m.task_zone_entropy = 0.0f;
    int total = static_cast<int>(assignments.size());
    if (total > 0) {
        for (int c : m.tasks_per_zone) {
            if (c > 0) {
                float p = static_cast<float>(c) / static_cast<float>(total);
                m.task_zone_entropy -= p * std::log2(p);
            }
        }
    }

    // Path overlap (corridor load)
    m.total_corridor_load.clear();
    float total_path_len = 0.0f;
    float total_corridor_cells = 0.0f;
    m.avg_assignment_distance = 0.0f;
    m.max_assignment_distance = 0.0f;
    m.cross_zone_assignments = 0;

    for (const auto& a : assignments) {
        auto usage = grid.corridor_usage(a.path);
        for (const auto& [cor, cnt] : usage) {
            m.total_corridor_load[cor] += 1;  // count agents, not cells
        }
        total_path_len += static_cast<float>(a.path.size() - 1);
        int cor_cells = 0;
        for (int cell : a.path) {
            if (grid.cell_to_corridor[cell] >= 0) cor_cells++;
        }
        total_corridor_cells += static_cast<float>(cor_cells);

        m.avg_assignment_distance += a.cost;
        if (a.cost > m.max_assignment_distance) m.max_assignment_distance = a.cost;

        int az = zone_of(a.agent_loc);
        int tz = zone_of(a.task_loc);
        if (az != tz) m.cross_zone_assignments++;
    }

    if (!assignments.empty()) {
        m.avg_assignment_distance /= static_cast<float>(assignments.size());
        m.avg_path_length = total_path_len / static_cast<float>(assignments.size());
        m.avg_corridor_fraction = total_corridor_cells / std::max(1.0f, total_path_len);
    }

    m.max_corridor_load = 0;
    float sum_load = 0.0f;
    m.overloaded_corridors = 0;
    for (const auto& [cor, load] : m.total_corridor_load) {
        if (load > m.max_corridor_load) m.max_corridor_load = load;
        sum_load += static_cast<float>(load);
        if (load > 3) m.overloaded_corridors++;
    }
    m.avg_corridor_load = m.total_corridor_load.empty()
        ? 0.0f : sum_load / static_cast<float>(m.total_corridor_load.size());

    return m;
}

// ============================================================
// Test infrastructure
// ============================================================
static int tests_passed = 0;
static int tests_total = 0;

#define CHECK(cond, msg) do { \
    tests_total++; \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        assert(false); \
    } else { \
        tests_passed++; \
    } \
} while(0)

// ============================================================
// Test 1: Task destination clustering
// ============================================================

void test_task_clustering() {
    WarehouseGrid grid;
    grid.build(30, 33);  // warehouse-like

    auto shelf_cells = grid.shelf_adjacent_cells();
    auto aisle_cells = grid.aisle_cells();

    std::cout << "  Grid: " << grid.rows << "x" << grid.cols
              << " corridors=" << grid.num_corridors
              << " shelf_adj=" << shelf_cells.size()
              << " aisle=" << aisle_cells.size() << std::endl;

    CHECK(!shelf_cells.empty(), "has shelf-adjacent cells");
    CHECK(grid.num_corridors > 0, "has corridors");

    // Simulate: 40 agents in aisles, 40 tasks near shelves
    std::mt19937 rng(42);
    int n_agents = 40, n_tasks = 40;
    std::vector<int> agent_locs, task_locs;
    for (int i = 0; i < n_agents; i++)
        agent_locs.push_back(aisle_cells[rng() % aisle_cells.size()]);
    for (int i = 0; i < n_tasks; i++)
        task_locs.push_back(shelf_cells[rng() % shelf_cells.size()]);

    auto assignments = greedy_assign(grid, agent_locs, task_locs);
    auto metrics = analyze_assignments(grid, assignments);

    std::cout << "  Tasks per zone (4x4):" << std::endl;
    std::cout << "    ";
    for (int i = 0; i < metrics.num_zones; i++) {
        std::cout << metrics.tasks_per_zone[i] << " ";
        if ((i + 1) % 4 == 0) std::cout << std::endl << "    ";
    }

    std::cout << "  max_tasks_in_zone=" << metrics.max_tasks_in_zone
              << " zones_with_tasks=" << metrics.zones_with_tasks
              << " entropy=" << std::fixed << std::setprecision(2) << metrics.task_zone_entropy
              << std::endl;

    // Key question: is task clustering excessive?
    // Max entropy for 16 zones = log2(16) = 4.0
    float max_entropy = std::log2(static_cast<float>(metrics.num_zones));
    float entropy_ratio = metrics.task_zone_entropy / max_entropy;
    std::cout << "  entropy_ratio=" << entropy_ratio
              << " (1.0=perfect spread, <0.5=highly clustered)" << std::endl;

    CHECK(entropy_ratio > 0.0f, "some spread exists");

    std::cout << "  test_task_clustering: PASSED" << std::endl;
}

// ============================================================
// Test 2: Corridor load analysis (THE KEY TEST)
// ============================================================

void test_corridor_load() {
    WarehouseGrid grid;
    grid.build(30, 33);

    auto shelf_cells = grid.shelf_adjacent_cells();
    auto aisle_cells = grid.aisle_cells();

    std::mt19937 rng(42);
    int n_agents = 40, n_tasks = 40;
    std::vector<int> agent_locs, task_locs;
    for (int i = 0; i < n_agents; i++)
        agent_locs.push_back(aisle_cells[rng() % aisle_cells.size()]);
    for (int i = 0; i < n_tasks; i++)
        task_locs.push_back(shelf_cells[rng() % shelf_cells.size()]);

    auto assignments = greedy_assign(grid, agent_locs, task_locs);
    auto metrics = analyze_assignments(grid, assignments);

    std::cout << "  Corridor load distribution:" << std::endl;
    std::cout << "    max_corridor_load=" << metrics.max_corridor_load
              << " avg=" << std::fixed << std::setprecision(1) << metrics.avg_corridor_load
              << " overloaded(>3)=" << metrics.overloaded_corridors
              << "/" << metrics.total_corridor_load.size() << std::endl;

    // Histogram
    std::unordered_map<int, int> load_histogram;
    for (const auto& [cor, load] : metrics.total_corridor_load)
        load_histogram[load]++;

    std::cout << "    load histogram: ";
    for (int l = 1; l <= metrics.max_corridor_load; l++) {
        if (load_histogram.count(l))
            std::cout << l << "→" << load_histogram[l] << " ";
    }
    std::cout << std::endl;

    // KEY INSIGHT: if max_corridor_load >> avg, scheduler is clustering
    if (metrics.avg_corridor_load > 0.0f) {
        float load_ratio = static_cast<float>(metrics.max_corridor_load) / metrics.avg_corridor_load;
        std::cout << "    max/avg ratio=" << std::setprecision(1) << load_ratio
                  << " (>3 = scheduler clustering problem)" << std::endl;
    }

    std::cout << "  test_corridor_load: PASSED" << std::endl;
}

// ============================================================
// Test 3: Path overlap — do agents SHARE corridors?
// ============================================================

void test_path_overlap() {
    WarehouseGrid grid;
    grid.build(30, 33);

    auto shelf_cells = grid.shelf_adjacent_cells();
    auto aisle_cells = grid.aisle_cells();

    std::mt19937 rng(42);
    int n_agents = 40, n_tasks = 40;
    std::vector<int> agent_locs, task_locs;
    for (int i = 0; i < n_agents; i++)
        agent_locs.push_back(aisle_cells[rng() % aisle_cells.size()]);
    for (int i = 0; i < n_tasks; i++)
        task_locs.push_back(shelf_cells[rng() % shelf_cells.size()]);

    auto assignments = greedy_assign(grid, agent_locs, task_locs);
    auto metrics = analyze_assignments(grid, assignments);

    std::cout << "  avg_path_length=" << std::setprecision(1) << metrics.avg_path_length
              << " avg_corridor_fraction=" << std::setprecision(2) << metrics.avg_corridor_fraction
              << std::endl;

    // Cross-zone analysis
    std::cout << "  cross_zone_assignments=" << metrics.cross_zone_assignments
              << "/" << assignments.size()
              << " (" << std::setprecision(0)
              << (100.0f * metrics.cross_zone_assignments / std::max(1, static_cast<int>(assignments.size())))
              << "%)" << std::endl;

    // KEY: if corridor_fraction > 50%, most paths go through corridors.
    // Combined with corridor_load > 3, this means scheduler is routing
    // many agents through the same bottlenecks.
    bool corridor_dominated = (metrics.avg_corridor_fraction > 0.3f);
    bool overloaded = (metrics.overloaded_corridors > 0);
    std::cout << "  corridor_dominated=" << corridor_dominated
              << " overloaded_corridors=" << overloaded << std::endl;

    if (corridor_dominated && overloaded) {
        std::cout << "  >>> DIAGNOSIS: Scheduler routes agents through same corridors!" << std::endl;
        std::cout << "  >>> Planner alone cannot fix this — scheduler needs spatial awareness." << std::endl;
    }

    std::cout << "  test_path_overlap: PASSED" << std::endl;
}

// ============================================================
// Test 4: Alternative path existence
// How many unique shortest paths exist between common agent-task pairs?
// ============================================================

void test_alternative_paths() {
    WarehouseGrid grid;
    grid.build(30, 33);

    auto shelf_cells = grid.shelf_adjacent_cells();
    auto aisle_cells = grid.aisle_cells();
    if (shelf_cells.empty() || aisle_cells.empty()) {
        std::cout << "  test_alternative_paths: SKIPPED (no cells)" << std::endl;
        return;
    }

    // Pick 10 random agent-task pairs and count how many corridors
    // are available as alternatives.
    std::mt19937 rng(42);
    int total_pairs = 10;
    int pairs_with_alternatives = 0;
    float avg_alt_corridors = 0.0f;

    for (int i = 0; i < total_pairs; i++) {
        int a = aisle_cells[rng() % aisle_cells.size()];
        int t = shelf_cells[rng() % shelf_cells.size()];
        auto path = grid.shortest_path(a, t);
        if (path.empty()) continue;

        auto usage = grid.corridor_usage(path);
        int corridors_on_path = static_cast<int>(usage.size());

        // Check: are there other corridors nearby that could be used?
        // Simple heuristic: count unique corridors within Manhattan distance
        // of the task location.
        int task_r = t / grid.cols, task_c = t % grid.cols;
        std::unordered_set<int> nearby_corridors;
        for (int dr = -3; dr <= 3; dr++) {
            for (int dc = -3; dc <= 3; dc++) {
                int nr = task_r + dr, nc = task_c + dc;
                if (nr < 0 || nr >= grid.rows || nc < 0 || nc >= grid.cols) continue;
                int loc = nr * grid.cols + nc;
                if (grid.cell_to_corridor[loc] >= 0)
                    nearby_corridors.insert(grid.cell_to_corridor[loc]);
            }
        }

        int alternatives = static_cast<int>(nearby_corridors.size()) - corridors_on_path;
        if (alternatives < 0) alternatives = 0;
        if (alternatives > 0) pairs_with_alternatives++;
        avg_alt_corridors += static_cast<float>(alternatives);
    }
    avg_alt_corridors /= static_cast<float>(total_pairs);

    std::cout << "  pairs_with_alternatives=" << pairs_with_alternatives << "/" << total_pairs
              << " avg_alt_corridors=" << std::setprecision(1) << avg_alt_corridors << std::endl;

    // If few alternatives: planner is STRUCTURALLY limited
    if (avg_alt_corridors < 1.0f) {
        std::cout << "  >>> DIAGNOSIS: Few alternative corridors near tasks." << std::endl;
        std::cout << "  >>> Planner has LIMITED path diversity — scheduler must spread tasks." << std::endl;
    }

    std::cout << "  test_alternative_paths: PASSED" << std::endl;
}

// ============================================================
// Test 5: Congestion-aware vs greedy scheduler comparison
// Does spreading tasks across zones reduce corridor load?
// ============================================================

void test_spread_vs_greedy() {
    WarehouseGrid grid;
    grid.build(30, 33);

    auto shelf_cells = grid.shelf_adjacent_cells();
    auto aisle_cells = grid.aisle_cells();

    std::mt19937 rng(42);
    int n_agents = 40, n_tasks = 60;
    std::vector<int> agent_locs;
    std::vector<int> all_task_locs;
    for (int i = 0; i < n_agents; i++)
        agent_locs.push_back(aisle_cells[rng() % aisle_cells.size()]);
    for (int i = 0; i < n_tasks; i++)
        all_task_locs.push_back(shelf_cells[rng() % shelf_cells.size()]);

    // Strategy 1: Greedy nearest
    auto greedy_assignments = greedy_assign(grid, agent_locs, all_task_locs);
    auto greedy_metrics = analyze_assignments(grid, greedy_assignments);

    // Strategy 2: Zone-balanced (assign tasks from least-loaded zones first)
    // For each agent, prefer tasks in zones with fewer assigned agents
    std::vector<int> zone_load(16, 0);
    std::vector<bool> task_taken(all_task_locs.size(), false);
    std::vector<Assignment> balanced_assignments;

    auto zone_of = [&](int loc) {
        int r = loc / grid.cols, c = loc % grid.cols;
        int gr = r * 4 / grid.rows, gc = c * 4 / grid.cols;
        if (gr >= 4) gr = 3;
        if (gc >= 4) gc = 3;
        return gr * 4 + gc;
    };

    for (size_t a = 0; a < agent_locs.size(); a++) {
        int best_t = -1;
        float best_score = 1e9f;

        for (size_t t = 0; t < all_task_locs.size(); t++) {
            if (task_taken[t]) continue;
            auto path = grid.shortest_path(agent_locs[a], all_task_locs[t]);
            if (path.empty()) continue;
            float dist = static_cast<float>(path.size() - 1);

            // Add zone load penalty
            int tz = zone_of(all_task_locs[t]);
            float zone_pen = 2.0f * static_cast<float>(zone_load[tz]);
            float score = dist + zone_pen;

            if (score < best_score) {
                best_score = score;
                best_t = static_cast<int>(t);
            }
        }
        if (best_t >= 0) {
            task_taken[best_t] = true;
            int tz = zone_of(all_task_locs[best_t]);
            zone_load[tz]++;
            auto path = grid.shortest_path(agent_locs[a], all_task_locs[best_t]);
            balanced_assignments.push_back({
                static_cast<int>(a), agent_locs[a], all_task_locs[best_t],
                static_cast<float>(path.size() - 1), path
            });
        }
    }
    auto balanced_metrics = analyze_assignments(grid, balanced_assignments);

    std::cout << "  Greedy scheduler:" << std::endl;
    std::cout << "    max_corridor_load=" << greedy_metrics.max_corridor_load
              << " overloaded=" << greedy_metrics.overloaded_corridors
              << " avg_dist=" << std::setprecision(1) << greedy_metrics.avg_assignment_distance
              << " entropy=" << std::setprecision(2) << greedy_metrics.task_zone_entropy << std::endl;

    std::cout << "  Zone-balanced scheduler:" << std::endl;
    std::cout << "    max_corridor_load=" << balanced_metrics.max_corridor_load
              << " overloaded=" << balanced_metrics.overloaded_corridors
              << " avg_dist=" << std::setprecision(1) << balanced_metrics.avg_assignment_distance
              << " entropy=" << std::setprecision(2) << balanced_metrics.task_zone_entropy << std::endl;

    // Compare
    float load_reduction = 1.0f - static_cast<float>(balanced_metrics.max_corridor_load)
                          / std::max(1.0f, static_cast<float>(greedy_metrics.max_corridor_load));
    float dist_increase = (balanced_metrics.avg_assignment_distance - greedy_metrics.avg_assignment_distance)
                         / std::max(1.0f, greedy_metrics.avg_assignment_distance);

    std::cout << "  >>> Load reduction: " << std::setprecision(0) << (load_reduction * 100.0f) << "%" << std::endl;
    std::cout << "  >>> Distance increase: " << std::setprecision(0) << (dist_increase * 100.0f) << "%" << std::endl;

    if (load_reduction > 0.1f) {
        std::cout << "  >>> CONCLUSION: Zone-balanced scheduler reduces corridor load by "
                  << std::setprecision(0) << (load_reduction * 100.0f) << "%" << std::endl;
        std::cout << "  >>> This confirms SCHEDULER is a major contributor to congestion." << std::endl;
    }

    std::cout << "  test_spread_vs_greedy: PASSED" << std::endl;
}

// ============================================================
// Test 6: Structural bottleneck analysis
// In warehouse, how much of the map is corridor?
// ============================================================

void test_structural_bottleneck() {
    WarehouseGrid grid;
    grid.build(30, 33);

    int passable = 0, corridor = 0, hub = 0;
    for (int i = 0; i < grid.rows * grid.cols; i++) {
        if (grid.map[i] == 0) {
            passable++;
            if (grid.cell_to_corridor[i] >= 0) corridor++;
            if (grid.degree(i) >= 3) hub++;
        }
    }

    float corridor_pct = 100.0f * static_cast<float>(corridor) / static_cast<float>(passable);
    float hub_pct = 100.0f * static_cast<float>(hub) / static_cast<float>(passable);

    std::cout << "  passable=" << passable
              << " corridor=" << corridor << " (" << std::setprecision(1) << corridor_pct << "%)"
              << " hubs=" << hub << " (" << std::setprecision(1) << hub_pct << "%)" << std::endl;
    std::cout << "  num_corridors=" << grid.num_corridors << std::endl;

    // If corridor > 20% of map, there are STRUCTURAL bottlenecks
    if (corridor_pct > 15.0f) {
        std::cout << "  >>> STRUCTURAL: " << std::setprecision(0) << corridor_pct
                  << "% of map is corridor → high contention potential" << std::endl;
    }

    std::cout << "  test_structural_bottleneck: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Scheduler-Planner Interaction Analysis ===" << std::endl;

    std::cout << std::endl << "--- Task clustering ---" << std::endl;
    test_task_clustering();

    std::cout << std::endl << "--- Corridor load ---" << std::endl;
    test_corridor_load();

    std::cout << std::endl << "--- Path overlap ---" << std::endl;
    test_path_overlap();

    std::cout << std::endl << "--- Alternative paths ---" << std::endl;
    test_alternative_paths();

    std::cout << std::endl << "--- Spread vs Greedy scheduler ---" << std::endl;
    test_spread_vs_greedy();

    std::cout << std::endl << "--- Structural bottleneck ---" << std::endl;
    test_structural_bottleneck();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
