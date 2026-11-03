// Realistic warehouse assignment simulation test.
// Loads actual warehouse_small map, places agents, generates tasks,
// and compares cost distributions with/without congestion penalty.
//
// Run: g++ -std=c++17 -o /tmp/wh_sim tests/warehouse_assignment_sim.cpp && /tmp/wh_sim
//
// No Boost dependency. Reads map file directly.

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <random>
#include <unordered_map>
#include <queue>
#include <cassert>

// ============================================================
// Map loading
// ============================================================
struct Map {
    int rows = 0, cols = 0;
    std::vector<int> grid;  // 0=passable, 1=obstacle
    std::vector<int> passable_cells;

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line); // "type octile"
        std::getline(f, line); rows = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line); cols = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line); // "map"
        grid.resize(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < (int)line.size(); c++) {
                char ch = line[c];
                if (ch == '.' || ch == 'E' || ch == 'S')
                    grid[r * cols + c] = 0;
            }
        }
        for (int i = 0; i < rows * cols; i++)
            if (grid[i] == 0) passable_cells.push_back(i);
        return true;
    }

    int bfs_dist(int from, int to) const {
        if (from == to) return 0;
        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q;
        dist[from] = 0;
        q.push(from);
        const int dr[] = {0, 1, 0, -1};
        const int dc[] = {1, 0, -1, 0};
        while (!q.empty()) {
            int loc = q.front(); q.pop();
            int r = loc / cols, c = loc % cols;
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int nloc = nr * cols + nc;
                if (grid[nloc] != 0 || dist[nloc] >= 0) continue;
                dist[nloc] = dist[loc] + 1;
                if (nloc == to) return dist[nloc];
                q.push(nloc);
            }
        }
        return 999999;
    }
};

// ============================================================
// Simplified zone classification (mirrors WarehouseOpt)
// ============================================================
struct ZoneInfo {
    std::vector<int> cell_zone;
    int num_zones = 0;
    std::vector<int> zone_passable_count;

    void build(const Map& map) {
        cell_zone.assign(map.rows * map.cols, -1);
        int shelf_start = 8, shelf_end = map.rows - 9;
        int shelf_repeat = 3, col_divisor = 4;
        int max_col_groups = (map.cols + col_divisor - 1) / col_divisor;

        for (int r = 0; r < map.rows; r++) {
            for (int c = 0; c < map.cols; c++) {
                int loc = r * map.cols + c;
                if (map.grid[loc] == 1) continue;
                if (r <= 2 || r >= map.rows - 2)
                    cell_zone[loc] = 0; // ENDPOINT
                else if (r == 3 || r == map.rows - 4)
                    cell_zone[loc] = 1; // CORRIDOR
                else if (r >= 4 && r < shelf_start)
                    cell_zone[loc] = 2; // ACCESS
                else if (r > shelf_end && r < map.rows - 4)
                    cell_zone[loc] = 2; // ACCESS
                else {
                    int cg = c / col_divisor;
                    int rg = (r - shelf_start) / shelf_repeat;
                    cell_zone[loc] = 3 + rg * max_col_groups + cg;
                }
            }
        }

        // Count zones
        int max_zone = *std::max_element(cell_zone.begin(), cell_zone.end());
        num_zones = max_zone + 1;
        zone_passable_count.assign(num_zones, 0);
        for (int loc = 0; loc < (int)cell_zone.size(); loc++)
            if (cell_zone[loc] >= 0) zone_passable_count[cell_zone[loc]]++;
    }
};

// ============================================================
// Phase D cost functions (exact copies from TaskScheduler.cpp)
// ============================================================
static float PARAM_ALPHA   = 7.0f;
static float ZONE_CAP_DIV  = 6.0f;
static float SOFT_CAP_MULT = 1.2f;
static float MAX_CONG_PEN  = 12.0f;
static float PARAM_W_ROT   = 1.0f;
static float PARAM_DELTA   = 2.0f;

float rotation_cost(int agent_loc, int agent_ori, int target_loc, int cols) {
    if (agent_loc == target_loc) return 0.0f;
    int dr = (target_loc / cols) - (agent_loc / cols);
    int dc = (target_loc % cols) - (agent_loc % cols);
    if (dr == 0 && dc == 0) return 0.0f;
    int needed = (std::abs(dc) >= std::abs(dr)) ? ((dc > 0) ? 0 : 2) : ((dr > 0) ? 1 : 3);
    int diff = std::abs(needed - agent_ori);
    if (diff == 3) diff = 1;
    return PARAM_W_ROT * diff;
}

float zone_congestion(float load, int zone_passable) {
    float cap = std::max(1.0f, zone_passable / ZONE_CAP_DIV);
    float soft_cap = cap * SOFT_CAP_MULT;
    float excess = std::max(0.0f, load - soft_cap);
    float ratio = excess / std::max(1.0f, soft_cap);
    return std::min(PARAM_ALPHA * ratio, MAX_CONG_PEN);
}

// ============================================================
// Simulation
// ============================================================
int main() {
    Map map;
    std::string map_path = "example_problems/warehouse.domain/maps/warehouse_small.map";
    if (!map.load(map_path)) {
        std::cerr << "Failed to load " << map_path << std::endl;
        return 1;
    }
    std::cout << "Map: " << map.rows << "x" << map.cols
              << " passable=" << map.passable_cells.size() << std::endl;

    ZoneInfo zones;
    zones.build(map);
    std::cout << "Zones: " << zones.num_zones << std::endl;

    // Place 200 agents randomly
    std::mt19937 rng(42);
    int num_agents = 200;
    int num_tasks = 100;

    std::vector<int> agent_locs(num_agents);
    std::vector<int> agent_oris(num_agents);
    for (int i = 0; i < num_agents; i++) {
        agent_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
        agent_oris[i] = rng() % 4;
    }

    // Generate tasks (pickup + delivery)
    struct Task { int pickup; int delivery; };
    std::vector<Task> tasks(num_tasks);
    for (int i = 0; i < num_tasks; i++) {
        tasks[i].pickup = map.passable_cells[rng() % map.passable_cells.size()];
        tasks[i].delivery = map.passable_cells[rng() % map.passable_cells.size()];
    }

    // Compute zone loads
    std::vector<int> zone_agent_count(zones.num_zones, 0);
    for (int i = 0; i < num_agents; i++) {
        int z = zones.cell_zone[agent_locs[i]];
        if (z >= 0) zone_agent_count[z]++;
    }

    // For each agent, compare: baseline cost vs Phase D cost for all tasks
    std::cout << "\n=== Cost Distribution Analysis ===" << std::endl;
    std::cout << "For 20 random agents, show top-5 tasks by baseline and Phase D cost\n" << std::endl;

    int flipped_count = 0;
    int total_comparisons = 0;

    // Sample 20 agents
    std::vector<int> sample_agents;
    for (int i = 0; i < std::min(20, num_agents); i++)
        sample_agents.push_back(i);

    for (int aid : sample_agents) {
        int aloc = agent_locs[aid];
        int aori = agent_oris[aid];
        int azone = zones.cell_zone[aloc];

        struct Scored { int tid; float dist; float rot; float cong; float total_base; float total_phaseD; };
        std::vector<Scored> scored;

        for (int t = 0; t < num_tasks; t++) {
            float d = (float)map.bfs_dist(aloc, tasks[t].pickup);
            if (d > 100) continue;  // skip unreachable
            float r = rotation_cost(aloc, aori, tasks[t].pickup, map.cols);
            int pickup_zone = zones.cell_zone[tasks[t].pickup];
            float c = (pickup_zone >= 0)
                ? zone_congestion((float)zone_agent_count[pickup_zone],
                                   zones.zone_passable_count[pickup_zone])
                : 0.0f;
            scored.push_back({t, d, r, c, d, d + r + c});
        }

        if (scored.size() < 2) continue;

        // Sort by baseline (distance only)
        auto baseline_order = scored;
        std::sort(baseline_order.begin(), baseline_order.end(),
                  [](auto& a, auto& b) { return a.total_base < b.total_base; });

        // Sort by Phase D cost
        auto phaseD_order = scored;
        std::sort(phaseD_order.begin(), phaseD_order.end(),
                  [](auto& a, auto& b) { return a.total_phaseD < b.total_phaseD; });

        // Check if #1 pick changed
        bool flipped = baseline_order[0].tid != phaseD_order[0].tid;
        if (flipped) flipped_count++;
        total_comparisons++;

        if (aid < 5 || flipped) {
            std::cout << "Agent " << aid << " (loc=" << aloc << " zone=" << azone << ")";
            if (flipped) std::cout << " [FLIPPED]";
            std::cout << std::endl;

            std::cout << "  Baseline top-3: ";
            for (int i = 0; i < std::min(3, (int)baseline_order.size()); i++) {
                auto& s = baseline_order[i];
                std::cout << "T" << s.tid << "(d=" << s.dist << ") ";
            }
            std::cout << std::endl;

            std::cout << "  Phase-D top-3: ";
            for (int i = 0; i < std::min(3, (int)phaseD_order.size()); i++) {
                auto& s = phaseD_order[i];
                std::cout << "T" << s.tid << "(d=" << s.dist
                          << " r=" << s.rot << " c=" << s.cong
                          << " tot=" << s.total_phaseD << ") ";
            }
            std::cout << std::endl;
        }
    }

    std::cout << "\n=== Summary ===" << std::endl;
    std::cout << "Flipped assignments: " << flipped_count << "/" << total_comparisons << std::endl;

    // Congestion penalty distribution across all (agent, task) pairs
    std::vector<float> all_cong;
    std::vector<float> all_rot;
    for (int aid = 0; aid < std::min(50, num_agents); aid++) {
        for (int t = 0; t < num_tasks; t++) {
            int pickup_zone = zones.cell_zone[tasks[t].pickup];
            if (pickup_zone < 0) continue;
            float c = zone_congestion((float)zone_agent_count[pickup_zone],
                                       zones.zone_passable_count[pickup_zone]);
            float r = rotation_cost(agent_locs[aid], agent_oris[aid],
                                     tasks[t].pickup, map.cols);
            all_cong.push_back(c);
            all_rot.push_back(r);
        }
    }

    std::sort(all_cong.begin(), all_cong.end());
    std::sort(all_rot.begin(), all_rot.end());

    auto percentile = [](const std::vector<float>& v, float p) -> float {
        if (v.empty()) return 0;
        int idx = (int)(v.size() * p);
        if (idx >= (int)v.size()) idx = v.size() - 1;
        return v[idx];
    };

    std::cout << "\nCongestion penalty distribution (n=" << all_cong.size() << "):" << std::endl;
    std::cout << "  p0=" << all_cong.front() << " p25=" << percentile(all_cong, 0.25)
              << " p50=" << percentile(all_cong, 0.5) << " p75=" << percentile(all_cong, 0.75)
              << " p95=" << percentile(all_cong, 0.95) << " max=" << all_cong.back() << std::endl;

    float nonzero = std::count_if(all_cong.begin(), all_cong.end(), [](float v) { return v > 0.01f; });
    std::cout << "  Nonzero: " << nonzero << "/" << all_cong.size()
              << " (" << 100.0f * nonzero / all_cong.size() << "%)" << std::endl;

    std::cout << "\nRotation cost distribution (n=" << all_rot.size() << "):" << std::endl;
    std::cout << "  p0=" << all_rot.front() << " p25=" << percentile(all_rot, 0.25)
              << " p50=" << percentile(all_rot, 0.5) << " p75=" << percentile(all_rot, 0.75)
              << " max=" << all_rot.back() << std::endl;

    return 0;
}
