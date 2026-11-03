// Warehouse Feature Ablation Test
// Systematically tests all 8 combinations of (rotation, congestion, supply_demand)
// on actual warehouse_small map data.
//
// Run: g++ -std=c++17 -O2 -o /tmp/wh_ablation tests/warehouse_ablation_test.cpp && /tmp/wh_ablation
//
// No Boost dependency. Reads map file directly.

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <random>
#include <queue>
#include <cassert>
#include <iomanip>
#include <unordered_set>
#include <unordered_map>
#include <functional>

// ============================================================
// Map
// ============================================================
struct Map {
    int rows = 0, cols = 0;
    std::vector<int> grid;
    std::vector<int> passable_cells;
    // BFS distance cache
    std::unordered_map<long long, int> dist_cache;

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line);
        std::getline(f, line); rows = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line); cols = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line);
        grid.resize(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < (int)line.size(); c++) {
                if (line[c] == '.' || line[c] == 'E' || line[c] == 'S')
                    grid[r * cols + c] = 0;
            }
        }
        for (int i = 0; i < rows * cols; i++)
            if (grid[i] == 0) passable_cells.push_back(i);
        return true;
    }

    int bfs_dist(int from, int to) {
        if (from == to) return 0;
        long long key = (long long)from * rows * cols + to;
        auto it = dist_cache.find(key);
        if (it != dist_cache.end()) return it->second;

        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q;
        dist[from] = 0; q.push(from);
        const int dr[] = {0, 1, 0, -1}, dc[] = {1, 0, -1, 0};
        while (!q.empty()) {
            int loc = q.front(); q.pop();
            int r = loc / cols, c = loc % cols;
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int nl = nr * cols + nc;
                if (grid[nl] != 0 || dist[nl] >= 0) continue;
                dist[nl] = dist[loc] + 1;
                if (nl == to) { dist_cache[key] = dist[nl]; return dist[nl]; }
                q.push(nl);
            }
        }
        dist_cache[key] = 999999;
        return 999999;
    }
};

// ============================================================
// Zone (mirrors WarehouseOpt)
// ============================================================
struct ZoneInfo {
    std::vector<int> cell_zone;
    int num_zones = 0;
    std::vector<int> zone_passable;

    void build(const Map& m) {
        int sz = m.rows * m.cols;
        cell_zone.assign(sz, -1);
        int shelf_start = 8, shelf_end = m.rows - 9;
        int shelf_repeat = 3, col_div = 4;
        int max_cg = (m.cols + col_div - 1) / col_div;
        for (int r = 0; r < m.rows; r++) {
            for (int c = 0; c < m.cols; c++) {
                int loc = r * m.cols + c;
                if (m.grid[loc] == 1) continue;
                if (r <= 2 || r >= m.rows - 2) cell_zone[loc] = 0;
                else if (r == 3 || r == m.rows - 4) cell_zone[loc] = 1;
                else if ((r >= 4 && r < shelf_start) || (r > shelf_end && r < m.rows - 4))
                    cell_zone[loc] = 2;
                else cell_zone[loc] = 3 + ((r - shelf_start) / shelf_repeat) * max_cg + c / col_div;
            }
        }
        int mx = *std::max_element(cell_zone.begin(), cell_zone.end());
        num_zones = mx + 1;
        zone_passable.assign(num_zones, 0);
        for (int loc = 0; loc < sz; loc++)
            if (cell_zone[loc] >= 0) zone_passable[cell_zone[loc]]++;
    }
};

// ============================================================
// Cost functions (parameterized ON/OFF)
// ============================================================
struct CostConfig {
    bool use_rotation = false;
    bool use_congestion = false;
    bool use_supply_demand = false;
    std::string name;

    // Congestion params
    float alpha = 7.0f;
    float zone_cap_div = 6.0f;
    float soft_cap_mult = 1.2f;
    float max_cong_pen = 12.0f;

    // Rotation params
    float w_rot = 1.0f;

    // Supply/demand params
    float delta = 2.0f;
};

struct ObsCong {
    std::vector<int> zone_agent_count;
    std::vector<int> zone_free_agent;
    std::vector<int> zone_free_task;
    std::vector<int> zone_inbound;

    void build(int num_zones, const std::vector<int>& agent_locs,
               const std::vector<int>& agent_goals,
               const std::unordered_set<int>& free_agents,
               const std::vector<int>& task_pickups,
               const std::unordered_set<int>& free_tasks,
               const ZoneInfo& zi) {
        zone_agent_count.assign(num_zones, 0);
        zone_free_agent.assign(num_zones, 0);
        zone_free_task.assign(num_zones, 0);
        zone_inbound.assign(num_zones, 0);
        for (int i = 0; i < (int)agent_locs.size(); i++) {
            int z = zi.cell_zone[agent_locs[i]];
            if (z < 0 || z >= num_zones) continue;
            zone_agent_count[z]++;
            if (free_agents.count(i)) zone_free_agent[z]++;
            if (i < (int)agent_goals.size() && agent_goals[i] >= 0) {
                int gz = zi.cell_zone[agent_goals[i]];
                if (gz >= 0 && gz < num_zones) zone_inbound[gz]++;
            }
        }
        for (int tid : free_tasks) {
            if (tid < (int)task_pickups.size()) {
                int z = zi.cell_zone[task_pickups[tid]];
                if (z >= 0 && z < num_zones) zone_free_task[z]++;
            }
        }
    }

    float pickup_pressure(int z) const {
        return (float)(zone_agent_count[z] + zone_inbound[z]);
    }
    float free_supply(int z) const {
        return (float)zone_free_agent[z];
    }
};

float compute_rotation(int aloc, int aori, int tloc, int cols) {
    if (aloc == tloc) return 0;
    int dr = (tloc / cols) - (aloc / cols);
    int dc = (tloc % cols) - (aloc % cols);
    if (dr == 0 && dc == 0) return 0;
    int needed = (std::abs(dc) >= std::abs(dr)) ? ((dc > 0) ? 0 : 2) : ((dr > 0) ? 1 : 3);
    int diff = std::abs(needed - aori);
    if (diff == 3) diff = 1;
    return (float)diff;
}

float compute_congestion(float load, int passable, const CostConfig& cfg) {
    float cap = std::max(1.0f, passable / cfg.zone_cap_div);
    float sc = cap * cfg.soft_cap_mult;
    float excess = std::max(0.0f, load - sc);
    float ratio = excess / std::max(1.0f, sc);
    return std::min(cfg.alpha * ratio, cfg.max_cong_pen);
}

float compute_supply_demand(float supply, int committed, int free_tasks, float delta) {
    float s = supply + (float)committed;
    float d = (float)free_tasks;
    if (d <= 0) return 0;
    float r = s / d;
    if (r > 2.0f) return delta * (r - 1.0f);
    if (r < 0.5f) return -delta * 0.5f * (1.0f - r);
    return 0;
}

float total_cost(int agent_id, int aloc, int aori, int task_pickup,
                 Map& map, const ZoneInfo& zi, const ObsCong& obs,
                 const CostConfig& cfg) {
    float dist = (float)map.bfs_dist(aloc, task_pickup);
    if (dist > 9999) return 1e9f;

    float cost = dist;

    if (cfg.use_rotation)
        cost += cfg.w_rot * compute_rotation(aloc, aori, task_pickup, map.cols);

    if (cfg.use_congestion) {
        int pz = zi.cell_zone[task_pickup];
        if (pz >= 0 && pz < zi.num_zones) {
            float load = obs.pickup_pressure(pz);
            cost += compute_congestion(load, zi.zone_passable[pz], cfg);
        }
    }

    if (cfg.use_supply_demand) {
        int pz = zi.cell_zone[task_pickup];
        if (pz >= 0 && pz < zi.num_zones)
            cost += compute_supply_demand(obs.free_supply(pz), 0,
                                           obs.zone_free_task[pz], cfg.delta);
    }

    return cost;
}

// ============================================================
// Greedy assignment (mirrors TaskScheduler::plan main loop)
// ============================================================
struct AssignResult {
    int assigned_count = 0;
    float total_distance = 0;      // sum of BFS distances of assigned pairs
    float total_cost = 0;          // sum of full cost
    float avg_pickup_zone_load = 0;// avg agent count in assigned pickup zones
    int unique_pickup_zones = 0;   // how many different zones are targeted
    std::vector<std::pair<int,int>> assignments; // (agent, task)
};

AssignResult greedy_assign(const std::vector<int>& free_agents_vec,
                           const std::vector<int>& free_tasks_vec,
                           const std::vector<int>& agent_locs,
                           const std::vector<int>& agent_oris,
                           const std::vector<int>& task_pickups,
                           Map& map, const ZoneInfo& zi,
                           const ObsCong& obs, const CostConfig& cfg) {
    AssignResult res;
    std::unordered_set<int> assigned_agents, assigned_tasks;

    // Build all (agent, task) candidates, sort by cost
    struct Cand { int agent; int task; float cost; float dist; };
    std::vector<Cand> cands;
    cands.reserve(free_agents_vec.size() * free_tasks_vec.size());

    for (int a : free_agents_vec) {
        for (int t : free_tasks_vec) {
            float c = total_cost(a, agent_locs[a], agent_oris[a],
                                  task_pickups[t], map, zi, obs, cfg);
            float d = (float)map.bfs_dist(agent_locs[a], task_pickups[t]);
            if (c < 1e8f)
                cands.push_back({a, t, c, d});
        }
    }

    std::sort(cands.begin(), cands.end(),
              [](const Cand& a, const Cand& b) { return a.cost < b.cost; });

    std::unordered_set<int> used_zones;
    float zone_load_sum = 0;

    for (auto& c : cands) {
        if (assigned_agents.count(c.agent) || assigned_tasks.count(c.task)) continue;
        assigned_agents.insert(c.agent);
        assigned_tasks.insert(c.task);
        res.assignments.push_back({c.agent, c.task});
        res.assigned_count++;
        res.total_distance += c.dist;
        res.total_cost += c.cost;

        int pz = zi.cell_zone[task_pickups[c.task]];
        if (pz >= 0) {
            used_zones.insert(pz);
            zone_load_sum += obs.zone_agent_count[pz];
        }
    }

    res.unique_pickup_zones = (int)used_zones.size();
    res.avg_pickup_zone_load = res.assigned_count > 0
        ? zone_load_sum / res.assigned_count : 0;

    return res;
}

// ============================================================
// Multi-round simulation
// ============================================================
struct SimResult {
    int total_tasks_completed = 0;
    float avg_service_time = 0;
    std::vector<int> tasks_per_round;
};

SimResult simulate_rounds(int num_rounds, int num_agents, int tasks_per_round_count,
                          Map& map, const ZoneInfo& zi, const CostConfig& cfg,
                          std::mt19937& rng) {
    SimResult sim;

    // Initial agent placement
    std::vector<int> agent_locs(num_agents);
    std::vector<int> agent_oris(num_agents);
    std::vector<int> agent_goals(num_agents, -1);
    std::vector<int> agent_task(num_agents, -1); // assigned task
    std::vector<int> agent_remaining(num_agents, 0); // ticks to finish

    for (int i = 0; i < num_agents; i++) {
        agent_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
        agent_oris[i] = rng() % 4;
    }

    int next_task_id = 0;
    std::vector<int> task_pickups;
    std::vector<int> task_deliveries;

    // Generate initial tasks
    for (int i = 0; i < num_agents * 2; i++) {
        task_pickups.push_back(map.passable_cells[rng() % map.passable_cells.size()]);
        task_deliveries.push_back(map.passable_cells[rng() % map.passable_cells.size()]);
        next_task_id++;
    }

    for (int round = 0; round < num_rounds; round++) {
        // Find free agents/tasks
        std::unordered_set<int> free_agents_set, free_tasks_set;
        std::vector<int> free_agents_vec, free_tasks_vec;

        for (int i = 0; i < num_agents; i++) {
            if (agent_remaining[i] <= 0) {
                if (agent_task[i] >= 0) {
                    sim.total_tasks_completed++;
                    agent_task[i] = -1;
                    agent_goals[i] = -1;
                }
                free_agents_set.insert(i);
                free_agents_vec.push_back(i);
            } else {
                agent_remaining[i]--;
            }
        }

        // Ensure enough free tasks
        while ((int)free_tasks_set.size() < (int)free_agents_vec.size() + tasks_per_round_count) {
            int tid = next_task_id++;
            if (tid >= (int)task_pickups.size()) {
                task_pickups.push_back(map.passable_cells[rng() % map.passable_cells.size()]);
                task_deliveries.push_back(map.passable_cells[rng() % map.passable_cells.size()]);
            }
            free_tasks_set.insert(tid);
            free_tasks_vec.push_back(tid);
        }

        if (free_agents_vec.empty()) {
            sim.tasks_per_round.push_back(0);
            continue;
        }

        // Build observed congestion
        ObsCong obs;
        obs.build(zi.num_zones, agent_locs, agent_goals, free_agents_set,
                  task_pickups, free_tasks_set, zi);

        // Assign
        auto result = greedy_assign(free_agents_vec, free_tasks_vec,
                                     agent_locs, agent_oris, task_pickups,
                                     map, zi, obs, cfg);

        // Execute assignments
        for (auto& [a, t] : result.assignments) {
            agent_task[a] = t;
            int pickup = task_pickups[t];
            int delivery = (t < (int)task_deliveries.size()) ? task_deliveries[t] : pickup;
            int service = map.bfs_dist(agent_locs[a], pickup)
                        + map.bfs_dist(pickup, delivery);
            agent_remaining[a] = std::max(1, service);
            agent_goals[a] = pickup;

            // Simulate movement: agent moves toward pickup
            // (simplified: teleport to pickup after service time)
            // For next round, agent is at delivery
            agent_locs[a] = delivery;
            agent_oris[a] = rng() % 4;
        }

        sim.tasks_per_round.push_back(result.assigned_count);
    }

    // Count remaining completions
    for (int i = 0; i < num_agents; i++) {
        if (agent_task[i] >= 0 && agent_remaining[i] <= 0)
            sim.total_tasks_completed++;
    }

    return sim;
}

// ============================================================
// Main: Run all 8 ablation configs
// ============================================================
int main() {
    Map map;
    if (!map.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map" << std::endl;
        return 1;
    }
    std::cout << "Map: " << map.rows << "x" << map.cols
              << " passable=" << map.passable_cells.size() << std::endl;

    ZoneInfo zi;
    zi.build(map);
    std::cout << "Zones: " << zi.num_zones << std::endl;

    // 8 configs: all combinations of (rot, cong, sd)
    std::vector<CostConfig> configs;
    for (int rot = 0; rot <= 1; rot++) {
        for (int cong = 0; cong <= 1; cong++) {
            for (int sd = 0; sd <= 1; sd++) {
                CostConfig cfg;
                cfg.use_rotation = rot;
                cfg.use_congestion = cong;
                cfg.use_supply_demand = sd;
                cfg.name = std::string(rot ? "ROT" : "---")
                         + " " + (cong ? "CONG" : "----")
                         + " " + (sd ? "S/D" : "---");
                configs.push_back(cfg);
            }
        }
    }

    int num_agents = 200;
    int num_rounds = 50;  // simulate 50 assignment rounds
    int tasks_per_round = 10;
    int num_seeds = 5;    // average over 5 random seeds

    std::cout << "\nSimulation: " << num_agents << " agents, "
              << num_rounds << " rounds, " << num_seeds << " seeds"
              << std::endl;

    // Header
    std::cout << "\n"
              << std::setw(20) << "Config"
              << std::setw(10) << "Tasks"
              << std::setw(12) << "AvgDist"
              << std::setw(12) << "AvgCost"
              << std::setw(10) << "Zones"
              << std::setw(12) << "AvgZLoad"
              << std::setw(10) << "Flips"
              << std::endl;
    std::cout << std::string(86, '-') << std::endl;

    // Baseline results (per seed) for flip counting
    std::vector<std::vector<std::pair<int,int>>> baseline_assignments_per_seed;

    for (int ci = 0; ci < (int)configs.size(); ci++) {
        auto& cfg = configs[ci];

        float total_tasks = 0, total_avg_dist = 0, total_avg_cost = 0;
        float total_zones = 0, total_zload = 0;
        int total_flips = 0;
        int total_assign = 0;

        for (int seed = 0; seed < num_seeds; seed++) {
            std::mt19937 rng(42 + seed);

            // Also do single-round comparison for flip counting
            // Generate same scenario
            std::mt19937 rng2(42 + seed);
            std::vector<int> alocs(num_agents), aoris(num_agents), agoals(num_agents, -1);
            for (int i = 0; i < num_agents; i++) {
                alocs[i] = map.passable_cells[rng2() % map.passable_cells.size()];
                aoris[i] = rng2() % 4;
            }
            int num_tasks = 150;
            std::vector<int> tpickups(num_tasks), tdeliveries(num_tasks);
            for (int i = 0; i < num_tasks; i++) {
                tpickups[i] = map.passable_cells[rng2() % map.passable_cells.size()];
                tdeliveries[i] = map.passable_cells[rng2() % map.passable_cells.size()];
            }

            std::unordered_set<int> free_a, free_t;
            std::vector<int> free_av, free_tv;
            for (int i = 0; i < num_agents; i++) { free_a.insert(i); free_av.push_back(i); }
            for (int i = 0; i < num_tasks; i++) { free_t.insert(i); free_tv.push_back(i); }

            ObsCong obs;
            obs.build(zi.num_zones, alocs, agoals, free_a, tpickups, free_t, zi);

            auto result = greedy_assign(free_av, free_tv, alocs, aoris, tpickups,
                                         map, zi, obs, cfg);

            total_assign += result.assigned_count;
            total_avg_dist += result.total_distance;
            total_avg_cost += result.total_cost;
            total_zones += result.unique_pickup_zones;
            total_zload += result.avg_pickup_zone_load;

            // Count flips vs baseline
            if (ci == 0) {
                // This IS the baseline
                baseline_assignments_per_seed.push_back(result.assignments);
            } else if (seed < (int)baseline_assignments_per_seed.size()) {
                // Compare with baseline
                auto& base = baseline_assignments_per_seed[seed];
                std::unordered_map<int, int> base_map;
                for (auto& [a, t] : base) base_map[a] = t;
                for (auto& [a, t] : result.assignments) {
                    auto it = base_map.find(a);
                    if (it != base_map.end() && it->second != t)
                        total_flips++;
                }
            }

            // Multi-round sim
            auto sim = simulate_rounds(num_rounds, num_agents, tasks_per_round,
                                        map, zi, cfg, rng);
            total_tasks += sim.total_tasks_completed;
        }

        float n = (float)num_seeds;
        std::cout << std::setw(20) << cfg.name
                  << std::setw(10) << std::fixed << std::setprecision(0) << total_tasks / n
                  << std::setw(12) << std::setprecision(1) << total_avg_dist / total_assign
                  << std::setw(12) << std::setprecision(1) << total_avg_cost / total_assign
                  << std::setw(10) << std::setprecision(0) << total_zones / n
                  << std::setw(12) << std::setprecision(1) << total_zload / n
                  << std::setw(10) << total_flips
                  << std::endl;
    }

    std::cout << "\n=== Legend ===" << std::endl;
    std::cout << "Tasks: multi-round sim total completed" << std::endl;
    std::cout << "AvgDist: avg BFS distance per assignment (lower=closer tasks)" << std::endl;
    std::cout << "AvgCost: avg full cost per assignment" << std::endl;
    std::cout << "Zones: unique pickup zones used (higher=more spread)" << std::endl;
    std::cout << "AvgZLoad: avg zone agent count at pickup zone" << std::endl;
    std::cout << "Flips: assignments changed vs baseline (row 1)" << std::endl;

    return 0;
}
