// Comprehensive rotation cost analysis test.
// Simulates agent movement over time with MAPF_T mechanics (max_counter ticks per action).
// Compares 4 scheduler configurations: baseline, rotation-only, congestion-only, S/D-only.
//
// Key questions answered:
//   Q1: How many ticks does rotation actually waste per task completion?
//   Q2: Does scheduler rotation cost help or hurt when PIBT forward-preference exists?
//   Q3: Why does supply_demand degrade performance?
//   Q4: What is the interaction between rotation cost and congestion?
//
// Run: g++ -std=c++17 -O2 -o /tmp/rot_analysis tests/rotation_analysis_test.cpp && /tmp/rot_analysis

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
#include <array>
#include <iomanip>
#include <functional>

// ============================================================
// Map loading (same as warehouse_assignment_sim)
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

    bool is_passable(int loc) const {
        return loc >= 0 && loc < rows * cols && grid[loc] == 0;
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

    // BFS with path: returns the direction of first step
    int bfs_first_direction(int from, int to) const {
        if (from == to) return -1;
        std::vector<int> parent(rows * cols, -1);
        std::vector<int> parent_dir(rows * cols, -1);
        std::queue<int> q;
        parent[from] = from;
        q.push(from);
        // 0=east(+1), 1=south(+cols), 2=west(-1), 3=north(-cols)
        const int dmove[] = {1, cols, -1, -cols};
        while (!q.empty()) {
            int loc = q.front(); q.pop();
            int r = loc / cols, c = loc % cols;
            for (int d = 0; d < 4; d++) {
                int nr = r + (d == 1 ? 1 : (d == 3 ? -1 : 0));
                int nc = c + (d == 0 ? 1 : (d == 2 ? -1 : 0));
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int nloc = nr * cols + nc;
                if (grid[nloc] != 0 || parent[nloc] >= 0) continue;
                parent[nloc] = loc;
                parent_dir[nloc] = d;
                if (nloc == to) {
                    // Trace back to find first direction from 'from'
                    int cur = to;
                    while (parent[cur] != from) cur = parent[cur];
                    return parent_dir[cur];
                }
                q.push(nloc);
            }
        }
        return -1;
    }
};

// ============================================================
// Zone classification (mirrors WarehouseOpt)
// ============================================================
struct ZoneInfo {
    std::vector<int> cell_zone;
    int num_zones = 0;
    std::vector<int> zone_passable_count;

    void build(const Map& map) {
        cell_zone.assign(map.rows * map.cols, -1);
        int shelf_start = 8, shelf_end = map.rows - 9;
        int col_divisor = 4;
        int max_col_groups = (map.cols + col_divisor - 1) / col_divisor;
        int shelf_repeat = 3;

        for (int r = 0; r < map.rows; r++) {
            for (int c = 0; c < map.cols; c++) {
                int loc = r * map.cols + c;
                if (map.grid[loc] == 1) continue;
                if (r <= 2 || r >= map.rows - 2)
                    cell_zone[loc] = 0;
                else if (r == 3 || r == map.rows - 4)
                    cell_zone[loc] = 1;
                else if (r >= 4 && r < shelf_start)
                    cell_zone[loc] = 2;
                else if (r > shelf_end && r < map.rows - 4)
                    cell_zone[loc] = 2;
                else {
                    int cg = c / col_divisor;
                    int rg = (r - shelf_start) / shelf_repeat;
                    cell_zone[loc] = 3 + rg * max_col_groups + cg;
                }
            }
        }
        int max_zone = *std::max_element(cell_zone.begin(), cell_zone.end());
        num_zones = max_zone + 1;
        zone_passable_count.assign(num_zones, 0);
        for (int loc = 0; loc < (int)cell_zone.size(); loc++)
            if (cell_zone[loc] >= 0) zone_passable_count[cell_zone[loc]]++;
    }
};

// ============================================================
// Phase D cost functions (exact copies)
// ============================================================
static float PARAM_ALPHA    = 7.0f;
static float ZONE_CAP_DIV   = 6.0f;
static float SOFT_CAP_MULT  = 1.2f;
static float MAX_CONG_PEN   = 12.0f;
static float PARAM_W_ROT    = 1.0f;
static float PARAM_DELTA    = 2.0f;

float rotation_cost_estimate(int agent_loc, int agent_ori, int target_loc, int cols) {
    if (agent_loc == target_loc) return 0.0f;
    int dr = (target_loc / cols) - (agent_loc / cols);
    int dc = (target_loc % cols) - (agent_loc % cols);
    if (dr == 0 && dc == 0) return 0.0f;
    int needed;
    if (std::abs(dc) >= std::abs(dr))
        needed = (dc > 0) ? 0 : 2;
    else
        needed = (dr > 0) ? 1 : 3;
    int diff = std::abs(needed - agent_ori);
    if (diff == 3) diff = 1;
    return static_cast<float>(diff);
}

float zone_congestion_cost(int pickup_loc, const ZoneInfo& zones,
                            const std::vector<int>& zone_agent_count) {
    int pz = zones.cell_zone[pickup_loc];
    if (pz < 0 || pz >= zones.num_zones) return 0.0f;
    float load = static_cast<float>(zone_agent_count[pz]);
    float cap = std::max(1.0f, static_cast<float>(zones.zone_passable_count[pz]) / ZONE_CAP_DIV);
    float soft_cap = cap * SOFT_CAP_MULT;
    float excess = std::max(0.0f, load - soft_cap);
    float ratio = excess / std::max(1.0f, soft_cap);
    return std::min(PARAM_ALPHA * ratio, MAX_CONG_PEN);
}

float supply_demand_cost(int pickup_loc, const ZoneInfo& zones,
                          const std::vector<int>& zone_agent_count,
                          const std::vector<int>& zone_free_task_count) {
    int pz = zones.cell_zone[pickup_loc];
    if (pz < 0 || pz >= zones.num_zones) return 0.0f;
    float supply = static_cast<float>(zone_agent_count[pz]);
    float demand = static_cast<float>(zone_free_task_count[pz]);
    if (demand <= 0.0f) return 0.0f;
    float ratio = supply / demand;
    if (ratio > 2.0f) return PARAM_DELTA * (ratio - 1.0f);
    if (ratio < 0.5f) return -PARAM_DELTA * 0.5f * (1.0f - ratio);
    return 0.0f;
}

// ============================================================
// Agent simulation with MAPF_T mechanics
// ============================================================
struct Agent {
    int loc;
    int orientation; // 0=E, 1=S, 2=W, 3=N
    int target_loc;  // current pickup target (-1 if none)
    int task_id;
    int ticks_moving;     // ticks spent on FW actions
    int ticks_rotating;   // ticks spent on CR/CCR actions
    int ticks_waiting;    // ticks spent on W actions
    int tasks_completed;
    int total_rotation_actions; // count of CR/CCR actions taken
};

// Simulate one agent moving toward its target using greedy BFS + PIBT-like forward preference
// Returns: number of ticks to reach target (or -1 if unreachable)
struct MoveResult {
    int ticks_total;
    int ticks_fw;
    int ticks_rot;
    int ticks_wait;
    int rotation_actions;
};

MoveResult simulate_agent_move(const Map& map, int start_loc, int start_ori,
                                int target_loc, int max_counter = 10,
                                int max_ticks = 5000) {
    MoveResult result = {0, 0, 0, 0, 0};
    int loc = start_loc;
    int ori = start_ori;

    for (int tick = 0; tick < max_ticks; tick++) {
        if (loc == target_loc) {
            result.ticks_total = tick;
            return result;
        }

        // Determine desired direction to target
        int desired_dir = map.bfs_first_direction(loc, target_loc);
        if (desired_dir < 0) {
            // Unreachable
            result.ticks_total = -1;
            return result;
        }

        // If facing the right way, move forward
        if (ori == desired_dir) {
            // FW action takes max_counter ticks
            result.ticks_fw += max_counter;
            result.ticks_total += max_counter;
            tick += max_counter - 1; // skip ticks
            int dmove[] = {1, map.cols, -1, -map.cols};
            int next_loc = loc + dmove[ori];
            if (map.is_passable(next_loc)) {
                loc = next_loc;
            } else {
                // Blocked — wait instead
                result.ticks_fw -= max_counter;
                result.ticks_wait += max_counter;
            }
        } else {
            // Need to rotate — determine CW or CCW
            int cw_diff = (desired_dir - ori + 4) % 4;
            int ccw_diff = (ori - desired_dir + 4) % 4;

            // Each rotation action takes max_counter ticks
            if (cw_diff <= ccw_diff) {
                // Clockwise
                ori = (ori + 1) % 4;
            } else {
                // Counter-clockwise
                ori = (ori + 3) % 4;
            }
            result.ticks_rot += max_counter;
            result.ticks_total += max_counter;
            result.rotation_actions++;
            tick += max_counter - 1;
        }
    }
    result.ticks_total = max_ticks;
    return result;
}

// ============================================================
// TEST 1: Rotation tick cost analysis
// ============================================================
void test1_rotation_tick_cost(const Map& map) {
    std::cout << "========================================" << std::endl;
    std::cout << "TEST 1: Rotation Tick Cost Analysis" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Question: How many ticks does rotation waste per task?\n" << std::endl;

    std::mt19937 rng(42);
    int max_counter = 10; // default MAPF_T value
    int num_trials = 1000;

    // Statistics
    std::vector<int> fw_ticks_all, rot_ticks_all, total_ticks_all;
    std::vector<float> rot_fraction_all;
    // By initial orientation mismatch
    std::array<std::vector<int>, 4> total_by_mismatch; // 0, 1, 2, 3 turns needed

    for (int trial = 0; trial < num_trials; trial++) {
        int start = map.passable_cells[rng() % map.passable_cells.size()];
        int target = map.passable_cells[rng() % map.passable_cells.size()];
        if (start == target) continue;

        int ori = rng() % 4;
        int dist = map.bfs_dist(start, target);
        if (dist > 30 || dist < 2) continue; // focus on typical task distances

        MoveResult res = simulate_agent_move(map, start, ori, target, max_counter);
        if (res.ticks_total < 0 || res.ticks_total >= 5000) continue;

        fw_ticks_all.push_back(res.ticks_fw);
        rot_ticks_all.push_back(res.ticks_rot);
        total_ticks_all.push_back(res.ticks_total);

        float rot_frac = (res.ticks_total > 0)
            ? static_cast<float>(res.ticks_rot) / res.ticks_total : 0.0f;
        rot_fraction_all.push_back(rot_frac);

        // Classify by initial mismatch
        float rot_est = rotation_cost_estimate(start, ori, target, map.cols);
        int mismatch = static_cast<int>(rot_est);
        if (mismatch >= 0 && mismatch < 4)
            total_by_mismatch[mismatch].push_back(res.ticks_total);
    }

    auto percentile = [](std::vector<float>& v, float p) {
        if (v.empty()) return 0.0f;
        std::sort(v.begin(), v.end());
        int idx = std::min((int)(v.size() * p), (int)v.size() - 1);
        return v[idx];
    };
    auto percentile_i = [](std::vector<int>& v, float p) {
        if (v.empty()) return 0;
        std::sort(v.begin(), v.end());
        int idx = std::min((int)(v.size() * p), (int)v.size() - 1);
        return v[idx];
    };

    std::cout << "Trials: " << fw_ticks_all.size() << " (distance 2-30)" << std::endl;
    std::cout << "max_counter = " << max_counter << " ticks per action\n" << std::endl;

    float avg_fw = std::accumulate(fw_ticks_all.begin(), fw_ticks_all.end(), 0.0f) / fw_ticks_all.size();
    float avg_rot = std::accumulate(rot_ticks_all.begin(), rot_ticks_all.end(), 0.0f) / rot_ticks_all.size();
    float avg_total = std::accumulate(total_ticks_all.begin(), total_ticks_all.end(), 0.0f) / total_ticks_all.size();

    std::cout << std::fixed << std::setprecision(1);
    std::cout << "Average ticks: FW=" << avg_fw << " ROT=" << avg_rot
              << " TOTAL=" << avg_total << std::endl;
    std::cout << "Rotation fraction: avg=" << (avg_rot / avg_total * 100) << "%" << std::endl;
    std::cout << "Rotation fraction distribution:" << std::endl;
    std::cout << "  p25=" << percentile(rot_fraction_all, 0.25) * 100 << "%"
              << " p50=" << percentile(rot_fraction_all, 0.50) * 100 << "%"
              << " p75=" << percentile(rot_fraction_all, 0.75) * 100 << "%"
              << " p95=" << percentile(rot_fraction_all, 0.95) * 100 << "%" << std::endl;

    std::cout << "\nTicks by initial orientation mismatch:" << std::endl;
    for (int m = 0; m < 3; m++) {
        auto& v = total_by_mismatch[m];
        if (v.empty()) continue;
        float avg = std::accumulate(v.begin(), v.end(), 0.0f) / v.size();
        std::cout << "  Mismatch=" << m << " turns: n=" << v.size()
                  << " avg_ticks=" << avg
                  << " p50=" << percentile_i(v, 0.5)
                  << " overhead=" << (m * max_counter) << " ticks (" << m << " rotations × " << max_counter << ")" << std::endl;
    }

    // Key metric: what % of total time is spent rotating?
    float total_rot = std::accumulate(rot_ticks_all.begin(), rot_ticks_all.end(), 0.0f);
    float total_all = std::accumulate(total_ticks_all.begin(), total_ticks_all.end(), 0.0f);
    std::cout << "\n>>> TOTAL rotation overhead: " << total_rot << " / " << total_all
              << " = " << (total_rot / total_all * 100) << "% of all movement time" << std::endl;
}

// ============================================================
// TEST 2: Scheduler rotation cost vs PIBT forward-preference
// ============================================================
void test2_rotation_vs_forward_preference(const Map& map) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 2: Rotation Cost vs Forward-Preference" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Question: Does assigning forward-facing tasks reduce total ticks?\n" << std::endl;

    std::mt19937 rng(123);
    int max_counter = 10;
    int num_agents = 100;
    int tasks_per_agent = 5; // 5 candidate tasks each

    int total_ticks_baseline = 0;   // assign nearest by BFS distance
    int total_ticks_rot_aware = 0;  // assign nearest by BFS + rotation cost
    int total_tasks_baseline = 0;
    int total_tasks_rot_aware = 0;
    int baseline_rot_ticks = 0;
    int rot_aware_rot_ticks = 0;
    int flip_count = 0;
    int flip_better = 0;  // cases where rot-aware assignment was faster
    int flip_worse = 0;   // cases where rot-aware assignment was slower

    for (int a = 0; a < num_agents; a++) {
        int agent_loc = map.passable_cells[rng() % map.passable_cells.size()];
        int agent_ori = rng() % 4;

        // Generate candidate tasks
        struct Candidate {
            int loc;
            float bfs_dist;
            float rot_cost;
            float cost_baseline;
            float cost_rot_aware;
        };
        std::vector<Candidate> candidates;

        for (int t = 0; t < tasks_per_agent * 10 && (int)candidates.size() < tasks_per_agent; t++) {
            int tloc = map.passable_cells[rng() % map.passable_cells.size()];
            float d = static_cast<float>(map.bfs_dist(agent_loc, tloc));
            if (d > 20 || d < 1) continue;
            float r = rotation_cost_estimate(agent_loc, agent_ori, tloc, map.cols);
            candidates.push_back({tloc, d, r, d, d + PARAM_W_ROT * r});
        }
        if (candidates.size() < 2) continue;

        // Baseline: pick by BFS distance only
        auto baseline = *std::min_element(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.cost_baseline < b.cost_baseline; });

        // Rot-aware: pick by BFS + rotation cost
        auto rot_aware = *std::min_element(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.cost_rot_aware < b.cost_rot_aware; });

        // Simulate actual movement for both
        MoveResult res_base = simulate_agent_move(map, agent_loc, agent_ori, baseline.loc, max_counter);
        MoveResult res_rot = simulate_agent_move(map, agent_loc, agent_ori, rot_aware.loc, max_counter);

        if (res_base.ticks_total > 0 && res_base.ticks_total < 5000) {
            total_ticks_baseline += res_base.ticks_total;
            baseline_rot_ticks += res_base.ticks_rot;
            total_tasks_baseline++;
        }
        if (res_rot.ticks_total > 0 && res_rot.ticks_total < 5000) {
            total_ticks_rot_aware += res_rot.ticks_total;
            rot_aware_rot_ticks += res_rot.ticks_rot;
            total_tasks_rot_aware++;
        }

        // Track flips
        if (baseline.loc != rot_aware.loc) {
            flip_count++;
            if (res_rot.ticks_total < res_base.ticks_total) flip_better++;
            else if (res_rot.ticks_total > res_base.ticks_total) flip_worse++;

            if (a < 10) { // Print first 10 flips for analysis
                std::cout << "  Agent " << a << " (loc=" << agent_loc << " ori=" << agent_ori << "):" << std::endl;
                std::cout << "    Baseline: task@" << baseline.loc
                          << " d=" << baseline.bfs_dist << " r=" << baseline.rot_cost
                          << " → " << res_base.ticks_total << " ticks"
                          << " (FW=" << res_base.ticks_fw << " ROT=" << res_base.ticks_rot << ")" << std::endl;
                std::cout << "    Rot-aware: task@" << rot_aware.loc
                          << " d=" << rot_aware.bfs_dist << " r=" << rot_aware.rot_cost
                          << " → " << res_rot.ticks_total << " ticks"
                          << " (FW=" << res_rot.ticks_fw << " ROT=" << res_rot.ticks_rot << ")" << std::endl;
                std::cout << "    Delta: " << (res_rot.ticks_total - res_base.ticks_total)
                          << " ticks (" << (res_rot.ticks_total < res_base.ticks_total ? "BETTER" : "WORSE") << ")" << std::endl;
            }
        }
    }

    std::cout << std::fixed << std::setprecision(1);
    std::cout << "\n--- Summary ---" << std::endl;
    std::cout << "Baseline (distance only): avg=" << (float)total_ticks_baseline / total_tasks_baseline
              << " ticks/task, rot_ticks=" << (float)baseline_rot_ticks / total_tasks_baseline << std::endl;
    std::cout << "Rot-aware (d + rotation): avg=" << (float)total_ticks_rot_aware / total_tasks_rot_aware
              << " ticks/task, rot_ticks=" << (float)rot_aware_rot_ticks / total_tasks_rot_aware << std::endl;
    std::cout << "Flips: " << flip_count << " / " << num_agents << std::endl;
    std::cout << "  Better: " << flip_better << " (" << (100.0f * flip_better / std::max(1, flip_count)) << "%)" << std::endl;
    std::cout << "  Worse:  " << flip_worse << " (" << (100.0f * flip_worse / std::max(1, flip_count)) << "%)" << std::endl;
    std::cout << "  Same:   " << (flip_count - flip_better - flip_worse) << std::endl;

    float speedup = 1.0f - (float)total_ticks_rot_aware / total_ticks_baseline;
    std::cout << "\n>>> Rot-aware speedup: " << (speedup * 100) << "% "
              << (speedup > 0 ? "(FASTER — rotation cost HELPS)" : "(SLOWER — rotation cost HURTS)") << std::endl;
}

// ============================================================
// TEST 3: Supply/Demand cost pathology analysis
// ============================================================
void test3_supply_demand_pathology(const Map& map, const ZoneInfo& zones) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 3: Supply/Demand Cost Pathology" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Question: Why does S/D cost degrade performance?\n" << std::endl;

    std::mt19937 rng(99);
    int num_agents = 200;
    int num_tasks = 100;

    // Place agents and tasks
    std::vector<int> agent_locs(num_agents), agent_oris(num_agents);
    for (int i = 0; i < num_agents; i++) {
        agent_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
        agent_oris[i] = rng() % 4;
    }
    struct Task { int pickup; };
    std::vector<Task> tasks(num_tasks);
    for (int i = 0; i < num_tasks; i++) {
        tasks[i].pickup = map.passable_cells[rng() % map.passable_cells.size()];
    }

    // Compute zone distributions
    std::vector<int> zone_agent_count(zones.num_zones, 0);
    std::vector<int> zone_task_count(zones.num_zones, 0);
    for (int i = 0; i < num_agents; i++) {
        int z = zones.cell_zone[agent_locs[i]];
        if (z >= 0) zone_agent_count[z]++;
    }
    for (int i = 0; i < num_tasks; i++) {
        int z = zones.cell_zone[tasks[i].pickup];
        if (z >= 0) zone_task_count[z]++;
    }

    // Analyze S/D distribution
    std::cout << "Zone supply/demand distribution:" << std::endl;
    int zones_oversupplied = 0, zones_undersupplied = 0, zones_balanced = 0;
    int zones_with_tasks = 0;
    float max_sd_penalty = 0, max_sd_bonus = 0;
    int worst_zone = -1;

    for (int z = 0; z < zones.num_zones; z++) {
        if (zone_task_count[z] == 0) continue;
        zones_with_tasks++;
        float ratio = (float)zone_agent_count[z] / zone_task_count[z];
        float sd = supply_demand_cost(0, zones, zone_agent_count, zone_task_count);
        // Recompute manually for accuracy
        if (ratio > 2.0f) {
            float pen = PARAM_DELTA * (ratio - 1.0f);
            zones_oversupplied++;
            if (pen > max_sd_penalty) { max_sd_penalty = pen; worst_zone = z; }
        } else if (ratio < 0.5f) {
            zones_undersupplied++;
            float bonus = PARAM_DELTA * 0.5f * (1.0f - ratio);
            if (bonus > max_sd_bonus) max_sd_bonus = bonus;
        } else {
            zones_balanced++;
        }
    }

    std::cout << "  Zones with tasks: " << zones_with_tasks << std::endl;
    std::cout << "  Oversupplied (ratio>2): " << zones_oversupplied
              << " (max penalty=" << max_sd_penalty << ")" << std::endl;
    std::cout << "  Undersupplied (ratio<0.5): " << zones_undersupplied
              << " (max bonus=" << max_sd_bonus << ")" << std::endl;
    std::cout << "  Balanced: " << zones_balanced << std::endl;

    // Show the pathological case: S/D flipping assignments to farther tasks
    std::cout << "\nPathological cases (S/D flips to farther task):" << std::endl;
    int sd_flip_count = 0;
    int sd_flip_worse = 0;
    int max_counter = 10;

    for (int a = 0; a < std::min(50, num_agents); a++) {
        struct Scored {
            int tid; float dist; float sd_cost; float total_base; float total_sd;
        };
        std::vector<Scored> scored;

        for (int t = 0; t < num_tasks; t++) {
            float d = (float)map.bfs_dist(agent_locs[a], tasks[t].pickup);
            if (d > 20) continue;
            int pz = zones.cell_zone[tasks[t].pickup];
            float sd = 0.0f;
            if (pz >= 0 && zone_task_count[pz] > 0) {
                float ratio = (float)zone_agent_count[pz] / zone_task_count[pz];
                if (ratio > 2.0f) sd = PARAM_DELTA * (ratio - 1.0f);
                else if (ratio < 0.5f) sd = -PARAM_DELTA * 0.5f * (1.0f - ratio);
            }
            scored.push_back({t, d, sd, d, d + sd});
        }
        if (scored.size() < 2) continue;

        auto base_best = *std::min_element(scored.begin(), scored.end(),
            [](auto& a, auto& b) { return a.total_base < b.total_base; });
        auto sd_best = *std::min_element(scored.begin(), scored.end(),
            [](auto& a, auto& b) { return a.total_sd < b.total_sd; });

        if (base_best.tid != sd_best.tid) {
            sd_flip_count++;
            // Simulate both
            auto res_base = simulate_agent_move(map, agent_locs[a], agent_oris[a], tasks[base_best.tid].pickup, max_counter);
            auto res_sd = simulate_agent_move(map, agent_locs[a], agent_oris[a], tasks[sd_best.tid].pickup, max_counter);
            if (res_sd.ticks_total > res_base.ticks_total) sd_flip_worse++;

            if (sd_flip_count <= 5) {
                std::cout << "  Agent " << a << ": base=T" << base_best.tid
                          << "(d=" << base_best.dist << ",sd=" << base_best.sd_cost << ")"
                          << " → SD=T" << sd_best.tid
                          << "(d=" << sd_best.dist << ",sd=" << sd_best.sd_cost << ")"
                          << " | actual: " << res_base.ticks_total << " vs " << res_sd.ticks_total
                          << " ticks" << std::endl;
            }
        }
    }

    std::cout << "\n>>> S/D flips: " << sd_flip_count << "/50 agents" << std::endl;
    std::cout << ">>> S/D flips that are WORSE: " << sd_flip_worse << "/" << sd_flip_count
              << " (" << (sd_flip_count > 0 ? 100.0f * sd_flip_worse / sd_flip_count : 0) << "%)" << std::endl;
}

// ============================================================
// TEST 4: Full 4-config comparison with movement simulation
// ============================================================
void test4_full_config_comparison(const Map& map, const ZoneInfo& zones) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 4: Full Config Comparison (Movement Sim)" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Simulates task assignment + movement for 4 configs\n" << std::endl;

    std::mt19937 rng(777);
    int max_counter = 10;
    int num_agents = 200;
    int num_rounds = 20; // each agent gets 20 sequential tasks

    enum Config { BASELINE = 0, ROT_ONLY, CONG_ONLY, ROT_CONG, SD_ONLY, ALL, NUM_CONFIGS };
    const char* config_names[] = {"Baseline (dist)", "Rotation only", "Congestion only",
                                   "Rot + Cong", "S/D only", "All (rot+cong+sd)"};

    struct ConfigResult {
        int total_ticks = 0;
        int total_rot_ticks = 0;
        int tasks_completed = 0;
    };
    std::array<ConfigResult, NUM_CONFIGS> results;

    for (int round = 0; round < num_rounds; round++) {
        // Place agents randomly each round
        std::vector<int> a_locs(num_agents), a_oris(num_agents);
        for (int i = 0; i < num_agents; i++) {
            a_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
            a_oris[i] = rng() % 4;
        }

        // Generate tasks
        int num_tasks = 100;
        std::vector<int> task_locs(num_tasks);
        for (int i = 0; i < num_tasks; i++) {
            task_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
        }

        // Zone distributions
        std::vector<int> zone_agent_count(zones.num_zones, 0);
        std::vector<int> zone_task_count(zones.num_zones, 0);
        for (int i = 0; i < num_agents; i++) {
            int z = zones.cell_zone[a_locs[i]];
            if (z >= 0) zone_agent_count[z]++;
        }
        for (int i = 0; i < num_tasks; i++) {
            int z = zones.cell_zone[task_locs[i]];
            if (z >= 0) zone_task_count[z]++;
        }

        // For each config, assign closest task to each of first 50 agents
        for (int cfg = 0; cfg < NUM_CONFIGS; cfg++) {
            std::vector<bool> task_taken(num_tasks, false);

            for (int a = 0; a < std::min(50, num_agents); a++) {
                float best_cost = 1e9f;
                int best_task = -1;

                for (int t = 0; t < num_tasks; t++) {
                    if (task_taken[t]) continue;
                    float d = (float)map.bfs_dist(a_locs[a], task_locs[t]);
                    if (d > 25) continue;

                    float cost = d;
                    float r = rotation_cost_estimate(a_locs[a], a_oris[a], task_locs[t], map.cols);
                    float c = zone_congestion_cost(task_locs[t], zones, zone_agent_count);
                    float sd = 0.0f;
                    int pz = zones.cell_zone[task_locs[t]];
                    if (pz >= 0 && zone_task_count[pz] > 0) {
                        float ratio = (float)zone_agent_count[pz] / zone_task_count[pz];
                        if (ratio > 2.0f) sd = PARAM_DELTA * (ratio - 1.0f);
                        else if (ratio < 0.5f) sd = -PARAM_DELTA * 0.5f * (1.0f - ratio);
                    }

                    switch (cfg) {
                        case ROT_ONLY:  cost += PARAM_W_ROT * r; break;
                        case CONG_ONLY: cost += c; break;
                        case ROT_CONG:  cost += PARAM_W_ROT * r + c; break;
                        case SD_ONLY:   cost += sd; break;
                        case ALL:       cost += PARAM_W_ROT * r + c + sd; break;
                        default: break;
                    }

                    if (cost < best_cost) {
                        best_cost = cost;
                        best_task = t;
                    }
                }

                if (best_task >= 0) {
                    task_taken[best_task] = true;
                    auto res = simulate_agent_move(map, a_locs[a], a_oris[a],
                                                    task_locs[best_task], max_counter);
                    if (res.ticks_total > 0 && res.ticks_total < 5000) {
                        results[cfg].total_ticks += res.ticks_total;
                        results[cfg].total_rot_ticks += res.ticks_rot;
                        results[cfg].tasks_completed++;
                    }
                }
            }
        }
    }

    // Print results
    std::cout << std::setw(20) << "Config"
              << std::setw(10) << "Tasks"
              << std::setw(15) << "Avg Ticks"
              << std::setw(15) << "Avg Rot"
              << std::setw(12) << "Rot%"
              << std::setw(12) << "vs Base" << std::endl;
    std::cout << std::string(84, '-') << std::endl;

    float base_avg = (results[BASELINE].tasks_completed > 0)
        ? (float)results[BASELINE].total_ticks / results[BASELINE].tasks_completed : 1.0f;

    for (int cfg = 0; cfg < NUM_CONFIGS; cfg++) {
        auto& r = results[cfg];
        if (r.tasks_completed == 0) continue;
        float avg = (float)r.total_ticks / r.tasks_completed;
        float rot_avg = (float)r.total_rot_ticks / r.tasks_completed;
        float rot_pct = (r.total_ticks > 0) ? 100.0f * r.total_rot_ticks / r.total_ticks : 0;
        float vs_base = (avg - base_avg) / base_avg * 100.0f;

        std::cout << std::setw(20) << config_names[cfg]
                  << std::setw(10) << r.tasks_completed
                  << std::setw(15) << std::fixed << std::setprecision(1) << avg
                  << std::setw(15) << rot_avg
                  << std::setw(11) << rot_pct << "%"
                  << std::setw(11) << std::showpos << vs_base << "%" << std::noshowpos << std::endl;
    }
}

// ============================================================
// TEST 5: PIBT forward-preference interaction deep dive
// ============================================================
void test5_pibt_interaction(const Map& map) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 5: PIBT Forward-Preference Interaction" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "When PIBT prefers forward, does scheduler rotation cost align or conflict?\n" << std::endl;

    std::mt19937 rng(321);
    int max_counter = 10;
    int num_trials = 500;

    // For each trial: agent has 2 equidistant tasks
    // One requires 0 rotations (forward), other requires 1-2 rotations
    int align_count = 0;  // rotation cost picks the forward task (aligns with PIBT)
    int conflict_count = 0; // rotation cost picks the backward task (conflicts)
    int total_align_speedup = 0;
    int total_conflict_slowdown = 0;

    for (int trial = 0; trial < num_trials; trial++) {
        int agent_loc = map.passable_cells[rng() % map.passable_cells.size()];
        int agent_ori = rng() % 4;

        // Find two tasks at similar distance but different rotation costs
        int forward_task = -1, other_task = -1;
        float forward_dist = -1, other_dist = -1;

        for (int attempt = 0; attempt < 200; attempt++) {
            int t = map.passable_cells[rng() % map.passable_cells.size()];
            float d = (float)map.bfs_dist(agent_loc, t);
            if (d < 3 || d > 15) continue;
            float r = rotation_cost_estimate(agent_loc, agent_ori, t, map.cols);

            if (r == 0 && forward_task < 0) {
                forward_task = t;
                forward_dist = d;
            } else if (r >= 1 && other_task < 0 && forward_task >= 0 &&
                       std::abs(d - forward_dist) <= 2) {
                other_task = t;
                other_dist = d;
            }

            if (forward_task >= 0 && other_task >= 0) break;
        }

        if (forward_task < 0 || other_task < 0) continue;

        // Simulate both
        auto res_fw = simulate_agent_move(map, agent_loc, agent_ori, forward_task, max_counter);
        auto res_ot = simulate_agent_move(map, agent_loc, agent_ori, other_task, max_counter);

        if (res_fw.ticks_total < 0 || res_ot.ticks_total < 0) continue;

        if (res_fw.ticks_total <= res_ot.ticks_total) {
            align_count++;
            total_align_speedup += (res_ot.ticks_total - res_fw.ticks_total);
        } else {
            conflict_count++;
            total_conflict_slowdown += (res_fw.ticks_total - res_ot.ticks_total);
        }
    }

    int total = align_count + conflict_count;
    std::cout << "Equidistant pairs tested: " << total << std::endl;
    std::cout << "Forward task faster (align): " << align_count
              << " (" << (100.0f * align_count / std::max(1, total)) << "%)"
              << " avg speedup=" << (align_count > 0 ? total_align_speedup / align_count : 0) << " ticks" << std::endl;
    std::cout << "Other task faster (conflict): " << conflict_count
              << " (" << (100.0f * conflict_count / std::max(1, total)) << "%)"
              << " avg penalty=" << (conflict_count > 0 ? total_conflict_slowdown / conflict_count : 0) << " ticks" << std::endl;
    std::cout << "\n>>> Net effect: " << (total_align_speedup - total_conflict_slowdown)
              << " ticks saved across " << total << " trials"
              << " (" << (total > 0 ? (float)(total_align_speedup - total_conflict_slowdown) / total : 0)
              << " ticks/trial avg)" << std::endl;
}

// ============================================================
// MAIN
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
    std::cout << "Zones: " << zones.num_zones << "\n" << std::endl;

    test1_rotation_tick_cost(map);
    test2_rotation_vs_forward_preference(map);
    test3_supply_demand_pathology(map, zones);
    test4_full_config_comparison(map, zones);
    test5_pibt_interaction(map);

    std::cout << "\n========================================" << std::endl;
    std::cout << "ANALYSIS COMPLETE" << std::endl;
    std::cout << "========================================" << std::endl;

    return 0;
}
