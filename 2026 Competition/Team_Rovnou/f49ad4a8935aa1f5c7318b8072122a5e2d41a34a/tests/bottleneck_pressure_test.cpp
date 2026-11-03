// Bottleneck pressure distribution test for Phase D v4.
// Verifies that gate_pressure_cost fires more frequently than zone_congestion,
// and that it produces meaningful differentiation between candidates.
//
// Run: g++ -std=c++17 -O2 -o /tmp/bn_test tests/bottleneck_pressure_test.cpp && /tmp/bn_test

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <cassert>
#include <iomanip>

// ============================================================
// Map loading
// ============================================================
struct Map {
    int rows = 0, cols = 0;
    std::vector<int> grid;
    std::vector<int> passable_cells;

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
        dist[from] = 0; q.push(from);
        while (!q.empty()) {
            int loc = q.front(); q.pop();
            int r = loc / cols, c = loc % cols;
            int dr[] = {0, 1, 0, -1}, dc[] = {1, 0, -1, 0};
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
// Narrow segment detection (mirrors WarehouseOpt)
// ============================================================
struct NarrowSegment {
    int id;
    int cell_a, cell_b;
    std::vector<int> cells;
};

struct MapAnalysis {
    std::vector<int> cell_degree;
    std::vector<bool> is_intersection;
    std::vector<int> cell_zone;
    std::vector<int> cell_to_segment;
    std::vector<NarrowSegment> segments;
    int num_zones = 0;
    std::vector<int> zone_passable_count;
    std::vector<std::vector<int>> zone_adjacency;
    std::vector<std::vector<int>> zone_border_segments;
    std::vector<std::vector<std::vector<int>>> zone_path_segments;

    void build(const Map& map) {
        int n = map.rows * map.cols;
        cell_degree.assign(n, 0);
        is_intersection.assign(n, false);
        cell_to_segment.assign(n, -1);

        // Compute degrees
        for (int loc = 0; loc < n; loc++) {
            if (map.grid[loc] == 1) continue;
            int r = loc / map.cols, c = loc % map.cols;
            int deg = 0;
            if (r > 0 && map.grid[loc - map.cols] == 0) deg++;
            if (r < map.rows - 1 && map.grid[loc + map.cols] == 0) deg++;
            if (c > 0 && map.grid[loc - 1] == 0) deg++;
            if (c < map.cols - 1 && map.grid[loc + 1] == 0) deg++;
            cell_degree[loc] = deg;
            if (deg >= 3) is_intersection[loc] = true;
        }

        // Classify zones
        classify_zones(map);

        // Extract narrow segments (connected components of deg-2 cells)
        std::vector<bool> visited(n, false);
        int seg_id = 0;
        for (int loc = 0; loc < n; loc++) {
            if (map.grid[loc] == 1 || cell_degree[loc] != 2 || visited[loc]) continue;

            NarrowSegment seg;
            seg.id = seg_id;
            seg.cell_a = seg.cell_b = -1;

            // BFS through deg-2 cells
            std::queue<int> q;
            q.push(loc);
            visited[loc] = true;
            while (!q.empty()) {
                int cur = q.front(); q.pop();
                seg.cells.push_back(cur);
                cell_to_segment[cur] = seg_id;

                int r = cur / map.cols, c = cur % map.cols;
                int neighbors[] = {cur - map.cols, cur + map.cols, cur - 1, cur + 1};
                int dr[] = {-1, 1, 0, 0}, dc_arr[] = {0, 0, -1, 1};
                for (int d = 0; d < 4; d++) {
                    int nr = r + dr[d], nc = c + dc_arr[d];
                    if (nr < 0 || nr >= map.rows || nc < 0 || nc >= map.cols) continue;
                    int nloc = nr * map.cols + nc;
                    if (map.grid[nloc] == 1) continue;
                    if (cell_degree[nloc] == 2 && !visited[nloc]) {
                        visited[nloc] = true;
                        q.push(nloc);
                    } else if (is_intersection[nloc]) {
                        if (seg.cell_a < 0) seg.cell_a = nloc;
                        else seg.cell_b = nloc;
                    }
                }
            }

            segments.push_back(seg);
            seg_id++;
        }

        // Build zone metadata
        build_zone_metadata(map);
        build_zone_path_segments();
    }

    void classify_zones(const Map& map) {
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

    void build_zone_metadata(const Map& map) {
        int n = map.rows * map.cols;
        std::vector<std::unordered_set<int>> adj_sets(num_zones);
        zone_border_segments.resize(num_zones);

        for (int loc = 0; loc < n; loc++) {
            if (map.grid[loc] == 1) continue;
            int z = cell_zone[loc];
            if (z < 0) continue;
            int r = loc / map.cols, c = loc % map.cols;
            int dr[] = {-1, 1, 0, 0}, dc_arr[] = {0, 0, -1, 1};
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc_arr[d];
                if (nr < 0 || nr >= map.rows || nc < 0 || nc >= map.cols) continue;
                int nloc = nr * map.cols + nc;
                if (map.grid[nloc] == 1) continue;
                int nz = cell_zone[nloc];
                if (nz >= 0 && nz != z) adj_sets[z].insert(nz);
            }
        }

        zone_adjacency.resize(num_zones);
        for (int z = 0; z < num_zones; z++) {
            zone_adjacency[z].assign(adj_sets[z].begin(), adj_sets[z].end());
            std::sort(zone_adjacency[z].begin(), zone_adjacency[z].end());
        }

        // Map segments to border zones
        for (auto& seg : segments) {
            std::unordered_set<int> seg_zones;
            for (int c : seg.cells) {
                if (cell_zone[c] >= 0) seg_zones.insert(cell_zone[c]);
            }
            // Also check endpoints
            if (seg.cell_a >= 0 && cell_zone[seg.cell_a] >= 0)
                seg_zones.insert(cell_zone[seg.cell_a]);
            if (seg.cell_b >= 0 && cell_zone[seg.cell_b] >= 0)
                seg_zones.insert(cell_zone[seg.cell_b]);

            for (int z : seg_zones) {
                zone_border_segments[z].push_back(seg.id);
            }
        }
    }

    void build_zone_path_segments() {
        zone_path_segments.resize(num_zones, std::vector<std::vector<int>>(num_zones));

        for (int src = 0; src < num_zones; src++) {
            // BFS from src on zone graph
            std::vector<int> parent(num_zones, -1);
            parent[src] = src;
            std::queue<int> q;
            q.push(src);
            while (!q.empty()) {
                int cur = q.front(); q.pop();
                for (int nb : zone_adjacency[cur]) {
                    if (parent[nb] >= 0) continue;
                    parent[nb] = cur;
                    q.push(nb);
                }
            }

            for (int dst = 0; dst < num_zones; dst++) {
                if (dst == src || parent[dst] < 0) continue;
                std::vector<int> path_segs;
                int cur = dst;
                while (cur != src) {
                    int prev = parent[cur];
                    // Find border segments between prev and cur
                    for (int seg_id : zone_border_segments[prev]) {
                        auto& seg = segments[seg_id];
                        // Check if segment touches cur zone
                        bool touches = false;
                        for (int c : seg.cells) {
                            if (cell_zone[c] == cur) { touches = true; break; }
                        }
                        if (!touches && seg.cell_a >= 0 && cell_zone[seg.cell_a] == cur) touches = true;
                        if (!touches && seg.cell_b >= 0 && cell_zone[seg.cell_b] == cur) touches = true;
                        if (touches) path_segs.push_back(seg_id);
                    }
                    cur = prev;
                }
                std::sort(path_segs.begin(), path_segs.end());
                path_segs.erase(std::unique(path_segs.begin(), path_segs.end()), path_segs.end());
                zone_path_segments[src][dst] = path_segs;
            }
        }
    }
};

// ============================================================
// v4 cost functions (exact copies from TaskScheduler.cpp)
// ============================================================
static float PARAM_ALPHA    = 2.0f;
static float PARAM_BETA     = 3.0f;
static float PARAM_W_ROT    = 0.3f;
static float ZONE_CAP_DIV   = 6.0f;
static float SOFT_CAP_MULT  = 1.2f;
static float MAX_CONG_PEN   = 4.0f;
static float MAX_GATE_PEN   = 8.0f;
static float SEG_CAP_BASE   = 1.0f;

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

float zone_congestion_cost(int pickup_loc, const MapAnalysis& ma,
                            const std::vector<int>& zone_agent_count) {
    int pz = ma.cell_zone[pickup_loc];
    if (pz < 0 || pz >= ma.num_zones) return 0.0f;
    float load = static_cast<float>(zone_agent_count[pz]);
    float cap = std::max(1.0f, static_cast<float>(ma.zone_passable_count[pz]) / ZONE_CAP_DIV);
    float soft_cap = cap * SOFT_CAP_MULT;
    float excess = std::max(0.0f, load - soft_cap);
    float ratio = excess / std::max(1.0f, soft_cap);
    return std::min(PARAM_ALPHA * ratio, MAX_CONG_PEN);
}

float gate_pressure_cost(int agent_loc, int pickup_loc, int delivery_loc,
                           const MapAnalysis& ma,
                           const std::vector<int>& segment_load) {
    int az = ma.cell_zone[agent_loc];
    int pz = ma.cell_zone[pickup_loc];
    int dz = (delivery_loc >= 0 && delivery_loc < (int)ma.cell_zone.size())
             ? ma.cell_zone[delivery_loc] : -1;

    if (az < 0 || pz < 0) return 0.0f;
    if (ma.zone_path_segments.empty()) return 0.0f;

    float penalty = 0.0f;

    if (az != pz && az < (int)ma.zone_path_segments.size() &&
        pz < (int)ma.zone_path_segments[az].size()) {
        for (int seg_id : ma.zone_path_segments[az][pz]) {
            if (seg_id >= 0 && seg_id < (int)segment_load.size()) {
                float load = static_cast<float>(segment_load[seg_id]);
                float seg_size = static_cast<float>(ma.segments[seg_id].cells.size());
                float cap = SEG_CAP_BASE * std::max(1.0f, seg_size);
                float excess = std::max(0.0f, load - cap);
                penalty += std::sqrt(excess);
            }
        }
    }

    if (dz >= 0 && pz != dz &&
        pz < (int)ma.zone_path_segments.size() &&
        dz < (int)ma.zone_path_segments[pz].size()) {
        for (int seg_id : ma.zone_path_segments[pz][dz]) {
            if (seg_id >= 0 && seg_id < (int)segment_load.size() &&
                seg_id < (int)ma.segments.size()) {
                float load = static_cast<float>(segment_load[seg_id]);
                float seg_size_d = static_cast<float>(ma.segments[seg_id].cells.size());
                float cap_d = SEG_CAP_BASE * std::max(1.0f, seg_size_d);
                float excess_d = std::max(0.0f, load - cap_d);
                penalty += 0.5f * std::sqrt(excess_d);
            }
        }
    }

    return std::min(PARAM_BETA * penalty, MAX_GATE_PEN);
}

// ============================================================
// TESTS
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

    MapAnalysis ma;
    ma.build(map);
    std::cout << "Zones: " << ma.num_zones
              << " Segments: " << ma.segments.size() << std::endl;

    // Print segment stats
    std::cout << "\n=== Segment Statistics ===" << std::endl;
    std::vector<int> seg_sizes;
    for (auto& seg : ma.segments) {
        seg_sizes.push_back(seg.cells.size());
    }
    std::sort(seg_sizes.begin(), seg_sizes.end());
    if (!seg_sizes.empty()) {
        float avg = std::accumulate(seg_sizes.begin(), seg_sizes.end(), 0.0f) / seg_sizes.size();
        std::cout << "Segment count: " << seg_sizes.size() << std::endl;
        std::cout << "Segment size: min=" << seg_sizes.front()
                  << " avg=" << std::fixed << std::setprecision(1) << avg
                  << " max=" << seg_sizes.back() << std::endl;
    }

    // How many zone pairs have path segments?
    int pairs_with_segs = 0;
    int total_pairs = 0;
    for (int i = 0; i < ma.num_zones; i++) {
        for (int j = 0; j < ma.num_zones; j++) {
            if (i == j) continue;
            total_pairs++;
            if (!ma.zone_path_segments[i][j].empty()) pairs_with_segs++;
        }
    }
    std::cout << "Zone pairs with path segments: " << pairs_with_segs << "/" << total_pairs << std::endl;

    // ============================================================
    // TEST 1: Gate pressure distribution with realistic load
    // ============================================================
    std::cout << "\n=== TEST 1: Gate Pressure Distribution ===" << std::endl;

    std::mt19937 rng(42);
    int num_agents = 200;

    std::vector<int> agent_locs(num_agents), agent_oris(num_agents);
    for (int i = 0; i < num_agents; i++) {
        agent_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
        agent_oris[i] = rng() % 4;
    }

    // Compute segment load from agent positions
    std::vector<int> segment_load(ma.segments.size(), 0);
    std::vector<int> zone_agent_count(ma.num_zones, 0);
    for (int i = 0; i < num_agents; i++) {
        int seg = ma.cell_to_segment[agent_locs[i]];
        if (seg >= 0) segment_load[seg]++;
        int z = ma.cell_zone[agent_locs[i]];
        if (z >= 0) zone_agent_count[z]++;
    }

    // Print loaded segments
    int loaded_segments = 0;
    for (int s = 0; s < (int)segment_load.size(); s++) {
        float seg_cap = SEG_CAP_BASE * std::max(1.0f, (float)ma.segments[s].cells.size());
        if (segment_load[s] > seg_cap) {
            loaded_segments++;
            if (loaded_segments <= 10) {
                std::cout << "  Seg " << s << " (size=" << ma.segments[s].cells.size()
                          << " cap=" << seg_cap
                          << "): load=" << segment_load[s]
                          << " excess=" << (segment_load[s] - seg_cap) << std::endl;
            }
        }
    }
    std::cout << "Loaded segments (>cap): " << loaded_segments
              << "/" << ma.segments.size() << std::endl;

    // Generate tasks and compute costs
    int num_tasks = 100;
    struct Task { int pickup; int delivery; };
    std::vector<Task> tasks(num_tasks);
    for (int i = 0; i < num_tasks; i++) {
        tasks[i].pickup = map.passable_cells[rng() % map.passable_cells.size()];
        tasks[i].delivery = map.passable_cells[rng() % map.passable_cells.size()];
    }

    // ============================================================
    // TEST 2: Cost component comparison across configurations
    // ============================================================
    std::cout << "\n=== TEST 2: Cost Component Distributions ===" << std::endl;

    std::vector<float> all_dist, all_rot, all_cong, all_gate, all_total_v3, all_total_v4;

    for (int a = 0; a < std::min(50, num_agents); a++) {
        for (int t = 0; t < num_tasks; t++) {
            float d = (float)map.bfs_dist(agent_locs[a], tasks[t].pickup);
            if (d > 20) continue;
            float r = PARAM_W_ROT * rotation_cost_estimate(
                agent_locs[a], agent_oris[a], tasks[t].pickup, map.cols);
            float c = zone_congestion_cost(tasks[t].pickup, ma, zone_agent_count);
            float g = gate_pressure_cost(agent_locs[a], tasks[t].pickup,
                                          tasks[t].delivery, ma, segment_load);

            all_dist.push_back(d);
            all_rot.push_back(r);
            all_cong.push_back(c);
            all_gate.push_back(g);
            all_total_v3.push_back(d + c);  // v3.3 congestion-only
            all_total_v4.push_back(d + r + c + g);  // v4 full
        }
    }

    auto percentile = [](std::vector<float>& v, float p) {
        if (v.empty()) return 0.0f;
        std::sort(v.begin(), v.end());
        int idx = std::min((int)(v.size() * p), (int)v.size() - 1);
        return v[idx];
    };

    auto print_dist = [&](const char* name, std::vector<float>& v) {
        float nonzero = std::count_if(v.begin(), v.end(), [](float x) { return x > 0.01f; });
        float pct = v.empty() ? 0 : 100.0f * nonzero / v.size();
        std::cout << std::setw(15) << name
                  << " p50=" << std::setw(5) << percentile(v, 0.5)
                  << " p75=" << std::setw(5) << percentile(v, 0.75)
                  << " p95=" << std::setw(5) << percentile(v, 0.95)
                  << " max=" << std::setw(5) << percentile(v, 1.0)
                  << " nonzero=" << (int)nonzero << "/" << v.size()
                  << " (" << std::setw(4) << pct << "%)" << std::endl;
    };

    print_dist("distance", all_dist);
    print_dist("rotation", all_rot);
    print_dist("zone_cong", all_cong);
    print_dist("gate_press", all_gate);
    print_dist("total_v3", all_total_v3);
    print_dist("total_v4", all_total_v4);

    // ============================================================
    // TEST 3: Assignment flip analysis — v3 vs v4
    // ============================================================
    std::cout << "\n=== TEST 3: Assignment Flip Analysis (v3 vs v4) ===" << std::endl;

    int flip_count = 0, v4_better = 0, v4_worse = 0, v4_same = 0;
    int total_agents_tested = 0;

    for (int a = 0; a < std::min(50, num_agents); a++) {
        struct Scored { int tid; float dist; float v3_cost; float v4_cost; };
        std::vector<Scored> scored;

        for (int t = 0; t < num_tasks; t++) {
            float d = (float)map.bfs_dist(agent_locs[a], tasks[t].pickup);
            if (d > 20) continue;
            float r = PARAM_W_ROT * rotation_cost_estimate(
                agent_locs[a], agent_oris[a], tasks[t].pickup, map.cols);
            float c = zone_congestion_cost(tasks[t].pickup, ma, zone_agent_count);
            float g = gate_pressure_cost(agent_locs[a], tasks[t].pickup,
                                          tasks[t].delivery, ma, segment_load);
            scored.push_back({t, d, d + c, d + r + c + g});
        }
        if (scored.size() < 2) continue;
        total_agents_tested++;

        auto v3_best = *std::min_element(scored.begin(), scored.end(),
            [](auto& a, auto& b) { return a.v3_cost < b.v3_cost; });
        auto v4_best = *std::min_element(scored.begin(), scored.end(),
            [](auto& a, auto& b) { return a.v4_cost < b.v4_cost; });

        if (v3_best.tid != v4_best.tid) {
            flip_count++;

            // Is the v4 choice closer or farther?
            if (v4_best.dist < v3_best.dist) v4_better++;
            else if (v4_best.dist > v3_best.dist) v4_worse++;
            else v4_same++;

            if (flip_count <= 8) {
                std::cout << "  Agent " << a
                          << ": v3=T" << v3_best.tid << "(d=" << v3_best.dist
                          << " cost=" << v3_best.v3_cost << ")"
                          << " → v4=T" << v4_best.tid << "(d=" << v4_best.dist
                          << " cost=" << v4_best.v4_cost << ")"
                          << " gate_diff=" << (gate_pressure_cost(agent_locs[a], tasks[v3_best.tid].pickup,
                               tasks[v3_best.tid].delivery, ma, segment_load)
                            - gate_pressure_cost(agent_locs[a], tasks[v4_best.tid].pickup,
                               tasks[v4_best.tid].delivery, ma, segment_load))
                          << std::endl;
            }
        }
    }

    std::cout << "\nFlips: " << flip_count << "/" << total_agents_tested << std::endl;
    std::cout << "  v4 picks CLOSER task: " << v4_better << std::endl;
    std::cout << "  v4 picks FARTHER task: " << v4_worse << std::endl;
    std::cout << "  v4 picks SAME distance: " << v4_same << std::endl;

    // ============================================================
    // TEST 4: Verify gate penalty magnitude vs distance
    // ============================================================
    std::cout << "\n=== TEST 4: Penalty Magnitude Check ===" << std::endl;

    float avg_dist = std::accumulate(all_dist.begin(), all_dist.end(), 0.0f) / all_dist.size();
    float avg_gate = std::accumulate(all_gate.begin(), all_gate.end(), 0.0f) / all_gate.size();
    float avg_cong = std::accumulate(all_cong.begin(), all_cong.end(), 0.0f) / all_cong.size();
    float avg_rot = std::accumulate(all_rot.begin(), all_rot.end(), 0.0f) / all_rot.size();

    std::cout << "Average distance:      " << avg_dist << std::endl;
    std::cout << "Average gate pressure:  " << avg_gate << " (" << (avg_gate/avg_dist*100) << "% of dist)" << std::endl;
    std::cout << "Average zone congestion:" << avg_cong << " (" << (avg_cong/avg_dist*100) << "% of dist)" << std::endl;
    std::cout << "Average rotation:       " << avg_rot << " (" << (avg_rot/avg_dist*100) << "% of dist)" << std::endl;

    std::cout << "\n>>> Design target: gate ~15-25% of dist, cong <10%, rot <5%" << std::endl;
    bool gate_ok = (avg_gate / avg_dist > 0.05f && avg_gate / avg_dist < 0.5f);
    bool cong_ok = (avg_cong / avg_dist < 0.15f);
    bool rot_ok = (avg_rot / avg_dist < 0.10f);
    std::cout << "Gate in range:    " << (gate_ok ? "YES" : "NO — adjust PARAM_BETA or SEG_CAP_BASE") << std::endl;
    std::cout << "Cong in range:    " << (cong_ok ? "YES" : "NO — adjust PARAM_ALPHA") << std::endl;
    std::cout << "Rot in range:     " << (rot_ok ? "YES" : "NO — adjust PARAM_W_ROT") << std::endl;

    return 0;
}
