// Test committed flow accumulation for bottleneck pressure.
// Simulates a batch assignment round where segment_committed grows,
// and verifies that later assignments avoid saturated segments.
//
// Run: g++ -std=c++17 -O2 -o /tmp/bn_commit tests/bottleneck_committed_test.cpp && /tmp/bn_commit

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <random>
#include <unordered_set>
#include <queue>
#include <iomanip>

// ============================================================
// Minimal map + zone + segment infrastructure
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
                if (line[c] == '.' || line[c] == 'E' || line[c] == 'S')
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

struct NarrowSegment { int id; int cell_a, cell_b; std::vector<int> cells; };

struct ZoneMap {
    std::vector<int> cell_zone, cell_degree, cell_to_segment;
    std::vector<bool> is_intersection;
    std::vector<NarrowSegment> segments;
    int num_zones = 0;
    std::vector<int> zone_passable;
    std::vector<std::vector<int>> zone_adjacency;
    std::vector<std::vector<int>> zone_border_segments;
    std::vector<std::vector<std::vector<int>>> zone_path_segments;

    void build(const Map& map) {
        int n = map.rows * map.cols;
        cell_degree.assign(n, 0);
        is_intersection.assign(n, false);
        cell_to_segment.assign(n, -1);
        cell_zone.assign(n, -1);

        // Degrees
        for (int loc = 0; loc < n; loc++) {
            if (map.grid[loc] == 1) continue;
            int r = loc / map.cols, c = loc % map.cols, deg = 0;
            if (r > 0 && map.grid[loc - map.cols] == 0) deg++;
            if (r < map.rows - 1 && map.grid[loc + map.cols] == 0) deg++;
            if (c > 0 && map.grid[loc - 1] == 0) deg++;
            if (c < map.cols - 1 && map.grid[loc + 1] == 0) deg++;
            cell_degree[loc] = deg;
            if (deg >= 3) is_intersection[loc] = true;
        }

        // Zones
        int shelf_start = 8, shelf_end = map.rows - 9, col_div = 4;
        int max_cg = (map.cols + col_div - 1) / col_div;
        for (int r = 0; r < map.rows; r++)
            for (int c = 0; c < map.cols; c++) {
                int loc = r * map.cols + c;
                if (map.grid[loc] == 1) continue;
                if (r <= 2 || r >= map.rows - 2) cell_zone[loc] = 0;
                else if (r == 3 || r == map.rows - 4) cell_zone[loc] = 1;
                else if ((r >= 4 && r < shelf_start) || (r > shelf_end && r < map.rows - 4)) cell_zone[loc] = 2;
                else cell_zone[loc] = 3 + ((r - shelf_start) / 3) * max_cg + c / col_div;
            }
        int mx = *std::max_element(cell_zone.begin(), cell_zone.end());
        num_zones = mx + 1;
        zone_passable.assign(num_zones, 0);
        for (int i = 0; i < n; i++) if (cell_zone[i] >= 0) zone_passable[cell_zone[i]]++;

        // Segments
        std::vector<bool> visited(n, false);
        int sid = 0;
        for (int loc = 0; loc < n; loc++) {
            if (map.grid[loc] == 1 || cell_degree[loc] != 2 || visited[loc]) continue;
            NarrowSegment seg{sid, -1, -1, {}};
            std::queue<int> q; q.push(loc); visited[loc] = true;
            while (!q.empty()) {
                int cur = q.front(); q.pop();
                seg.cells.push_back(cur);
                cell_to_segment[cur] = sid;
                int r = cur / map.cols, c = cur % map.cols;
                int dr[] = {-1, 1, 0, 0}, dc[] = {0, 0, -1, 1};
                for (int d = 0; d < 4; d++) {
                    int nr = r + dr[d], nc = c + dc[d];
                    if (nr < 0 || nr >= map.rows || nc < 0 || nc >= map.cols) continue;
                    int nl = nr * map.cols + nc;
                    if (map.grid[nl] == 1) continue;
                    if (cell_degree[nl] == 2 && !visited[nl]) { visited[nl] = true; q.push(nl); }
                    else if (is_intersection[nl]) { if (seg.cell_a < 0) seg.cell_a = nl; else seg.cell_b = nl; }
                }
            }
            segments.push_back(seg); sid++;
        }

        // Zone adjacency + border segments + path segments
        std::vector<std::unordered_set<int>> adj(num_zones);
        zone_border_segments.resize(num_zones);
        for (int loc = 0; loc < n; loc++) {
            if (map.grid[loc] == 1) continue;
            int z = cell_zone[loc]; if (z < 0) continue;
            int r = loc / map.cols, c = loc % map.cols;
            int dr[] = {-1, 1, 0, 0}, dc[] = {0, 0, -1, 1};
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr < 0 || nr >= map.rows || nc < 0 || nc >= map.cols) continue;
                int nl = nr * map.cols + nc;
                if (map.grid[nl] == 1) continue;
                int nz = cell_zone[nl]; if (nz >= 0 && nz != z) adj[z].insert(nz);
            }
        }
        zone_adjacency.resize(num_zones);
        for (int z = 0; z < num_zones; z++) { zone_adjacency[z].assign(adj[z].begin(), adj[z].end()); std::sort(zone_adjacency[z].begin(), zone_adjacency[z].end()); }

        for (auto& seg : segments) {
            std::unordered_set<int> szones;
            for (int c : seg.cells) if (cell_zone[c] >= 0) szones.insert(cell_zone[c]);
            if (seg.cell_a >= 0 && cell_zone[seg.cell_a] >= 0) szones.insert(cell_zone[seg.cell_a]);
            if (seg.cell_b >= 0 && cell_zone[seg.cell_b] >= 0) szones.insert(cell_zone[seg.cell_b]);
            for (int z : szones) zone_border_segments[z].push_back(seg.id);
        }

        zone_path_segments.resize(num_zones, std::vector<std::vector<int>>(num_zones));
        for (int src = 0; src < num_zones; src++) {
            std::vector<int> parent(num_zones, -1); parent[src] = src;
            std::queue<int> q; q.push(src);
            while (!q.empty()) { int cur = q.front(); q.pop(); for (int nb : zone_adjacency[cur]) { if (parent[nb] >= 0) continue; parent[nb] = cur; q.push(nb); } }
            for (int dst = 0; dst < num_zones; dst++) {
                if (dst == src || parent[dst] < 0) continue;
                std::vector<int> ps;
                int cur = dst;
                while (cur != src) {
                    int prev = parent[cur];
                    for (int si : zone_border_segments[prev]) {
                        auto& s = segments[si]; bool t = false;
                        for (int c : s.cells) if (cell_zone[c] == cur) { t = true; break; }
                        if (!t && s.cell_a >= 0 && cell_zone[s.cell_a] == cur) t = true;
                        if (!t && s.cell_b >= 0 && cell_zone[s.cell_b] == cur) t = true;
                        if (t) ps.push_back(si);
                    }
                    cur = prev;
                }
                std::sort(ps.begin(), ps.end()); ps.erase(std::unique(ps.begin(), ps.end()), ps.end());
                zone_path_segments[src][dst] = ps;
            }
        }
    }
};

// v4 parameters
static float PARAM_BETA = 3.0f;
static float SEG_CAP_BASE = 1.0f;
static float MAX_GATE_PEN = 8.0f;
static float PARAM_W_ROT = 0.3f;

float gate_pressure(int az, int pz, const ZoneMap& zm,
                     const std::vector<int>& seg_load,
                     const std::vector<int>& seg_committed) {
    if (az < 0 || pz < 0 || az == pz) return 0.0f;
    if (zm.zone_path_segments.empty()) return 0.0f;
    if (az >= (int)zm.zone_path_segments.size() || pz >= (int)zm.zone_path_segments[az].size()) return 0.0f;

    float penalty = 0.0f;
    for (int sid : zm.zone_path_segments[az][pz]) {
        if (sid >= 0 && sid < (int)seg_load.size() && sid < (int)zm.segments.size()) {
            float load = seg_load[sid] + seg_committed[sid];
            float cap = SEG_CAP_BASE * std::max(1.0f, (float)zm.segments[sid].cells.size());
            float excess = std::max(0.0f, load - cap);
            penalty += std::sqrt(excess);
        }
    }
    return std::min(PARAM_BETA * penalty, MAX_GATE_PEN);
}

int main() {
    Map map;
    if (!map.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map\n"; return 1;
    }
    std::cout << "Map: " << map.rows << "x" << map.cols << " passable=" << map.passable_cells.size() << std::endl;

    ZoneMap zm;
    zm.build(map);
    std::cout << "Zones: " << zm.num_zones << " Segments: " << zm.segments.size() << "\n" << std::endl;

    std::mt19937 rng(42);
    int num_agents = 200, num_tasks = 100;

    // Place agents more realistically: 60% near endpoints (rows 0-3, rows-4 to end), 40% random
    std::vector<int> endpoint_cells, other_cells;
    for (int loc : map.passable_cells) {
        int r = loc / map.cols;
        if (r <= 3 || r >= map.rows - 4) endpoint_cells.push_back(loc);
        else other_cells.push_back(loc);
    }

    std::vector<int> agent_locs(num_agents), agent_oris(num_agents);
    for (int i = 0; i < num_agents; i++) {
        if (i < num_agents * 6 / 10 && !endpoint_cells.empty())
            agent_locs[i] = endpoint_cells[rng() % endpoint_cells.size()];
        else
            agent_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
        agent_oris[i] = rng() % 4;
    }

    // Tasks in shelf areas
    std::vector<int> shelf_cells;
    for (int loc : map.passable_cells) {
        int r = loc / map.cols;
        if (r >= 8 && r <= map.rows - 9) shelf_cells.push_back(loc);
    }
    std::vector<int> task_locs(num_tasks);
    for (int i = 0; i < num_tasks; i++) {
        if (!shelf_cells.empty())
            task_locs[i] = shelf_cells[rng() % shelf_cells.size()];
        else
            task_locs[i] = map.passable_cells[rng() % map.passable_cells.size()];
    }

    // Initial segment load
    std::vector<int> seg_load(zm.segments.size(), 0);
    std::vector<int> seg_committed(zm.segments.size(), 0);
    for (int i = 0; i < num_agents; i++) {
        int s = zm.cell_to_segment[agent_locs[i]];
        if (s >= 0) seg_load[s]++;
    }

    std::cout << "=== Batch Assignment Simulation ===" << std::endl;
    std::cout << "Agents: 60% at endpoints, 40% random" << std::endl;
    std::cout << "Tasks: in shelf zones\n" << std::endl;

    // Simulate batch assignment: each agent picks the best task
    // After each assignment, increment committed segments
    std::vector<bool> task_taken(num_tasks, false);
    int assignments = 0;
    int gate_flips = 0;  // times gate pressure changed the best task

    for (int a = 0; a < std::min(50, num_agents); a++) {
        int aloc = agent_locs[a];
        int az = zm.cell_zone[aloc];

        float best_base = 1e9f, best_gate = 1e9f;
        int best_base_t = -1, best_gate_t = -1;

        for (int t = 0; t < num_tasks; t++) {
            if (task_taken[t]) continue;
            float d = (float)map.bfs_dist(aloc, task_locs[t]);
            if (d > 25) continue;

            int pz = zm.cell_zone[task_locs[t]];
            float gp = gate_pressure(az, pz, zm, seg_load, seg_committed);

            if (d < best_base) { best_base = d; best_base_t = t; }
            if (d + gp < best_gate) { best_gate = d + gp; best_gate_t = t; }
        }

        if (best_gate_t >= 0) {
            task_taken[best_gate_t] = true;

            // Commit: increment segment_committed for agent→pickup path
            int pz = zm.cell_zone[task_locs[best_gate_t]];
            if (az >= 0 && pz >= 0 && az != pz &&
                az < (int)zm.zone_path_segments.size() &&
                pz < (int)zm.zone_path_segments[az].size()) {
                for (int sid : zm.zone_path_segments[az][pz]) {
                    if (sid >= 0 && sid < (int)seg_committed.size())
                        seg_committed[sid]++;
                }
            }

            if (best_base_t != best_gate_t) {
                gate_flips++;
                float base_d = (float)map.bfs_dist(aloc, task_locs[best_base_t]);
                float gate_d = (float)map.bfs_dist(aloc, task_locs[best_gate_t]);
                if (assignments < 10) {
                    float gp_base = gate_pressure(az, zm.cell_zone[task_locs[best_base_t]], zm, seg_load, seg_committed);
                    float gp_gate = gate_pressure(az, zm.cell_zone[task_locs[best_gate_t]], zm, seg_load, seg_committed);
                    std::cout << "  Agent " << a << " [FLIP]: base=T" << best_base_t
                              << "(d=" << base_d << " gp=" << gp_base << ")"
                              << " → gate=T" << best_gate_t
                              << "(d=" << gate_d << " gp=" << gp_gate << ")"
                              << std::endl;
                }
            }
            assignments++;
        }
    }

    // Print committed segment state
    int committed_nonzero = 0;
    int committed_hot = 0;
    for (int s = 0; s < (int)seg_committed.size(); s++) {
        if (seg_committed[s] > 0) committed_nonzero++;
        if (seg_committed[s] >= 3) committed_hot++;
    }

    std::cout << "\n--- After " << assignments << " assignments ---" << std::endl;
    std::cout << "Gate flips: " << gate_flips << "/" << assignments << std::endl;
    std::cout << "Committed segments nonzero: " << committed_nonzero << "/" << zm.segments.size() << std::endl;
    std::cout << "Hot segments (committed>=3): " << committed_hot << "/" << zm.segments.size() << std::endl;

    // Show top-5 most committed segments
    std::vector<std::pair<int, int>> seg_rank;
    for (int s = 0; s < (int)seg_committed.size(); s++)
        seg_rank.push_back({seg_committed[s], s});
    std::sort(seg_rank.rbegin(), seg_rank.rend());
    std::cout << "\nTop-5 most committed segments:" << std::endl;
    for (int i = 0; i < std::min(5, (int)seg_rank.size()); i++) {
        int s = seg_rank[i].second;
        std::cout << "  Seg " << s << " (size=" << zm.segments[s].cells.size()
                  << "): committed=" << seg_rank[i].first
                  << " current_load=" << seg_load[s]
                  << " total_pressure=" << (seg_load[s] + seg_rank[i].first)
                  << std::endl;
    }

    return 0;
}
