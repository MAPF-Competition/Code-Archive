#pragma once
// ============================================================
// WarehouseOpt: Map classification, zone system, narrow segment
// identification for warehouse-specific scheduler optimization.
//
// Phase A: infrastructure only — no cost or assignment changes.
// ============================================================

#include <vector>
#include <string>
#include <array>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>

#include "SharedEnv.h"
#include "CorridorRegistry.h"

// Map type classification
enum MapType {
    MAP_WAREHOUSE_SMALL,
    MAP_WAREHOUSE_LARGE,
    MAP_SORTATION,
    MAP_OTHER
};

// Narrow segment between two intersection cells
struct NarrowSegment {
    int id;
    int cell_a;              // intersection cell (deg>=3) at one end, or -1
    int cell_b;              // intersection cell (deg>=3) at other end, or -1
    std::vector<int> cells;  // deg-2 cells forming the segment
    int zone_a = -1;         // zone of cell_a (set in build_zone_metadata)
    int zone_b = -1;         // zone of cell_b (set in build_zone_metadata)
};

// Zone identifier constants
static constexpr int ZONE_ENDPOINT   = 0;
static constexpr int ZONE_CORRIDOR   = 1;
static constexpr int ZONE_ACCESS     = 2;
static constexpr int ZONE_SHELF_BASE = 10;  // shelf zones start from here

struct WarehouseOpt {
    // Classification
    MapType map_type = MAP_OTHER;
    bool is_warehouse = false;

    // Map geometry cache
    int map_rows = 0;
    int map_cols = 0;
    int map_size = 0;

    // Cell-level data (size = map_size)
    std::vector<int> cell_degree;       // 0-4
    std::vector<int> cell_zone;         // zone id for each passable cell, -1 for obstacles
    std::vector<int> cell_to_segment;   // segment id, -1 if not in a segment
    std::vector<bool> is_intersection;  // true if deg >= 3

    // Narrow segments
    std::vector<NarrowSegment> narrow_segments;

    // Zone metadata
    int num_zones = 0;
    std::vector<int> zone_passable_count;            // cells per zone
    std::vector<std::vector<int>> zone_adjacency;    // zone_id -> neighbor zone_ids
    std::vector<std::vector<int>> zone_border_segments; // zone_id -> segment_ids on border

    // Zone graph shortest path segments (precomputed)
    // zone_path_segments[from][to] = segment_ids on shortest zone-graph path
    std::vector<std::vector<std::vector<int>>> zone_path_segments;

    // Shelf structure parameters (detected from map)
    int shelf_start_row = -1;
    int shelf_end_row = -1;
    int shelf_repeat = 3;  // row period of shelf blocks
    int col_divisor = 4;   // column group width

    // Zone budget: cap total zones to keep build_zone_path_segments O(Z^2) feasible
    static constexpr int MAX_ZONES_TARGET = 200;

    // ============================================================
    // 1. Map Classification
    // ============================================================
    void classify_map(const std::string& map_name) {
        // Primary: name-based (100% reliable for known competition maps)
        std::string name = map_name;
        // Normalize: extract filename without path/extension
        auto slash = name.find_last_of("/\\");
        if (slash != std::string::npos) name = name.substr(slash + 1);
        auto dot = name.find_last_of('.');
        if (dot != std::string::npos) name = name.substr(0, dot);

        if (name.find("warehouse") != std::string::npos) {
            if (map_size > 50000)
                map_type = MAP_WAREHOUSE_LARGE;
            else
                map_type = MAP_WAREHOUSE_SMALL;
            is_warehouse = true;
        } else if (name.find("sortation") != std::string::npos) {
            map_type = MAP_SORTATION;
            is_warehouse = false;
        } else {
            map_type = MAP_OTHER;
            is_warehouse = false;
        }

        std::cerr << "[MapClassifier] name=\"" << name
                  << "\" type=" << map_type_str()
                  << " is_warehouse=" << (is_warehouse ? "YES" : "NO")
                  << std::endl;
    }

    const char* map_type_str() const {
        switch (map_type) {
            case MAP_WAREHOUSE_SMALL: return "WAREHOUSE_SMALL";
            case MAP_WAREHOUSE_LARGE: return "WAREHOUSE_LARGE";
            case MAP_SORTATION:       return "SORTATION";
            default:                  return "OTHER";
        }
    }

    // ============================================================
    // 2. Build all data structures
    // ============================================================
    void build(const std::vector<int>& map, int rows, int cols,
               const std::string& map_name) {
        map_rows = rows;
        map_cols = cols;
        map_size = rows * cols;

        classify_map(map_name);
        compute_degrees(map, rows, cols);
        extract_narrow_segments(map, rows, cols);

        if (is_warehouse) {
            detect_shelf_structure(map, rows, cols);
            classify_zones(map, rows, cols);
            build_zone_metadata(map, rows, cols);
            build_zone_path_segments();
        }

        log_summary();
    }

    // ============================================================
    // 3. Compute cell degrees
    // ============================================================
    void compute_degrees(const std::vector<int>& map, int rows, int cols) {
        cell_degree.assign(map_size, 0);
        is_intersection.assign(map_size, false);

        const int dr[] = {0, 1, 0, -1};
        const int dc[] = {1, 0, -1, 0};

        for (int r = 0; r < rows; r++) {
            for (int c = 0; c < cols; c++) {
                int loc = r * cols + c;
                if (map[loc] == 1) continue;
                int deg = 0;
                for (int d = 0; d < 4; d++) {
                    int nr = r + dr[d], nc = c + dc[d];
                    if (nr >= 0 && nr < rows && nc >= 0 && nc < cols &&
                        map[nr * cols + nc] == 0)
                        deg++;
                }
                cell_degree[loc] = deg;
                if (deg >= 3) is_intersection[loc] = true;
            }
        }
    }

    // ============================================================
    // 4. Extract narrow segments (connected components of deg-2 cells)
    // ============================================================
    void extract_narrow_segments(const std::vector<int>& map, int rows, int cols) {
        cell_to_segment.assign(map_size, -1);
        narrow_segments.clear();

        std::vector<bool> visited(map_size, false);
        const int dr[] = {0, 1, 0, -1};
        const int dc[] = {1, 0, -1, 0};

        for (int loc = 0; loc < map_size; loc++) {
            if (map[loc] == 1 || cell_degree[loc] != 2 || visited[loc])
                continue;

            // BFS to find connected component of deg-2 cells
            NarrowSegment seg;
            seg.id = static_cast<int>(narrow_segments.size());
            seg.cell_a = -1;
            seg.cell_b = -1;

            std::vector<int> stack = {loc};
            visited[loc] = true;

            while (!stack.empty()) {
                int cur = stack.back();
                stack.pop_back();
                seg.cells.push_back(cur);
                cell_to_segment[cur] = seg.id;

                int r = cur / cols, c = cur % cols;
                for (int d = 0; d < 4; d++) {
                    int nr = r + dr[d], nc = c + dc[d];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    int nloc = nr * cols + nc;
                    if (map[nloc] == 1) continue;

                    if (cell_degree[nloc] == 2 && !visited[nloc]) {
                        visited[nloc] = true;
                        stack.push_back(nloc);
                    } else if (cell_degree[nloc] >= 3) {
                        // Record intersection endpoint
                        if (seg.cell_a < 0) seg.cell_a = nloc;
                        else seg.cell_b = nloc;
                    }
                }
            }

            narrow_segments.push_back(std::move(seg));
        }

        std::cerr << "[NarrowSegments] count=" << narrow_segments.size()
                  << " total_cells=" << std::accumulate(
                      narrow_segments.begin(), narrow_segments.end(), 0,
                      [](int s, const NarrowSegment& seg) {
                          return s + static_cast<int>(seg.cells.size());
                      })
                  << std::endl;
    }

    // ============================================================
    // 5. Detect shelf structure parameters from map
    // ============================================================
    void detect_shelf_structure(const std::vector<int>& map, int rows, int cols) {
        // Find first row that has the S@@@S pattern (shelf block)
        // Indicator: row has both passable and obstacle cells in alternating pattern
        shelf_start_row = -1;
        for (int r = 4; r < rows / 2; r++) {
            int obstacles_in_row = 0;
            int passable_in_row = 0;
            for (int c = 0; c < cols; c++) {
                if (map[r * cols + c] == 1) obstacles_in_row++;
                else passable_in_row++;
            }
            // Shelf rows have significant obstacles (>20% of cols) mixed with passable
            if (obstacles_in_row > cols / 5 && passable_in_row > cols / 5) {
                shelf_start_row = r;
                break;
            }
        }

        if (shelf_start_row < 0) {
            shelf_start_row = 7;  // fallback
        }

        // Find shelf end row (mirror from bottom)
        shelf_end_row = rows - shelf_start_row - 1;

        // Detect row period: distance between consecutive "gap rows"
        // Gap rows have mostly passable cells (few obstacles) within shelf zone
        std::vector<int> gap_rows;
        for (int r = shelf_start_row; r <= shelf_end_row; r++) {
            int obs = 0;
            for (int c = 0; c < cols; c++) {
                if (map[r * cols + c] == 1) obs++;
            }
            // Gap row: <10% obstacles
            if (obs < cols / 10) {
                gap_rows.push_back(r);
            }
        }

        if (gap_rows.size() >= 2) {
            // Period = average distance between consecutive gap rows
            int total_gap = 0;
            for (size_t i = 1; i < gap_rows.size(); i++) {
                total_gap += gap_rows[i] - gap_rows[i - 1];
            }
            shelf_repeat = total_gap / static_cast<int>(gap_rows.size() - 1);
            if (shelf_repeat < 2) shelf_repeat = 3;
        } else {
            shelf_repeat = 3;  // fallback
        }

        std::cerr << "[ShelfStructure] shelf_start=" << shelf_start_row
                  << " shelf_end=" << shelf_end_row
                  << " repeat=" << shelf_repeat
                  << " gap_rows=" << gap_rows.size()
                  << std::endl;
    }

    // ============================================================
    // 6. Classify zones
    // ============================================================
    void classify_zones(const std::vector<int>& map, int rows, int cols) {
        cell_zone.assign(map_size, -1);

        // Auto-adjust zone granularity to stay within MAX_ZONES_TARGET
        int shelf_rows = std::max(1, shelf_end_row - shelf_start_row + 1);
        {
            int est_row_groups = shelf_rows / shelf_repeat + 1;
            int est_col_groups = (cols + col_divisor - 1) / col_divisor;
            int est_zones = est_row_groups * est_col_groups + 3;

            while (est_zones > MAX_ZONES_TARGET && (col_divisor < 40 || shelf_repeat < 20)) {
                if (est_col_groups > est_row_groups) {
                    col_divisor *= 2;
                } else {
                    shelf_repeat *= 2;
                }
                est_row_groups = shelf_rows / shelf_repeat + 1;
                est_col_groups = (cols + col_divisor - 1) / col_divisor;
                est_zones = est_row_groups * est_col_groups + 3;
            }

            std::cerr << "[ZoneClassifier] auto-adjust: col_divisor=" << col_divisor
                      << " shelf_repeat=" << shelf_repeat
                      << " est_zones=" << est_zones << std::endl;
        }

        int max_col_groups = (cols + col_divisor - 1) / col_divisor;

        for (int r = 0; r < rows; r++) {
            for (int c = 0; c < cols; c++) {
                int loc = r * cols + c;
                if (map[loc] == 1) continue;

                if (r <= 2 || r >= rows - 2) {
                    cell_zone[loc] = ZONE_ENDPOINT;
                } else if (r == 3 || r == rows - 4) {
                    cell_zone[loc] = ZONE_CORRIDOR;
                } else if ((r >= 4 && r < shelf_start_row) ||
                           (r > shelf_end_row && r < rows - 4)) {
                    cell_zone[loc] = ZONE_ACCESS;
                } else {
                    // Shelf zone: subdivide by col_group and row_group
                    int col_group = c / col_divisor;
                    int row_group = (r - shelf_start_row) / shelf_repeat;
                    cell_zone[loc] = ZONE_SHELF_BASE
                        + row_group * max_col_groups + col_group;
                }
            }
        }

        // Merge tiny zones (< 3 cells) into nearest neighbor
        merge_tiny_zones(map, rows, cols, 3);

        // Remap zone ids to be contiguous 0..N-1
        remap_zones();
    }

    void merge_tiny_zones(const std::vector<int>& map, int rows, int cols,
                          int min_size) {
        // Count cells per zone
        std::unordered_map<int, int> counts;
        for (int loc = 0; loc < map_size; loc++) {
            if (cell_zone[loc] >= 0)
                counts[cell_zone[loc]]++;
        }

        // Find tiny zones
        std::unordered_set<int> tiny;
        for (auto& kv : counts) {
            if (kv.second < min_size && kv.first >= ZONE_SHELF_BASE)
                tiny.insert(kv.first);
        }

        if (tiny.empty()) return;

        const int dr[] = {0, 1, 0, -1};
        const int dc[] = {1, 0, -1, 0};

        // For each cell in a tiny zone, find nearest non-tiny zone neighbor
        for (int loc = 0; loc < map_size; loc++) {
            if (cell_zone[loc] < 0 || tiny.find(cell_zone[loc]) == tiny.end())
                continue;

            int r = loc / cols, c = loc % cols;
            int best_zone = -1;
            int best_dist = 999;

            // BFS for nearest non-tiny zone cell
            for (int radius = 1; radius <= 4 && best_zone < 0; radius++) {
                for (int dd = -radius; dd <= radius; dd++) {
                    for (int ee = -radius; ee <= radius; ee++) {
                        if (std::abs(dd) != radius && std::abs(ee) != radius) continue;
                        int nr = r + dd, nc = c + ee;
                        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                        int nloc = nr * cols + nc;
                        if (cell_zone[nloc] >= 0 &&
                            tiny.find(cell_zone[nloc]) == tiny.end()) {
                            int dist = std::abs(dd) + std::abs(ee);
                            if (dist < best_dist) {
                                best_dist = dist;
                                best_zone = cell_zone[nloc];
                            }
                        }
                    }
                }
            }

            if (best_zone >= 0) {
                cell_zone[loc] = best_zone;
            }
        }
    }

    void remap_zones() {
        // Collect unique zone ids
        std::unordered_map<int, int> old_to_new;
        int next_id = 0;

        // Assign fixed ids for base zones first
        for (int base : {ZONE_ENDPOINT, ZONE_CORRIDOR, ZONE_ACCESS}) {
            bool exists = false;
            for (int loc = 0; loc < map_size; loc++) {
                if (cell_zone[loc] == base) { exists = true; break; }
            }
            if (exists) {
                old_to_new[base] = next_id++;
            }
        }

        // Then shelf zones in sorted order
        std::vector<int> shelf_ids;
        for (int loc = 0; loc < map_size; loc++) {
            if (cell_zone[loc] >= ZONE_SHELF_BASE) {
                int zid = cell_zone[loc];
                if (old_to_new.find(zid) == old_to_new.end()) {
                    shelf_ids.push_back(zid);
                }
            }
        }
        std::sort(shelf_ids.begin(), shelf_ids.end());
        shelf_ids.erase(std::unique(shelf_ids.begin(), shelf_ids.end()),
                        shelf_ids.end());
        for (int zid : shelf_ids) {
            old_to_new[zid] = next_id++;
        }

        // Remap
        for (int loc = 0; loc < map_size; loc++) {
            if (cell_zone[loc] >= 0) {
                auto it = old_to_new.find(cell_zone[loc]);
                if (it != old_to_new.end())
                    cell_zone[loc] = it->second;
            }
        }

        num_zones = next_id;
    }

    // ============================================================
    // 7. Build zone metadata
    // ============================================================
    void build_zone_metadata(const std::vector<int>& map, int rows, int cols) {
        zone_passable_count.assign(num_zones, 0);
        zone_adjacency.assign(num_zones, {});
        zone_border_segments.assign(num_zones, {});

        for (int loc = 0; loc < map_size; loc++) {
            if (cell_zone[loc] >= 0)
                zone_passable_count[cell_zone[loc]]++;
        }

        // Zone adjacency: two zones are adjacent if any cell in one
        // neighbors a cell in the other
        std::vector<std::unordered_set<int>> adj_sets(num_zones);
        const int dr[] = {0, 1, 0, -1};
        const int dc[] = {1, 0, -1, 0};

        for (int loc = 0; loc < map_size; loc++) {
            if (cell_zone[loc] < 0) continue;
            int z1 = cell_zone[loc];
            int r = loc / cols, c = loc % cols;
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int nloc = nr * cols + nc;
                if (cell_zone[nloc] >= 0 && cell_zone[nloc] != z1) {
                    adj_sets[z1].insert(cell_zone[nloc]);
                }
            }
        }

        for (int z = 0; z < num_zones; z++) {
            zone_adjacency[z].assign(adj_sets[z].begin(), adj_sets[z].end());
            std::sort(zone_adjacency[z].begin(), zone_adjacency[z].end());
        }

        // Border segments: segments whose endpoint intersections border this zone
        // Also set zone_a/zone_b for direction-aware scheduling.
        for (auto& seg : narrow_segments) {
            // Set zone_a/zone_b from intersection cell zones
            if (seg.cell_a >= 0 && seg.cell_a < map_size && cell_zone[seg.cell_a] >= 0)
                seg.zone_a = cell_zone[seg.cell_a];
            if (seg.cell_b >= 0 && seg.cell_b < map_size && cell_zone[seg.cell_b] >= 0)
                seg.zone_b = cell_zone[seg.cell_b];

            // Find which zones the segment's cells belong to
            std::unordered_set<int> seg_zones;
            for (int c : seg.cells) {
                if (cell_zone[c] >= 0) seg_zones.insert(cell_zone[c]);
            }
            // Also check intersection endpoints
            if (seg.zone_a >= 0) seg_zones.insert(seg.zone_a);
            if (seg.zone_b >= 0) seg_zones.insert(seg.zone_b);

            for (int z : seg_zones) {
                zone_border_segments[z].push_back(seg.id);
            }
        }
    }

    // ============================================================
    // 8. Build zone graph shortest path segments
    // ============================================================
    void build_zone_path_segments() {
        // BFS on zone graph for all pairs. Guard: skip if too many zones.
        if (num_zones > MAX_ZONES_TARGET) {
            std::cerr << "[ZonePathSegments] SKIPPED: num_zones=" << num_zones
                      << " > " << MAX_ZONES_TARGET << std::endl;
            return;
        }
        zone_path_segments.assign(num_zones,
            std::vector<std::vector<int>>(num_zones));

        for (int src = 0; src < num_zones; src++) {
            // BFS from src
            std::vector<int> parent(num_zones, -1);
            std::vector<bool> visited(num_zones, false);
            std::vector<int> queue = {src};
            visited[src] = true;
            size_t head = 0;

            while (head < queue.size()) {
                int z = queue[head++];
                for (int nz : zone_adjacency[z]) {
                    if (!visited[nz]) {
                        visited[nz] = true;
                        parent[nz] = z;
                        queue.push_back(nz);
                    }
                }
            }

            // Reconstruct paths and collect segments
            for (int dst = 0; dst < num_zones; dst++) {
                if (dst == src || parent[dst] < 0) continue;

                std::vector<int>& path_segs = zone_path_segments[src][dst];
                int cur = dst;
                while (cur != src) {
                    int prev = parent[cur];
                    // Find segments on the border between prev and cur
                    for (int seg_id : zone_border_segments[prev]) {
                        const auto& seg = narrow_segments[seg_id];
                        // Check if this segment connects prev and cur zones
                        bool touches_cur = false;
                        for (int c : seg.cells) {
                            if (cell_zone[c] == cur) { touches_cur = true; break; }
                        }
                        if (!touches_cur && seg.cell_a >= 0 && cell_zone[seg.cell_a] == cur)
                            touches_cur = true;
                        if (!touches_cur && seg.cell_b >= 0 && cell_zone[seg.cell_b] == cur)
                            touches_cur = true;

                        if (touches_cur) {
                            path_segs.push_back(seg_id);
                        }
                    }
                    cur = prev;
                }
                // Deduplicate
                std::sort(path_segs.begin(), path_segs.end());
                path_segs.erase(std::unique(path_segs.begin(), path_segs.end()),
                                path_segs.end());
            }
        }
    }

    // ============================================================
    // 9. Summary logging
    // ============================================================
    void log_summary() const {
        if (!is_warehouse) {
            std::cerr << "[WarehouseOpt] not warehouse, skipping zone/segment analysis"
                      << std::endl;
            return;
        }

        int min_zpc = *std::min_element(zone_passable_count.begin(),
                                        zone_passable_count.end());
        int max_zpc = *std::max_element(zone_passable_count.begin(),
                                        zone_passable_count.end());

        int shelf_zones = 0;
        for (int z = 0; z < num_zones; z++) {
            if (zone_passable_count[z] > 0 && z >= 3) shelf_zones++;
        }

        int total_adj = 0;
        for (int z = 0; z < num_zones; z++)
            total_adj += static_cast<int>(zone_adjacency[z].size());

        std::cerr << "[ZoneClassifier] zones=" << num_zones
                  << " shelf_zones=" << shelf_zones
                  << " min_size=" << min_zpc
                  << " max_size=" << max_zpc
                  << std::endl;
        std::cerr << "[ZoneClassifier] adjacency_edges=" << total_adj / 2
                  << " border_segments_total="
                  << std::accumulate(zone_border_segments.begin(),
                                     zone_border_segments.end(), 0,
                      [](int s, const std::vector<int>& v) {
                          return s + static_cast<int>(v.size());
                      })
                  << std::endl;
        std::cerr << "[NarrowSegments] count=" << narrow_segments.size()
                  << " intersections="
                  << std::count(is_intersection.begin(), is_intersection.end(), true)
                  << std::endl;
    }
};

// ============================================================
// ObservedCongestion: Phase B
//
// Rebuilt from scratch every plan cycle from curr_states + goals.
// No stale state accumulation. Committed future pressure is
// tracked separately and updated incrementally per assignment.
// ============================================================
struct ObservedCongestion {
    // === Observed (rebuilt every cycle from curr_states) ===
    std::vector<int> zone_agent_count;      // agents currently IN this zone
    std::vector<int> zone_inbound_count;    // agents heading TO this zone (from goal_locations)
    std::vector<int> zone_free_agent_count; // FREE agents in this zone
    std::vector<int> zone_free_task_count;  // free tasks in this zone
    std::vector<int> segment_load;          // agents currently ON this narrow segment

    // === Direction-aware corridor flow (v5) ===
    // segment_dir_flow[seg_id] = {count_a_to_b, count_b_to_a}
    // Direction inferred from agent's goal relative to segment endpoints.
    std::vector<std::array<int, 2>> segment_dir_flow;

    // === Corridor-level entry-intent queue (for serving window controller) ===
    // corridor_in_body[cor_id] = agents physically on corridor body cells
    // corridor_mouth_queue[cor_id] = {intent_from_hub_a, intent_from_hub_b}
    // Counted using CorridorRegistry entry_edges + agent guide path direction.
    std::vector<int> corridor_in_body;
    std::vector<std::array<int, 2>> corridor_mouth_queue;
    int num_corridors = 0;

    // === Committed future (updated incrementally per assignment in round) ===
    std::vector<int> zone_committed_pickup;   // round commits: heading to pickup zone
    std::vector<int> zone_committed_delivery; // round commits: heading to delivery zone
    std::vector<int> segment_committed;       // committed flow through segments (v4)

    int num_zones = 0;
    int num_segments = 0;

    // Direction-aware pressure: excess flow in the given traversal direction.
    // Returns sqrt(same - opposite) if same > opposite, else 0.
    float direction_pressure(int seg_id, int traversal_dir) const {
        if (seg_id < 0 || seg_id >= num_segments) return 0.0f;
        if (traversal_dir < 0 || traversal_dir > 1) return 0.0f;
        int same = segment_dir_flow[seg_id][traversal_dir];
        int opp = segment_dir_flow[seg_id][1 - traversal_dir];
        int excess = same - opp;
        if (excess <= 0) return 0.0f;
        return std::sqrt(static_cast<float>(excess));
    }

    // Infer traversal direction for a segment on a zone-path.
    // from_zone: zone the agent is coming from
    // to_zone: zone the agent is going to
    // Returns 0 (a→b) or 1 (b→a).
    static int infer_traversal_dir(const NarrowSegment& seg,
                                    int from_zone, int to_zone) {
        // If from_zone matches zone_a → entering from a-side → direction 0
        if (from_zone == seg.zone_a) return 0;
        if (from_zone == seg.zone_b) return 1;
        // If to_zone matches zone_b → heading toward b → direction 0
        if (to_zone == seg.zone_b) return 0;
        if (to_zone == seg.zone_a) return 1;
        return 0;  // default
    }

    // Full rebuild: called once at cycle start. O(A + T)
    void rebuild(SharedEnvironment* env,
                 const WarehouseOpt& wopt,
                 const std::unordered_set<int>& free_agents_set,
                 const std::unordered_set<int>& free_tasks_set) {
        num_zones = wopt.num_zones;
        num_segments = static_cast<int>(wopt.narrow_segments.size());

        zone_agent_count.assign(num_zones, 0);
        zone_inbound_count.assign(num_zones, 0);
        zone_free_agent_count.assign(num_zones, 0);
        zone_free_task_count.assign(num_zones, 0);
        segment_load.assign(num_segments, 0);
        segment_dir_flow.assign(num_segments, {0, 0});
        segment_committed.assign(num_segments, 0);
        zone_committed_pickup.assign(num_zones, 0);
        zone_committed_delivery.assign(num_zones, 0);

        // Corridor-level counts (from CorridorRegistry)
        num_corridors = static_cast<int>(g_corridor_registry.corridors.size());
        corridor_in_body.assign(num_corridors, 0);
        corridor_mouth_queue.assign(num_corridors, {0, 0});

        // O(A): scan all agents
        for (int i = 0; i < env->num_of_agents; i++) {
            int loc = env->curr_states[i].location;
            int zone = wopt.cell_zone[loc];
            if (zone < 0 || zone >= num_zones) continue;

            zone_agent_count[zone]++;

            if (free_agents_set.count(i))
                zone_free_agent_count[zone]++;

            int seg = wopt.cell_to_segment[loc];
            if (seg >= 0 && seg < num_segments) {
                segment_load[seg]++;

                // Direction-aware: infer direction from goal
                if (!env->goal_locations[i].empty()) {
                    int goal_loc = env->goal_locations[i][0].first;
                    if (goal_loc >= 0 && goal_loc < static_cast<int>(wopt.cell_zone.size())) {
                        int goal_zone = wopt.cell_zone[goal_loc];
                        const auto& s = wopt.narrow_segments[seg];
                        int dir = infer_traversal_dir(s, zone, goal_zone);
                        segment_dir_flow[seg][dir]++;
                    }
                }
            }

            if (!env->goal_locations[i].empty()) {
                int goal_loc = env->goal_locations[i][0].first;
                if (goal_loc >= 0 && goal_loc < static_cast<int>(wopt.cell_zone.size())) {
                    int goal_zone = wopt.cell_zone[goal_loc];
                    if (goal_zone >= 0 && goal_zone < num_zones)
                        zone_inbound_count[goal_zone]++;
                }
            }

            // Corridor-level: body count + entry-intent queue
            if (num_corridors > 0 && !g_corridor_registry.cell_to_corridor.empty()) {
                int cor = g_corridor_registry.cell_to_corridor[loc];
                if (cor >= 0 && cor < num_corridors) {
                    // Agent on corridor body cell
                    corridor_in_body[cor]++;
                } else if (!env->goal_locations[i].empty()) {
                    // Agent on non-body cell: check entry intent via goal direction.
                    // Find the neighbor closest to goal using manhattan distance.
                    int goal_loc = env->goal_locations[i][0].first;
                    int cols = env->cols;
                    int best_nb = -1;
                    int best_dist = std::abs(loc / cols - goal_loc / cols)
                                  + std::abs(loc % cols - goal_loc % cols);
                    int nb_arr[4] = {loc + 1, loc + cols, loc - 1, loc - cols};
                    for (int d = 0; d < 4; d++) {
                        int nb = nb_arr[d];
                        if (nb < 0 || nb >= static_cast<int>(env->map.size())) continue;
                        if (env->map[nb] == 1) continue;
                        int nd = std::abs(nb / cols - goal_loc / cols)
                               + std::abs(nb % cols - goal_loc % cols);
                        if (nd < best_dist) {
                            best_dist = nd;
                            best_nb = nb;
                        }
                    }
                    if (best_nb >= 0) {
                        int entering_cor = g_corridor_registry.check_entering(loc, best_nb);
                        if (entering_cor >= 0 && entering_cor < num_corridors) {
                            int edir = g_corridor_registry.entry_direction(loc, best_nb);
                            if (edir >= 0 && edir <= 1) {
                                corridor_mouth_queue[entering_cor][edir]++;
                            }
                        }
                    }
                }
            }
        }

        // O(T): count free tasks per zone
        for (int tid : free_tasks_set) {
            auto it = env->task_pool.find(tid);
            if (it != env->task_pool.end() && !it->second.locations.empty()) {
                int pickup_loc = it->second.locations[0];
                if (pickup_loc >= 0 && pickup_loc < static_cast<int>(wopt.cell_zone.size())) {
                    int zone = wopt.cell_zone[pickup_loc];
                    if (zone >= 0 && zone < num_zones)
                        zone_free_task_count[zone]++;
                }
            }
        }
    }

    // Incremental: called after each assignment commit in batch round.
    // O(S) where S = segments on path (typically 0-3).
    void commit_assignment(int agent_zone, int pickup_zone, int delivery_zone,
                            const WarehouseOpt& wopt) {
        if (pickup_zone >= 0 && pickup_zone < num_zones) {
            zone_committed_pickup[pickup_zone]++;
            zone_free_task_count[pickup_zone] =
                std::max(0, zone_free_task_count[pickup_zone] - 1);
        }
        if (delivery_zone >= 0 && delivery_zone < num_zones) {
            zone_committed_delivery[delivery_zone]++;
        }

        // Increment committed segment load for agent→pickup path
        if (agent_zone >= 0 && pickup_zone >= 0 && agent_zone != pickup_zone &&
            !wopt.zone_path_segments.empty() &&
            agent_zone < static_cast<int>(wopt.zone_path_segments.size()) &&
            pickup_zone < static_cast<int>(wopt.zone_path_segments[agent_zone].size())) {
            for (int seg_id : wopt.zone_path_segments[agent_zone][pickup_zone]) {
                if (seg_id >= 0 && seg_id < num_segments)
                    segment_committed[seg_id]++;
            }
        }
    }

    // Accessors for cost functions (Phase D will use these)
    float pickup_pressure(int zone) const {
        if (zone < 0 || zone >= num_zones) return 0.0f;
        return static_cast<float>(zone_agent_count[zone]
                                + zone_inbound_count[zone]
                                + zone_committed_pickup[zone]);
    }

    float delivery_pressure(int zone) const {
        if (zone < 0 || zone >= num_zones) return 0.0f;
        return static_cast<float>(zone_committed_delivery[zone]);
    }

    float free_supply(int zone) const {
        if (zone < 0 || zone >= num_zones) return 0.0f;
        return static_cast<float>(zone_free_agent_count[zone]);
    }

    // Logging (called every 100 timesteps)
    void log(int timestep) const {
        if (num_zones <= 0) return;

        int max_zone = *std::max_element(zone_agent_count.begin(),
                                         zone_agent_count.end());
        float sum_zone = 0;
        int active_zones = 0;
        for (int z = 0; z < num_zones; z++) {
            if (zone_agent_count[z] > 0) {
                sum_zone += zone_agent_count[z];
                active_zones++;
            }
        }
        float avg_zone = (active_zones > 0) ? sum_zone / active_zones : 0.0f;

        int overloaded = 0;
        // A zone is overloaded if agent_count > passable_count / 4
        // (threshold is approximate; will be refined in Phase D)

        int max_seg = 0;
        if (!segment_load.empty())
            max_seg = *std::max_element(segment_load.begin(), segment_load.end());

        int total_free_tasks = 0;
        for (int v : zone_free_task_count) total_free_tasks += v;

        int total_committed = 0;
        for (int v : zone_committed_pickup) total_committed += v;

        std::cerr << "[ObsCongestion] ts=" << timestep
                  << " max_zone=" << max_zone
                  << " avg_zone=" << avg_zone
                  << " max_seg=" << max_seg
                  << " free_tasks=" << total_free_tasks
                  << " committed=" << total_committed
                  << std::endl;
    }
};
