#pragma once
// Phase 0: Time-windowed corridor metrics tracker.
// Tracks cumulative per-corridor state across planning cycles:
// queue_ticks, crossings, stall_ticks, hotspot_score.

#include <vector>
#include <array>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <unordered_map>

struct CorridorSnapshot {
    std::array<int, 2> entry_intent = {0, 0};
    int in_body = 0;
    std::array<int, 2> body_dir = {0, 0};
};

struct CorridorAccum {
    std::array<int, 2> queue_ticks = {0, 0};
    std::array<int, 2> crossings = {0, 0};
    int stall_ticks = 0;
    float hotspot_score = 0.0f;

    void reset() {
        queue_ticks = {0, 0};
        crossings = {0, 0};
        stall_ticks = 0;
        hotspot_score = 0.0f;
    }
};

// Minimal corridor info for standalone testing (no CorridorRegistry dependency)
struct MetricCorridorInfo {
    int id;
    int hub_a, hub_b;
    std::vector<int> body;
    int zone_a = -1, zone_b = -1;
};

class CorridorMetricsTracker {
public:
    std::vector<CorridorSnapshot> snapshot;
    std::vector<CorridorAccum> accum;
    std::vector<int> parallel_count;

    int num_corridors = 0;

    // cell_to_corridor: maps cell → corridor id (-1 if not corridor body)
    std::vector<int> cell_to_corridor;

    // entry_edges: (from_cell, to_cell) → (corridor_id, direction)
    // Stored as hash map with key = (from << 32 | to)
    struct EntryInfo { int corridor_id; int direction; };
    std::unordered_map<uint64_t, EntryInfo> entry_edges;

    // Per-agent: which corridor body they were on last cycle (-1 if none)
    std::vector<int> prev_body_corridor;

    void init(const std::vector<MetricCorridorInfo>& corridors,
              int map_size) {
        num_corridors = static_cast<int>(corridors.size());
        snapshot.assign(num_corridors, CorridorSnapshot{});
        accum.assign(num_corridors, CorridorAccum{});

        cell_to_corridor.assign(map_size, -1);
        for (const auto& c : corridors) {
            for (int cell : c.body) {
                if (cell >= 0 && cell < map_size)
                    cell_to_corridor[cell] = c.id;
            }
        }

        // Build entry edges: hub → adjacent body cell
        entry_edges.clear();
        for (const auto& c : corridors) {
            for (int body_cell : c.body) {
                // Check if body_cell is adjacent to hub_a or hub_b
                // Adjacency: diff of 1 or cols (we don't know cols here,
                // so we store all hub→body edges during init from caller)
            }
            // Direct approach: first/last body cell connects to hub
            if (!c.body.empty() && c.hub_a >= 0) {
                // We need to know which body cell is adjacent to hub_a.
                // For simplicity, accept explicit entry edges from caller.
            }
        }

        // Compute parallel_count from zone info
        parallel_count.assign(num_corridors, 0);
        std::unordered_map<uint64_t, int> zone_pair_count;
        for (const auto& c : corridors) {
            if (c.zone_a >= 0 && c.zone_b >= 0) {
                int za = std::min(c.zone_a, c.zone_b);
                int zb = std::max(c.zone_a, c.zone_b);
                uint64_t key = (static_cast<uint64_t>(za) << 32) | zb;
                zone_pair_count[key]++;
            }
        }
        for (const auto& c : corridors) {
            if (c.zone_a >= 0 && c.zone_b >= 0) {
                int za = std::min(c.zone_a, c.zone_b);
                int zb = std::max(c.zone_a, c.zone_b);
                uint64_t key = (static_cast<uint64_t>(za) << 32) | zb;
                parallel_count[c.id] = zone_pair_count[key] - 1; // exclude self
            }
        }
    }

    void add_entry_edge(int from_cell, int to_cell, int corridor_id, int direction) {
        uint64_t key = (static_cast<uint64_t>(static_cast<unsigned>(from_cell)) << 32)
                     | static_cast<unsigned>(to_cell);
        entry_edges[key] = {corridor_id, direction};
    }

    // Check if moving from→to enters a corridor. Returns {cor_id, dir} or {-1,-1}.
    EntryInfo check_entering(int from, int to) const {
        uint64_t key = (static_cast<uint64_t>(static_cast<unsigned>(from)) << 32)
                     | static_cast<unsigned>(to);
        auto it = entry_edges.find(key);
        if (it != entry_edges.end()) return it->second;
        return {-1, -1};
    }

    void init_agents(int num_agents) {
        prev_body_corridor.assign(num_agents, -1);
    }

    // Update metrics from agent positions.
    // agent_locations: current location per agent
    // agent_prev_locations: previous location per agent (for stall detection)
    // agent_goal_neighbors: for each agent, the neighbor cell closest to goal
    //   (-1 if no goal). Used for entry intent detection.
    // elapsed_ticks: ticks since last update
    void update(
        const std::vector<int>& agent_locations,
        const std::vector<int>& agent_prev_locations,
        const std::vector<int>& agent_goal_neighbors,
        int elapsed_ticks
    ) {
        int na = static_cast<int>(agent_locations.size());

        // Reset snapshot
        for (auto& s : snapshot) {
            s = CorridorSnapshot{};
        }

        for (int i = 0; i < na; i++) {
            int loc = agent_locations[i];
            int prev_loc = (i < static_cast<int>(agent_prev_locations.size()))
                           ? agent_prev_locations[i] : loc;

            int cor = (loc >= 0 && loc < static_cast<int>(cell_to_corridor.size()))
                      ? cell_to_corridor[loc] : -1;

            // Crossing detection: was on corridor last cycle, now not
            int prev_cor = (i < static_cast<int>(prev_body_corridor.size()))
                           ? prev_body_corridor[i] : -1;
            if (prev_cor >= 0 && prev_cor < num_corridors && cor != prev_cor) {
                // Agent exited corridor prev_cor. Determine exit direction:
                // If agent is now at a hub, check which hub it exited from.
                // Exit from hub_b → was traveling dir 0 (a→b). Exit from hub_a → dir 1 (b→a).
                auto exit_ei = check_entering(loc, prev_loc);
                int exit_dir = 0;
                if (exit_ei.corridor_id == prev_cor) {
                    // Agent at hub, prev_loc was body. entry direction from hub→body
                    // is the REVERSE of the travel direction.
                    exit_dir = 1 - exit_ei.direction;
                }
                accum[prev_cor].crossings[exit_dir]++;
            }

            if (cor >= 0 && cor < num_corridors) {
                // Agent on body
                snapshot[cor].in_body++;

                // Stall: on body AND did not move
                if (loc == prev_loc) {
                    accum[cor].stall_ticks += elapsed_ticks;
                }
            } else {
                // Not on body: check entry intent
                int gnb = (i < static_cast<int>(agent_goal_neighbors.size()))
                          ? agent_goal_neighbors[i] : -1;
                if (gnb >= 0) {
                    auto ei = check_entering(loc, gnb);
                    if (ei.corridor_id >= 0 && ei.corridor_id < num_corridors) {
                        snapshot[ei.corridor_id].entry_intent[ei.direction]++;
                    }
                }
            }

            // Update prev_body_corridor for next cycle
            if (i < static_cast<int>(prev_body_corridor.size()))
                prev_body_corridor[i] = cor;
        }

        // Accumulate queue_ticks: blocked intent × elapsed
        for (int c = 0; c < num_corridors; c++) {
            // Both directions accumulate (we don't know serving direction here)
            // Queue ticks = total entry intent that isn't being served
            // For now: intent on both sides accumulates as potential queue
            accum[c].queue_ticks[0] += snapshot[c].entry_intent[0] * elapsed_ticks;
            accum[c].queue_ticks[1] += snapshot[c].entry_intent[1] * elapsed_ticks;
        }
    }

    void compute_hotspot_scores() {
        for (int c = 0; c < num_corridors; c++) {
            int total_queue = accum[c].queue_ticks[0] + accum[c].queue_ticks[1];
            int total_intent = snapshot[c].entry_intent[0] + snapshot[c].entry_intent[1] + 1;
            float par = static_cast<float>(std::max(1, parallel_count[c]));

            // Include corridor length and stall: longer corridors with more stall
            // are worse bottlenecks than short corridors with same queue.
            int body_len = 1;
            if (c < static_cast<int>(cell_to_corridor.size())) {
                // Count body cells for this corridor
                int count = 0;
                for (int cell = 0; cell < static_cast<int>(cell_to_corridor.size()); cell++) {
                    if (cell_to_corridor[cell] == c) count++;
                }
                body_len = std::max(1, count);
            }
            float stall_factor = 1.0f + static_cast<float>(accum[c].stall_ticks) / 100.0f;
            float length_factor = static_cast<float>(body_len);

            accum[c].hotspot_score = static_cast<float>(total_queue)
                                   * static_cast<float>(total_intent)
                                   * stall_factor
                                   * length_factor
                                   * (1.0f / par);
        }
    }

    void log_and_reset(int timestep) {
        // Find top 5 hotspots
        std::vector<std::pair<float, int>> scored;
        for (int c = 0; c < num_corridors; c++) {
            if (accum[c].hotspot_score > 0)
                scored.push_back({accum[c].hotspot_score, c});
        }
        std::sort(scored.rbegin(), scored.rend());

        int total_crossings = 0, total_stalls = 0;
        for (int c = 0; c < num_corridors; c++) {
            total_crossings += accum[c].crossings[0] + accum[c].crossings[1];
            total_stalls += accum[c].stall_ticks;
        }

        std::cerr << "[CorridorMetrics] ts=" << timestep
                  << " crossings=" << total_crossings
                  << " stalls=" << total_stalls;
        if (!scored.empty()) {
            std::cerr << " top_hotspots:";
            for (int i = 0; i < std::min(5, static_cast<int>(scored.size())); i++) {
                auto [score, cid] = scored[i];
                std::cerr << " c" << cid << "(s=" << static_cast<int>(score)
                          << ",q=" << accum[cid].queue_ticks[0] + accum[cid].queue_ticks[1]
                          << ",st=" << accum[cid].stall_ticks << ")";
            }
        }
        std::cerr << std::endl;

        // Reset accum (keep snapshot for current-cycle reads)
        for (auto& a : accum) a.reset();
    }

    // Accessors for Layer A
    float get_queue_pressure(int c, int dir) const {
        if (c < 0 || c >= num_corridors || dir < 0 || dir > 1) return 0.0f;
        return std::sqrt(static_cast<float>(accum[c].queue_ticks[dir]) / 100.0f);
    }

    float get_stall_pressure(int c) const {
        if (c < 0 || c >= num_corridors) return 0.0f;
        return std::sqrt(static_cast<float>(accum[c].stall_ticks) / 100.0f);
    }

    float get_demand_ratio(int c, int dir) const {
        if (c < 0 || c >= num_corridors || dir < 0 || dir > 1) return 0.0f;
        int cross = accum[c].crossings[dir];
        if (cross <= 0) cross = 1;
        return static_cast<float>(snapshot[c].entry_intent[dir]) / static_cast<float>(cross);
    }

    float get_hotspot_score(int c) const {
        if (c < 0 || c >= num_corridors) return 0.0f;
        return accum[c].hotspot_score;
    }
};
