#include "TaskScheduler.h"

#include "scheduler.h"
#include "heuristics.h"
#include "const.h"
#include "GuidanceAsset.h"
#include "LandmarkOracle.h"
#include "CorridorRegistry.h"
#include "SchedulerETA.h"
#include <chrono>
#include <algorithm>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <climits>

using SteadyClock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;

// Global ETA model (built in Entry.cpp, used here for ETA-based assignment)
extern SchedulerETA g_scheduler_eta;
extern bool g_scheduler_eta_initialized;

// S0 experiment flag: use ETA key instead of compute_task_cost
static constexpr bool USE_ETA_KEY = false;  // REVERTED: Exp S0 = 459
static constexpr bool USE_REBIDDING = false; // REVERTED: S1a=460, S1b=455

// Global landmark oracle (built in Entry::initialize).
extern LandmarkOracle g_landmark_oracle;

// Cached map geometry.
static int cached_map_area = 0;
static int cached_map_cols = 0;

// Manhattan distance: O(1) cheap heuristic fallback.
static inline int manhattan_distance(int from, int to, int cols) {
    int r1 = from / cols, c1 = from % cols;
    int r2 = to / cols, c2 = to % cols;
    return std::abs(r1 - r2) + std::abs(c1 - c2);
}

// Whether to use fast heuristic (landmark or Manhattan) instead of BFS get_h().
// For large maps or large candidate counts, BFS is too slow online.
static inline bool use_fast_heuristic(int map_area, size_t estimated_candidates) {
    if (map_area > 200000) return true;   // brc202d-class
    return estimated_candidates > 50000;
}

// Best available fast distance: landmark oracle >> Manhattan.
static inline float fast_distance(int from, int to) {
    if (g_landmark_oracle.is_ready()) {
        return static_cast<float>(g_landmark_oracle.estimate_distance(from, to));
    }
    return static_cast<float>(manhattan_distance(from, to, cached_map_cols));
}

// Distance cap for large map task assignment.
static int cached_distance_cap = INT_MAX;
static int compute_distance_cap(int map_area, int num_agents) {
    if (map_area <= 10000) return INT_MAX;
    int base = static_cast<int>(std::sqrt(static_cast<double>(map_area)) / 4.0);
    if (num_agents >= 400) base = base * 2 / 3;
    return std::max(20, base);
}

// Adaptive candidate cap based on map size.
static inline size_t adaptive_max_candidates(int map_area) {
    if (map_area > 100000) return 10000;
    if (map_area > 10000)  return 50000;
    return 500000;
}

// ============================================================
// RegionIndexer: shared region abstraction (Phase 3)
// ============================================================
struct RegionIndexer {
    int map_rows = 0;
    int map_cols = 0;
    int grid_rows = 8;
    int grid_cols = 8;
    int total_regions = 64;

    void init(int rows, int cols) {
        map_rows = rows;
        map_cols = cols;
        int area = rows * cols;
        if (area <= 2048) {
            grid_rows = 4; grid_cols = 4;
        } else if (area <= 65536) {
            grid_rows = 6; grid_cols = 6;
        } else {
            grid_rows = 8; grid_cols = 8;
        }
        total_regions = grid_rows * grid_cols;
    }

    int region_of(int loc) const {
        int r = loc / map_cols;
        int c = loc % map_cols;
        int gr = r * grid_rows / map_rows;
        int gc = c * grid_cols / map_cols;
        if (gr >= grid_rows) gr = grid_rows - 1;
        if (gc >= grid_cols) gc = grid_cols - 1;
        return gr * grid_cols + gc;
    }

    int region_distance(int ra, int rb) const {
        int row_a = ra / grid_cols, col_a = ra % grid_cols;
        int row_b = rb / grid_cols, col_b = rb % grid_cols;
        return std::abs(row_a - row_b) + std::abs(col_a - col_b);
    }
};

// ============================================================
// Static state
// ============================================================
static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

static GuidanceAsset guidance;
static RegionIndexer region_idx;

static int eff_congestion_radius = 5;
static float eff_congestion_penalty = 3.0f;
static float eff_bottleneck_penalty = 2.0f;
static constexpr size_t MAX_CANDIDATES = 500000;

static std::vector<float> bottleneck_score;
static int density_region_cols = 1;

// ============================================================
// Phase 1: Collision-free density region key
// ============================================================
static inline int density_region_key(int loc, int cols) {
    return (loc / cols) / eff_congestion_radius * density_region_cols +
           (loc % cols) / eff_congestion_radius;
}

// ============================================================
// Phase 2: Agent density per region
// ============================================================
static std::unordered_map<int, int> build_agent_density(
    SharedEnvironment* env) {
    std::unordered_map<int, int> agent_density;
    for (int i = 0; i < env->num_of_agents; i++) {
        int loc = env->curr_states[i].location;
        int region = region_idx.region_of(loc);
        agent_density[region]++;
    }
    return agent_density;
}

// ============================================================
// Phase 3: Region-level features
// ============================================================
struct RegionFeatures {
    std::vector<int> agent_supply;
    std::vector<int> task_demand;
    std::vector<int> goal_pressure;
    std::vector<float> agent_density;
    std::vector<int> inbound_supply;
};

static RegionFeatures compute_region_features(
    SharedEnvironment* env,
    const std::unordered_set<int>& free_ag,
    const std::unordered_set<int>& free_tk,
    const std::vector<int>& proposed_schedule) {

    int n = region_idx.total_regions;
    RegionFeatures rf;
    rf.agent_supply.assign(n, 0);
    rf.task_demand.assign(n, 0);
    rf.goal_pressure.assign(n, 0);
    rf.agent_density.assign(n, 0.0f);
    rf.inbound_supply.assign(n, 0);

    for (int aid : free_ag) {
        int region = region_idx.region_of(env->curr_states[aid].location);
        rf.agent_supply[region]++;
    }

    for (int i = 0; i < env->num_of_agents; i++) {
        int region = region_idx.region_of(env->curr_states[i].location);
        rf.agent_density[region] += 1.0f;
    }

    for (int tid : free_tk) {
        auto pool_it = env->task_pool.find(tid);
        if (pool_it != env->task_pool.end() && !pool_it->second.locations.empty()) {
            int region = region_idx.region_of(pool_it->second.locations[0]);
            rf.task_demand[region]++;
        }
    }

    for (int i = 0; i < env->num_of_agents; i++) {
        if (i < static_cast<int>(env->goal_locations.size()) &&
            !env->goal_locations[i].empty()) {
            int goal_loc = env->goal_locations[i][0].first;
            int region = region_idx.region_of(goal_loc);
            rf.goal_pressure[region]++;
        }
    }

    // Inbound supply: agents heading to unopened tasks.
    for (int i = 0; i < env->num_of_agents; i++) {
        int tid = proposed_schedule[i];
        if (tid < 0) continue;
        auto pool_it = env->task_pool.find(tid);
        if (pool_it == env->task_pool.end()) continue;
        if (pool_it->second.idx_next_loc == 0 && !pool_it->second.locations.empty()) {
            int region = region_idx.region_of(pool_it->second.locations[0]);
            rf.inbound_supply[region]++;
        }
    }

    return rf;
}

// ============================================================
// Phase 2-4: Integrated segment cost (proven scoring model)
// ============================================================
static float compute_segment_cost(
    int from, int to, int role,
    const std::unordered_map<int, int>& goal_density,
    const std::unordered_map<int, int>& agent_density_map,
    int cols, SharedEnvironment* env,
    bool use_fast = false)
{
    // Use landmark oracle for large maps (much better than Manhattan), BFS for small.
    float cost = use_fast
        ? fast_distance(from, to)
        : static_cast<float>(DefaultPlanner::get_h(env, from, to));

    // Guidance region bias.
    if (guidance.loaded) {
        int region = guidance.region_id(to, env->rows, env->cols);
        float bias = (role == 0)
            ? guidance.pickup_region_bias[region]
            : guidance.delivery_region_bias[region];
        cost += guidance.lambda_region_bias * bias;
    }

    // Bottleneck penalty (float).
    if (to < static_cast<int>(bottleneck_score.size()))
        cost += eff_bottleneck_penalty * bottleneck_score[to];

    // Live congestion penalty (collision-free keys).
    int dk = density_region_key(to, cols);
    auto it = goal_density.find(dk);
    if (it != goal_density.end()) {
        float lambda = guidance.loaded
            ? guidance.lambda_live_goal_density
            : 1.0f;
        cost += lambda * eff_congestion_penalty * static_cast<float>(it->second);
    }

    // Agent density penalty at destination region.
    int dest_region = region_idx.region_of(to);
    auto ad_it = agent_density_map.find(dest_region);
    if (ad_it != agent_density_map.end() && ad_it->second > 0) {
        cost += 0.5f * std::sqrt(static_cast<float>(ad_it->second));
    }

    return cost;
}

// ============================================================
// Phase D: Warehouse-specific cost functions (v4: bottleneck-aware)
// ============================================================
//
// Design principle (post-review):
//   Main lever  = bottleneck/gate pressure (narrow segment load)
//   Tie-break   = rotation cost (weak), zone congestion (weak)
//   Frozen      = supply/demand (evidence: always degrades)
//
// Evidence summary (TESTED.md):
//   v3.3 all:          420→409 (-2.6%) — S/D was the culprit
//   v3.3 cong only:    420→420 (±0%)   — zone cong too coarse (90% penalty=0)
//   rot+cong (S/D OFF):420→429 (+2.1%) — rotation helps as tie-break
//   Local sim:         rotation is neutral~-0.5% alone, S/D is +7.9% worse
//
// v4 parameters:
static float PARAM_ALPHA    = 2.0f;   // zone congestion: demoted to weak tie-break
static float PARAM_BETA     = 3.0f;   // bottleneck/gate: MAIN LEVER
static float PARAM_W_ROT    = 0.3f;   // rotation: weak tie-break only
static float ZONE_CAP_DIV   = 6.0f;   // zone capacity = passable_count / this
static float SOFT_CAP_MULT  = 1.2f;   // 20% headroom before penalty
static float MAX_CONG_PEN   = 4.0f;   // REVERTED to baseline
static float MAX_GATE_PEN   = 8.0f;   // REVERTED to baseline
static float SEG_CAP_BASE   = 1.0f;   // base segment capacity (per cell in segment)
static float DIR_WEIGHT     = 0.0f;   // direction-aware excess weight (v5) — 0 for A/B test

// D5: Corridor load tracking (root cause fix for STOP_TPG 45%)
// Diagnosis showed 22 agents assigned through same 1-cell corridor.
// Track per-corridor committed load and penalize overloaded corridors.
static float PARAM_COR_WEIGHT = 0.0f;  // D5 corridor balance: OFF by default (neutral in testing)
static int   PARAM_COR_CAP    = 2;     // capacity before penalty kicks in
static float MAX_COR_PEN      = 10.0f; // penalty clamp

struct CorridorLoadTracker {
    std::vector<int> committed_load;
    int num_corridors = 0;

    void init(int n) { num_corridors = n; committed_load.assign(n, 0); }
    void reset() { std::fill(committed_load.begin(), committed_load.end(), 0); }
    void commit(int cor) {
        if (cor >= 0 && cor < num_corridors) committed_load[cor]++;
    }
    int load(int cor) const {
        return (cor >= 0 && cor < num_corridors) ? committed_load[cor] : 0;
    }
};

static CorridorLoadTracker corridor_tracker;

// Find corridors adjacent to a cell (the cell itself + its neighbors).
// Returns corridor IDs that an agent would traverse to reach this cell.
static std::vector<int> corridors_near_cell(int loc) {
    std::vector<int> cors;
    if (g_corridor_registry.corridors.empty()) return cors;
    const auto& c2c = g_corridor_registry.cell_to_corridor;
    if (loc < 0 || loc >= static_cast<int>(c2c.size())) return cors;

    // Check the cell itself
    if (c2c[loc] >= 0) cors.push_back(c2c[loc]);

    // Check 4-connected neighbors
    int r = loc / cached_map_cols, c = loc % cached_map_cols;
    int rows = cached_map_area / cached_map_cols;
    auto check = [&](int nl) {
        if (nl >= 0 && nl < static_cast<int>(c2c.size()) && c2c[nl] >= 0) {
            // Avoid duplicates
            int cid = c2c[nl];
            for (int existing : cors) if (existing == cid) return;
            cors.push_back(cid);
        }
    };
    if (r > 0) check(loc - cached_map_cols);
    if (r < rows - 1) check(loc + cached_map_cols);
    if (c > 0) check(loc - 1);
    if (c < cached_map_cols - 1) check(loc + 1);
    return cors;
}

// D5: Corridor directional balance cost.
// Penalizes same-direction excess on corridors near the pickup.
// Only fires when excess > capacity (distance-preserving).
// Uses corridor_tracker for per-corridor directional load.
static float corridor_direction_cost(int agent_loc, int pickup_loc) {
    if (PARAM_COR_WEIGHT <= 0.0f) return 0.0f;
    if (corridor_tracker.num_corridors == 0) return 0.0f;
    if (g_corridor_registry.corridors.empty()) return 0.0f;

    // Find corridors adjacent to pickup (via cell_corridor of neighbors)
    const auto& c2c = g_corridor_registry.cell_to_corridor;
    std::vector<int> nearby;
    if (pickup_loc < static_cast<int>(c2c.size()) && c2c[pickup_loc] >= 0)
        nearby.push_back(c2c[pickup_loc]);
    int rows = cached_map_area / cached_map_cols;
    int r = pickup_loc / cached_map_cols, c = pickup_loc % cached_map_cols;
    auto check_nb = [&](int nl) {
        if (nl >= 0 && nl < static_cast<int>(c2c.size()) && c2c[nl] >= 0) {
            int cor = c2c[nl];
            for (int existing : nearby) if (existing == cor) return;
            nearby.push_back(cor);
        }
    };
    if (r > 0) check_nb(pickup_loc - cached_map_cols);
    if (r < rows - 1) check_nb(pickup_loc + cached_map_cols);
    if (c > 0) check_nb(pickup_loc - 1);
    if (c < cached_map_cols - 1) check_nb(pickup_loc + 1);

    if (nearby.empty()) return 0.0f;

    float penalty = 0.0f;
    for (int cor : nearby) {
        if (cor >= static_cast<int>(g_corridor_registry.corridors.size())) continue;
        auto& ci = g_corridor_registry.corridors[cor];
        int capacity = std::max(1, ci.length);

        // Estimate direction: agent approaches from hub closer to agent_loc
        int load = corridor_tracker.load(cor);
        int excess = std::max(0, load - capacity);
        if (excess > 0) {
            penalty += std::sqrt(static_cast<float>(excess));
        }
    }
    return std::min(PARAM_COR_WEIGHT * penalty, MAX_COR_PEN);
}

// D1: Rotation cost estimate — O(1) per candidate
static float rotation_cost_estimate(int agent_loc, int agent_ori,
                                     int target_loc, int cols) {
    if (agent_loc == target_loc) return 0.0f;
    int dr = (target_loc / cols) - (agent_loc / cols);
    int dc = (target_loc % cols) - (agent_loc % cols);
    if (dr == 0 && dc == 0) return 0.0f;

    int needed;
    if (std::abs(dc) >= std::abs(dr))
        needed = (dc > 0) ? 0 : 2;  // east or west
    else
        needed = (dr > 0) ? 1 : 3;  // south or north

    int diff = std::abs(needed - agent_ori);
    if (diff == 3) diff = 1;  // wrap-around
    return static_cast<float>(diff);
}

// D2: Zone congestion cost — ratio-based, pickup only, clamped (v3.3)
// Penalty = ALPHA * (excess / soft_cap), clamped to MAX_CONG_PEN.
// Only pickup zone is penalized; delivery side disabled to reduce noise.
static float zone_congestion_cost(int pickup_loc,
                                   const WarehouseOpt& wopt,
                                   const ObservedCongestion& obs) {
    int pz = wopt.cell_zone[pickup_loc];
    if (pz < 0 || pz >= wopt.num_zones) return 0.0f;

    float load = obs.pickup_pressure(pz);
    float cap = std::max(1.0f,
        static_cast<float>(wopt.zone_passable_count[pz]) / ZONE_CAP_DIV);
    float soft_cap = cap * SOFT_CAP_MULT;

    float excess = std::max(0.0f, load - soft_cap);
    float ratio = excess / std::max(1.0f, soft_cap);

    return std::min(PARAM_ALPHA * ratio, MAX_CONG_PEN);
}

// D3: Bottleneck/gate pressure — MAIN LEVER (v4)
// Uses zone_path_segments to find narrow segments on the proxy path
// from agent→pickup and pickup→delivery. Penalizes routes that must
// traverse already-loaded bottleneck segments.
//
// Capacity per segment = SEG_CAP_BASE * segment_size (cells).
// Penalty per segment: sqrt(excess) where excess = load - capacity.
// sqrt dampens extreme values while still penalizing heavily loaded gates.
// Agent→pickup segments weighted 1.0, pickup→delivery weighted 0.5.
static float gate_pressure_cost(int agent_loc, int pickup_loc, int delivery_loc,
                                 const WarehouseOpt& wopt,
                                 const ObservedCongestion& obs) {
    int az = wopt.cell_zone[agent_loc];
    int pz = (pickup_loc >= 0 && pickup_loc < wopt.map_size)
             ? wopt.cell_zone[pickup_loc] : -1;
    int dz = (delivery_loc >= 0 && delivery_loc < wopt.map_size)
             ? wopt.cell_zone[delivery_loc] : -1;

    if (az < 0 || pz < 0) return 0.0f;
    if (wopt.zone_path_segments.empty()) return 0.0f;

    float penalty = 0.0f;

    // Agent -> Pickup path: segments that must be traversed
    if (az != pz && az < static_cast<int>(wopt.zone_path_segments.size()) &&
        pz < static_cast<int>(wopt.zone_path_segments[az].size())) {
        for (int seg_id : wopt.zone_path_segments[az][pz]) {
            if (seg_id >= 0 && seg_id < static_cast<int>(obs.segment_load.size()) &&
                seg_id < static_cast<int>(wopt.narrow_segments.size())) {
                float load = static_cast<float>(obs.segment_load[seg_id]);
                // Include committed flow from earlier assignments in this round
                if (seg_id < static_cast<int>(obs.segment_committed.size()))
                    load += static_cast<float>(obs.segment_committed[seg_id]) * 0.5f;
                float seg_size = static_cast<float>(wopt.narrow_segments[seg_id].cells.size());
                float cap = SEG_CAP_BASE * std::max(1.0f, seg_size);
                float excess = std::max(0.0f, load - cap);
                penalty += std::sqrt(excess);

                // v5: direction-aware excess penalty
                if (DIR_WEIGHT > 0.0f &&
                    seg_id < static_cast<int>(obs.segment_dir_flow.size())) {
                    const auto& seg = wopt.narrow_segments[seg_id];
                    int trav_dir = ObservedCongestion::infer_traversal_dir(seg, az, pz);
                    penalty += DIR_WEIGHT * obs.direction_pressure(seg_id, trav_dir);
                }
            }
        }
    }

    // Pickup -> Delivery path: weighted lower (future, less certain)
    if (dz >= 0 && pz != dz &&
        pz < static_cast<int>(wopt.zone_path_segments.size()) &&
        dz < static_cast<int>(wopt.zone_path_segments[pz].size())) {
        for (int seg_id : wopt.zone_path_segments[pz][dz]) {
            if (seg_id >= 0 && seg_id < static_cast<int>(obs.segment_load.size()) &&
                seg_id < static_cast<int>(wopt.narrow_segments.size())) {
                float load = static_cast<float>(obs.segment_load[seg_id]);
                if (seg_id < static_cast<int>(obs.segment_committed.size()))
                    load += static_cast<float>(obs.segment_committed[seg_id]) * 0.5f;
                float seg_size = static_cast<float>(wopt.narrow_segments[seg_id].cells.size());
                float cap = SEG_CAP_BASE * std::max(1.0f, seg_size);
                float excess = std::max(0.0f, load - cap);
                penalty += 0.5f * std::sqrt(excess);

                // v5: direction-aware excess (half weight for delivery leg)
                if (DIR_WEIGHT > 0.0f &&
                    seg_id < static_cast<int>(obs.segment_dir_flow.size())) {
                    const auto& seg = wopt.narrow_segments[seg_id];
                    int trav_dir = ObservedCongestion::infer_traversal_dir(seg, pz, dz);
                    penalty += 0.5f * DIR_WEIGHT * obs.direction_pressure(seg_id, trav_dir);
                }
            }
        }
    }

    return std::min(PARAM_BETA * penalty, MAX_GATE_PEN);
}

// D4: Supply/demand balance — FROZEN (evidence: always degrades, see TESTED.md)
// Kept for reference but not called. Do not re-enable without new evidence.
// static float supply_demand_cost(...) { ... }

// Full task cost with region-aware + delay features.
static float compute_task_cost(
    int agent_id,
    int agent_loc,
    int task_id,
    const std::vector<int>& task_locs,
    const std::unordered_map<int, int>& goal_density,
    const std::unordered_map<int, int>& agent_density_map,
    const RegionFeatures& rf,
    int cols, SharedEnvironment* env,
    bool use_fast = false,
    const WarehouseOpt* wopt = nullptr,
    const ObservedCongestion* obs = nullptr)
{
    // Distance cap: reject tasks too far on large maps.
    if (cached_distance_cap != INT_MAX && !task_locs.empty()) {
        int pickup_dist;
        if (g_landmark_oracle.is_ready()) {
            pickup_dist = g_landmark_oracle.lower_bound(agent_loc, task_locs[0]);
        } else {
            pickup_dist = manhattan_distance(agent_loc, task_locs[0], cols);
        }
        if (pickup_dist > cached_distance_cap) {
            return static_cast<float>(INT_MAX / 2);
        }
    }

    // Base segment costs.
    float total = 0.0f;
    int c_loc = agent_loc;
    for (int i = 0; i < static_cast<int>(task_locs.size()); i++)
    {
        int role = (i == 0) ? 0 : 1;
        total += compute_segment_cost(c_loc, task_locs[i], role,
                                       goal_density, agent_density_map,
                                       cols, env, use_fast);
        c_loc = task_locs[i];
    }

    // Phase 3: Region-aware scoring.
    int agent_region = region_idx.region_of(agent_loc);
    int pickup_region = region_idx.region_of(task_locs[0]);
    int delivery_region = (task_locs.size() > 1)
        ? region_idx.region_of(task_locs.back())
        : pickup_region;

    int rdist = region_idx.region_distance(agent_region, pickup_region);

    float cross_pen_unit = 3.0f;
    float same_bonus = 2.0f;
    float nearby_bonus = 1.0f;

    if (rdist == 0) {
        total -= same_bonus;
    } else if (rdist == 1) {
        total -= nearby_bonus;
    } else {
        total += cross_pen_unit * static_cast<float>(rdist - 1);
    }

    // Target region pressure.
    if (pickup_region < static_cast<int>(rf.goal_pressure.size())) {
        float pressure = static_cast<float>(rf.goal_pressure[pickup_region]);
        total += 0.3f * std::sqrt(pressure);
    }
    if (delivery_region < static_cast<int>(rf.goal_pressure.size()) &&
        delivery_region != pickup_region) {
        float pressure = static_cast<float>(rf.goal_pressure[delivery_region]);
        total += 0.2f * std::sqrt(pressure);
    }

    // Sparse local bonus.
    if (agent_region < static_cast<int>(rf.agent_density.size())) {
        float src_density = rf.agent_density[agent_region];
        if (src_density <= 2.0f && rdist == 0) {
            total -= 1.0f;
        }
    }

    // Undersupplied region discount.
    if (pickup_region < static_cast<int>(rf.task_demand.size()) &&
        pickup_region < static_cast<int>(rf.agent_supply.size())) {
        int demand = rf.task_demand[pickup_region];
        int supply = rf.agent_supply[pickup_region];
        // Count inbound at half weight (some may be delayed/rerouted).
        if (pickup_region < static_cast<int>(rf.inbound_supply.size()))
            supply += rf.inbound_supply[pickup_region] / 2;
        if (demand > supply && rdist > 0) {
            float need = static_cast<float>(demand - supply);
            total -= 0.5f * std::sqrt(need);
        }
    }

    // Phase S: REVERTED — surcharge caused -24 tasks regression.
    // Surcharge + cap tightening interfered with planner macro scoring.
    // Need different approach: possibly estimated_close_time sort, not additive penalty.

    // Phase D: Warehouse-specific costs (v4: bottleneck-aware)
    if (wopt && obs && wopt->is_warehouse && !task_locs.empty()) {
        int pickup_loc = task_locs[0];
        int delivery_loc = (task_locs.size() > 1) ? task_locs.back() : pickup_loc;

        // D1: Rotation cost — weak tie-break (v4: W_ROT=0.3)
        int agent_ori = env->curr_states[agent_id].orientation;
        total += PARAM_W_ROT * rotation_cost_estimate(
            agent_loc, agent_ori, pickup_loc, cols);

        // D2: Zone congestion — demoted to weak tie-break (v4: ALPHA=2, MAX=4)
        total += zone_congestion_cost(pickup_loc, *wopt, *obs);

        // D3: Gate/bottleneck pressure — MAIN LEVER (v4: BETA=3)
        total += gate_pressure_cost(agent_loc, pickup_loc, delivery_loc, *wopt, *obs);

        // D4: Supply/demand — FROZEN (evidence: always degrades)
        // total += supply_demand_cost(pickup_loc, *wopt, *obs);

        // D5: Corridor directional balance — capacity-excess penalty
        total += corridor_direction_cost(agent_loc, pickup_loc);
    }

    return total;
}

// Update density for all errand locations of a task.
static void update_density(
    const std::vector<int>& task_locs,
    std::unordered_map<int, int>& goal_density,
    int cols)
{
    for (int loc : task_locs)
        goal_density[density_region_key(loc, cols)]++;
}

// ============================================================
// Phase 5 Enhanced: Reallocation with swap + steal
// ============================================================
static void try_reallocation(
    SharedEnvironment* env,
    std::vector<int>& proposed_schedule,
    const std::unordered_map<int, int>& goal_density,
    const std::unordered_map<int, int>& agent_density_map,
    const RegionFeatures& rf,
    int cols,
    SteadyClock::time_point endtime,
    const WarehouseOpt* wopt = nullptr,
    const ObservedCongestion* obs = nullptr)
{
    auto now = SteadyClock::now();
    auto remaining = std::chrono::duration_cast<Ms>(endtime - now);
    if (remaining.count() < 3) return;
    auto realloc_deadline = now + Ms(remaining.count() / 4);

    struct AgentEntry {
        int agent;
        int current_task;  // -1 if free
        float current_cost;
    };

    std::vector<AgentEntry> entries;
    entries.reserve(256);

    constexpr int MAX_ENTRIES = 300;

    for (int i = 0; i < env->num_of_agents; i++) {
        if (static_cast<int>(entries.size()) >= MAX_ENTRIES) break;

        int tid = proposed_schedule[i];
        if (tid < 0) {
            // Free agent: include for steal phase.
            entries.push_back({i, -1, static_cast<float>(INT_MAX)});
            continue;
        }

        auto pool_it = env->task_pool.find(tid);
        if (pool_it == env->task_pool.end()) continue;

        // Only consider unopened tasks.
        if (pool_it->second.idx_next_loc > 0) continue;

        int agent_loc = env->curr_states[i].location;
        bool fast_r = use_fast_heuristic(cached_map_area, 0);
        float cost = compute_task_cost(
            i, agent_loc, tid, pool_it->second.locations,
            goal_density, agent_density_map, rf, cols, env, fast_r,
            wopt, obs);

        entries.push_back({i, tid, cost});
    }

    if (entries.size() < 2) return;

    bool fast_r = use_fast_heuristic(cached_map_area, 0);

    // === Pairwise swap optimization ===
    // More aggressive on small maps where computation is cheap.
    float SWAP_THRESHOLD = (cached_map_area <= 10000) ? 0.5f : 2.0f;
    int swaps_done = 0;
    int MAX_SWAPS = (cached_map_area <= 10000) ? 200 : 80;

    for (size_t i = 0; i < entries.size() && swaps_done < MAX_SWAPS; i++) {
        if (SteadyClock::now() > realloc_deadline) break;
        auto& ca = entries[i];
        if (ca.current_task < 0) continue;

        for (size_t j = i + 1; j < entries.size() && swaps_done < MAX_SWAPS; j++) {
            if (SteadyClock::now() > realloc_deadline) break;
            auto& cb = entries[j];
            if (cb.current_task < 0) continue;

            int agent_a = ca.agent, agent_b = cb.agent;
            int task_a = ca.current_task, task_b = cb.current_task;

            auto pool_a = env->task_pool.find(task_a);
            auto pool_b = env->task_pool.find(task_b);
            if (pool_a == env->task_pool.end() || pool_b == env->task_pool.end()) continue;

            int loc_a = env->curr_states[agent_a].location;
            int loc_b = env->curr_states[agent_b].location;

            float cost_a_gets_b = compute_task_cost(
                agent_a, loc_a, task_b, pool_b->second.locations,
                goal_density, agent_density_map, rf, cols, env, fast_r,
                wopt, obs);
            float cost_b_gets_a = compute_task_cost(
                agent_b, loc_b, task_a, pool_a->second.locations,
                goal_density, agent_density_map, rf, cols, env, fast_r,
                wopt, obs);

            float current_total = ca.current_cost + cb.current_cost;
            float swapped_total = cost_a_gets_b + cost_b_gets_a;

            if (current_total - swapped_total > SWAP_THRESHOLD) {
                proposed_schedule[agent_a] = task_b;
                proposed_schedule[agent_b] = task_a;
                ca.current_task = task_b;
                ca.current_cost = cost_a_gets_b;
                cb.current_task = task_a;
                cb.current_cost = cost_b_gets_a;
                swaps_done++;
            }
        }
    }

    // === Free-agent steal: free agent takes unopened task if significantly closer ===
    float STEAL_THRESHOLD = (cached_map_area <= 10000) ? 2.0f : 6.0f;
    int steals_done = 0;
    int MAX_STEALS = (cached_map_area <= 10000) ? 50 : 20;

    for (size_t i = 0; i < entries.size() && steals_done < MAX_STEALS; i++) {
        if (SteadyClock::now() > realloc_deadline) break;
        auto& free_entry = entries[i];
        if (free_entry.current_task >= 0) continue;

        int free_agent = free_entry.agent;
        int free_loc = env->curr_states[free_agent].location;

        float best_gain = STEAL_THRESHOLD;
        int best_j = -1;
        float best_new_cost = 0.0f;

        for (size_t j = 0; j < entries.size(); j++) {
            if (i == j) continue;
            if (SteadyClock::now() > realloc_deadline) break;
            auto& busy_entry = entries[j];
            if (busy_entry.current_task < 0) continue;

            auto pool_it = env->task_pool.find(busy_entry.current_task);
            if (pool_it == env->task_pool.end()) continue;

            float new_cost = compute_task_cost(
                free_agent, free_loc, busy_entry.current_task,
                pool_it->second.locations,
                goal_density, agent_density_map, rf, cols, env, fast_r,
                wopt, obs);

            float gain = busy_entry.current_cost - new_cost;
            if (gain > best_gain) {
                best_gain = gain;
                best_j = static_cast<int>(j);
                best_new_cost = new_cost;
            }
        }

        if (best_j >= 0) {
            auto& victim = entries[best_j];
            int stolen_task = victim.current_task;
            int victim_agent = victim.agent;

            proposed_schedule[free_agent] = stolen_task;
            free_entry.current_task = stolen_task;
            free_entry.current_cost = best_new_cost;

            // Victim becomes free.
            proposed_schedule[victim_agent] = -1;
            victim.current_task = -1;
            victim.current_cost = static_cast<float>(INT_MAX);

            steals_done++;

            // Re-steal chain (depth 1): victim tries to find another task
            if (steals_done < MAX_STEALS &&
                SteadyClock::now() < realloc_deadline) {
                int v_loc = env->curr_states[victim_agent].location;
                float v_best_gain = STEAL_THRESHOLD;
                int v_best_j = -1;
                float v_best_cost = 0.0f;

                for (size_t k = 0; k < entries.size(); k++) {
                    if (static_cast<int>(k) == best_j) continue;
                    if (SteadyClock::now() > realloc_deadline) break;
                    auto& target = entries[k];
                    if (target.current_task < 0) continue;

                    auto pit = env->task_pool.find(target.current_task);
                    if (pit == env->task_pool.end()) continue;

                    float nc = compute_task_cost(
                        victim_agent, v_loc, target.current_task,
                        pit->second.locations,
                        goal_density, agent_density_map, rf, cols, env, fast_r,
                        wopt, obs);

                    float g = target.current_cost - nc;
                    if (g > v_best_gain) {
                        v_best_gain = g;
                        v_best_j = static_cast<int>(k);
                        v_best_cost = nc;
                    }
                }

                if (v_best_j >= 0) {
                    auto& chain_victim = entries[v_best_j];
                    int chain_task = chain_victim.current_task;

                    proposed_schedule[victim_agent] = chain_task;
                    victim.current_task = chain_task;
                    victim.current_cost = v_best_cost;

                    proposed_schedule[chain_victim.agent] = -1;
                    chain_victim.current_task = -1;
                    chain_victim.current_cost = static_cast<float>(INT_MAX);

                    steals_done++;
                }
            }
        }
    }
}

// ============================================================
// Initialize
// ============================================================
void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);

    region_idx.init(env->rows, env->cols);

    // Cache map geometry.
    cached_map_area = env->rows * env->cols;
    cached_map_cols = env->cols;
    cached_distance_cap = compute_distance_cap(cached_map_area, env->num_of_agents);

    std::cerr << "[TaskScheduler::initialize] map_area=" << cached_map_area
              << " distance_cap=" << cached_distance_cap
              << " landmark_oracle=" << (g_landmark_oracle.is_ready() ? "YES" : "NO")
              << std::endl;

    // Load guidance asset.
    std::string fp = GuidanceAsset::compute_fingerprint(
        env->rows, env->cols, env->map);
    std::string storage = env->file_storage_path;
    std::string map_hint = env->map_name;
    auto slash = map_hint.find_last_of("/\\");
    if (slash != std::string::npos) map_hint = map_hint.substr(slash + 1);
    auto dot = map_hint.find_last_of('.');
    if (dot != std::string::npos) map_hint = map_hint.substr(0, dot);

    guidance = GuidanceAsset();
    guidance.try_load(storage, map_hint, fp);

    if (guidance.loaded) {
        eff_congestion_radius = guidance.congestion_radius;
        eff_congestion_penalty = static_cast<float>(guidance.congestion_penalty);
        eff_bottleneck_penalty = static_cast<float>(guidance.bottleneck_penalty);
    } else {
        eff_congestion_radius = 5;
        eff_congestion_penalty = 3.0f;
        eff_bottleneck_penalty = 2.0f;
    }

    density_region_cols = (env->cols + eff_congestion_radius - 1) / eff_congestion_radius;

    // Build warehouse optimization data structures (Phase A).
    warehouse_opt.build(env->map, env->rows, env->cols, env->map_name);

    // Pre-compute bottleneck scores.
    int map_size = static_cast<int>(env->map.size());
    int rows = env->rows;
    int cols = env->cols;
    bottleneck_score.assign(map_size, 0.0f);

    float bw1 = guidance.loaded ? guidance.degree1_bottleneck_weight : 3.0f;
    float bw2 = guidance.loaded ? guidance.degree2_bottleneck_weight : 1.0f;

    int dr[] = {0, 1, 0, -1};
    int dc[] = {1, 0, -1, 0};
    for (int loc = 0; loc < map_size; loc++)
    {
        if (env->map[loc] == 1) continue;
        int degree = 0;
        int r = loc / cols, c = loc % cols;
        for (int d = 0; d < 4; d++)
        {
            int nr = r + dr[d], nc = c + dc[d];
            if (nr >= 0 && nr < rows && nc >= 0 && nc < cols &&
                env->map[nr * cols + nc] == 0)
                degree++;
        }
        if (degree <= 1)
            bottleneck_score[loc] = bw1;
        else if (degree == 2)
            bottleneck_score[loc] = bw2;
    }

    // D5: Initialize corridor load tracker
    if (!g_corridor_registry.corridors.empty()) {
        corridor_tracker.init(static_cast<int>(g_corridor_registry.corridors.size()));
        std::cerr << "[TaskScheduler] corridor_tracker=" << corridor_tracker.num_corridors
                  << " corridors" << std::endl;
    }

    // Phase A: Reduce deg-2 bottleneck in warehouse aisle cells
    // (traffic cost in Phase D will handle these more precisely)
    if (warehouse_opt.is_warehouse) {
        for (int loc = 0; loc < map_size; loc++) {
            if (warehouse_opt.cell_degree[loc] == 2 &&
                warehouse_opt.cell_to_segment[loc] >= 0) {
                bottleneck_score[loc] *= 0.3f;
            }
        }
        std::cerr << "[WarehouseOpt] bottleneck_score adjusted: deg2_aisle *= 0.3"
                  << std::endl;
    }
}

// ============================================================
// Plan
// ============================================================
void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    // Adaptive time budget: minimize scheduler time to maximize planner time.
    // Small maps (<10K): scheduler finishes in <1ms, give it minimal budget.
    // Medium maps (10K-100K): moderate budget.
    // Large maps (>100K): still keep scheduler lean.
    int sched_budget;
    if (cached_map_area <= 10000) {
        // Small maps: scheduler is instant, give almost all time to planner.
        sched_budget = std::max(5, time_limit / 8 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    } else if (cached_map_area <= 100000) {
        sched_budget = time_limit / 4 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    } else {
        sched_budget = time_limit / 3 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    }
    auto endtime = SteadyClock::now() + Ms(sched_budget);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // D5: Reset corridor load tracker for this round
    if (corridor_tracker.num_corridors > 0) {
        corridor_tracker.reset();
        // Pre-load from existing assignments (agents already heading to corridors)
        for (int i = 0; i < env->num_of_agents; i++) {
            if (free_agents.count(i)) continue;
            if (i >= static_cast<int>(env->goal_locations.size())) continue;
            if (env->goal_locations[i].empty()) continue;
            int goal = env->goal_locations[i][0].first;
            auto cors = corridors_near_cell(goal);
            for (int c : cors) corridor_tracker.commit(c);
        }
    }

    // Phase B: Rebuild observed congestion from curr_states (O(A+T), no stale state)
    if (warehouse_opt.is_warehouse && warehouse_opt.num_zones > 0) {
        obs_congestion.rebuild(env, warehouse_opt, free_agents, free_tasks);
        if (env->curr_timestep % 100 == 0) {
            obs_congestion.log(env->curr_timestep);
        }
    }

    int cols = env->cols;

    // Phase D: warehouse pointers for cost functions
    const WarehouseOpt* wopt_ptr = warehouse_opt.is_warehouse ? &warehouse_opt : nullptr;
    const ObservedCongestion* obs_ptr = warehouse_opt.is_warehouse ? &obs_congestion : nullptr;

    // Build goal density from curr_task_schedule (all errands).
    std::unordered_map<int, int> goal_density;
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int tid = env->curr_task_schedule[i];
        if (tid >= 0) {
            auto pool_it = env->task_pool.find(tid);
            if (pool_it != env->task_pool.end()) {
                for (int loc : pool_it->second.locations)
                    goal_density[density_region_key(loc, cols)]++;
            }
        }
    }

    // Build agent density map.
    auto agent_density_map = build_agent_density(env);

    // Compute region features.
    auto rf = compute_region_features(env, free_agents, free_tasks, proposed_schedule);

    if (free_agents.empty() || free_tasks.empty()) {
        if (env->curr_timestep > 0 && env->num_of_agents > 1 && !USE_ETA_KEY) {
            try_reallocation(env, proposed_schedule, goal_density,
                             agent_density_map, rf, cols, endtime,
                             wopt_ptr, obs_ptr);
        }
        return;
    }

    struct Assignment {
        int agent;
        int task;
        float cost;
    };

    size_t estimated_size = free_agents.size() * free_tasks.size();
    size_t max_cand = adaptive_max_candidates(cached_map_area);
    bool fast = use_fast_heuristic(cached_map_area, estimated_size);

    if (env->curr_timestep % 100 == 0) {
        std::cerr << "[TaskScheduler::plan] ts=" << env->curr_timestep
                  << " estimated_size=" << estimated_size
                  << " max_cand=" << max_cand
                  << " fast=" << (fast ? "YES" : "NO")
                  << " landmark=" << (g_landmark_oracle.is_ready() ? "YES" : "NO")
                  << std::endl;
    }

    if (estimated_size <= max_cand)
    {
        std::vector<Assignment> candidates;
        candidates.reserve(estimated_size);

        for (int agent_id : free_agents)
        {
            if (SteadyClock::now() > endtime) break;
            int agent_loc = env->curr_states.at(agent_id).location;

            for (int task_id : free_tasks)
            {
                float cost;
                if (USE_ETA_KEY && g_scheduler_eta_initialized) {
                    // Exp S0: ETA-based cost (estimated close time)
                    auto& task = env->task_pool[task_id];
                    if (!task.locations.empty()) {
                        int pickup = task.locations[task.idx_next_loc];
                        int map_dist;
                        if (g_landmark_oracle.is_ready()) {
                            map_dist = g_landmark_oracle.lower_bound(agent_loc, pickup);
                            if (map_dist <= 0)
                                map_dist = manhattan_distance(agent_loc, pickup, cols);
                        } else {
                            map_dist = manhattan_distance(agent_loc, pickup, cols);
                        }
                        int optimistic = map_dist * 10;
                        int az = -1, pz = -1;
                        if (wopt_ptr && !wopt_ptr->cell_zone.empty()) {
                            az = wopt_ptr->cell_zone[agent_loc];
                            pz = wopt_ptr->cell_zone[pickup];
                        }
                        cost = g_scheduler_eta.estimate(az, pz, optimistic);
                    } else {
                        cost = static_cast<float>(INT_MAX / 2);
                    }
                } else {
                    cost = compute_task_cost(
                        agent_id, agent_loc, task_id,
                        env->task_pool[task_id].locations,
                        goal_density, agent_density_map, rf, cols, env, fast,
                        wopt_ptr, obs_ptr);
                }
                candidates.push_back({agent_id, task_id, cost});
            }
        }

        std::sort(candidates.begin(), candidates.end(),
                  [](const Assignment& a, const Assignment& b) {
                      return a.cost < b.cost;
                  });

        // Regret telemetry: gap between top-1 and top-2 per agent
        if (env->curr_timestep % 200 == 0) {
            std::unordered_map<int, std::pair<float,float>> agent_top2; // best, 2nd-best
            for (const auto& c : candidates) {
                auto& t2 = agent_top2[c.agent];
                if (t2.first == 0 && t2.second == 0) {
                    t2.first = c.cost; t2.second = c.cost;
                } else if (c.cost < t2.first) {
                    t2.second = t2.first; t2.first = c.cost;
                } else if (c.cost < t2.second) {
                    t2.second = c.cost;
                }
            }
            float sum_regret = 0; int regret_count = 0;
            float max_regret = 0;
            for (auto& [aid, t2] : agent_top2) {
                float regret = t2.second - t2.first;
                sum_regret += regret;
                if (regret > max_regret) max_regret = regret;
                regret_count++;
            }
            if (regret_count > 0) {
                std::cerr << "[RegretInfo] ts=" << env->curr_timestep
                          << " agents=" << regret_count
                          << " avg_regret=" << sum_regret / regret_count
                          << " max_regret=" << max_regret
                          << std::endl;
            }
        }

        // Lambda for commit operations after each assignment
        auto commit_assignment = [&](int agent_id, int task_id) {
            proposed_schedule[agent_id] = task_id;
            update_density(env->task_pool[task_id].locations, goal_density, cols);
            if (wopt_ptr && obs_ptr) {
                auto& task_locs = env->task_pool[task_id].locations;
                int agent_loc = env->curr_states[agent_id].location;
                int pz = (!task_locs.empty() && task_locs[0] >= 0 &&
                          task_locs[0] < wopt_ptr->map_size)
                         ? wopt_ptr->cell_zone[task_locs[0]] : -1;
                int dz = (task_locs.size() > 1 && task_locs.back() >= 0 &&
                          task_locs.back() < wopt_ptr->map_size)
                         ? wopt_ptr->cell_zone[task_locs.back()] : -1;
                int az = wopt_ptr->cell_zone[agent_loc];
                const_cast<ObservedCongestion*>(obs_ptr)->commit_assignment(
                    az, pz, dz, *wopt_ptr);
            }
            if (corridor_tracker.num_corridors > 0 &&
                !env->task_pool[task_id].locations.empty()) {
                auto cors = corridors_near_cell(env->task_pool[task_id].locations[0]);
                for (int cor : cors) corridor_tracker.commit(cor);
            }
            free_agents.erase(agent_id);
            free_tasks.erase(task_id);
        };

        if (USE_REBIDDING) {
            // Rebidding conflict resolution
            // Build per-agent sorted candidate list
            std::unordered_map<int, std::vector<std::pair<float, int>>> agent_prefs;
            for (const auto& c : candidates) {
                agent_prefs[c.agent].push_back({c.cost, c.task});
            }
            for (auto& [aid, prefs] : agent_prefs) {
                std::sort(prefs.begin(), prefs.end());
            }

            std::unordered_map<int, int> agent_idx;
            for (auto& [aid, _] : agent_prefs) agent_idx[aid] = 0;

            std::unordered_set<int> assigned_agents_rb;
            std::unordered_set<int> assigned_tasks_rb;

            for (int round = 0; round < 3; round++) {
                // Each unassigned agent bids on current best
                std::unordered_map<int, std::vector<std::pair<float, int>>> task_bids;
                for (auto& [aid, prefs] : agent_prefs) {
                    if (assigned_agents_rb.count(aid)) continue;
                    int idx = agent_idx[aid];
                    while (idx < static_cast<int>(prefs.size()) &&
                           assigned_tasks_rb.count(prefs[idx].second)) idx++;
                    agent_idx[aid] = idx;
                    if (idx >= static_cast<int>(prefs.size())) continue;
                    task_bids[prefs[idx].second].push_back({prefs[idx].first, aid});
                }
                if (task_bids.empty()) break;

                bool any_conflict = false;
                for (auto& [task, bids] : task_bids) {
                    std::sort(bids.begin(), bids.end());
                    int winner = bids[0].second;
                    commit_assignment(winner, task);
                    assigned_agents_rb.insert(winner);
                    assigned_tasks_rb.insert(task);
                    for (size_t i = 1; i < bids.size(); i++) {
                        agent_idx[bids[i].second]++;
                        any_conflict = true;
                    }
                }
                if (!any_conflict) break;
            }

            // Fallback
            for (auto& [aid, prefs] : agent_prefs) {
                if (assigned_agents_rb.count(aid)) continue;
                for (int idx = agent_idx[aid]; idx < static_cast<int>(prefs.size()); idx++) {
                    if (!assigned_tasks_rb.count(prefs[idx].second)) {
                        commit_assignment(aid, prefs[idx].second);
                        assigned_agents_rb.insert(aid);
                        assigned_tasks_rb.insert(prefs[idx].second);
                        break;
                    }
                }
            }
        } else {
            // Original greedy pick
            std::unordered_set<int> assigned_agents;
            std::unordered_set<int> assigned_tasks;
            for (const auto& c : candidates) {
                if (assigned_agents.count(c.agent) || assigned_tasks.count(c.task))
                    continue;
                commit_assignment(c.agent, c.task);
                assigned_agents.insert(c.agent);
                assigned_tasks.insert(c.task);
                if (free_agents.empty()) break;
            }
        }
    }
    else
    {
        constexpr int TOP_K = 8;
        std::vector<Assignment> candidates;
        candidates.reserve(free_agents.size() * TOP_K);

        for (int agent_id : free_agents)
        {
            if (SteadyClock::now() > endtime) break;
            int agent_loc = env->curr_states.at(agent_id).location;

            std::vector<Assignment> agent_top;
            agent_top.reserve(free_tasks.size());
            int count = 0;

            for (int task_id : free_tasks)
            {
                if (count % 20 == 0 && SteadyClock::now() > endtime) break;
                float cost;
                if (USE_ETA_KEY && g_scheduler_eta_initialized) {
                    auto& task = env->task_pool[task_id];
                    if (!task.locations.empty()) {
                        int pickup = task.locations[task.idx_next_loc];
                        int map_dist;
                        if (g_landmark_oracle.is_ready()) {
                            map_dist = g_landmark_oracle.lower_bound(agent_loc, pickup);
                            if (map_dist <= 0)
                                map_dist = manhattan_distance(agent_loc, pickup, cols);
                        } else {
                            map_dist = manhattan_distance(agent_loc, pickup, cols);
                        }
                        int optimistic = map_dist * 10;
                        int az = -1, pz = -1;
                        if (wopt_ptr && !wopt_ptr->cell_zone.empty()) {
                            az = wopt_ptr->cell_zone[agent_loc];
                            pz = wopt_ptr->cell_zone[pickup];
                        }
                        cost = g_scheduler_eta.estimate(az, pz, optimistic);
                    } else {
                        cost = static_cast<float>(INT_MAX / 2);
                    }
                } else {
                    cost = compute_task_cost(
                        agent_id, agent_loc, task_id,
                        env->task_pool[task_id].locations,
                        goal_density, agent_density_map, rf, cols, env, fast,
                        wopt_ptr, obs_ptr);
                }
                agent_top.push_back({agent_id, task_id, cost});
                count++;
            }

            if (static_cast<int>(agent_top.size()) > TOP_K)
            {
                std::partial_sort(agent_top.begin(),
                                  agent_top.begin() + TOP_K,
                                  agent_top.end(),
                                  [](const Assignment& a, const Assignment& b) {
                                      return a.cost < b.cost;
                                  });
                agent_top.resize(TOP_K);
            }

            candidates.insert(candidates.end(),
                              agent_top.begin(), agent_top.end());
        }

        std::sort(candidates.begin(), candidates.end(),
                  [](const Assignment& a, const Assignment& b) {
                      return a.cost < b.cost;
                  });

        std::unordered_set<int> assigned_agents;
        std::unordered_set<int> assigned_tasks;

        for (const auto& c : candidates)
        {
            if (assigned_agents.count(c.agent) || assigned_tasks.count(c.task))
                continue;
            proposed_schedule[c.agent] = c.task;
            assigned_agents.insert(c.agent);
            assigned_tasks.insert(c.task);
            update_density(env->task_pool[c.task].locations, goal_density, cols);

            // v4: commit segment-level pressure
            if (wopt_ptr && obs_ptr) {
                auto& task_locs = env->task_pool[c.task].locations;
                int agent_loc = env->curr_states[c.agent].location;
                int pz = (!task_locs.empty() && task_locs[0] >= 0 &&
                          task_locs[0] < wopt_ptr->map_size)
                         ? wopt_ptr->cell_zone[task_locs[0]] : -1;
                int dz = (task_locs.size() > 1 && task_locs.back() >= 0 &&
                          task_locs.back() < wopt_ptr->map_size)
                         ? wopt_ptr->cell_zone[task_locs.back()] : -1;
                int az = wopt_ptr->cell_zone[agent_loc];
                const_cast<ObservedCongestion*>(obs_ptr)->commit_assignment(
                    az, pz, dz, *wopt_ptr);
            }

            // D5: commit corridor load
            if (corridor_tracker.num_corridors > 0 && !env->task_pool[c.task].locations.empty()) {
                auto cors = corridors_near_cell(env->task_pool[c.task].locations[0]);
                for (int cor : cors) corridor_tracker.commit(cor);
            }

            free_agents.erase(c.agent);
            free_tasks.erase(c.task);
            if (free_agents.empty()) break;
        }

        // Fallback greedy for unmatched agents.
        auto it = free_agents.begin();
        while (it != free_agents.end())
        {
            if (SteadyClock::now() > endtime) break;
            int agent_id = *it;
            int agent_loc = env->curr_states.at(agent_id).location;
            int best_task = -1;
            float best_cost = static_cast<float>(INT_MAX);

            for (int task_id : free_tasks)
            {
                float cost = compute_task_cost(
                    agent_id, agent_loc, task_id,
                    env->task_pool[task_id].locations,
                    goal_density, agent_density_map, rf, cols, env, fast,
                    wopt_ptr, obs_ptr);
                if (cost < best_cost) { best_cost = cost; best_task = task_id; }
            }

            if (best_task != -1)
            {
                proposed_schedule[agent_id] = best_task;
                it = free_agents.erase(it);
                free_tasks.erase(best_task);
                update_density(env->task_pool[best_task].locations, goal_density, cols);

                // v4: commit segment-level pressure for subsequent candidates
                if (wopt_ptr && obs_ptr) {
                    auto& task_locs = env->task_pool[best_task].locations;
                    int pz = (!task_locs.empty() && task_locs[0] >= 0 &&
                              task_locs[0] < wopt_ptr->map_size)
                             ? wopt_ptr->cell_zone[task_locs[0]] : -1;
                    int dz = (task_locs.size() > 1 && task_locs.back() >= 0 &&
                              task_locs.back() < wopt_ptr->map_size)
                             ? wopt_ptr->cell_zone[task_locs.back()] : -1;
                    int az = wopt_ptr->cell_zone[agent_loc];
                    const_cast<ObservedCongestion*>(obs_ptr)->commit_assignment(
                        az, pz, dz, *wopt_ptr);
                }
            }
            else
            {
                proposed_schedule[agent_id] = -1;
                ++it;
            }
        }
    }

    // Phase 5: Unopened-task reallocation (swap + steal).
    if (env->curr_timestep > 0 && env->num_of_agents > 1 && !USE_ETA_KEY) {
        try_reallocation(env, proposed_schedule, goal_density,
                         agent_density_map, rf, cols, endtime);
    }

    // Telemetry: scheduler oracle quality
    if (env->curr_timestep % 200 == 0 && wopt_ptr && obs_ptr) {
        // How much committed load accumulated this cycle?
        int max_committed = 0;
        int total_committed = 0;
        int overloaded_segs = 0;
        for (int s = 0; s < obs_ptr->num_segments; s++) {
            int c = obs_ptr->segment_committed[s];
            total_committed += c;
            if (c > max_committed) max_committed = c;
            float load = static_cast<float>(obs_ptr->segment_load[s]) + c * 0.5f;
            float cap = SEG_CAP_BASE * std::max(1.0f,
                static_cast<float>(wopt_ptr->narrow_segments[s].cells.size()));
            if (load > cap) overloaded_segs++;
        }

        // Assignment quality: how many agents got assigned vs free
        int assigned_count = 0;
        for (size_t i = 0; i < proposed_schedule.size(); i++)
            if (proposed_schedule[i] != -1) assigned_count++;

        // Regret proxy: how different is top candidate vs 2nd candidate per agent?
        // (Not computing here — too expensive. Just log what we have.)

        std::cerr << "[SchedulerOracle] ts=" << env->curr_timestep
                  << " assigned=" << assigned_count
                  << " max_seg_committed=" << max_committed
                  << " total_seg_committed=" << total_committed
                  << " overloaded_segs=" << overloaded_segs
                  << "/" << obs_ptr->num_segments
                  << std::endl;
    }
}
