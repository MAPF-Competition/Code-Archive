#pragma once

#include "ActionModel.h"
#include "Plan.h"
#include "SharedEnv.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace sota {

constexpr int kUnreachableDistance = 1000000000;

enum class SotaComponent { Scheduler, Planner, Executor, ProcessNewPlan, Preprocess };
enum class DistanceMode { Uninitialized, SmallExact, LandmarkAStar, HugeLocal };
enum class MapMorphology { Unknown, Warehouse, Maze, Room, City, GameTerrain, Random, Mixed };

const char* component_name(SotaComponent component);
const char* distance_mode_name(DistanceMode mode);
const char* morphology_name(MapMorphology morphology);

struct GraphSummary {
    int rows = 0, cols = 0, cells = 0;
    int passable_cells = 0, obstacle_cells = 0;
    int connected_components = 0, largest_component_size = 0;
    int articulation_points = 0, bridges = 0, bridge_connected_components = 0;
    int corridors = 0, doors = 0, regions = 0;
    int warehouse_lane_cells = 0, warehouse_intersections = 0;
    double obstacle_ratio = 0.0, dead_end_ratio = 0.0, degree_two_ratio = 0.0, junction_ratio = 0.0;
    DistanceMode distance_mode = DistanceMode::Uninitialized;
    MapMorphology morphology = MapMorphology::Unknown;
};

struct CorridorFeature { int id = -1; std::vector<int> cells; int endpoint_a = -1, endpoint_b = -1; int length = 0, capacity = 1; float risk = 0.0f; };
struct DoorFeature { int location = -1, component_id = -1, region_a = -1, region_b = -1; float score = 0.0f; };
struct RegionFeature { int id = -1, row_min = 0, row_max = 0, col_min = 0, col_max = 0, free_cells = 0, hub_location = -1; float hub_score = 0.0f; int dynamic_occupancy = 0, dynamic_delayed = 0; };
struct BottleneckFeature { float centrality = 0.0f, delay_sensitivity = 0.0f; int corridor_id = -1, capacity = 1; bool articulation = false, bridge_endpoint = false; };
struct GuidanceCell { int preferred_direction = -1, region_id = -1; float metering_score = 0.0f; bool is_door = false, is_warehouse_lane = false, is_intersection = false; };

struct AdvisoryRanking { int agent_id = -1, location = -1, timestep = -1; double confidence = 0.0; std::string source; std::vector<Action> action_ranking; };

class SotaAdvisoryBus {
public:
    bool submit_action_ranking(const AdvisoryRanking& ranking);
    std::vector<AdvisoryRanking> snapshot_rankings() const;
    void clear_expired(int min_timestep);
    bool can_issue_direct_control() const { return false; }
private:
    mutable std::mutex mutex_;
    std::vector<Action> sanitize_ranking(const std::vector<Action>& ranking) const;
    std::vector<AdvisoryRanking> rankings_;
};

struct TimingSummary { long long count = 0, total_us = 0, max_us = 0; std::deque<long long> samples_us; };

class SotaTelemetry {
public:
    void record_timing(SotaComponent component, long long elapsed_us);
    void update_from_environment(const SharedEnvironment* env);
    void record_schedule_validation(const SharedEnvironment* env, const std::vector<int>& proposed_schedule);
    void record_stop_commands(const SharedEnvironment* env, const std::vector<ExecutionCommand>& commands);
    void record_empty_staged_actions(const SharedEnvironment* env);
    void record_stale_plan_events(long long events);
    void record_executor_cycle();
    void record_timeout();
    void record_bottleneck_queue(int corridor_id, int queue_length);
    void record_token_wait(int corridor_id, long long wait_ticks);
    void record_planner_summary(int planned_horizon, bool lns_used, int lns_agents, bool learned_used, bool hit_time_guard);
    void set_region_imbalance(double imbalance);
    std::string to_json_string() const;
    void flush_if_enabled() const;
private:
    mutable std::mutex mutex_;
    std::map<SotaComponent, TimingSummary> timings_;
    long long tasks_completed_ = 0, invalid_schedule_count_ = 0, timeout_count_ = 0;
    std::unordered_set<int> seen_completed_tasks_;
    long long go_count_ = 0, stop_count_ = 0, delayed_stop_count_ = 0, mid_action_stop_count_ = 0, empty_staged_actions_ = 0;
    long long executor_cycle_count_ = 0, stale_plan_events_ = 0;
    long long task_age_samples_ = 0, task_age_total_ = 0, max_task_age_ = 0;
    long long planner_horizon_samples_ = 0, planner_horizon_total_ = 0, planner_horizon_max_ = 0;
    long long planner_lns_runs_ = 0, planner_lns_agents_ = 0, planner_learned_ranking_uses_ = 0, planner_time_guard_hits_ = 0;
    double region_imbalance_ = 0.0;
    std::unordered_map<int, int> max_bottleneck_queue_;
    std::unordered_map<int, long long> token_wait_ticks_;
    static double percentile(std::deque<long long> samples, double q);
};

class SotaContext;
class ScopedTimer {
public:
    ScopedTimer(SotaContext* context, SotaComponent component);
    ~ScopedTimer();
    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;
private:
    SotaContext* context_ = nullptr;
    SotaComponent component_ = SotaComponent::Preprocess;
    std::chrono::steady_clock::time_point start_;
};

class SotaContext : public std::enable_shared_from_this<SotaContext> {
public:
    static std::shared_ptr<SotaContext> for_environment(const SharedEnvironment* env);
    bool initialize(const SharedEnvironment* env, int preprocess_time_limit_ms) noexcept;
    bool ready() const;
    bool same_map(const SharedEnvironment* env) const;
    void update_dynamic_state(const SharedEnvironment* env) noexcept;

    bool passable(int location) const;
    int degree(int location) const;
    std::vector<int> neighbors(int location) const;
    int component_id(int location) const;
    int region_id(int location) const;
    int corridor_id(int location) const;
    int distance(int source, int target) const noexcept;

    const GraphSummary& graph_summary() const { return summary_; }
    const std::vector<CorridorFeature>& corridors() const { return corridors_; }
    const std::vector<DoorFeature>& doors() const { return doors_; }
    const std::vector<RegionFeature>& regions() const { return regions_; }
    const BottleneckFeature& bottleneck(int location) const;
    const GuidanceCell& guidance(int location) const;
    SotaTelemetry& telemetry() { return telemetry_; }
    const SotaTelemetry& telemetry() const { return telemetry_; }
    SotaAdvisoryBus& advisory_bus() { return advisory_bus_; }
    const SotaAdvisoryBus& advisory_bus() const { return advisory_bus_; }
    bool learned_control_is_advisory_only() const { return !advisory_bus_.can_issue_direct_control(); }
private:
    explicit SotaContext(std::string key);
    static std::string make_key(const SharedEnvironment* env);
    static std::uint64_t map_hash(const SharedEnvironment* env);
    void build_from_environment(const SharedEnvironment* env);
    void build_passability_and_degrees();
    void build_components();
    void build_lowlink();
    void build_bridge_components();
    void extract_corridors_and_doors();
    void classify_morphology();
    void build_regions_and_hubs();
    void build_bottlenecks_and_guidance();
    void build_distance_oracle();
    std::vector<int> bfs_distances(int source, int expansion_limit = -1) const;
    int astar_distance(int source, int target, int expansion_limit) const;
    int approximate_huge_distance(int source, int target) const;
    int heuristic(int location, int target) const;
    int manhattan(int a, int b) const;
    int select_preferred_direction(int location) const;
    bool in_bounds(int location) const;
    std::array<int,4> raw_neighbors(int location) const;
    std::uint64_t bridge_key(int a, int b) const;
    bool is_bridge_edge(int a, int b) const;

    std::string key_, map_name_;
    mutable std::mutex mutex_;
    bool initialized_ = false, initializing_ = false;
    std::vector<int> map_;
    GraphSummary summary_;
    std::vector<unsigned char> passable_, degree_, articulation_, bridge_endpoint_;
    std::vector<int> passable_locations_, passable_index_, component_id_, component_sizes_, tin_, low_;
    std::vector<std::pair<int,int>> bridges_;
    std::unordered_map<std::uint64_t, unsigned char> bridge_lookup_;
    std::vector<int> bridge_component_id_, bridge_component_sizes_, corridor_id_, region_id_;
    std::vector<CorridorFeature> corridors_;
    std::vector<DoorFeature> doors_;
    std::vector<RegionFeature> regions_;
    std::vector<BottleneckFeature> bottlenecks_;
    std::vector<GuidanceCell> guidance_;
    mutable std::mutex distance_mutex_;
    std::vector<std::vector<int>> all_pairs_distances_, landmark_distances_;
    std::vector<int> landmark_locations_;
    mutable std::unordered_map<int, std::vector<int>> source_distance_cache_;
    mutable std::deque<int> source_cache_lru_;
    std::size_t source_cache_limit_ = 32;
    SotaTelemetry telemetry_;
    SotaAdvisoryBus advisory_bus_;
};

} // namespace sota
