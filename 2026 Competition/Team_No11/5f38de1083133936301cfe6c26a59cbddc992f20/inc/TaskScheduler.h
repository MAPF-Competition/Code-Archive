#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include "SchedulerGrid.h"
#include "SchedulerTaskSpatialIndex.h"
#include <chrono>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>


class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

    private:
        // A/B switch, read once from the LORR_SCHEDULER env var in initialize().
        // GREEDY delegates to DefaultPlanner::schedule_plan so the baseline can be
        // measured with the exact same binary; HUNGARIAN is our sparse matching;
        // HEAP is the winner-style per-agent pool + global lazy heap matcher.
        // Defaults to HUNGARIAN, so an unset env var (i.e. the grading run) always
        // gets our scheduler.
        enum class Mode { HUNGARIAN, HEAP, GREEDY };
        Mode mode = Mode::HUNGARIAN;

        // Weight on the agent -> first-errand leg in the assignment objective.
        // One preserves the current makespan cost; public 2024 winner code used
        // a larger pickup weight to favor throughput. Env-gated for a clean
        // sweep before any default changes (LORR_PICKUP_WEIGHT, 1..20).
        int pickup_weight = 1;
        // Base weight on the pickup -> remaining-errands tail. Optional
        // dynamic completion pressure raises it only for a task whose own
        // delivery route crosses currently saturated coarse corridors.
        double delivery_weight = 1.0;
        bool dynamic_completion_enabled = false;
        double dynamic_delivery_gain = 0.5;
        bool task_aging_enabled = false;
        double task_aging_weight = 0.05;
        int task_aging_cap = 100;
        // Cost for turning at the first errand before continuing toward the
        // second: straight=0, left/right=1, U-turn=2. Scheduler-owned and
        // disabled by default for clean A/B testing.
        int continuation_weight = 0;

        // Verstand-style task-region density penalty. SHADOW collects the
        // same online observations as ON without changing any edge cost;
        // default OFF preserves the established scheduler until A/B validates
        // the signal. ON adds gamma * density(pickup_tile) * pickup_distance.
        enum class CongestionMode { OFF, SHADOW, ON };
        CongestionMode congestion_mode = CongestionMode::OFF;

        // Coarse map-topology layer.  The free-cell grid is contracted into
        // small tiles; boundary width is the edge capacity and sampled
        // shortest-path demand identifies low-capacity cuts.  Unlike the
        // pickup-density congestion feature, this prices the complete
        // agent->pickup->errand route before traffic reaches a bottleneck.
        // OFF preserves the established objective, SHADOW builds/reports the
        // model without charging it, AUTO charges only maps whose normalized
        // bottleneck score passes the detector, and ON forces the charge.
        enum class TopologyMode { OFF, SHADOW, AUTO, ON };
        TopologyMode topology_mode = TopologyMode::OFF;

        struct TopologyArc
        {
            int to = -1;
            int edge = -1;
        };

        int topology_tile_size = 8;
        int topology_tile_rows = 0;
        int topology_tile_cols = 0;
        int topology_tile_count = 0;
        int topology_max_tiles = 2048;
        int topology_samples = 64;
        double topology_weight = 1.0;
        bool topology_ready = false;
        bool topology_detected = false;
        double topology_max_score = 0.0;
        double topology_p95_score = 0.0;
        double topology_init_ms = 0.0;
        std::vector<char> topology_tile_open;
        std::vector<std::vector<TopologyArc>> topology_graph;
        std::vector<int> topology_edge_u;
        std::vector<int> topology_edge_v;
        std::vector<int> topology_edge_capacity;
        std::vector<double> topology_edge_price;
        std::vector<int> topology_edge_load;
        // Directional load uses the canonical edge_u -> edge_v orientation.
        // Existing assignments are weighted by how long they have remained
        // active, mirroring the planner's accumulated-priority effect without
        // reading or modifying protected planner state.
        std::vector<double> topology_edge_forward_load;
        std::vector<double> topology_edge_reverse_load;
        std::vector<double> topology_edge_forward_delivery_load;
        std::vector<double> topology_edge_reverse_delivery_load;
        // Soft traffic-light phase in canonical edge orientation: +1 is
        // edge_u->edge_v green, -1 the reverse, 0 uncommitted.
        std::vector<signed char> topology_edge_phase;
        std::vector<int> topology_edge_phase_since;
        std::vector<int> active_task_id;
        std::vector<int> active_task_start;
        // parent[source * tile_count + destination] walks destination one
        // edge back toward source along a deterministic coarse shortest path.
        std::vector<int> topology_parent;

        struct AssignmentObservation
        {
            int task_id = -1;
            int start_timestep = -1;
            double base_distance = 0.0;
            double feature = 0.0;
            bool pending = false; // proposed but not yet confirmed in curr_task_schedule
        };

        // When true (LORR_SCHED_TRACE=1), emit one key=value line per plan() call
        // to stderr. The output JSON carries no usable per-call timing: its
        // plannerTimes field comes from CompetitionSystem::planner_times, which is
        // declared and serialized but never written to. stderr is the only channel
        // we own, and utils/benchmark_maps.py parses these lines.
        bool trace = false;

        // Counts reported on one trace line; -1 means "not observable in this mode"
        // (GREEDY keeps its free sets inside DefaultPlanner, out of our reach).
        // rows_built < rows_total means candidate generation hit its deadline and
        // some agents never entered the exact matching; edges is the total number
        // of candidate edges built; fb_matched is how many of `matched` came from
        // the greedy fallback sweep instead of the exact matching.
        //
        // fb_matched alone cannot say *why* a row missed the exact matching, and
        // the three causes call for opposite fixes: rows_empty/rows_left mean the
        // solver ran out of time (make it faster, shrink k), while sat means it
        // finished and genuinely could not do better on the candidate graph it was
        // given (widen or rebalance the candidates -- more k, or two-sided k-NN).
        // Unmatched rows decompose as rows_empty + sat + rows_left, where
        // rows_empty folds in the (rows_total - rows_built) rows the build never
        // reached, since those keep an empty candidate list.
        struct PlanStats
        {
            int free_agents = -1;
            int free_tasks  = -1;
            int rows_built  = -1;
            int rows_total  = -1;
            int edges       = -1;
            int matched     = -1;
            int fb_matched  = -1;
            int rows_empty  = -1;
            int sat         = -1;
            int rows_left   = -1;
            int cold        = -1; // h_est answered from the ALT bound (pair not warm yet)
            int warmed      = -1; // get_h tables grown by this call's warm-up loop
            int pre         = -1; // rows matched by the row-reduction pre-pass, no Dijkstra
            int heap_pops = 0;
            int heap_stale = 0;
            int heap_refills = 0;
            int heap_peak = 0;
            int spatial_tasks = 0;
            int spatial_buckets = 0;
            int spatial_bucket_scans = 0;
            int spatial_task_scans = 0;
            long long candidate_bytes = 0;
            long long spatial_bytes = 0;
            int repair_attempts = 0;
            int repair_swaps = 0;
            int repair_reassignments = 0;
            int admission_rejected = 0;
            long long repair_base_delta = 0;
            double repair_energy_delta = 0.0;
            double repair_direction_delta = 0.0;
            double repair_ms = 0.0;
            double build_ms = -1; // candidate build phase wall time (parallel or not)
            double solve_ms = -1; // matching phase wall time (pre-pass + Dijkstras)
        };

        // Persist across planning cycles, same convention as the default scheduler.
        // Only used in HUNGARIAN mode; in GREEDY mode the equivalent state lives in
        // DefaultPlanner's own globals and these stay empty.
        std::unordered_set<int> free_agents;
        std::unordered_set<int> free_tasks;

        // Persistent pickup index used by HEAP. Tasks are inserted when
        // revealed and swap-removed when assigned, so scans depend on the
        // currently available pool rather than the full task history.
        SchedulerTaskSpatialIndex task_spatial_index;
        int heap_pool_size = 96;
        int heap_bucket_size = 12;
        int heap_refill_limit = 4;
        int heap_warm_ms = 5;

        // Agent-independent chain cost (first errand -> ... -> last) per task.
        // It primes/reuses matching edge costs and rejects impossible chains;
        // geometric kept-K ranking deliberately excludes it. get_h is
        // deterministic and a task's errand list never changes.
        std::unordered_map<int, long long> task_tail_cache;

        // ALT landmark distances, built once in initialize().  Small maps use
        // them to avoid growing get_h's lazy BFS tables on the hot path.  A
        // resource-gated large-map mode (LORR_ALT_LARGE=1) also uses ALT as the
        // final wall-aware estimate because stock get_h is only Manhattan
        // there; this is aimed at sparse-but-large maps such as orz/game.
        // alt_dist[l][cell] is the BFS distance from landmark l, -1 if
        // unreachable. Used to answer cold get_h pairs with a lower bound
        // instead of growing a BFS table in the middle of the build.
        std::vector<std::vector<int>> alt_dist;
        std::vector<int> alt_component;
        int alt_component_count = 0;
        bool alt_ready = false;
        bool alt_large_enabled = false;
        int alt_max_mb = 128;
        int alt_max_free_cells = 250000;
        int alt_cells = 0;
        int alt_free_cells = 0;
        int alt_fail_code = 0; // 0 ready, 1 disabled, 2 free cap, 3 memory cap, 4 no table/deadline, 5 alloc
        double alt_init_ms = 0.0;

        // Static 12x12 tile capacity plus one immutable occupancy snapshot per
        // plan call.  Worker rows only read congestion_density_now. Gamma is
        // either forced by LORR_CONGESTION_GAMMA or learned with an online
        // centered regression of actual_duration-base on the density feature.
        int congestion_tile_size = 12;
        int congestion_tile_cols = 0;
        std::vector<int> congestion_free_cells;
        std::vector<double> congestion_density_now;
        std::vector<int> congestion_counts; // per-call occupancy scratch, reused
        std::vector<AssignmentObservation> assignment_observations;
        double congestion_fixed_gamma = -1.0;
        double congestion_gamma = 0.0;
        double congestion_mean_x = 0.0;
        double congestion_mean_y = 0.0;
        double congestion_sxx = 0.0;
        double congestion_sxy = 0.0;
        double congestion_density_max_now = 0.0;
        int congestion_samples = 0;
        int congestion_min_samples = 32;

        // Parallel candidate build (LORR_PARALLEL=1; default off, so the
        // submitted single-thread pipeline is untouched unless asked). This
        // parallelizes only the per-agent candidate-generation loop in
        // plan_hungarian -- worker threads independently fill adj[i] for
        // disjoint row indices i, then the SAME single solve_sparse call runs
        // over the complete graph. Unlike
        // an earlier region-clustered pre-matching design (measured and
        // reverted: it traded real quality for a speed margin the sequential
        // pipeline didn't need -- see notes/devlog.md), this preserves the
        // global objective/solver and only changes how fast adj[] is filled.
        // Deadline cuts and cold-pair warm-up order can still cause small A/B
        // differences, so it is a measured optimization, not bit-equivalence.
        // worker_count
        // adapts to the machine at initialize() time (hardware_concurrency:
        // 8 on the capped local WSL VM, 32 vCPUs on the grading box);
        // LORR_THREADS overrides it for sweeps.
        bool parallel_enabled = false;
        int worker_count = 1;
        bool map_is_large = false; // cached DefaultPlanner::is_large_map(env)

        // Per-worker sink for what h_est / tail_of_task would otherwise write
        // to shared members (warm_want / cold_hits / task_tail_cache):
        // workers only read shared state and record into their own scratch,
        // and the main thread merges after join. tail_cache is a purely
        // local memoization during the parallel build -- a mutex around the
        // shared task_tail_cache was tried first and measured to serialize
        // the build almost back to sequential speed (iron: 139ms -> 131ms
        // across 8 threads, since the rerank loop calls tail_of_task up to
        // gather_pool times per row and even an uncontended lock/unlock adds
        // up at that call volume). A few tasks may get their tail computed
        // more than once across different workers' local caches; that is
        // cheap (an ALT bound or Manhattan chain, never a cold BFS -- see
        // task_tail) and far less costly than a shared lock on the hot path.
        struct ParScratch
        {
            std::vector<std::pair<int, int>> cold_pairs; // (target, source)
            int cold_hits = 0;
            std::unordered_map<int, long long> tail_cache;
        };

        // Cold pairs seen by h_est this run (target -> one requesting source),
        // drained by the post-solve warm-up loop: each drained entry pays its
        // get_h expansion inside leftover budget so the pair is warm next call.
        // Capped (WARM_WANT_CAP in the .cpp): a backlog deeper than a few
        // calls' drain rate is stale before it drains, and the queue must not
        // become one more unbounded map.
        std::unordered_map<int, int> warm_want;

        // Round-robin start for the next plan() call: the id of the first
        // agent a deadline left unserved (or fallback-served while the exact
        // matcher was cut). agent_ids gets sorted, then rotated to start at
        // lower_bound(rr_cursor), so every deadline truncation sweeps a
        // different stretch of agents instead of always the same tail.
        int rr_cursor = 0;

        // Optional post-matching 2-opt.  It never touches an opened task: only
        // assignments created for the currently-free batch are swapped before
        // proposed_schedule leaves TaskScheduler::plan.  The baseline distance
        // objective remains primary (bounded deterioration); topology overload
        // is only the secondary acceptance criterion.
        bool local_repair_enabled = false;
        int local_repair_ms = 10;
        int local_repair_attempt_cap = 5000;
        int local_repair_min_batch = 16;
        double local_repair_max_base_pct = 0.0;
        bool directional_repair_enabled = false;
        double directional_repair_weight = 0.1;
        int directional_age_scale = 100;
        double directional_age_cap = 8.0;
        bool portal_delivery_enabled = false;
        double portal_delivery_gain = 1.0;
        bool directional_entropy_enabled = false;
        double directional_entropy_weight = 4.0;
        bool traffic_phase_enabled = false;
        double traffic_phase_weight = 1.0;
        int traffic_phase_min_ticks = 40;
        int traffic_phase_max_ticks = 160;
        double traffic_phase_switch_ratio = 1.25;
        bool unmatched_repair_enabled = false;
        int unmatched_repair_cap = 2048;
        bool admission_control_enabled = false;
        long long admission_red_threshold = 2;
        int admission_max_idle_ticks = 40;
        std::vector<int> free_agent_wait_since;

        // Per-call counters mirrored into PlanStats (h_est has no stats handle).
        int cold_hits = 0;
        int warmed_now = 0;

        void build_alt_tables(int preprocess_time_limit);
        int alt_h(int from, int to) const;
        void initialize_congestion();
        void update_congestion_model();
        double congestion_feature(int pickup_loc, int pickup_distance) const;
        long long dynamic_penalty(int pickup, int pickup_distance) const;
        int pickup_continuation_feature(int from, const std::vector<int> & locations) const;
        double active_congestion_gamma() const;
        void initialize_topology(int preprocess_time_limit);
        void update_topology_load();
        bool topology_cost_enabled() const;
        int topology_tile_of(int location) const;
        int topology_edge_between(int a, int b) const;
        double topology_route_feature(int from, int to) const;
        long long topology_penalty(int from, const std::vector<int> & locations) const;
        long long directional_penalty(int from, const std::vector<int> & locations) const;
        long long traffic_phase_penalty(int from, const std::vector<int> & locations) const;
        double topology_delivery_pressure(const std::vector<int> & locations) const;
        double effective_delivery_weight(const std::vector<int> & locations) const;
        long long task_aging_bonus(const Task & task) const;
        bool admission_blocked(int agent_id, const Task & task) const;
        void topology_route_edges(int from, const std::vector<int> & locations,
                                  std::vector<int> & edges) const;
        void topology_route_steps(int from, const std::vector<int> & locations,
                                  std::vector<int> & signed_edges) const;
        void run_local_repair(const std::vector<int> & agent_ids,
                              std::vector<std::uint8_t> & matched,
                              std::vector<int> & proposed_schedule,
                              const std::chrono::steady_clock::time_point & deadline,
                              PlanStats & stats);
        int warm_h_lookup(int from, int to) const;
        int observation_h(int from, int to) const;
        void warm_heuristic_pair(int from, int to, long long & pair_count);
        void disable_optional_layers(const char * why);
        void record_assignment_observation(int agent_id, int task_id, long long objective_cost);
        int h_est(int from, int to, ParScratch * scratch = nullptr);
        long long task_cost(int agent_id, int task_id, ParScratch * scratch = nullptr);
        long long task_tail(int task_id, ParScratch * scratch = nullptr);
        void initialize_task_spatial_index();
        void spatial_insert_task(int task_id);
        void plan_heap(int limit, std::vector<int> & proposed_schedule, PlanStats & stats);
        void plan_hungarian(int limit, std::vector<int> & proposed_schedule, PlanStats & stats);
};
