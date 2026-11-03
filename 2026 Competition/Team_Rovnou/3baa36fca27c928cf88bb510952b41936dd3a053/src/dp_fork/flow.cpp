

#include "flow.h"


#include "fw_realloc.h"
#include "planner_cap.h"
#include "restart_racing.h"
#include "static_guidance.h"
#include "trajlns_metrics.h"
#include "SolverStats.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <thread>
#include <unordered_set>

namespace DPFork{

constexpr int kMaxFwParallelWorkers = 32;
// Small batch keeps the ordered speculative FW score-neutral on congested maps:
// a batch of B lets up to B-1 earlier commits invalidate a speculation, so large
// B drives serial reruns to ~85% at orz congestion and lost -1.3% (6-seed A/B,
// significant). B=8 tracks serial within noise (mean +0.41%, 95% CI [-1.76,+5.09],
// NOT significant) while still engaging ~1.8x cores. See project memory
// project_orz_fw_parallel_conflict_limit.
constexpr int kDefaultFwParallelBatch = 8;

//I4: Frank-Wolfe convergence cap (see frank_wolfe below).
//LORR_FW_PASSES overrides the cap (mechanism probe: dec_fwoff -5.1%
//with freed time UNCONSUMED vs ann_random -4.0% with restarts consuming
//it => the loss is the FLOW FIELD itself, not time allocation; if one
//pass retains the field's value, passes=1 frees the rest of the budget
//for the improvement loop at no cost).
//
//2026-06-23: default lowered 4 -> 1. The "passes=1 is free" hypothesis above
//was CONFIRMED by a profiled remote A/B (iron-mini/random/warehouse, 3000t):
//passes=1 holds the score on every FW-relevant map (random 2313 vs 2303 @4,
//warehouse 5238 vs 5229 @4 — far above the fw-OFF 4771, iron 671 vs 661)
//while slashing FW wall time (iron guide_path 877 -> 68 ms/cycle = 13x; random
//12.8 -> 3.9 ms/tick = 3.3x). FW is the dominant budget hog; one pass lays down
//the flow field, the extra passes only refine it at near-zero score gain. The
//-5.1%/-8.8% losses are from full REMOVAL (passes=0), which still never
//happens (fw stays on); LORR_FW_PASSES restores any higher cap for probes.
inline int max_fw_passes() {
    static const int v = [] {
        const char* p = std::getenv("LORR_FW_PASSES");
        const int n = p != nullptr ? std::atoi(p) : 1;
        return n >= 1 ? n : 1;
    }();
    return v;
}

// -1 = uncapped (FW runs to the full planner deadline) = the GOOD 9d93324
// behavior. The ms-cap (introduced by 6958d1f/b6c48cc) truncates the
// Frank-Wolfe flow field and caused the 2026-06-26 production -32% regression
// (fulfill -50%, bos -20%, orz -16%). Per-map MapConfig.fw_ms_cap overrides
// this at planner/scheduler init; every map currently pins -1.
constexpr int kDefaultFwMsCap = -1;

int& fw_ms_map_default() {
    static int d = kDefaultFwMsCap;
    return d;
}

int fw_ms_cap() {
    const char* p = std::getenv("LORR_FW_MS");
    if (p == nullptr || *p == '\0') return fw_ms_map_default();
    const int n = std::atoi(p);
    return n >= 0 ? n : fw_ms_map_default();
}

int& fw_replan_cap_map_default() {
    static int d = 0;  // 0 = unbounded full FW pass.
    return d;
}

int fw_replan_cap() {
    const char* p = std::getenv("LORR_FW_REPLAN_CAP");
    if (p == nullptr || *p == '\0') return fw_replan_cap_map_default();
    const int n = std::atoi(p);
    return n >= 0 ? n : fw_replan_cap_map_default();
}

inline TimePoint fw_deadline(TimePoint timelimit) {
    const int ms_cap = fw_ms_cap();
    if (ms_cap < 0) return timelimit;
    return std::min(timelimit,
                    std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(ms_cap));
}

// LORR_FW=off discards the Frank-Wolfe iteration entirely (measured:
// improvement ~zero at dominant budget share; six-team meta: every team
// that tried soft flow guidance abandoned it). Guide-path builds on
// goal change are KEPT (E0: removing them = -44%). Freed budget feeds
// the restart-racing/annealing layer.
bool& fw_map_default() {
    static bool d = true;  // FW stays ON unless a map ships it off
    return d;
}
bool fw_enabled() {
    if (DPFork::FWRealloc::enabled()) return false;
    const char* p = std::getenv("LORR_FW");
    if (p != nullptr) {
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return true;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return false;
    }
    return fw_map_default();
}

static bool fw_cap_enabled(){
    static const bool v = [](){
        const char* p = std::getenv("LORR_FW_CAP");
        return !(p != nullptr && (std::strcmp(p, "off") == 0 ||
                                  std::strcmp(p, "0") == 0));
    }();
    return v;
}

static bool fw_log_enabled(){
    static const bool v = [](){
        const char* p = std::getenv("LORR_FW_LOG");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Per-map pin default for the parallel FW, set from MapConfig at planner init
// (planner.cpp). false = opt-in only. Pinned true for orz (score-neutral 2.2x
// core load distribution; batch=8 via kDefaultFwParallelBatch).
bool& fw_jacobi_map_default() {
    static bool d = false;
    return d;
}

bool fw_jacobi_enabled() {
    // Explicit env wins (cached); otherwise the per-map pin decides. The pin is
    // set before FW runs, so this resolves correctly the first time it is read.
    static const int env = [] {
        const char* p = std::getenv("LORR_FW_JACOBI");
        if (p == nullptr || *p == '\0') return -1;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    if (env >= 0) return env == 1;
    return fw_jacobi_map_default();
}

int fw_jacobi_threads_for(int work_size) {
    if (work_size <= 1) return 1;
    static const int env_threads = [] {
        const char* p = std::getenv("LORR_FW_JACOBI_T");
        int v = p != nullptr ? std::atoi(p) : 0;
        return v > 0 ? v : 0;
    }();
    int want = env_threads;
    if (want <= 0) {
        const unsigned hw = std::thread::hardware_concurrency();
        want = hw == 0 ? 1 : static_cast<int>(hw);
    }
    want = std::max(1, std::min(want, kMaxFwParallelWorkers));
    return std::max(1, std::min(want, work_size));
}

int fw_jacobi_batch_size(int work_size) {
    if (work_size <= 1) return 1;
    static const int env_batch = [] {
        const char* p = std::getenv("LORR_FW_JACOBI_BATCH");
        int v = p != nullptr ? std::atoi(p) : 0;
        return v > 0 ? v : 0;
    }();
    int v = env_batch > 0 ? env_batch : kDefaultFwParallelBatch;
    v = std::max(1, std::min(v, 4096));
    return std::max(1, std::min(v, work_size));
}

bool fw_multistart_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_FW_MULTISTART");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

int fw_multistart_count() {
    if (!fw_multistart_enabled()) return 1;
    static const int env_count = [] {
        const char* p = std::getenv("LORR_FW_MULTISTART_N");
        int v = p != nullptr ? std::atoi(p) : 2;
        v = std::max(2, std::min(v, 4));
        return v;
    }();
    return env_count;
}

unsigned long long flow_sumsq(const std::vector<Int4>& flow) {
    unsigned long long total = 0;
    for (const Int4& cell : flow) {
        for (int k = 0; k < 4; ++k) {
            const long long v = cell.d[k];
            total += static_cast<unsigned long long>(v * v);
        }
    }
    return total;
}

std::mt19937 g(0);

enum class TrajMetricKind { kAdd, kRemove, kUpdateDist };

class ScopedTrajMetric {
public:
    ScopedTrajMetric(TrajLNS& lns, TrajMetricKind kind)
        : lns_(lns), kind_(kind), enabled_(DPFork::TrajMetrics::enabled()) {
        if (enabled_) start_ = std::chrono::steady_clock::now();
    }

    ~ScopedTrajMetric() {
        if (!enabled_) return;
        const long long us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_).count();
        switch (kind_) {
            case TrajMetricKind::kAdd:
                DPFork::TrajMetrics::store().record_add_traj_us(us);
                break;
            case TrajMetricKind::kRemove:
                DPFork::TrajMetrics::store().record_remove_traj_us(us);
                break;
            case TrajMetricKind::kUpdateDist:
                DPFork::TrajMetrics::store().record_update_dist_2_path_us(us);
                break;
        }
    }

private:
    TrajLNS& lns_;
    TrajMetricKind kind_;
    bool enabled_ = false;
    std::chrono::steady_clock::time_point start_;
};

std::size_t traj_dists_entry_count(const TrajLNS& lns) {
    std::size_t total = 0;
    for (const Dist2Path& dp : lns.traj_dists) {
        total += dp.dist2path.size();
        total += dp.open.size();
    }
    return total;
}


//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent){
    ScopedTrajMetric timer(lns, TrajMetricKind::kRemove);
    lns.soc -= lns.trajs[agent].size() - 1;
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    int loc, prev_loc, diff, d, to;

    to = lns.trajs[agent].size();

    for (int j = 1; j < to; j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);


        lns.flow[prev_loc].d[d] -= 1;

    }
}

void add_traj(TrajLNS& lns, int agent){
    ScopedTrajMetric timer(lns, TrajMetricKind::kAdd);

    //update last replan time for agent
    lns.fw_metrics[agent].last_replan_t = lns.env->curr_timestep;

    lns.soc += lns.trajs[agent].size() - 1;
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    int loc, prev_loc, diff, d;
    for (int j = 1; j < lns.trajs[agent].size(); j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);

        lns.flow[prev_loc].d[d] += 1;

    }
}


void get_deviation(TrajLNS& lns){
    lns.deviation_agents.clear();
    for  (int i=0; i< lns.env->num_of_agents;i++){
        if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
            continue;

        std::pair<int,int> dists =  get_source_2_path(lns.traj_dists[i], lns.env, lns.env->curr_states[i].location, &(lns.neighbors));

        if (dists.first > 0){
            lns.deviation_agents.emplace_back(dists.first, i);
        }
    }

    std::sort(lns.deviation_agents.begin(), lns.deviation_agents.end(),
        [](std::pair<int,int>& a, std::pair<int,int>& b)
		{
            return a.first > b.first;
        });
    return;
}

void update_fw_metrics_impl(TrajLNS& lns, const TimePoint* deadline,
                            int active_n, std::mt19937* seeded_rng){
    if (active_n < 0) active_n = lns.env->num_of_agents;
    active_n = std::max(0, std::min(active_n, lns.env->num_of_agents));
    for  (int i=0; i< active_n;i++){
        //P1: this scan ran 10,000 get_source_2_path with NO deadline check
        //(each deviated agent triggers a ring BFS) and could eat the whole
        //episode budget before FW even started.
        if (deadline != nullptr && (i & 63) == 0 &&
            std::chrono::steady_clock::now() >= *deadline) {
            return;
        }
        lns.fw_metrics[i].id = i;
        lns.fw_metrics[i].rand = seeded_rng != nullptr
            ? static_cast<int>((*seeded_rng)() & 0x7fffffffu)
            : rand();
        lns.fw_metrics[i].deviation = 0;
        if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
            continue;
        std::pair<int,int> dists =  get_source_2_path(lns.traj_dists[i], lns.env, lns.env->curr_states[i].location, &(lns.neighbors));
        assert(dists.first >= 0 );
        lns.fw_metrics[i].deviation = dists.first;
    }
    return;
}

void update_fw_metrics(TrajLNS& lns, const TimePoint* deadline, int active_n){
    update_fw_metrics_impl(lns, deadline, active_n, nullptr);
}

namespace {

#include "fw_ordered_parallel.inc"

FwJacobiRunStats run_frank_wolfe_jacobi(
        TrajLNS& lns,
        std::unordered_set<int>& updated,
        TimePoint timelimit,
        std::uint32_t seed,
        bool use_seed,
        bool count_solver_stats) {
    FwJacobiRunStats totals;
    TimePoint fw_timelimit = fw_deadline(timelimit);
    const int active_n = PlannerCap::static_active_limit(lns.env);
    if (active_n <= 0) return totals;

    const int n = active_n;
    const int replan_cap = fw_replan_cap();
    const int max_attempts = replan_cap > 0 ? std::min(replan_cap, n) : n;
    const bool cap = fw_cap_enabled();
    totals.batch_size = fw_jacobi_batch_size(max_attempts);
    totals.workers = fw_jacobi_threads_for(totals.batch_size);
    totals.replan_cap = replan_cap;
    totals.active_n = active_n;
    totals.cap = cap;
    std::mt19937 seeded_rng(seed);
    // Persist the worker MemoryPools across windows: each pool sizes to the map
    // (~1M nodes), so re-allocating 24 of them every window cost ~0.6 s outside
    // the search (measured). The framework runs each window's planner on a fresh
    // thread, so thread_local does NOT persist -- a process-wide singleton does.
    // Windows are planned one at a time, so the single arm never shares it
    // concurrently. Multistart (default OFF) calls this from parallel worker
    // threads, so it takes a private pool instead of the singleton.
    static FwJacobiPools singleton_pool;
    FwJacobiPools multistart_pool;
    FwJacobiPools& pool_set = use_seed ? multistart_pool : singleton_pool;

    while (std::chrono::steady_clock::now() < fw_timelimit) {
        const auto t_metric0 = std::chrono::steady_clock::now();
        std::vector<FW_Metric> replan_order = build_replan_order(
            lns, &fw_timelimit, active_n, use_seed ? &seeded_rng : nullptr);
        fw_par_timers().metric_wall_us.fetch_add(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - t_metric0).count(),
            std::memory_order_relaxed);

        int pass_changed = 0;
        int count = 0;
        while (count < max_attempts &&
               std::chrono::steady_clock::now() < fw_timelimit) {
            const int batch_count = std::min(
                fw_jacobi_batch_size(max_attempts - count),
                max_attempts - count);
            FwJacobiStats s = frank_wolfe_jacobi_batch(
                lns, replan_order, count, batch_count, &fw_timelimit, updated,
                count_solver_stats, pool_set);
            totals.skipped_empty += s.skipped_empty;
            totals.attempted += s.attempted;
            totals.succeeded += s.succeeded;
            totals.speculative_completed += s.speculative_completed;
            totals.parallel_committed += s.parallel_committed;
            totals.serial_reruns += s.serial_reruns;
            totals.deadline_discarded += s.deadline_discarded;
            pass_changed += s.changed;
            totals.changed_total += s.changed;
            count += batch_count;
            if (s.truncated) {
                totals.truncated = true;
                goto jacobi_done;
            }
        }

        ++totals.passes;
        if (count_solver_stats) SolverStats::inc(SolverStats::kFwPasses);
        if (cap && (pass_changed * 20 < n || totals.passes >= max_fw_passes())) {
            totals.cap_exit = true;
            if (count_solver_stats) SolverStats::inc(SolverStats::kFwCapExits);
            break;
        }
        if (!cap && max_attempts <= 0) break;
    }

jacobi_done:
    return totals;
}

void emit_fw_jacobi_log(const FwJacobiRunStats& stats,
                        const TrajLNS& lns,
                        int starts,
                        int best_start,
                        unsigned long long best_score,
                        unsigned long long score_spread) {
    if (fw_log_enabled()){
        std::cerr << "[FWLOG] active_n=" << stats.active_n
                  << " full_n=" << lns.env->num_of_agents
                  << " tick=" << lns.env->system_timestep
                  << " workers=" << stats.workers
                  << " batch_size=" << stats.batch_size
                  << " attempted=" << stats.attempted
                  << " succeeded=" << stats.succeeded
                  << " skipped_empty=" << stats.skipped_empty
                  << " changed=" << stats.changed_total
                  << " speculative_completed=" << stats.speculative_completed
                  << " parallel_committed=" << stats.parallel_committed
                  << " serial_reruns=" << stats.serial_reruns
                  << " deadline_discarded=" << stats.deadline_discarded
                  << " passes=" << stats.passes
                  << " replan_cap=" << stats.replan_cap
                  << " cap=" << (stats.cap ? 1 : 0)
                  << " jacobi=1"
                  << " ordered=1"
                  << " multistart=" << (starts > 1 ? 1 : 0)
                  << " starts=" << starts
                  << " best_start=" << best_start
                  << " flow_sumsq_best=" << best_score
                  << " flow_sumsq_spread=" << score_spread
                  << std::endl;
        // DIAGNOSTIC: per-window parallel FW time breakdown (copy vs goal-lock
        // wait vs A*). Emitted once per window then reset so the numbers are
        // per-window totals summed across all workers.
        FwParTimers& timers = fw_par_timers();
        const long long searches = timers.searches.load();
        if (searches > 0) {
            std::cerr << "[FWPAR] tick=" << lns.env->system_timestep
                      << " searches=" << searches
                      << " setup_wall_ms=" << (timers.setup_wall_us.load() / 1000)
                      << " metric_wall_ms=" << (timers.metric_wall_us.load() / 1000)
                      << " spec_wall_ms=" << (timers.spec_wall_us.load() / 1000)
                      << " commit_wall_ms=" << (timers.commit_wall_us.load() / 1000)
                      << " overlay_ms=" << (timers.overlay_us.load() / 1000)
                      << " astar_ms_sum=" << (timers.astar_us.load() / 1000)
                      << " astar_us_per=" << (timers.astar_us.load() / searches)
                      << std::endl;
        }
        timers.reset();
    }
}

void frank_wolfe_jacobi(TrajLNS& lns,
                        std::unordered_set<int>& updated,
                        TimePoint timelimit) {
    FwJacobiRunStats stats = run_frank_wolfe_jacobi(
        lns, updated, timelimit, 0u, false, true);
    emit_fw_jacobi_log(stats, lns, 1, 0, flow_sumsq(lns.flow), 0);
}

std::unique_ptr<TrajLNS> clone_traj_state(const TrajLNS& src) {
    auto dst = std::make_unique<TrajLNS>(
        src.env, const_cast<std::unordered_map<int, HeuristicTable>&>(src.heuristics),
        const_cast<Neighbors&>(src.neighbors));
    dst->tasks = src.tasks;
    dst->start_time = src.start_time;
    dst->t_ms = src.t_ms;
    dst->trajs = src.trajs;
    dst->deviation_agents = src.deviation_agents;
    dst->flow = src.flow;
    dst->traj_dists = src.traj_dists;
    dst->goal_nodes = src.goal_nodes;
    dst->fw_metrics = src.fw_metrics;
    dst->traj_inited = src.traj_inited;
    dst->dist2path_inited = src.dist2path_inited;
    dst->soc = src.soc;
    dst->init_mem();
    return dst;
}

void adopt_traj_state(TrajLNS& dst, const TrajLNS& src) {
    dst.tasks = src.tasks;
    dst.start_time = src.start_time;
    dst.t_ms = src.t_ms;
    dst.trajs = src.trajs;
    dst.deviation_agents = src.deviation_agents;
    dst.flow = src.flow;
    dst.traj_dists = src.traj_dists;
    dst.goal_nodes = src.goal_nodes;
    dst.fw_metrics = src.fw_metrics;
    dst.traj_inited = src.traj_inited;
    dst.dist2path_inited = src.dist2path_inited;
    dst.soc = src.soc;
}

void record_selected_fw_stats(const FwJacobiRunStats& stats) {
    for (int i = 0; i < stats.changed_total; ++i)
        SolverStats::inc(SolverStats::kFwPathsChanged);
    for (int i = 0; i < stats.passes; ++i)
        SolverStats::inc(SolverStats::kFwPasses);
    if (stats.cap_exit) SolverStats::inc(SolverStats::kFwCapExits);
}

struct FwMultistartCandidate {
    std::unique_ptr<TrajLNS> lns;
    std::unordered_set<int> updated;
    FwJacobiRunStats stats;
    unsigned long long score = std::numeric_limits<unsigned long long>::max();
    bool valid = false;
};

void frank_wolfe_multistart(TrajLNS& lns,
                            std::unordered_set<int>& updated,
                            TimePoint timelimit) {
    const int starts = fw_multistart_count();
    if (starts <= 1) {
        frank_wolfe_jacobi(lns, updated, timelimit);
        return;
    }

    const int active_n = PlannerCap::static_active_limit(lns.env);
    for (int i = 0; i < active_n; ++i) {
        if (i >= 0 && i < static_cast<int>(lns.tasks.size()))
            (void)lns.heuristics[lns.tasks[i]];
    }

    std::vector<FwMultistartCandidate> candidates(
        static_cast<std::size_t>(starts));
    std::atomic<int> next{0};
    const int T = std::max(1, std::min(starts,
        static_cast<int>(std::thread::hardware_concurrency() == 0
            ? 1 : std::thread::hardware_concurrency())));

    auto worker = [&]() {
        for (;;) {
            const int s = next.fetch_add(1, std::memory_order_relaxed);
            if (s >= starts) break;
            FwMultistartCandidate c;
            c.lns = clone_traj_state(lns);
            const std::uint32_t seed =
                Restarts::seed_for(lns.env->system_timestep, s);
            c.stats = run_frank_wolfe_jacobi(
                *c.lns, c.updated, timelimit, seed, true, false);
            c.score = flow_sumsq(c.lns->flow);
            c.valid = true;
            candidates[static_cast<std::size_t>(s)] = std::move(c);
        }
    };

    std::vector<std::thread> threads;
    threads.reserve(static_cast<std::size_t>(std::max(0, T - 1)));
    for (int t = 1; t < T; ++t) threads.emplace_back(worker);
    worker();
    for (auto& th : threads) th.join();

    int best_start = -1;
    unsigned long long best_score = std::numeric_limits<unsigned long long>::max();
    unsigned long long worst_score = 0;
    for (int s = 0; s < starts; ++s) {
        const FwMultistartCandidate& c = candidates[static_cast<std::size_t>(s)];
        if (!c.valid) continue;
        worst_score = std::max(worst_score, c.score);
        if (c.score < best_score) {
            best_score = c.score;
            best_start = s;
        }
    }
    if (best_start < 0) return;

    const FwMultistartCandidate& best =
        candidates[static_cast<std::size_t>(best_start)];
    adopt_traj_state(lns, *best.lns);
    updated.insert(best.updated.begin(), best.updated.end());
    record_selected_fw_stats(best.stats);
    emit_fw_jacobi_log(best.stats, lns, starts, best_start, best_score,
                       worst_score >= best_score ? worst_score - best_score : 0);
}

}  // namespace


void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit){
    if (!fw_enabled()) return;  // LORR_FW=off
    if (fw_multistart_enabled()) {
        frank_wolfe_multistart(lns, updated, timelimit);
        return;
    }
    if (fw_jacobi_enabled()) {
        frank_wolfe_jacobi(lns, updated, timelimit);
        return;
    }
    TimePoint fw_timelimit = fw_deadline(timelimit);
    const int active_n = PlannerCap::static_active_limit(lns.env);
    if (active_n <= 0) return;
    update_fw_metrics(lns, &fw_timelimit, active_n);
    std::vector<FW_Metric> replan_order;
    replan_order.reserve(active_n);
    for (int i = 0; i < active_n; ++i) {
        replan_order.push_back(lns.fw_metrics[i]);
    }
    assert(replan_order.size() == static_cast<std::size_t>(active_n));

    std::sort(replan_order.begin(), replan_order.end(), fw_metric_less);

    int count=0;
    int a, index;
    const int n = active_n;
    const int replan_cap = fw_replan_cap();
    const int max_attempts = replan_cap > 0 ? std::min(replan_cap, n) : n;
    int changed_this_pass = 0;
    int changed_total = 0;
    int skipped_empty = 0;
    int attempted = 0;
    int succeeded = 0;
    int passes = 0;
    const bool cap = fw_cap_enabled();
    while (std::chrono::steady_clock::now() < fw_timelimit){
        if (count >= max_attempts) {
            break;
        }
        index = count%n;
        //Convergence exit (fork-only; LORR_FW_CAP=off reverts): the
        //baseline loop is purely deadline-bound and measured ~16 full
        //passes per episode while the congestion equilibrium converges in
        //2-3 (-0.3% sum-of-costs after pass 3, the rest is rand()-tiebreak
        //oscillation). Stop after a pass that changed <5% of paths, or
        //after max_fw_passes(), and leave the budget to the caller.
        if (cap && index == 0 && count > 0){
            passes++;
            SolverStats::inc(SolverStats::kFwPasses);
            if (changed_this_pass * 20 < n || passes >= max_fw_passes()){
                SolverStats::inc(SolverStats::kFwCapExits);
                break;
            }
            changed_this_pass = 0;
        }
        a = replan_order[index].id;
        count++;
        if (lns.traj_dists[a].empty() || lns.trajs[a].empty()){
            skipped_empty++;
            continue;
        }
        std::vector<int> old_traj = lns.trajs[a];
        remove_traj(lns,a);
        attempted++;
        if (!update_traj(lns,a, &fw_timelimit)){
            lns.trajs[a] = old_traj;
            add_traj(lns,a);
            break;
        }
        succeeded++;
        if (cap && lns.trajs[a] != old_traj){
            changed_this_pass++;
            changed_total++;
            SolverStats::inc(SolverStats::kFwPathsChanged);
        }

    }
    if (fw_log_enabled()){
        std::cerr << "[FWLOG] active_n=" << active_n
                  << " full_n=" << lns.env->num_of_agents
                  << " tick=" << lns.env->system_timestep
                  << " attempted=" << attempted
                  << " succeeded=" << succeeded
                  << " skipped_empty=" << skipped_empty
                  << " changed=" << changed_total
                  << " passes=" << passes
                  << " replan_cap=" << replan_cap
                  << " cap=" << (cap ? 1 : 0)
                  << std::endl;
    }
    return;

}




void update_dist_2_path(TrajLNS& lns, int i){
    ScopedTrajMetric timer(lns, TrajMetricKind::kUpdateDist);
    init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
    if (DPFork::TrajMetrics::enabled()) {
        DPFork::TrajMetrics::store().observe_traj_dists_entries(traj_dists_entry_count(lns));
    }
}

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount){

    int count = 0;
    for (int i=0 ; i <lns.env->num_of_agents; i++){
                // std::cout<<i<<";";
        if (count >= amount){
            break;
        }
        if(!lns.trajs[i].empty() && lns.trajs[i].size() == get_heuristic(lns.heuristics[lns.trajs[i].back()], lns.env,lns.trajs[i].front(),&(lns.neighbors)))
            continue;
        if(!lns.trajs[i].empty() && lns.traj_dists[i].empty()){
            init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
            count++;
            lns.dist2path_inited++;
        }

    }
}

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline){
    int start = lns.env->curr_states[i].location;
    int goal = lns.tasks[i];
    std::vector<int> prev_traj = lns.trajs[i];
    s_node goal_node = astar(lns.env, lns.flow, lns.heuristics[goal],
                             lns.trajs[i], lns.mem, start, goal,
                             &(lns.neighbors), deadline,
                             &DPFork::StaticGuide::base_flow_store(), i,
                             lns.env->curr_states[i].orientation);
    if (goal_node.id == -1){
        return false;
    }
    lns.goal_nodes[i] = goal_node;
    add_traj(lns,i);
    //P4: >95% of FW replans after convergence rebuild an IDENTICAL path;
    //skip the Dist2Path rebuild then. Also cap the per-agent hash (stale
    //label entries never free: ~11GB at 10k agents otherwise).
    if (lns.trajs[i] != prev_traj){
        if (lns.traj_dists[i].dist2path.size() > 8192){
            lns.traj_dists[i].dist2path.clear();
            if (DPFork::TrajMetrics::enabled())
                DPFork::TrajMetrics::store().record_dist2path_truncation();
        }
        update_dist_2_path(lns,i);
    }
    return true;
}

}
