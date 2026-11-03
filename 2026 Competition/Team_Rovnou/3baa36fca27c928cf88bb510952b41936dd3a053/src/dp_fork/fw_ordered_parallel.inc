// Included once by flow.cpp inside DPFork's anonymous namespace.
//
// Ordered speculative-parallel Frank-Wolfe. Every worker shares one read-only
// snapshot (lns.flow, unwritten during speculation) and applies its own
// "subtract my current trajectory" delta through a sparse FlowOverlay at A*
// read time. That keeps the A* cache-friendly and copy-free: an earlier design
// that gave each worker a private 16 MB flow copy was memory-bandwidth bound
// (FWPAR receipt: 21 ms/search copy, then 1.1 ms/search cold-cache A*). Results
// are committed in the original Gauss-Seidel order; any candidate whose reads a
// prior commit touched is re-run serially, so the committed trajectories and
// flow are byte-identical to sequential Gauss-Seidel (see fw_jacobi_test).

struct FwJacobiResult {
    int agent = -1;
    bool started = false;
    bool skipped = false;
    bool ok = false;
    std::vector<int> traj;
    s_node node;
    FlowReadTracker flow_reads;
};

struct FwJacobiStats {
    int skipped_empty = 0;
    int attempted = 0;
    int succeeded = 0;
    int changed = 0;
    int speculative_completed = 0;
    int parallel_committed = 0;
    int serial_reruns = 0;
    int deadline_discarded = 0;
    bool truncated = false;
};

struct FwJacobiRunStats {
    int workers = 0;
    int batch_size = 0;
    int skipped_empty = 0;
    int attempted = 0;
    int succeeded = 0;
    int changed_total = 0;
    int speculative_completed = 0;
    int parallel_committed = 0;
    int serial_reruns = 0;
    int deadline_discarded = 0;
    int passes = 0;
    int replan_cap = 0;
    int active_n = 0;
    bool cap = false;
    bool cap_exit = false;
    bool truncated = false;
};

struct FwJacobiPools {
    std::vector<std::unique_ptr<MemoryPool>> pools;
    int threads = 0;
    std::size_t cells = 0;

    void ensure(int want_threads, std::size_t want_cells) {
        if (threads >= want_threads && cells == want_cells) return;
        const int new_threads = std::max(threads, want_threads);
        pools.resize(static_cast<std::size_t>(new_threads));
        for (int t = 0; t < new_threads; ++t) {
            if (pools[static_cast<std::size_t>(t)] == nullptr ||
                cells != want_cells) {
                pools[static_cast<std::size_t>(t)] =
                    std::make_unique<MemoryPool>();
                pools[static_cast<std::size_t>(t)]->init(
                    static_cast<int>(want_cells));
            }
        }
        threads = new_threads;
        cells = want_cells;
    }
};

std::array<std::mutex, 1024>& fw_jacobi_goal_locks() {
    static std::array<std::mutex, 1024> locks;
    return locks;
}

// DIAGNOSTIC (LORR_FW_LOG): per-window parallel FW time split so the parallel
// efficiency can be attributed. overlay_us covers building the own-trajectory
// overlay; astar_us is the shared-snapshot search.
struct FwParTimers {
    std::atomic<long long> overlay_us{0};
    std::atomic<long long> lock_wait_us{0};
    std::atomic<long long> astar_us{0};
    std::atomic<long long> spec_wall_us{0};    // run_fw_speculation wall
    std::atomic<long long> commit_wall_us{0};  // commit_fw_results wall
    std::atomic<long long> metric_wall_us{0};  // build_replan_order wall
    std::atomic<long long> setup_wall_us{0};   // pool ensure + heuristic prewarm
    std::atomic<long long> searches{0};
    void reset() {
        overlay_us.store(0);
        lock_wait_us.store(0);
        astar_us.store(0);
        spec_wall_us.store(0);
        commit_wall_us.store(0);
        metric_wall_us.store(0);
        setup_wall_us.store(0);
        searches.store(0);
    }
};
inline FwParTimers& fw_par_timers() {
    static FwParTimers timers;
    return timers;
}

bool fw_metric_less(const FW_Metric& a, const FW_Metric& b) {
    if (a.deviation > b.deviation)
        return true;
    else if (a.deviation < b.deviation)
        return false;

    if (a.last_replan_t < b.last_replan_t)
        return true;
    else if (a.last_replan_t > b.last_replan_t)
        return false;

    return a.rand > b.rand;
}

std::vector<FW_Metric> build_replan_order(
        TrajLNS& lns,
        const TimePoint* deadline,
        int active_n,
        std::mt19937* seeded_rng) {
    update_fw_metrics_impl(lns, deadline, active_n, seeded_rng);
    std::vector<FW_Metric> replan_order;
    replan_order.reserve(active_n);
    for (int i = 0; i < active_n; ++i) {
        replan_order.push_back(lns.fw_metrics[i]);
    }
    std::sort(replan_order.begin(), replan_order.end(), fw_metric_less);
    return replan_order;
}

// Builds the sparse own-trajectory overlay: the Gauss-Seidel step removes the
// agent's current path from the flow before it re-plans. Each edge subtracts one
// from flow[from].d[dir], mirroring the in-place subtract the serial path does.
// Only meaningful when live pricing reads the dynamic flow at all.
void build_own_traj_overlay(FlowOverlay& overlay,
                            const std::vector<int>& traj,
                            const SharedEnvironment* env) {
    overlay.clear();
    if (traj.size() <= 1 || !StaticGuide::live_pricing_enabled()) return;
    for (std::size_t j = 1; j < traj.size(); ++j) {
        const int loc = traj[j];
        const int prev = traj[j - 1];
        const int d = get_d(loc - prev, env);
        overlay.add(prev, d, -1);
    }
}

// Marks the directed edges (from, dir) whose dynamic flow a committed trajectory
// changes -- exactly the flow[from].d[dir] cells remove_traj/add_traj touch --
// so a later speculative result conflicts only if it read one of those edges.
void mark_traj_flow_writes(std::vector<unsigned char>& changed,
                           const std::vector<int>& traj,
                           const SharedEnvironment* env) {
    for (std::size_t step = 1; step < traj.size(); ++step) {
        const int from = traj[step - 1];
        if (from < 0) continue;
        const int d = get_d(traj[step] - from, env);
        const std::size_t key = static_cast<std::size_t>(from) * 4u +
                                static_cast<std::size_t>(d & 3);
        if (key < changed.size()) changed[key] = 1;
    }
}

void record_fw_change(TrajLNS& lns,
                      int agent,
                      const std::vector<int>& old_traj,
                      std::unordered_set<int>& updated,
                      bool count_solver_stats,
                      bool rebuild_dist,
                      std::vector<unsigned char>& changed,
                      FwJacobiStats& stats) {
    if (lns.trajs[agent] == old_traj) return;
    ++stats.changed;
    updated.insert(agent);
    if (count_solver_stats)
        SolverStats::inc(SolverStats::kFwPathsChanged);
    mark_traj_flow_writes(changed, old_traj, lns.env);
    mark_traj_flow_writes(changed, lns.trajs[agent], lns.env);
    if (!rebuild_dist) return;
    if (lns.traj_dists[agent].dist2path.size() > 8192) {
        lns.traj_dists[agent].dist2path.clear();
        if (DPFork::TrajMetrics::enabled())
            DPFork::TrajMetrics::store().record_dist2path_truncation();
    }
    update_dist_2_path(lns, agent);
}

bool commit_speculative_result(TrajLNS& lns,
                               FwJacobiResult& result,
                               std::unordered_set<int>& updated,
                               bool count_solver_stats,
                               std::vector<unsigned char>& changed,
                               FwJacobiStats& stats) {
    if (!result.ok) return false;
    const int agent = result.agent;
    const std::vector<int> old_traj = lns.trajs[agent];
    remove_traj(lns, agent);
    lns.trajs[agent] = std::move(result.traj);
    lns.goal_nodes[agent] = result.node;
    add_traj(lns, agent);
    ++stats.succeeded;
    ++stats.parallel_committed;
    record_fw_change(lns, agent, old_traj, updated, count_solver_stats,
                     true, changed, stats);
    return true;
}

bool rerun_serial_result(TrajLNS& lns,
                         int agent,
                         TimePoint* deadline,
                         std::unordered_set<int>& updated,
                         bool count_solver_stats,
                         std::vector<unsigned char>& changed,
                         FwJacobiStats& stats) {
    const std::vector<int> old_traj = lns.trajs[agent];
    remove_traj(lns, agent);
    ++stats.serial_reruns;
    if (!update_traj(lns, agent, deadline)) {
        lns.trajs[agent] = old_traj;
        add_traj(lns, agent);
        return false;
    }
    ++stats.succeeded;
    record_fw_change(lns, agent, old_traj, updated, count_solver_stats,
                     false, changed, stats);
    return true;
}

void prewarm_fw_heuristics(TrajLNS& lns,
                           const std::vector<FW_Metric>& replan_order,
                           int begin,
                           int batch_count) {
    for (int local = 0; local < batch_count; ++local) {
        const int agent = replan_order[begin + local].id;
        if (agent >= 0 && agent < static_cast<int>(lns.tasks.size()))
            (void)lns.heuristics[lns.tasks[agent]];
    }
}

// Speculative search against the shared read-only lns.flow. The own-trajectory
// removal is supplied as an overlay, so no per-worker flow copy is made.
FwJacobiResult speculate_fw_result(TrajLNS& lns,
                                   int agent,
                                   MemoryPool& mem,
                                   TimePoint* deadline) {
    FwJacobiResult result;
    result.started = true;
    result.agent = agent;
    if (agent < 0 || agent >= lns.env->num_of_agents ||
        lns.traj_dists[agent].empty() || lns.trajs[agent].empty()) {
        result.skipped = true;
        return result;
    }

    const auto t_build0 = std::chrono::steady_clock::now();
    FlowOverlay overlay;
    build_own_traj_overlay(overlay, lns.trajs[agent], lns.env);
    std::vector<int> traj = lns.trajs[agent];
    const int start = lns.env->curr_states[agent].location;
    const int goal = lns.tasks[agent];
    result.flow_reads.reset(lns.env->map.size() * 4);
    const FlowOverlay* overlay_ptr = overlay.empty() ? nullptr : &overlay;
    std::mutex& goal_lock = fw_jacobi_goal_locks()[
        static_cast<std::size_t>(goal) & 1023u];
    const auto t_lock0 = std::chrono::steady_clock::now();
    goal_lock.lock();
    const auto t_astar0 = std::chrono::steady_clock::now();
    const s_node node = astar(
        lns.env, lns.flow, lns.heuristics[goal], traj, mem, start, goal,
        &(lns.neighbors), deadline, &DPFork::StaticGuide::base_flow_store(),
        agent, lns.env->curr_states[agent].orientation, &result.flow_reads,
        nullptr, nullptr, overlay_ptr);
    const auto t_astar1 = std::chrono::steady_clock::now();
    goal_lock.unlock();
    using us = std::chrono::microseconds;
    FwParTimers& timers = fw_par_timers();
    timers.overlay_us.fetch_add(
        std::chrono::duration_cast<us>(t_lock0 - t_build0).count(),
        std::memory_order_relaxed);
    timers.lock_wait_us.fetch_add(
        std::chrono::duration_cast<us>(t_astar0 - t_lock0).count(),
        std::memory_order_relaxed);
    timers.astar_us.fetch_add(
        std::chrono::duration_cast<us>(t_astar1 - t_astar0).count(),
        std::memory_order_relaxed);
    timers.searches.fetch_add(1, std::memory_order_relaxed);
    if (node.id == -1) return result;
    result.ok = true;
    result.traj = std::move(traj);
    result.node = node;
    return result;
}

std::vector<FwJacobiResult> run_fw_speculation(
        TrajLNS& lns,
        const std::vector<FW_Metric>& replan_order,
        int begin,
        int batch_count,
        int workers,
        TimePoint* deadline,
        FwJacobiPools& pool_set) {
    std::vector<FwJacobiResult> results(static_cast<std::size_t>(batch_count));
    std::atomic<int> next{0};
    auto worker = [&](int worker_id) {
        MemoryPool& mem = *pool_set.pools[static_cast<std::size_t>(worker_id)];
        for (;;) {
            const int local = next.fetch_add(1, std::memory_order_relaxed);
            if (local >= batch_count ||
                std::chrono::steady_clock::now() >= *deadline) return;
            const int agent = replan_order[begin + local].id;
            results[static_cast<std::size_t>(local)] =
                speculate_fw_result(lns, agent, mem, deadline);
        }
    };

    std::vector<std::thread> threads;
    threads.reserve(static_cast<std::size_t>(std::max(0, workers - 1)));
    for (int id = 1; id < workers; ++id) threads.emplace_back(worker, id);
    worker(0);
    for (auto& thread : threads) thread.join();
    return results;
}

FwJacobiStats commit_fw_results(
        TrajLNS& lns,
        std::vector<FwJacobiResult>& results,
        int batch_count,
        TimePoint* deadline,
        std::unordered_set<int>& updated,
        bool count_solver_stats) {
    FwJacobiStats stats;
    // Directed-edge conflict bitmap: 4 directions per cell.
    std::vector<unsigned char> changed_cells(lns.env->map.size() * 4, 0);
    for (int local = 0; local < batch_count; ++local) {
        FwJacobiResult& result = results[static_cast<std::size_t>(local)];
        if (result.skipped) {
            ++stats.skipped_empty;
            continue;
        }
        if (!result.started || std::chrono::steady_clock::now() >= *deadline) {
            stats.deadline_discarded += batch_count - local;
            stats.truncated = true;
            break;
        }
        ++stats.attempted;
        ++stats.speculative_completed;
        const bool conflict = result.flow_reads.conflicts_with(changed_cells);
        const bool committed = conflict
            ? rerun_serial_result(lns, result.agent, deadline, updated,
                                  count_solver_stats, changed_cells, stats)
            : commit_speculative_result(lns, result, updated,
                                        count_solver_stats, changed_cells, stats);
        if (committed) continue;
        stats.deadline_discarded += batch_count - local - 1;
        stats.truncated = true;
        break;
    }
    return stats;
}

FwJacobiStats frank_wolfe_jacobi_batch(
        TrajLNS& lns,
        const std::vector<FW_Metric>& replan_order,
        int begin,
        int batch_count,
        TimePoint* deadline,
        std::unordered_set<int>& updated,
        bool count_solver_stats,
        FwJacobiPools& pool_set) {
    FwJacobiStats stats;
    if (batch_count <= 0) return stats;

    const auto t_setup0 = std::chrono::steady_clock::now();
    const int workers = fw_jacobi_threads_for(batch_count);
    pool_set.ensure(workers, lns.env->map.size());
    const auto t_ensure1 = std::chrono::steady_clock::now();
    prewarm_fw_heuristics(lns, replan_order, begin, batch_count);
    const auto t_spec0 = std::chrono::steady_clock::now();
    // setup_wall = ensure (pool alloc), metric_wall reused as prewarm here.
    fw_par_timers().setup_wall_us.fetch_add(
        std::chrono::duration_cast<std::chrono::microseconds>(
            t_ensure1 - t_setup0).count(),
        std::memory_order_relaxed);
    fw_par_timers().metric_wall_us.fetch_add(
        std::chrono::duration_cast<std::chrono::microseconds>(
            t_spec0 - t_ensure1).count(),
        std::memory_order_relaxed);
    std::vector<FwJacobiResult> results = run_fw_speculation(
        lns, replan_order, begin, batch_count, workers, deadline, pool_set);
    const auto t_commit0 = std::chrono::steady_clock::now();
    stats = commit_fw_results(lns, results, batch_count, deadline, updated,
                              count_solver_stats);
    const auto t_commit1 = std::chrono::steady_clock::now();
    FwParTimers& timers = fw_par_timers();
    timers.spec_wall_us.fetch_add(
        std::chrono::duration_cast<std::chrono::microseconds>(
            t_commit0 - t_spec0).count(),
        std::memory_order_relaxed);
    timers.commit_wall_us.fetch_add(
        std::chrono::duration_cast<std::chrono::microseconds>(
            t_commit1 - t_commit0).count(),
        std::memory_order_relaxed);
    return stats;
}
