#pragma once

// Parallel adapter for the maze PreopenRematch. Matching inside each rotating
// batch uses the same exact pair cost, Hungarian reference, deadline guard, and
// completion-aware atomic commit. Independent adaptive-depth full assignment
// clones explore alternatives to that reference; exact cost construction stays
// on the shared immutable warmed oracle.

#include "preopen_rematch.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>
#include <vector>

namespace dp_fork::preopen {

class BatchPreopenRematch : public PreopenRematch {
public:
    // The rotating agent/task scope bounds the exact Hungarian on large fleets.
    int batch_n = 256;
    int threads = 0;
    int window_ms = 200;
    int max_batches = 16;
    int prewarm_goal_cap = 0;
    int churn_budget = 0;
    double rel_margin_pct = 0.0;

    enum class CostMode { kAuto, kManhattan, kExact };
    CostMode cost_mode = CostMode::kAuto;

    void rematch(SharedEnvironment* env, std::vector<int>& schedule,
                 TimePoint endtime) {
        if (env == nullptr) return;
        parallel_threads = resolved_thread_count();
        ensure_init(env);
        last_worker_count_ = 0;
        last_cost_worker_count_ = 0;
        last_prewarm_worker_count_ = 0;
        last_prewarm_source_count_ = 0;
        last_prewarm_cached_source_count_ = 0;
        last_prewarm_new_source_count_ = 0;
        last_batch_agent_count_ = 0;
        reset_chain_stats();

        const std::vector<int> original = schedule;
        std::vector<int> proposed = original;
        ++stat_windows_;
        if (compute_rematch(proposed, endtime, std::max(1, batch_n),
                            &cursor_)) {
            proposed = merge_framework_completions(
                original, schedule, proposed);
            int changes = 0;
            for (std::size_t agent = 0;
                 agent < schedule.size() && agent < proposed.size(); ++agent) {
                if (schedule[agent] != proposed[agent]) ++changes;
            }
            stat_changes_ += changes;
            ++stat_applied_;
            schedule.swap(proposed);
        } else {
            ++stat_aborts_;
        }

        emit_mode_once(env);
        if (stat_windows_ % 200 == 0) emit_stats();
    }

    int cursor_value() const { return cursor_; }

private:
    int resolved_thread_count() const {
        if (threads > 0) return threads;
        return static_cast<int>(
            std::max(1U, std::thread::hardware_concurrency()));
    }

    void emit_mode_once(const SharedEnvironment* env) {
        if (mode_emitted_) return;
        if (parallel_threads > 1 && last_chain_count() == 0) return;
        mode_emitted_ = true;
        std::fprintf(stderr,
            "[PREOPEN_BATCH:MODE] assignment_sa=1 depth=%d threads=%d "
            "agents=%d batch_agents=%d batch_limit=%d cost_workers=%d "
            "prewarm_workers=%d prewarm_sources=%d full_clones=%d "
            "reference_clones=%d chains=%d transitions=%d accepts=%d initial_unique=%d "
            "assignment_unique=%d prewarm_cached=%d prewarm_new=%d\n",
            last_chain_depth(), parallel_threads,
            env->num_of_agents, last_batch_agent_count(), batch_n,
            last_cost_worker_count(), last_prewarm_worker_count(),
            last_prewarm_source_count(), last_full_clone_count(),
            last_reference_clone_count(), last_chain_count(),
            last_chain_transitions(), last_chain_accepts(),
            last_unique_initial_assignments(),
            last_unique_assignments(), last_prewarm_cached_source_count(),
            last_prewarm_new_source_count());
    }

    void emit_stats() const {
        std::fprintf(stderr,
            "[PREOPEN_BATCH:STATS] win=%d applied=%d aborted=%d changes=%d "
            "workers=%d workers_max=%d batch_agents=%d batch_limit=%d "
            "cost_workers=%d prewarm_workers=%d prewarm_sources=%d "
            "full_clones=%d reference_clones=%d chains=%d transitions=%d accepts=%d "
            "initial_unique=%d assignment_unique=%d prewarm_cached=%d "
            "prewarm_new=%d assignment_sa=1\n",
            stat_windows_, stat_applied_, stat_aborts_, stat_changes_,
            last_worker_count(), max_worker_count(), last_batch_agent_count(),
            batch_n, last_cost_worker_count(), last_prewarm_worker_count(),
            last_prewarm_source_count(), last_full_clone_count(),
            last_reference_clone_count(), last_chain_count(),
            last_chain_transitions(), last_chain_accepts(),
            last_unique_initial_assignments(),
            last_unique_assignments(), last_prewarm_cached_source_count(),
            last_prewarm_new_source_count());
    }

    int cursor_ = 0;
    bool mode_emitted_ = false;
};

}  // namespace dp_fork::preopen
