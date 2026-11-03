#pragma once
// ============================================================================
// src/dp_fork/preopen_rematch.h -- dynamic pre-open errand rematch with a
// corridor-congestion externality (docs/PREOPEN_REMATCH_SPEC.md, A1 core).
// Port of Takahiro's P11 rematch_pickup path: every reoptimizable agent (free,
// or holding an UNOPENED task) is re-matched to all unopened tasks with a
// rectangular Hungarian; each pair cost = exact pickup distance + a congestion
// price on bottleneck corridors. With rematch_pickup weights the live externality
// per bottleneck use is (ref:1079) 2.5*(2*total+1)*sqrt(len) + 7.0*opposite*
// sqrt(len) + 0.8*sqrt(len) plus a destination-region term; the 7.0*opposite
// head-on penalty is the maze/room lever. Every method is a faithful port of the
// same-named TaskScheduler member (ref lines cited above each), including the
// inert uturn/strict_short helpers (kept behind their guards for a clean switch).
// SPEC deltas: (1) MEASUREMENT SWITCH -- externality_weight is a mutable member
// (default 0.25); 0.0 collapses to a pure pickup-distance Hungarian; env
// LORR_PREOPEN_EXTW (float) wins over it. (2) per-signature min_bottleneck_cells
// (maze=3, room=1; caller-set). (3) ATOMIC deadline-guard: rematch() computes on
// a COPY, checks `endtime` (top, inside the BFS-heavy ranking loop, pre-Hungarian,
// pre-apply); any breach leaves the ORIGINAL sched byte-identical. (4) ensure_init
// builds oracle+topology ONCE by identity. Determinism: the one-worker reference
// has no RNG; multi-worker clones use fixed per-window/per-clone seeds and a
// fixed best-result reduction.
// OWNER WIRING (NOT this pass): gate (preopen_rematch_gate.h) + eligibility are
// A2; the parent wires the branch at src/TaskScheduler.cpp:228; tests are A3.
// Standalone under g++ -std=c++17 (framework headers + STL only).
// ============================================================================

#include "preopen_distance_oracle.h"
#include "preopen_assignment_anneal.h"
#include "preopen_batch_gate.h"
#include "preopen_churn_commit.h"
#include "preopen_topology.h"

#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace dp_fork::preopen {

// Large finite cost used to fence infeasible / unreachable pairs (ref:30).
inline constexpr float kLargeCost = 1.0e20f;
// Direction bucket for a corridor traversal sign (ref sign_index, :61).
inline int sign_index(int sign) { return sign >= 0 ? 1 : 0; }

struct CorridorUse {
    int cid = -1;
    int sign = 0;
    int eta = 0;
};

struct CorridorProfile {
    std::vector<CorridorUse> directed;
    int bottleneck_crossings = 0;
};

struct TaskRouteProfile {
    float distance = kLargeCost;
    CorridorProfile corridor;
    std::vector<int> junctions;
    int destination_region = -1;
};

class PreopenRematch {
public:
    // SPEC-pinned config (public, direct set). externality_weight=0 is the
    // measurement switch (collapses to a pure-distance Hungarian).
    double externality_weight = 0.25;
    // maze=3 (reference); the caller sets 1 for room (1-cell-wide doors).
    int min_bottleneck_cells = 3;
    int candidate_k = 24;
    double switch_margin = 4.0;
    double tail_weight = 0.0;
    // Pickup lock: an agent within this true-distance of its current unopened
    // task's pickup is committed by the executor (it will open the task before a
    // reassignment can take effect), so keep it assigned instead of churning it.
    // Its task is also withheld from the rematch pool. 0 disables (pure reference
    // behavior). Cuts the framework's "already opened/finished" schedule errors.
    int pickup_lock_dist = 2;
    // One preserves the exact maze reference. Larger values divide cost-row
    // construction and run one independent assignment chain per worker.
    int parallel_threads = 1;

    int last_worker_count() const { return last_worker_count_; }
    int max_worker_count() const { return max_worker_count_; }
    int last_cost_worker_count() const { return last_cost_worker_count_; }
    int last_prewarm_worker_count() const { return last_prewarm_worker_count_; }
    int last_prewarm_source_count() const { return last_prewarm_source_count_; }
    int last_prewarm_cached_source_count() const {
        return last_prewarm_cached_source_count_;
    }
    int last_prewarm_new_source_count() const {
        return last_prewarm_new_source_count_;
    }
    int last_batch_agent_count() const { return last_batch_agent_count_; }
    int last_full_clone_count() const { return last_full_clone_count_; }
    int last_reference_clone_count() const {
        return last_reference_clone_count_;
    }
    int last_chain_count() const { return last_chain_count_; }
    int last_chain_transitions() const { return last_chain_transitions_; }
    int last_chain_accepts() const { return last_chain_accepts_; }
    int last_unique_assignments() const { return last_unique_assignments_; }
    int last_unique_initial_assignments() const {
        return last_unique_initial_assignments_;
    }
    int last_chain_depth() const {
        return last_chain_count_ > 0
            ? last_chain_transitions_ / last_chain_count_
            : assignment_anneal::kTransitionsPerChain;
    }

    // R1 CAP-EXCLUSION SEAM (plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md Sec. 4 R1):
    // agents in this set are subtracted from collect_reoptimizable_agents'
    // result before the Hungarian, mirroring the batch path's Phase-0 contract
    // (preopen_batch.h). The CALLER populates it (e.g. from is_capped() at the
    // TaskScheduler call site, cleared + rebuilt per call so a dynamic cap is
    // honored); rematch() only READS it. Exclusion boundary, derived from how
    // compute_rematch works: an excluded agent is never collected, therefore
    // (a) it never RECEIVES a new/changed assignment (its sched entry is
    //     byte-identical across rematch());
    // (b) it is never RELEASED: an excluded agent holding an UNOPENED task
    //     keeps it, and that task is withheld from the candidate pool below
    //     (never stolen INTO the pool), independent of pickup_lock_dist;
    // (c) an excluded agent with an OPENED task (idx_next_loc > 0) was already
    //     framework-locked and keeps finishing per the existing cap policy;
    // (d) tasks released by NON-excluded agents remain available to the
    //     non-excluded fleet.
    // DEFAULT-EMPTY == ZERO behavior change: every consultation below reduces
    // to the legacy code path when the set is empty (byte-identical schedules).
    // NOTE: BatchPreopenRematch (WIP subclass) declares its own same-named
    // member which HIDES this one, so the batch pipeline keeps consulting its
    // member and this one stays empty there -- batch behavior is unchanged.
    std::unordered_set<int> excluded_agents;

    // Inert optional-mode weights (0/false; kept verbatim for a faithful switch).
    double convex_strength = 0.0;
    double basin_weight = 0.0;
    double queue_weight = 0.0;
    double temporal_weight = 0.0;
    double junction_weight = 0.0;
    double uturn_penalty = 0.0;
    bool strict_short = false;
    double short_keep_ratio = 1.0;

    // Build oracle + topology ONCE per (env identity, min_bottleneck_cells) and
    // size loads; same-identity repeat is a no-op. Never rebuild per window.
    void ensure_init(SharedEnvironment* env) {
        if (env == nullptr) return;
        const Identity id{env, env->rows, env->cols, env->map.size(),
                          min_bottleneck_cells};
        env_ = env;
        if (initialized_ && built_ == id) return;

        oracle_.reset(env, kOracleSourceBudget, 0);
        frozen_exact_tables_.clear();
        topology_.build(env, min_bottleneck_cells);

        corridor_load_.assign(topology_.corridors().size(), {0, 0});
        corridor_time_load_.assign(topology_.corridors().size(), {});
        corridor_observed_queue_.assign(topology_.corridors().size(), 0);

        int region_count = 0;
        for (int r : topology_.region_ids()) region_count = std::max(region_count, r + 1);
        region_agent_load_.assign(region_count, 0);
        region_free_cells_.assign(region_count, 0);
        region_escape_capacity_.assign(region_count, 0);
        region_observed_queue_.assign(region_count, 0);
        junction_load_.assign(env->map.size(), 0);

        for (int loc = 0; loc < static_cast<int>(topology_.region_ids().size()); ++loc) {
            const int r = topology_.region_of(loc);
            if (r >= 0) ++region_free_cells_[r];
        }
        for (const CorridorInfo& corridor : topology_.corridors()) {
            if (!topology_.is_bottleneck(corridor.id)) continue;
            const int ra = region_for_location(corridor.endpoint_a);
            const int rb = region_for_location(corridor.endpoint_b);
            if (ra >= 0 && ra < static_cast<int>(region_escape_capacity_.size())) {
                ++region_escape_capacity_[ra];
            }
            if (rb >= 0 && rb < static_cast<int>(region_escape_capacity_.size()) && rb != ra) {
                ++region_escape_capacity_[rb];
            }
        }

        previous_locations_.assign(env->num_of_agents, -1);
        stalled_plan_calls_.assign(env->num_of_agents, 0);
        for (int i = 0; i < env->num_of_agents &&
             i < static_cast<int>(env->curr_states.size()); ++i) {
            previous_locations_[i] = env->curr_states[i].location;
        }

        built_ = id;
        initialized_ = true;
    }

    // ATOMIC: computes on a COPY, swaps in only if finished within `endtime`.
    void rematch(SharedEnvironment* env, std::vector<int>& sched, TimePoint endtime) {
        if (env == nullptr) return;
        const int configured_threads = PreopenBatchGate::batch_threads();
        if (configured_threads > 0) parallel_threads = configured_threads;
        ensure_init(env);
        last_worker_count_ = 0;
        last_cost_worker_count_ = 0;
        last_prewarm_worker_count_ = 0;
        last_prewarm_source_count_ = 0;
        last_prewarm_cached_source_count_ = 0;
        last_prewarm_new_source_count_ = 0;
        last_batch_agent_count_ = 0;
        reset_chain_stats();
        const std::vector<int> original = sched;
        std::vector<int> work = original;
        ++stat_windows_;
        if (compute_rematch(work, endtime)) {
            work = merge_framework_completions(original, sched, work);
            int ch = 0;
            for (std::size_t i = 0; i < sched.size() && i < work.size(); ++i)
                if (sched[i] != work[i]) ++ch;
            stat_changes_ += ch;
            ++stat_applied_;
            sched.swap(work);
        } else {
            ++stat_aborts_;  // deadline breach: whole window discarded
        }
        if (parallel_threads > 1 && last_chain_count_ > 0 &&
            !parallel_mode_emitted_) {
            parallel_mode_emitted_ = true;
            std::fprintf(stderr,
                "[PREOPEN_REMATCH:MODE] assignment_sa=1 depth=%d threads=%d "
                "agents=%d batch_agents=%d cost_workers=%d full_clones=%d "
                "reference_clones=%d chains=%d transitions=%d accepts=%d initial_unique=%d "
                "assignment_unique=%d prewarm_cached=%d prewarm_new=%d\n",
                last_chain_depth(), parallel_threads,
                env->num_of_agents, last_batch_agent_count_,
                last_cost_worker_count_, last_full_clone_count_,
                last_reference_clone_count_, last_chain_count_,
                last_chain_transitions_, last_chain_accepts_,
                last_unique_initial_assignments_,
                last_unique_assignments_, last_prewarm_cached_source_count_,
                last_prewarm_new_source_count_);
        }
        if (stat_windows_ % 200 == 0) {
            std::fprintf(stderr,
                "[PREOPEN_REMATCH:STATS] win=%d applied=%d aborted=%d changes=%d "
                "workers=%d workers_max=%d batch_agents=%d cost_workers=%d "
                "full_clones=%d reference_clones=%d chains=%d transitions=%d accepts=%d "
                "initial_unique=%d assignment_unique=%d prewarm_cached=%d "
                "prewarm_new=%d assignment_sa=1\n",
                stat_windows_, stat_applied_, stat_aborts_, stat_changes_,
                last_worker_count_, max_worker_count_, last_batch_agent_count_,
                last_cost_worker_count_, last_full_clone_count_,
                last_reference_clone_count_, last_chain_count_,
                last_chain_transitions_, last_chain_accepts_,
                last_unique_initial_assignments_,
                last_unique_assignments_, last_prewarm_cached_source_count_,
                last_prewarm_new_source_count_);
        }
    }

    int stat_windows_ = 0, stat_applied_ = 0, stat_aborts_ = 0, stat_changes_ = 0;

// Behaviour-neutral promotion (private -> protected): the parallel batch
// subclass (preopen_batch.h, BatchPreopenRematch) reuses these primitives
// (oracle_, env_, collect_*, hungarian_min_assignment, past_deadline, the
// config knobs). No external code accessed these members, so widening from
// private to protected changes no behaviour and no ABI the tests depend on.
protected:
    static constexpr int kTemporalBins = 4;
    static constexpr int kDeadlinePollStride = 16;
    static constexpr int kAssignmentCommitReserveMs = 5;
    static constexpr std::size_t kOracleSourceBudget = 1024U;

    struct Identity {
        const SharedEnvironment* env = nullptr;
        int rows = -1;
        int cols = -1;
        std::size_t cells = 0;
        int min_bottleneck = -1;
        bool operator==(const Identity& o) const {
            return env == o.env && rows == o.rows && cols == o.cols &&
                   cells == o.cells && min_bottleneck == o.min_bottleneck;
        }
    };

    static bool past_deadline(TimePoint endtime) {
        return std::chrono::steady_clock::now() > endtime;
    }

    struct AgentBatch {
        int total_agents = 0;
        int next_cursor = 0;
        bool limited = false;
    };

    static AgentBatch select_agent_batch(std::vector<int>& agents,
                                         int batch_limit, int cursor) {
        AgentBatch selection;
        selection.total_agents = static_cast<int>(agents.size());
        if (batch_limit <= 0 || selection.total_agents <= batch_limit) {
            return selection;
        }

        const int start = ((cursor % selection.total_agents) +
                           selection.total_agents) % selection.total_agents;
        std::vector<int> selected;
        selected.reserve(static_cast<std::size_t>(batch_limit));
        for (int index = 0; index < batch_limit; ++index) {
            selected.push_back(agents[(start + index) % selection.total_agents]);
        }
        agents = std::move(selected);
        selection.next_cursor = (start + batch_limit) % selection.total_agents;
        selection.limited = true;
        return selection;
    }

    int nearest_agent_manhattan(int task_id,
                                const std::vector<int>& agents) const {
        const auto task = env_->task_pool.find(task_id);
        if (task == env_->task_pool.end() || task->second.locations.empty()) {
            return kInfDistance;
        }
        const int pickup = task->second.locations[0];
        int best = kInfDistance;
        for (int agent_id : agents) {
            if (agent_id < 0 ||
                agent_id >= static_cast<int>(env_->curr_states.size())) {
                continue;
            }
            best = std::min(best, manhattan(
                env_, env_->curr_states[agent_id].location, pickup));
        }
        return best;
    }

    void select_task_batch(std::vector<int>& tasks,
                           const std::vector<int>& agents,
                           const std::vector<int>& old_assignment,
                           int batch_limit) const {
        if (batch_limit <= 0 ||
            static_cast<int>(tasks.size()) <= batch_limit) return;

        std::unordered_set<int> available(tasks.begin(), tasks.end());
        std::unordered_set<int> selected_ids;
        std::vector<int> selected;
        selected.reserve(static_cast<std::size_t>(batch_limit));
        for (int agent_id : agents) {
            const int old_task = old_assignment[agent_id];
            if (old_task >= 0 && available.count(old_task) != 0 &&
                selected_ids.insert(old_task).second) {
                selected.push_back(old_task);
            }
        }

        std::vector<std::pair<int, int>> ranked;
        ranked.reserve(tasks.size());
        for (int task_id : tasks) {
            if (selected_ids.count(task_id) == 0) {
                ranked.emplace_back(nearest_agent_manhattan(task_id, agents),
                                    task_id);
            }
        }
        std::sort(ranked.begin(), ranked.end());
        for (const auto& candidate : ranked) {
            if (static_cast<int>(selected.size()) >= batch_limit) break;
            selected.push_back(candidate.second);
        }
        std::sort(selected.begin(), selected.end());
        tasks = std::move(selected);
    }

    static void commit_agent_batch(const AgentBatch& selection,
                                   int* rotation_cursor) {
        if (rotation_cursor != nullptr && selection.limited) {
            *rotation_cursor = selection.next_cursor;
        }
    }

    // LORR_PREOPEN_EXTW (float) env override; parsed once, wins over the member.
    static bool has_env_extw() {
        static const bool present = [] {
            const char* p = std::getenv("LORR_PREOPEN_EXTW");
            return p != nullptr && *p != '\0';
        }();
        return present;
    }
    static double env_extw() {
        static const double v = [] {
            const char* p = std::getenv("LORR_PREOPEN_EXTW");
            return (p != nullptr && *p != '\0') ? std::atof(p) : 0.0;
        }();
        return v;
    }
    double effective_externality_weight() const {
        return has_env_extw() ? env_extw() : externality_weight;
    }

    // ---- ported: dynamic_preopen_rematch (ref:1417) on a COPY, deadline-guarded.
    // true (=> `work` holds a full new assignment) iff finished within `endtime`.
    bool compute_rematch(std::vector<int>& work, TimePoint endtime) {
        return compute_rematch(work, endtime, 0, nullptr);
    }

    bool compute_rematch(std::vector<int>& work, TimePoint endtime,
                         int batch_limit, int* rotation_cursor) {
        if (past_deadline(endtime)) return false;

        std::vector<int> agents = collect_reoptimizable_agents(work);
        // R1: subtract the caller-populated exclusion set (capped agents) so an
        // excluded agent is neither released nor rematched. Empty set => no-op.
        if (!excluded_agents.empty()) {
            agents.erase(std::remove_if(agents.begin(), agents.end(),
                [&](int a) { return excluded_agents.count(a) != 0; }),
                agents.end());
        }
        if (agents.empty()) return true;
        const AgentBatch agent_batch = select_agent_batch(
            agents, batch_limit,
            rotation_cursor != nullptr ? *rotation_cursor : 0);
        last_batch_agent_count_ = static_cast<int>(agents.size());

        std::vector<int> old_assignment(env_->num_of_agents, -1);
        for (int agent_id : agents) {
            if (agent_id < 0 || agent_id >= static_cast<int>(work.size())) continue;
            old_assignment[agent_id] = work[agent_id];
            work[agent_id] = -1;
        }

        std::vector<int> tasks = collect_all_unopened_tasks();
        // Withhold unopened tasks still held by pickup-locked agents (not released
        // above) so the Hungarian cannot double-assign them (duplicate schedule
        // error). Opened tasks are already excluded by collect_all_unopened_tasks.
        // R1: an EXCLUDED agent's unopened task also stays in `work` (never
        // released), so the withholding must run whenever the exclusion set is
        // populated too -- otherwise a capped holder's task could be double-
        // assigned when pickup_lock_dist == 0. Empty set => legacy condition.
        if (pickup_lock_dist > 0 || !excluded_agents.empty() ||
            agent_batch.limited) {
            std::unordered_set<int> held;
            for (int t : work) if (t >= 0) held.insert(t);
            if (!held.empty()) {
                tasks.erase(std::remove_if(tasks.begin(), tasks.end(),
                    [&](int t) { return held.count(t) != 0; }), tasks.end());
            }
        }
        filter_strict_short_tasks(tasks);
        select_task_batch(tasks, agents, old_assignment, batch_limit);
        if (tasks.empty()) {
            commit_agent_batch(agent_batch, rotation_cursor);
            return true;
        }

        update_observed_queue_feedback();
        const std::vector<int> prewarm_tasks =
            collect_candidate_and_background_tasks(tasks, work);
        if (!prepare_parallel_cost_tables(prewarm_tasks, endtime)) return false;
        if (!reset_loads(work, endtime)) return false;

        const int num_agents = static_cast<int>(agents.size());
        const int num_tasks = static_cast<int>(tasks.size());
        const int num_cols = num_tasks + num_agents;
        const double blocked = 1.0e12;
        const double dummy = 1.0e11;

        std::unordered_map<int, int> task_col;
        task_col.reserve(tasks.size() * 2U + 1U);
        for (int j = 0; j < num_tasks; ++j) task_col[tasks[j]] = j;

        std::vector<std::vector<double>> cost(num_agents, std::vector<double>(num_cols, blocked));
        const int keep_k = std::max(1, candidate_k);

        if (!build_cost_rows(agents, tasks, old_assignment, task_col, keep_k,
                             blocked, dummy, cost, endtime)) {
            return false;
        }

        if (past_deadline(endtime)) return false;  // before the Hungarian
        std::vector<int> chosen;
        if (parallel_threads <= 1) {
            chosen = hungarian_min_assignment(cost);
        } else if (!solve_parallel_assignment(cost, chosen, endtime)) {
            return false;
        }
        if (past_deadline(endtime)) return false;  // before apply

        std::unordered_set<int> claimed;
        claimed.reserve(tasks.size() * 2U + 1U);
        for (int row = 0; row < num_agents; ++row) {
            const int agent_id = agents[row];
            const int col = row < static_cast<int>(chosen.size()) ? chosen[row] : -1;
            if (col < 0 || col >= num_tasks || cost[row][col] >= blocked / 2.0) continue;
            const int task_id = tasks[col];
            if (!claimed.insert(task_id).second) continue;
            work[agent_id] = task_id;
        }

        if (!strict_short) {  // conservative: keep an unclaimed old unopened task
            for (int agent_id : agents) {
                if (work[agent_id] >= 0) continue;
                const int old_task = old_assignment[agent_id];
                if (old_task < 0 || claimed.find(old_task) != claimed.end()) continue;
                const auto it = env_->task_pool.find(old_task);
                if (it == env_->task_pool.end() ||
                    it->second.idx_next_loc != 0 ||
                    it->second.t_completed >= 0 ||
                    it->second.locations.empty()) continue;
                work[agent_id] = old_task;
                claimed.insert(old_task);
            }
        }
        commit_agent_batch(agent_batch, rotation_cursor);
        return true;
    }

    void reset_chain_stats() {
        last_full_clone_count_ = 0;
        last_reference_clone_count_ = 0;
        last_chain_count_ = 0;
        last_chain_transitions_ = 0;
        last_chain_accepts_ = 0;
        last_unique_initial_assignments_ = 0;
        last_unique_assignments_ = 0;
    }

    std::vector<assignment_anneal::ChainResult> run_assignment_clones(
        const std::vector<std::vector<double>>& cost,
        int clone_count, int transition_count, TimePoint deadline) const {
        std::vector<assignment_anneal::ChainResult> results(
            static_cast<std::size_t>(clone_count));
        const std::vector<int> shared_columns =
            assignment_anneal::shared_feasible_columns(cost);
        std::vector<std::thread> clones;
        clones.reserve(static_cast<std::size_t>(clone_count));
        for (int clone_index = 0; clone_index < clone_count; ++clone_index) {
            clones.emplace_back([&, clone_index] {
                const std::uint32_t seed = assignment_anneal::chain_seed(
                    stat_windows_, clone_index);
                if (clone_index == 0 &&
                    assignment_anneal::uses_reference_clone(cost.size())) {
                    const std::vector<int> reference =
                        assignment_anneal::hungarian_assignment_until(
                            cost, deadline);
                    if (!reference.empty()) {
                        results[0] = assignment_anneal::run_chain(
                            cost, reference, seed, transition_count, deadline);
                    }
                    return;
                }
                results[static_cast<std::size_t>(clone_index)] =
                    assignment_anneal::run_full_clone(
                        cost, seed, transition_count, deadline,
                        &shared_columns);
            });
        }
        for (std::thread& clone : clones) clone.join();
        return results;
    }

    void record_assignment_clone_stats(
        const std::vector<assignment_anneal::ChainResult>& results,
        bool reference_requested) {
        if (reference_requested && !results.empty() &&
            !results.front().visited_hashes.empty() &&
            std::isfinite(results.front().best_energy)) {
            last_reference_clone_count_ = 1;
        }
        for (const assignment_anneal::ChainResult& result : results) {
            if (!result.visited_hashes.empty() &&
                std::isfinite(result.best_energy)) {
                ++last_full_clone_count_;
            }
            last_chain_transitions_ += result.transitions;
            last_chain_accepts_ += result.accepts;
        }
        last_chain_count_ = last_full_clone_count_;
        last_worker_count_ = std::max(last_worker_count_,
                                      last_full_clone_count_);
        max_worker_count_ = std::max(max_worker_count_, last_worker_count_);
        last_unique_assignments_ =
            assignment_anneal::unique_assignment_count(results);
        last_unique_initial_assignments_ =
            assignment_anneal::unique_initial_assignment_count(results);
    }

    bool solve_parallel_assignment(
        const std::vector<std::vector<double>>& cost,
        std::vector<int>& assignment, TimePoint endtime) {
        if (cost.size() < 2U) return false;
        const int clone_count = std::max(2, parallel_threads);
        const int transition_count =
            assignment_anneal::transition_count_for_rows(cost.size());
        const TimePoint search_deadline = endtime -
            std::chrono::milliseconds(kAssignmentCommitReserveMs);
        const std::vector<assignment_anneal::ChainResult> results =
            run_assignment_clones(cost, clone_count, transition_count,
                                  search_deadline);
        record_assignment_clone_stats(
            results, assignment_anneal::uses_reference_clone(cost.size()));
        if (past_deadline(endtime)) return false;

        const assignment_anneal::ChainResult* best =
            assignment_anneal::best_chain(results);
        if (best == nullptr) return false;
        assignment = best->best_assignment;
        return !assignment.empty();
    }

    bool build_cost_row(
        int row, const std::vector<int>& agents, const std::vector<int>& tasks,
        const std::vector<int>& old_assignment,
        const std::unordered_map<int, int>& task_col, int keep_k,
        double blocked, double dummy, std::vector<double>& cost_row,
        DistanceOracle& distance_oracle, TimePoint endtime) {
        const int agent_id = agents[row];
        const int old_task = old_assignment[agent_id];
        std::vector<std::pair<float, int>> ranked;
        ranked.reserve(tasks.size());
        for (int task_index = 0;
             task_index < static_cast<int>(tasks.size()); ++task_index) {
            if (task_index % kDeadlinePollStride == 0 &&
                past_deadline(endtime)) {
                return false;
            }
            const int task_id = tasks[task_index];
            ranked.emplace_back(
                exact_task_cost_with(distance_oracle, agent_id, task_id), task_id);
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto& left,
                                                   const auto& right) {
            if (left.first != right.first) return left.first < right.first;
            return left.second < right.second;
        });

        std::unordered_set<int> candidates;
        candidates.reserve(static_cast<std::size_t>(keep_k) * 2U + 3U);
        for (int index = 0;
             index < keep_k && index < static_cast<int>(ranked.size()); ++index) {
            if (ranked[index].first < kLargeCost / 2.0f) {
                candidates.insert(ranked[index].second);
            }
        }
        if (old_task >= 0 && task_col.find(old_task) != task_col.end()) {
            candidates.insert(old_task);
        }

        for (int task_id : candidates) {
            if (past_deadline(endtime)) return false;
            const auto column = task_col.find(task_id);
            if (column == task_col.end()) continue;
            const double value = rematch_pair_cost_with(
                distance_oracle, agent_id, task_id, old_task);
            if (value < blocked / 2.0) cost_row[column->second] = value;
        }
        for (int column = static_cast<int>(tasks.size());
             column < static_cast<int>(cost_row.size()); ++column) {
            cost_row[column] = dummy + static_cast<double>(row) * 1.0e-6;
        }
        return true;
    }

    bool build_cost_rows(
        const std::vector<int>& agents, const std::vector<int>& tasks,
        const std::vector<int>& old_assignment,
        const std::unordered_map<int, int>& task_col, int keep_k,
        double blocked, double dummy, std::vector<std::vector<double>>& cost,
        TimePoint endtime) {
        last_worker_count_ = 0;
        const int worker_count = std::min(
            std::max(1, parallel_threads), static_cast<int>(agents.size()));
        if (worker_count <= 1) {
            for (int row = 0; row < static_cast<int>(agents.size()); ++row) {
                if (past_deadline(endtime)) return false;
                if (!build_cost_row(row, agents, tasks, old_assignment,
                                    task_col, keep_k, blocked, dummy,
                                    cost[row], oracle_, endtime)) {
                    return false;
                }
            }
            last_cost_worker_count_ = agents.empty() ? 0 : 1;
            last_worker_count_ = last_cost_worker_count_;
            max_worker_count_ = std::max(max_worker_count_, last_worker_count_);
            return true;
        }

        std::atomic<bool> deadline_missed{false};
        std::atomic<int> workers_used{0};
        std::vector<std::thread> workers;
        workers.reserve(static_cast<std::size_t>(worker_count));
        for (int worker = 0; worker < worker_count; ++worker) {
            workers.emplace_back([&, worker] {
                bool processed_row = false;
                for (int row = worker;
                     row < static_cast<int>(agents.size());
                     row += worker_count) {
                    if (deadline_missed.load(std::memory_order_relaxed) ||
                        past_deadline(endtime)) {
                        deadline_missed.store(true, std::memory_order_relaxed);
                        break;
                    }
                    processed_row = true;
                    if (!build_cost_row(
                            row, agents, tasks, old_assignment, task_col,
                            keep_k, blocked, dummy, cost[row], oracle_, endtime)) {
                        deadline_missed.store(true, std::memory_order_relaxed);
                        break;
                    }
                }
                if (processed_row) {
                    workers_used.fetch_add(1, std::memory_order_relaxed);
                }
            });
        }
        for (std::thread& worker : workers) worker.join();
        last_cost_worker_count_ = workers_used.load(std::memory_order_relaxed);
        last_worker_count_ = last_cost_worker_count_;
        max_worker_count_ = std::max(max_worker_count_, last_worker_count_);
        return !deadline_missed.load(std::memory_order_relaxed);
    }

    struct ExactTableBuild {
        std::vector<std::vector<int>> tables;
        int workers_used = 0;
        bool failed = false;
    };

    struct BackgroundProfileBuild {
        std::vector<TaskRouteProfile> profiles;
        int workers_used = 0;
        bool failed = false;
    };

    static std::vector<int> collect_candidate_and_background_tasks(
        const std::vector<int>& candidates,
        const std::vector<int>& schedule) {
        std::vector<int> tasks = candidates;
        tasks.reserve(candidates.size() + schedule.size());
        for (int task_id : schedule) {
            if (task_id >= 0) tasks.push_back(task_id);
        }
        std::sort(tasks.begin(), tasks.end());
        tasks.erase(std::unique(tasks.begin(), tasks.end()), tasks.end());
        return tasks;
    }

    std::vector<int> collect_prewarm_sources(
        const std::vector<int>& tasks) const {
        std::vector<int> sources;
        for (int task_id : tasks) {
            const auto task = env_->task_pool.find(task_id);
            if (task == env_->task_pool.end()) continue;
            const int begin = std::max(0, task->second.idx_next_loc);
            for (int index = begin;
                 index < static_cast<int>(task->second.locations.size());
                 ++index) {
                sources.push_back(task->second.locations[index]);
            }
        }
        std::sort(sources.begin(), sources.end());
        sources.erase(std::unique(sources.begin(), sources.end()), sources.end());
        return sources;
    }

    std::vector<int> prune_and_find_missing_sources(
        const std::vector<int>& sources) {
        const std::unordered_set<int> required_sources(
            sources.begin(), sources.end());
        for (auto table = frozen_exact_tables_.begin();
             table != frozen_exact_tables_.end();) {
            if (required_sources.count(table->first) == 0U) {
                table = frozen_exact_tables_.erase(table);
            } else {
                ++table;
            }
        }

        std::vector<int> missing_sources;
        missing_sources.reserve(sources.size());
        for (int source : sources) {
            if (frozen_exact_tables_.count(source) != 0U) {
                ++last_prewarm_cached_source_count_;
            } else {
                missing_sources.push_back(source);
            }
        }
        return missing_sources;
    }

    ExactTableBuild build_missing_exact_tables(
        const std::vector<int>& missing_sources, TimePoint endtime) const {
        const int worker_count = std::min(
            std::max(1, parallel_threads),
            static_cast<int>(missing_sources.size()));
        ExactTableBuild build;
        build.tables.resize(missing_sources.size());
        std::atomic<std::size_t> next_source{0};
        std::atomic<bool> failed{false};
        std::atomic<int> workers_used{0};
        std::vector<std::thread> workers;
        workers.reserve(static_cast<std::size_t>(worker_count));
        for (int worker = 0; worker < worker_count; ++worker) {
            workers.emplace_back([&] {
                bool processed_source = false;
                while (!failed.load(std::memory_order_relaxed)) {
                    const std::size_t index =
                        next_source.fetch_add(1, std::memory_order_relaxed);
                    if (index >= missing_sources.size()) break;
                    if (past_deadline(endtime)) {
                        failed.store(true, std::memory_order_relaxed);
                        break;
                    }
                    processed_source = true;
                    build.tables[index] =
                        oracle_.exact_table(missing_sources[index]);
                    if (build.tables[index].empty()) {
                        failed.store(true, std::memory_order_relaxed);
                        break;
                    }
                }
                if (processed_source) {
                    workers_used.fetch_add(1, std::memory_order_relaxed);
                }
            });
        }
        for (std::thread& worker : workers) worker.join();
        build.workers_used = workers_used.load(std::memory_order_relaxed);
        build.failed = failed.load(std::memory_order_relaxed);
        return build;
    }

    int commit_exact_tables(const std::vector<int>& missing_sources,
                            std::vector<std::vector<int>> tables) {
        int committed = 0;
        frozen_exact_tables_.reserve(
            frozen_exact_tables_.size() + missing_sources.size());
        for (std::size_t index = 0; index < missing_sources.size(); ++index) {
            if (tables[index].empty()) continue;
            frozen_exact_tables_.emplace(missing_sources[index],
                                         std::move(tables[index]));
            ++committed;
        }
        return committed;
    }

    bool prepare_parallel_cost_tables(const std::vector<int>& tasks,
                                      TimePoint endtime) {
        last_prewarm_worker_count_ = 0;
        last_prewarm_cached_source_count_ = 0;
        last_prewarm_new_source_count_ = 0;
        if (parallel_threads <= 1 || !oracle_.exact_enabled()) {
            last_prewarm_source_count_ = 0;
            oracle_.set_frozen_tables(nullptr);
            return true;
        }

        const std::vector<int> sources = collect_prewarm_sources(tasks);
        last_prewarm_source_count_ = static_cast<int>(sources.size());
        const std::vector<int> missing_sources =
            prune_and_find_missing_sources(sources);
        oracle_.set_frozen_tables(&frozen_exact_tables_);
        if (missing_sources.empty()) return true;

        ExactTableBuild build = build_missing_exact_tables(
            missing_sources, endtime);
        last_prewarm_worker_count_ = build.workers_used;
        last_prewarm_new_source_count_ = commit_exact_tables(
            missing_sources, std::move(build.tables));
        oracle_.set_frozen_tables(&frozen_exact_tables_);
        return last_prewarm_new_source_count_ ==
            static_cast<int>(missing_sources.size()) && !build.failed &&
            !past_deadline(endtime);
    }

    // ---- ported: collect_reoptimizable_agents (ref:708). Free agents + UNOPENED-
    // task holders (idx_next_loc==0); opened (idx_next_loc>0) is framework-locked.
    std::vector<int> collect_reoptimizable_agents(const std::vector<int>& proposed_schedule) {
        std::vector<int> agents;
        agents.reserve(env_->num_of_agents);
        for (int i = 0; i < env_->num_of_agents; ++i) {
            const int task_id = i < static_cast<int>(proposed_schedule.size())
                ? proposed_schedule[i]
                : -1;
            if (task_id < 0) {
                agents.push_back(i);
                continue;
            }
            const auto it = env_->task_pool.find(task_id);
            if (it == env_->task_pool.end() ||
                it->second.t_completed >= 0 ||
                it->second.locations.empty() ||
                it->second.idx_next_loc >=
                    static_cast<int>(it->second.locations.size())) {
                agents.push_back(i);  // stale holder must be cleared, never pickup-locked
                continue;
            }
            if (it->second.idx_next_loc != 0) continue;
            // Pickup-lock: an agent about to reach its pickup is executor-committed
            // (it opens the task before a reassignment can take effect), so keep it
            // rather than churn it into "already opened/finished" schedule errors.
            if (pickup_lock_dist > 0 && !it->second.locations.empty() &&
                i < static_cast<int>(env_->curr_states.size())) {
                const bool pickup_locked = within_grid_distance(
                    env_, it->second.locations[0],
                    env_->curr_states[i].location, pickup_lock_dist);
                if (pickup_locked) continue;
            }
            agents.push_back(i);
        }
        return agents;
    }

    // ---- ported: collect_all_unopened_tasks (ref:751) ----------------------
    std::vector<int> collect_all_unopened_tasks() const {
        std::vector<int> tasks;
        tasks.reserve(env_->task_pool.size());
        for (const auto& kv : env_->task_pool) {
            const int task_id = kv.first;
            const Task& task = kv.second;
            if (task.t_completed >= 0 || task.idx_next_loc != 0 || task.locations.empty()) continue;
            tasks.push_back(task_id);
        }
        std::sort(tasks.begin(), tasks.end());
        return tasks;
    }

    // ---- ported: task_tail_distance (ref:766). Used only by the inert filter.
    int task_tail_distance(int task_id) {
        const auto it = env_->task_pool.find(task_id);
        if (it == env_->task_pool.end()) return kInfDistance;
        const Task& task = it->second;
        if (task.locations.empty()) return kInfDistance;

        const int begin = std::max(0, task.idx_next_loc);
        if (begin >= static_cast<int>(task.locations.size()) - 1) return 0;

        long long tail = 0;
        for (int idx = begin + 1; idx < static_cast<int>(task.locations.size()); ++idx) {
            const int d = oracle_.distance(task.locations[idx - 1], task.locations[idx]);
            if (d >= kInfDistance) return kInfDistance;
            tail += d;
            if (tail >= static_cast<long long>(kInfDistance)) return kInfDistance;
        }
        return static_cast<int>(tail);
    }

    // ---- ported: uturn_penalty_cost (ref:786). Inert (uturn_penalty=0 -> 0).
    double uturn_penalty_cost(int agent_id, int task_id) {
        return uturn_penalty_cost_with(oracle_, agent_id, task_id);
    }

    double uturn_penalty_cost_with(DistanceOracle& distance_oracle,
                                   int agent_id, int task_id) {
        if (uturn_penalty <= 0.0 ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(env_->curr_states.size())) {
            return 0.0;
        }

        const auto it = env_->task_pool.find(task_id);
        if (it == env_->task_pool.end()) return 0.0;
        const Task& task = it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size())) {
            return 0.0;
        }

        const State& state = env_->curr_states[agent_id];
        if (state.counter.count > 0) return 0.0;

        const int source = state.location;
        const int target = task.locations[task.idx_next_loc];
        if (source == target) return 0.0;

        const std::vector<int> path =
            distance_oracle.shortest_path(source, target);
        if (path.size() < 2U) return 0.0;

        const int delta = path[1] - path[0];
        int desired = -1;
        if (delta == 1) desired = 0;
        else if (delta == env_->cols) desired = 1;
        else if (delta == -1) desired = 2;
        else if (delta == -env_->cols) desired = 3;
        if (desired < 0) return 0.0;

        const int orientation = ((state.orientation % 4) + 4) % 4;
        return desired == ((orientation + 2) % 4) ? uturn_penalty : 0.0;
    }

    // ---- ported: filter_strict_short_tasks (ref:825). Inert (strict_short=false).
    void filter_strict_short_tasks(std::vector<int>& task_ids) {
        if (!strict_short || task_ids.size() < 2U) return;

        std::vector<std::pair<int, int>> ranked;
        ranked.reserve(task_ids.size());
        for (int task_id : task_ids) {
            ranked.emplace_back(task_tail_distance(task_id), task_id);
        }
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
            if (a.first != b.first) return a.first < b.first;
            return a.second < b.second;
        });

        const double ratio = std::max(0.05, std::min(1.0, short_keep_ratio));
        const std::size_t keep = std::max<std::size_t>(
            1U,
            static_cast<std::size_t>(std::ceil(ratio * static_cast<double>(ranked.size()))));

        std::unordered_set<int> allowed;
        allowed.reserve(keep * 2U + 1U);
        for (std::size_t i = 0; i < keep && i < ranked.size(); ++i) {
            if (ranked[i].first < kInfDistance) allowed.insert(ranked[i].second);
        }

        task_ids.erase(
            std::remove_if(task_ids.begin(), task_ids.end(), [&](int task_id) {
                return allowed.find(task_id) == allowed.end();
            }),
            task_ids.end());
        std::sort(task_ids.begin(), task_ids.end());
    }

    // ---- ported: exact_task_cost (ref:858) ---------------------------------
    float exact_task_cost(int agent_id, int task_id) {
        return exact_task_cost_with(oracle_, agent_id, task_id);
    }

    float exact_task_cost_with(DistanceOracle& distance_oracle,
                               int agent_id, int task_id) {
        auto it = env_->task_pool.find(task_id);
        if (it == env_->task_pool.end() ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(env_->curr_states.size())) {
            return kLargeCost;
        }

        const Task& task = it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size())) {
            return kLargeCost;
        }

        int current = env_->curr_states[agent_id].location;
        long long pickup = 0;
        long long tail = 0;

        for (int idx = task.idx_next_loc;
             idx < static_cast<int>(task.locations.size());
             ++idx) {
            const int d = distance_oracle.distance(
                task.locations[idx], current);  // stable-source key
            if (d >= kInfDistance) return kLargeCost;
            if (idx == task.idx_next_loc) pickup = d;
            else tail += d;
            if (pickup + tail >= static_cast<long long>(kInfDistance)) return kLargeCost;
            current = task.locations[idx];
        }

        const double weighted = static_cast<double>(pickup)
            + tail_weight * static_cast<double>(tail)
            + uturn_penalty_cost_with(distance_oracle, agent_id, task_id);
        if (!std::isfinite(weighted) || weighted >= static_cast<double>(kInfDistance)) {
            return kLargeCost;
        }
        return static_cast<float>(weighted);
    }

    // ---- ported: rematch_pair_cost (ref:897). pickup + extw*price + margin.
    double rematch_pair_cost(int agent_id, int task_id, int old_task_id) {
        return rematch_pair_cost_with(oracle_, agent_id, task_id, old_task_id);
    }

    double rematch_pair_cost_with(DistanceOracle& distance_oracle,
                                  int agent_id, int task_id,
                                  int old_task_id) {
        const double direct = static_cast<double>(
            exact_task_cost_with(distance_oracle, agent_id, task_id));
        if (!std::isfinite(direct) || direct >= static_cast<double>(kLargeCost) / 2.0) {
            return static_cast<double>(kLargeCost);
        }

        TaskRouteProfile profile =
            build_route_profile_with(distance_oracle, agent_id, task_id);
        if (profile.distance >= kLargeCost / 2.0f) {
            return static_cast<double>(kLargeCost);
        }

        double score = direct + effective_externality_weight() * marginal_cost(profile);
        if (old_task_id >= 0 && task_id != old_task_id) {
            score += switch_margin;
        }
        return std::isfinite(score) ? score : static_cast<double>(kLargeCost);
    }

    // ---- ported: region_for_location (ref:917) -----------------------------
    int region_for_location(int loc) const {
        int r = topology_.region_of(loc);
        if (r >= 0) return r;
        for (int nxt : neighbors(env_, loc)) {
            r = topology_.region_of(nxt);
            if (r >= 0) return r;
        }
        return -1;
    }

    // ---- ported: build_route_profile (ref:928) -----------------------------
    TaskRouteProfile build_route_profile(int agent_id, int task_id) {
        return build_route_profile_with(oracle_, agent_id, task_id);
    }

    TaskRouteProfile build_route_profile_with(DistanceOracle& distance_oracle,
                                               int agent_id, int task_id) {
        TaskRouteProfile out;
        auto it = env_->task_pool.find(task_id);
        if (it == env_->task_pool.end() ||
            agent_id < 0 ||
            agent_id >= static_cast<int>(env_->curr_states.size())) {
            return out;
        }

        const Task& task = it->second;
        int current = env_->curr_states[agent_id].location;
        long long total = 0;
        long long pickup = 0;
        long long tail = 0;
        int eta = 0;
        int last_cid = -1;
        int last_sign = 0;

        for (int idx = task.idx_next_loc;
             idx < static_cast<int>(task.locations.size());
             ++idx) {
            const int target = task.locations[idx];
            const int d = distance_oracle.distance(
                target, current);  // stable-source key
            if (d >= kInfDistance) return out;
            total += d;
            if (idx == task.idx_next_loc) pickup = d;
            else tail += d;
            if (total >= static_cast<long long>(kInfDistance)) return out;

            const std::vector<int> path =
                distance_oracle.shortest_path(current, target);
            for (std::size_t i = 1; i < path.size(); ++i) {
                ++eta;
                const int cid = topology_.corridor_for_transition(path[i - 1], path[i]);
                if (!topology_.is_bottleneck(cid)) {
                    last_cid = -1;
                    last_sign = 0;
                    continue;
                }

                const int sign = topology_.movement_sign(path[i - 1], path[i], cid);
                if (sign == 0) continue;
                if (cid != last_cid || sign != last_sign) {
                    out.corridor.directed.push_back({cid, sign, eta});
                    ++out.corridor.bottleneck_crossings;
                    const CorridorInfo& corridor = topology_.corridors()[cid];
                    if (corridor.endpoint_a >= 0) out.junctions.push_back(corridor.endpoint_a);
                    if (corridor.endpoint_b >= 0) out.junctions.push_back(corridor.endpoint_b);
                    last_cid = cid;
                    last_sign = sign;
                }
            }
            current = target;
        }

        std::sort(out.junctions.begin(), out.junctions.end());
        out.junctions.erase(std::unique(out.junctions.begin(), out.junctions.end()), out.junctions.end());

        const double weighted_distance = static_cast<double>(pickup)
            + tail_weight * static_cast<double>(tail)
            + uturn_penalty_cost_with(distance_oracle, agent_id, task_id);
        out.distance = (!std::isfinite(weighted_distance) ||
                        weighted_distance >= static_cast<double>(kInfDistance))
            ? kLargeCost
            : static_cast<float>(weighted_distance);
        if (!task.locations.empty()) {
            out.destination_region = region_for_location(task.locations.back());
        }
        return out;
    }

    // ---- ported: update_observed_queue_feedback (ref:1000). Inert (queue_weight=0).
    void update_observed_queue_feedback() {
        std::fill(corridor_observed_queue_.begin(), corridor_observed_queue_.end(), 0);
        std::fill(region_observed_queue_.begin(), region_observed_queue_.end(), 0);

        if (previous_locations_.size() != static_cast<std::size_t>(env_->num_of_agents)) {
            previous_locations_.assign(env_->num_of_agents, -1);
            stalled_plan_calls_.assign(env_->num_of_agents, 0);
        }

        for (int i = 0; i < env_->num_of_agents &&
             i < static_cast<int>(env_->curr_states.size()); ++i) {
            const State& state = env_->curr_states[i];
            const bool delayed = state.delay.inDelay;
            if (!delayed && previous_locations_[i] == state.location) {
                stalled_plan_calls_[i] = std::min(8, stalled_plan_calls_[i] + 1);
            } else {
                stalled_plan_calls_[i] = 0;
            }

            int pressure = stalled_plan_calls_[i];
            if (!delayed && state.current_action == Action::W) pressure += 1;
            if (pressure > 0) {
                const int cid = topology_.corridor_of(state.location);
                if (topology_.is_bottleneck(cid) && cid < static_cast<int>(corridor_observed_queue_.size())) {
                    corridor_observed_queue_[cid] += pressure;
                }
                const int r = region_for_location(state.location);
                if (r >= 0 && r < static_cast<int>(region_observed_queue_.size())) {
                    region_observed_queue_[r] += pressure;
                }
            }
            previous_locations_[i] = state.location;
        }
    }

    BackgroundProfileBuild build_background_profiles(
        const std::vector<int>& proposed_schedule, TimePoint endtime) {
        BackgroundProfileBuild build;
        build.profiles.resize(proposed_schedule.size());
        const int worker_count = std::min(
            std::max(1, parallel_threads),
            static_cast<int>(proposed_schedule.size()));
        std::atomic<bool> failed{false};
        std::atomic<int> workers_used{0};
        std::vector<std::thread> workers;
        workers.reserve(static_cast<std::size_t>(worker_count));
        for (int worker = 0; worker < worker_count; ++worker) {
            workers.emplace_back([&, worker] {
                bool processed_profile = false;
                for (int agent = worker;
                     agent < static_cast<int>(proposed_schedule.size());
                     agent += worker_count) {
                    if (failed.load(std::memory_order_relaxed) ||
                        past_deadline(endtime)) {
                        failed.store(true, std::memory_order_relaxed);
                        break;
                    }
                    const int task_id = proposed_schedule[agent];
                    if (task_id < 0) continue;
                    processed_profile = true;
                    build.profiles[agent] =
                        build_route_profile(agent, task_id);
                }
                if (processed_profile) {
                    workers_used.fetch_add(1, std::memory_order_relaxed);
                }
            });
        }
        for (std::thread& worker : workers) worker.join();
        build.workers_used = workers_used.load(std::memory_order_relaxed);
        build.failed = failed.load(std::memory_order_relaxed);
        return build;
    }

    void clear_background_loads() {
        corridor_load_.assign(topology_.corridors().size(), {0, 0});
        corridor_time_load_.assign(topology_.corridors().size(), {});
        std::fill(region_agent_load_.begin(), region_agent_load_.end(), 0);
        std::fill(junction_load_.begin(), junction_load_.end(), 0);

        for (const State& state : env_->curr_states) {
            const int r = region_for_location(state.location);
            if (r >= 0 && r < static_cast<int>(region_agent_load_.size())) {
                ++region_agent_load_[r];
            }
        }
    }

    // ---- ported: reset_loads (ref:1035). Background = opened tasks only.
    bool reset_loads(const std::vector<int>& proposed_schedule,
                     TimePoint endtime) {
        BackgroundProfileBuild build =
            build_background_profiles(proposed_schedule, endtime);
        if (build.failed || past_deadline(endtime)) return false;

        clear_background_loads();
        for (const TaskRouteProfile& profile : build.profiles) {
            apply_profile_load(profile, +1);
        }
        return !past_deadline(endtime);
    }

    // ---- ported: marginal_cost (ref:1059). weight>0 branches inert but kept.
    double marginal_cost(const TaskRouteProfile& profile) const {
        if (profile.distance >= kLargeCost / 2.0f) {
            return static_cast<double>(kLargeCost);
        }

        double cost = profile.distance;
        for (const CorridorUse& use : profile.corridor.directed) {
            const int cid = use.cid;
            const int sign = use.sign;
            if (cid < 0 || cid >= static_cast<int>(corridor_load_.size())) continue;

            const int si = sign_index(sign);
            const int oi = 1 - si;
            const int same = corridor_load_[cid][si];
            const int opposite = corridor_load_[cid][oi];
            const int total = same + opposite;
            const double length_scale = std::sqrt(
                static_cast<double>(std::max(1, topology_.corridor_length(cid))));

            cost += 2.5 * (2.0 * total + 1.0) * length_scale;
            cost += 7.0 * opposite * length_scale;  // DIRECTIONAL head-on lever
            cost += 0.8 * length_scale;

            if (convex_strength > 0.0) {
                const double capacity = std::max(1.0, length_scale);
                const double x0 = static_cast<double>(total) / capacity;
                const double x1 = static_cast<double>(total + 1) / capacity;
                const double marginal_cubic = x1 * x1 * x1 - x0 * x0 * x0;
                cost += convex_strength * 6.0 * marginal_cubic * length_scale;
            }

            if (queue_weight > 0.0 && cid < static_cast<int>(corridor_observed_queue_.size())) {
                cost += queue_weight * corridor_observed_queue_[cid] * length_scale;
            }

            if (temporal_weight > 0.0 && cid < static_cast<int>(corridor_time_load_.size())) {
                const int b = temporal_bin(use.eta);
                const int base = si * kTemporalBins;
                const int obase = oi * kTemporalBins;
                double temporal_pressure = corridor_time_load_[cid][base + b]
                    + 2.0 * corridor_time_load_[cid][obase + b];
                if (b > 0) {
                    temporal_pressure += 0.5 * corridor_time_load_[cid][base + b - 1];
                    temporal_pressure += 0.75 * corridor_time_load_[cid][obase + b - 1];
                }
                if (b + 1 < kTemporalBins) {
                    temporal_pressure += 0.5 * corridor_time_load_[cid][base + b + 1];
                    temporal_pressure += 0.75 * corridor_time_load_[cid][obase + b + 1];
                }
                cost += temporal_weight * temporal_pressure * length_scale;
            }
        }

        const int r = profile.destination_region;
        if (r >= 0 && r < static_cast<int>(region_agent_load_.size())) {
            const double cap = std::sqrt(
                static_cast<double>(std::max(1, region_free_cells_[r])));
            cost += 1.5 * (2.0 * region_agent_load_[r] + 1.0) / cap;

            if (basin_weight > 0.0) {
                const double escape = std::max(1.0,
                    static_cast<double>(region_escape_capacity_[r]) + cap / 10.0);
                cost += basin_weight * (2.0 * region_agent_load_[r] + 1.0) / escape;
            }

            if (queue_weight > 0.0 && r < static_cast<int>(region_observed_queue_.size())) {
                cost += 0.5 * queue_weight * region_observed_queue_[r] / cap;
            }
        }

        if (junction_weight > 0.0) {
            for (int junction : profile.junctions) {
                if (junction < 0 || junction >= static_cast<int>(junction_load_.size())) continue;
                cost += junction_weight * (2.0 * junction_load_[junction] + 1.0);
            }
        }

        return cost;
    }

    // ---- ported: apply_profile_load (ref:1140) -----------------------------
    void apply_profile_load(const TaskRouteProfile& profile, int delta) {
        for (const CorridorUse& use : profile.corridor.directed) {
            const int cid = use.cid;
            if (cid < 0 || cid >= static_cast<int>(corridor_load_.size())) continue;
            const int si = sign_index(use.sign);
            corridor_load_[cid][si] = std::max(0, corridor_load_[cid][si] + delta);

            const int b = temporal_bin(use.eta);
            const int idx = si * kTemporalBins + b;
            corridor_time_load_[cid][idx] = std::max(0, corridor_time_load_[cid][idx] + delta);
        }

        const int r = profile.destination_region;
        if (r >= 0 && r < static_cast<int>(region_agent_load_.size())) {
            region_agent_load_[r] = std::max(0, region_agent_load_[r] + delta);
        }

        for (int junction : profile.junctions) {
            if (junction < 0 || junction >= static_cast<int>(junction_load_.size())) continue;
            junction_load_[junction] = std::max(0, junction_load_[junction] + delta);
        }
    }

    // ---- ported: temporal_bin (ref:610) ------------------------------------
    static int temporal_bin(int eta) {
        if (eta < 16) return 0;
        if (eta < 32) return 1;
        if (eta < 64) return 2;
        return 3;
    }

    // ---- ported Hungarian reference (ref:1358). The one-worker path uses an
    // unbounded deadline; the parallel reference clone uses the bounded form. --
    static std::vector<int> hungarian_min_assignment(
        const std::vector<std::vector<double>>& cost) {
        return assignment_anneal::hungarian_assignment_until(
            cost, TimePoint::max());
    }

    // ---- persistent module state (built once by ensure_init) ----------------
    DistanceOracle oracle_;
    DistanceOracle::ExactTableMap frozen_exact_tables_;
    int last_worker_count_ = 0;
    int max_worker_count_ = 0;
    int last_cost_worker_count_ = 0;
    int last_prewarm_worker_count_ = 0;
    int last_prewarm_source_count_ = 0;
    int last_prewarm_cached_source_count_ = 0;
    int last_prewarm_new_source_count_ = 0;
    int last_batch_agent_count_ = 0;
    int last_full_clone_count_ = 0;
    int last_reference_clone_count_ = 0;
    int last_chain_count_ = 0;
    int last_chain_transitions_ = 0;
    int last_chain_accepts_ = 0;
    int last_unique_initial_assignments_ = 0;
    int last_unique_assignments_ = 0;
    bool parallel_mode_emitted_ = false;
    CorridorTopology topology_;
    SharedEnvironment* env_ = nullptr;
    bool initialized_ = false;
    Identity built_;

    // ---- congestion load scratch (recomputed each rematch) -----------------
    std::vector<std::array<int, 2>> corridor_load_;
    std::vector<std::array<int, 2 * kTemporalBins>> corridor_time_load_;
    std::vector<int> region_agent_load_;
    std::vector<int> region_free_cells_;
    std::vector<int> region_escape_capacity_;
    std::vector<int> junction_load_;
    std::vector<int> corridor_observed_queue_;
    std::vector<int> region_observed_queue_;
    std::vector<int> previous_locations_;
    std::vector<int> stalled_plan_calls_;
};

}  // namespace dp_fork::preopen
