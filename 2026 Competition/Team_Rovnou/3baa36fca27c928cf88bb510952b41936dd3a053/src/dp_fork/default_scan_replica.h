#pragma once
// ============================================================================
// src/dp_fork/default_scan_replica.h -- DefaultPlanner::schedule_plan's
// greedy scan, replicated LITERALLY, with the distance function injected.
//
// WHY THIS EXISTS. Corridor maps (fulfill: ratio 0.712 >= 0.5, walkable
// 38,643 >= 10,000) ship the DEFAULT scheduler, whose greedy makespan scan
// won the fulfill maps in competition -- and whose lazy get_h pays the cold
// BFS that pegs the boot phase at ~500ms/window
// (project_fulfill_sched_p95_is_boot_cold_bfs: 21 windows, 3829 roots,
// 1 assignment/window early; end-to-end warm-up receipt +4.6~5.7%).
// default_planner/* is overwritten by eval, so neither the scan nor its
// tables can be fixed THERE. This header replicates the scan so the CUSTOM
// path can run the same semantics fed by DistOracle's dense uint16 goal
// tables (dist_oracle.h goal_tables + goal_bfs_prefetch.h background
// builds), with get_h as the miss fallback.
//
// THE GOLDEN CONTRACT IS THE LITERAL OFFICIAL CODE (default_planner/
// scheduler.cpp:23-97), not an idealized greedy (the PIBT tie-break lesson:
// replicate, do not interpret):
//   - makespan(agent, task) = dist(agent_loc, locs[0]) + sum_w
//     dist(locs[w-1], locs[w]); an empty errand list costs 0.
//   - strict '<' comparison: an equal-cost later task never displaces the
//     incumbent.
//   - the deadline is probed before the outer per-agent scan, and inside the
//     scan every 10 LIVE task evaluations (count % 10 == 0); a mid-scan
//     expiry still assigns the best found so far -- the official break falls
//     through to the assignment.
//   - an assigned task leaves the pool for later agents; an agent with no
//     assignable task stays at -1.
// ONE DELIBERATE DIVERGENCE: the official scan iterates unordered_set in
// hash order; here the caller passes explicit vectors, so iteration order is
// the caller's choice and deterministic. Document the order at the call
// site; it is part of the arm's identity in an A/B.
// SECOND DELIBERATE DIVERGENCE: assign_root_dominance() evaluates one
// undominated representative per first-errand root. A completed agent scan is
// exactly equivalent to the literal scan. A deadline-limited best-so-far may
// differ because the evaluation order and probe count are compressed; the
// purpose is to make those partial scans disappear, not to claim monotonic
// quality for their prefixes. Cold rows never trigger preparation-time work:
// the whole window falls back to assign_greedy() until every required row is
// already cached by the background workers.
//
// This header is framework-independent (callbacks only) so the contract
// above is pinned by tests/default_scan_replica_test.cpp without a
// SharedEnvironment.
// ============================================================================

#include <algorithm>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace DPFork {
namespace DefaultScanReplica {

inline bool should_use_exact_consumer(bool use_default_scheduler,
                                      bool is_fulfill,
                                      bool prefetch_enabled,
                                      bool allpairs_ready) {
    return use_default_scheduler &&
           (prefetch_enabled || (is_fulfill && allpairs_ready));
}

struct Result {
    // agent id -> assigned task id, or -1 (agent stays free).
    std::unordered_map<int, int> assignment;
    int assigned = 0;
    bool deadline_hit = false;
    bool root_dominance_used = false;
    std::size_t root_groups = 0;
    long long candidate_evaluations = 0;
    std::size_t tail_ready = 0;
    std::size_t tail_misses = 0;
};

struct TailEntry {
    std::vector<int> locations;
    long long cost = 0;
};

class TailCache {
public:
    std::size_t size() const { return entries_.size(); }

    template <class TryDistFn>
    bool try_get(int task, const std::vector<int>& locations,
                 TryDistFn try_dist, long long& cost) {
        const auto found = entries_.find(task);
        if (found != entries_.end() && found->second.locations == locations) {
            cost = found->second.cost;
            return true;
        }

        long long computed = 0;
        for (std::size_t i = 1; i < locations.size(); ++i) {
            long long leg = 0;
            if (!try_dist(locations[i - 1], locations[i], leg)) return false;
            computed += leg;
        }
        entries_.insert_or_assign(task, TailEntry{locations, computed});
        cost = computed;
        return true;
    }

private:
    std::unordered_map<int, TailEntry> entries_;
};

struct RankedTask {
    int task = -1;
    std::size_t scan_rank = 0;
    long long tail = 0;
};

struct RootGroup {
    int root = -1;
    std::vector<RankedTask> tasks;
    std::size_t next = 0;
};

template <class TaskLocsFn>
std::vector<int> collect_distinct_roots(const std::vector<int>& tasks,
                                        TaskLocsFn task_locs) {
    std::vector<int> roots;
    std::unordered_set<int> seen;
    for (const int task : tasks) {
        for (const int root : task_locs(task)) {
            if (seen.insert(root).second) roots.push_back(root);
        }
    }
    return roots;
}

// AgentLocFn: (int agent_id) -> int location
// TaskLocsFn: (int task_id) -> const std::vector<int>& errand locations
// DistFn:     (int from, int to) -> long long
// ExpiredFn:  () -> bool, true once the deadline has passed
template <class AgentLocFn, class TaskLocsFn, class DistFn, class ExpiredFn>
Result assign_greedy(const std::vector<int>& agents,
                     const std::vector<int>& tasks, AgentLocFn agent_loc,
                     TaskLocsFn task_locs, DistFn dist, ExpiredFn expired) {
    Result r;
    for (const int a : agents) r.assignment[a] = -1;
    std::vector<char> taken(tasks.size(), 0);

    for (const int a : agents) {
        if (expired()) {
            r.deadline_hit = true;
            break;
        }
        long long best = std::numeric_limits<long long>::max();
        int best_idx = -1;
        int count = 0;  // counts LIVE evaluations, like the official set scan
        for (std::size_t j = 0; j < tasks.size(); ++j) {
            if (taken[j]) continue;
            if (count % 10 == 0 && expired()) {
                r.deadline_hit = true;
                break;
            }
            const std::vector<int>& locs = task_locs(tasks[j]);
            long long makespan = 0;
            int c_loc = agent_loc(a);
            for (const int loc : locs) {
                makespan += dist(c_loc, loc);
                c_loc = loc;
            }
            if (makespan < best) {
                best = makespan;
                best_idx = static_cast<int>(j);
            }
            ++count;
            ++r.candidate_evaluations;
        }
        // The official code assigns best-so-far even after a mid-scan break.
        if (best_idx >= 0) {
            taken[best_idx] = 1;
            r.assignment[a] = tasks[best_idx];
            ++r.assigned;
        }
    }
    return r;
}

inline bool ranked_task_less(const RankedTask& lhs, const RankedTask& rhs) {
    if (lhs.tail != rhs.tail) return lhs.tail < rhs.tail;
    return lhs.scan_rank < rhs.scan_rank;
}

template <class TaskLocsFn, class TryDistFn, class RootReadyFn>
bool build_root_groups(const std::vector<int>& tasks, TaskLocsFn task_locs,
                       TryDistFn try_dist, RootReadyFn root_ready,
                       TailCache& tail_cache, std::vector<RootGroup>& groups,
                       Result& result) {
    std::unordered_map<int, std::size_t> group_for_root;
    group_for_root.reserve(tasks.size());
    for (std::size_t rank = 0; rank < tasks.size(); ++rank) {
        const int task = tasks[rank];
        const std::vector<int>& locations = task_locs(task);
        long long tail = 0;
        if (!tail_cache.try_get(task, locations, try_dist, tail)) {
            ++result.tail_misses;
            return false;
        }
        const int root = locations.empty() ? -1 : locations.front();
        if (root >= 0 && !root_ready(root)) {
            ++result.tail_misses;
            return false;
        }
        ++result.tail_ready;
        auto [found, inserted] = group_for_root.emplace(root, groups.size());
        if (inserted) groups.push_back(RootGroup{root, {}, 0});
        groups[found->second].tasks.push_back(RankedTask{task, rank, tail});
    }
    for (RootGroup& group : groups) {
        std::sort(group.tasks.begin(), group.tasks.end(), ranked_task_less);
    }
    result.root_groups = groups.size();
    return true;
}

template <class DistFn, class ExpiredFn>
int best_group_for_agent(std::vector<RootGroup>& groups, int agent_location,
                         DistFn dist, ExpiredFn expired, Result& result) {
    long long best_cost = std::numeric_limits<long long>::max();
    std::size_t best_rank = std::numeric_limits<std::size_t>::max();
    int best_group = -1;
    int count = 0;
    for (std::size_t i = 0; i < groups.size(); ++i) {
        RootGroup& group = groups[i];
        if (group.next >= group.tasks.size()) continue;
        if (count % 10 == 0 && expired()) {
            result.deadline_hit = true;
            break;
        }
        const RankedTask& candidate = group.tasks[group.next];
        const long long first_leg =
            group.root < 0 ? 0 : dist(agent_location, group.root);
        const long long cost = first_leg + candidate.tail;
        if (cost < best_cost ||
            (cost == best_cost && candidate.scan_rank < best_rank)) {
            best_cost = cost;
            best_rank = candidate.scan_rank;
            best_group = static_cast<int>(i);
        }
        ++count;
        ++result.candidate_evaluations;
    }
    return best_group;
}

// Exact factorization of the complete official greedy scan:
//   cost(agent, task) = dist(agent, first_root) + task_tail.
// Within one root only the smallest (tail, current scan rank) can win. The
// selected root promotes its next representative after assignment.
template <class AgentLocFn, class TaskLocsFn, class DistFn, class TryDistFn,
          class RootReadyFn, class ExpiredFn>
Result assign_root_dominance(const std::vector<int>& agents,
                             const std::vector<int>& tasks,
                             AgentLocFn agent_loc, TaskLocsFn task_locs,
                             DistFn dist, TryDistFn try_dist,
                             RootReadyFn root_ready, ExpiredFn expired,
                             TailCache& tail_cache) {
    Result prepared;
    std::vector<RootGroup> groups;
    groups.reserve(tasks.size());
    if (!build_root_groups(tasks, task_locs, try_dist, root_ready, tail_cache,
                           groups, prepared)) {
        Result fallback = assign_greedy(agents, tasks, agent_loc, task_locs,
                                        dist, expired);
        fallback.tail_ready = prepared.tail_ready;
        fallback.tail_misses = prepared.tail_misses;
        return fallback;
    }

    prepared.root_dominance_used = true;
    for (const int agent : agents) prepared.assignment[agent] = -1;
    for (const int agent : agents) {
        if (expired()) {
            prepared.deadline_hit = true;
            break;
        }
        const int group_index = best_group_for_agent(
            groups, agent_loc(agent), dist, expired, prepared);
        if (group_index < 0) continue;
        RootGroup& group = groups[static_cast<std::size_t>(group_index)];
        prepared.assignment[agent] = group.tasks[group.next].task;
        ++group.next;
        ++prepared.assigned;
    }
    return prepared;
}

}  // namespace DefaultScanReplica
}  // namespace DPFork
