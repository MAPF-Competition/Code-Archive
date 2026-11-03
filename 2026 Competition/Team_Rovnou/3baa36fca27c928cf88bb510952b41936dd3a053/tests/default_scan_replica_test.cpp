// RED-first unit test for the DEFAULT-scheduler scan replica
// (src/dp_fork/default_scan_replica.h). Framework-independent asserts,
// mirroring the sched_cold_probe_test convention.
//
// WHAT THIS PINS. On corridor maps (fulfill: ratio 0.712 >= 0.5) the shipped
// scheduler is DefaultPlanner::schedule_plan — a greedy makespan scan whose
// competition win we must not disturb. The replica exists so the SAME
// semantics can be fed by DistOracle's dense uint16 goal tables instead of
// lazy get_h (whose cold BFS costs the boot phase ~500ms/window,
// project_fulfill_sched_p95_is_boot_cold_bfs). The golden contract is the
// LITERAL official code (scheduler.cpp:23-97), not an idealized greedy:
//   - makespan = dist(agent, loc[0]) + sum dist(loc[w-1], loc[w])   (t2)
//   - strict '<': an equal-cost later task NEVER displaces the incumbent (t6)
//   - deadline probed every 10 task evaluations (count % 10 == 0), and a
//     mid-scan expiry still assigns the best found so far (t5) — the official
//     inner break falls through to the assignment, it does not discard
//   - an expired deadline before an agent's scan stops the outer loop (t4)
//   - an assigned task leaves the pool for later agents (t3)
//   - no assignable task => agent keeps -1 and stays free (t7)
//
// Build: g++ -std=c++17 -O2 -I inc -I src -I . \
//   tests/default_scan_replica_test.cpp -o /tmp/x && /tmp/x
#include <cassert>
#include <iostream>
#include <unordered_map>
#include <vector>

#include "../src/dp_fork/default_scan_replica.h"

namespace DS = DPFork::DefaultScanReplica;

namespace {

struct World {
    std::unordered_map<int, int> agent_loc;
    std::unordered_map<int, std::vector<int>> task_locs;
    int dist_calls = 0;
    int expire_after = -1;  // -1 = never

    DS::Result run(const std::vector<int>& agents,
                   const std::vector<int>& tasks) {
        return DS::assign_greedy(
            agents, tasks,
            [&](int a) { return agent_loc.at(a); },
            [&](int t) -> const std::vector<int>& { return task_locs.at(t); },
            [&](int from, int to) {
                ++dist_calls;
                return static_cast<long long>(from > to ? from - to : to - from);
            },
            [&] { return expire_after >= 0 && dist_calls >= expire_after; });
    }

    DS::Result run_root_dominance(const std::vector<int>& agents,
                                  const std::vector<int>& tasks,
                                  DS::TailCache& tail_cache,
                                  bool rows_ready = true) {
        return DS::assign_root_dominance(
            agents, tasks,
            [&](int a) { return agent_loc.at(a); },
            [&](int t) -> const std::vector<int>& { return task_locs.at(t); },
            [&](int from, int to) {
                ++dist_calls;
                return static_cast<long long>(from > to ? from - to : to - from);
            },
            [&](int from, int to, long long& distance) {
                if (!rows_ready) return false;
                distance = static_cast<long long>(from > to ? from - to
                                                            : to - from);
                return true;
            },
            [&](int) { return rows_ready; },
            [&] { return expire_after >= 0 && dist_calls >= expire_after; },
            tail_cache);
    }
};

}  // namespace

// t1: single agent picks the smaller-makespan task.
static void t1_picks_min_makespan() {
    World w;
    w.agent_loc[7] = 0;
    w.task_locs[100] = {5};   // makespan 5
    w.task_locs[101] = {3};   // makespan 3
    const DS::Result r = w.run({7}, {100, 101});
    assert(r.assignment.at(7) == 101);
    assert(r.assigned == 1);
    std::cout << "t1 min makespan OK\n";
}

// t2: makespan sums the whole errand chain, not just the pickup leg.
// agent@0: task 100 = |0-1| + |1-9| = 9; task 101 = |0-6| = 6 -> 101 wins,
// even though 100's pickup (1) is closer than 101's (6).
static void t2_chain_sum() {
    World w;
    w.agent_loc[1] = 0;
    w.task_locs[100] = {1, 9};
    w.task_locs[101] = {6};
    const DS::Result r = w.run({1}, {100, 101});
    assert(r.assignment.at(1) == 101);
    std::cout << "t2 chain sum OK\n";
}

// t3: greedy order — the first agent takes the shared-cheapest task, the
// second gets what remains.
static void t3_pool_shrinks() {
    World w;
    w.agent_loc[1] = 0;
    w.agent_loc[2] = 0;
    w.task_locs[100] = {2};
    w.task_locs[101] = {8};
    const DS::Result r = w.run({1, 2}, {100, 101});
    assert(r.assignment.at(1) == 100);
    assert(r.assignment.at(2) == 101);
    assert(r.assigned == 2);
    std::cout << "t3 pool shrinks OK\n";
}

// t4: deadline already expired -> outer loop never scans, nothing assigned.
static void t4_expired_before_start() {
    World w;
    w.agent_loc[1] = 0;
    w.task_locs[100] = {2};
    w.expire_after = 0;
    const DS::Result r = w.run({1}, {100});
    assert(r.assigned == 0);
    assert(r.assignment.at(1) == -1);
    assert(r.deadline_hit);
    std::cout << "t4 expired before start OK\n";
}

// t5: the deadline is probed every 10 evaluations, and a mid-scan expiry
// still assigns the best-so-far. 12 tasks: costs 100,99,...,89 in iteration
// order; the global best (89, the 12th) sits past the probe at count=10, so
// the scan stops there and the best among the first 10 (91) is assigned —
// exactly what the official code does.
static void t5_midscan_assigns_best_so_far() {
    World w;
    w.agent_loc[1] = 0;
    std::vector<int> tasks;
    for (int k = 0; k < 12; ++k) {
        w.task_locs[200 + k] = {100 - k};
        tasks.push_back(200 + k);
    }
    w.expire_after = 10;  // each evaluation costs 1 dist call here
    const DS::Result r = w.run({1}, tasks);
    assert(r.deadline_hit);
    assert(r.assignment.at(1) == 209);  // cost 91, best among evals 0..9
    assert(r.assigned == 1);
    std::cout << "t5 mid-scan best-so-far OK\n";
}

// t6: strict '<' — an equal-cost later task never displaces the incumbent.
static void t6_tie_keeps_first() {
    World w;
    w.agent_loc[1] = 0;
    w.task_locs[100] = {4};
    w.task_locs[101] = {4};
    const DS::Result r = w.run({1}, {100, 101});
    assert(r.assignment.at(1) == 100);
    std::cout << "t6 tie keeps first OK\n";
}

// t7: no tasks -> -1, not an error; agent reported unassigned.
static void t7_no_tasks() {
    World w;
    w.agent_loc[1] = 0;
    const DS::Result r = w.run({1}, {});
    assert(r.assigned == 0);
    assert(r.assignment.at(1) == -1);
    assert(!r.deadline_hit);
    std::cout << "t7 no tasks OK\n";
}

// t8: scheduler-side prefetch sees every distinct errand root in the free-task
// pool, including tail errands, without enqueueing a shared root twice.
static void t8_collects_distinct_task_roots() {
    World w;
    w.task_locs[100] = {5, 7, 9};
    w.task_locs[101] = {7, 11};
    const std::vector<int> roots = DS::collect_distinct_roots(
        std::vector<int>{100, 101},
        [&](int task) -> const std::vector<int>& {
            return w.task_locs.at(task);
        });
    assert((roots == std::vector<int>{5, 7, 9, 11}));
    std::cout << "t8 distinct roots OK\n";
}

// t9: when every required row is ready and the scan completes, root
// dominance returns the literal greedy assignment. Shared pickup roots and
// agent-dependent first legs both participate in the fixture.
static void t9_root_dominance_matches_complete_literal_scan() {
    World literal;
    literal.agent_loc = {{1, 0}, {2, 20}, {3, 9}};
    literal.task_locs = {
        {100, {5, 8}}, {101, {5, 6}}, {102, {15, 19}},
        {103, {15, 16}}, {104, {9, 12}}, {105, {9, 10}}};
    World compressed = literal;
    const std::vector<int> agents = {1, 2, 3};
    const std::vector<int> tasks = {100, 101, 102, 103, 104, 105};
    const DS::Result expected = literal.run(agents, tasks);
    DS::TailCache tail_cache;
    const DS::Result actual =
        compressed.run_root_dominance(agents, tasks, tail_cache);
    assert(actual.assignment == expected.assignment);
    assert(actual.assigned == expected.assigned);
    assert(actual.root_dominance_used);
    assert(actual.root_groups == 3);
    assert(actual.candidate_evaluations < expected.candidate_evaluations);
    std::cout << "t9 complete root dominance equivalence OK\n";
}

// t10: equal tails within one pickup root retain the earlier current scan
// rank, exactly matching the official strict-'<' rule.
static void t10_equal_tail_keeps_current_scan_rank() {
    World literal;
    literal.agent_loc = {{1, 0}, {2, 0}};
    literal.task_locs = {{101, {5, 7}}, {100, {5, 3}}, {102, {9}}};
    World compressed = literal;
    const std::vector<int> agents = {1, 2};
    const std::vector<int> tasks = {101, 100, 102};
    const DS::Result expected = literal.run(agents, tasks);
    DS::TailCache tail_cache;
    const DS::Result actual =
        compressed.run_root_dominance(agents, tasks, tail_cache);
    assert(actual.assignment == expected.assignment);
    assert(actual.assignment.at(1) == 101);
    assert(actual.assignment.at(2) == 100);
    std::cout << "t10 root tie scan rank OK\n";
}

// t11: an unavailable tail row never invokes a builder from the compression
// preparation path. The arm falls back to the literal scan for this window.
static void t11_cold_tail_falls_back_without_compression() {
    World literal;
    literal.agent_loc = {{1, 0}};
    literal.task_locs = {{100, {5, 8}}, {101, {9, 10}}};
    World cold = literal;
    const DS::Result expected = literal.run({1}, {100, 101});
    DS::TailCache tail_cache;
    const DS::Result actual =
        cold.run_root_dominance({1}, {100, 101}, tail_cache,
                                /*rows_ready=*/false);
    assert(actual.assignment == expected.assignment);
    assert(!actual.root_dominance_used);
    assert(actual.tail_misses == 1);
    assert(tail_cache.size() == 0);
    std::cout << "t11 cold tail literal fallback OK\n";
}

// t12: two pickup roots collapse four tasks to two candidates per agent.
// Once a representative is assigned, the next task in that root is promoted.
static void t12_candidate_count_is_root_bounded() {
    World literal;
    literal.agent_loc = {{1, 0}, {2, 10}};
    literal.task_locs = {
        {100, {2, 3}}, {101, {2, 6}}, {102, {8, 9}}, {103, {8, 12}}};
    World compressed = literal;
    const std::vector<int> agents = {1, 2};
    const std::vector<int> tasks = {100, 101, 102, 103};
    const DS::Result expected = literal.run(agents, tasks);
    DS::TailCache tail_cache;
    const DS::Result actual =
        compressed.run_root_dominance(agents, tasks, tail_cache);
    assert(actual.assignment == expected.assignment);
    assert(expected.candidate_evaluations == 7);
    assert(actual.candidate_evaluations == 4);
    assert(actual.root_groups == 2);
    std::cout << "t12 candidate count root bounded OK\n";
}

// t13: deadline-limited output is deliberately not literal-replica output.
// Compression completes more agent scans before the same wall-clock probe;
// only completed scans claim assignment equivalence.
static void t13_deadline_prefix_is_deliberate_divergence() {
    World literal;
    for (int a = 0; a < 6; ++a) literal.agent_loc[a] = 0;
    std::vector<int> tasks;
    for (int k = 0; k < 12; ++k) {
        const int task = 200 + k;
        literal.task_locs[task] = {(k % 2 == 0) ? 2 : 8};
        tasks.push_back(task);
    }
    World compressed = literal;
    literal.expire_after = 10;
    compressed.expire_after = 10;
    const std::vector<int> agents = {0, 1, 2, 3, 4, 5};
    const DS::Result old_prefix = literal.run(agents, tasks);
    DS::TailCache tail_cache;
    const DS::Result compressed_prefix =
        compressed.run_root_dominance(agents, tasks, tail_cache);
    assert(old_prefix.deadline_hit);
    assert(compressed_prefix.deadline_hit);
    assert(old_prefix.assigned == 1);
    assert(compressed_prefix.assigned == 5);
    std::cout << "t13 deadline divergence OK\n";
}

int main() {
    t1_picks_min_makespan();
    t2_chain_sum();
    t3_pool_shrinks();
    t4_expired_before_start();
    t5_midscan_assigns_best_so_far();
    t6_tie_keeps_first();
    t7_no_tasks();
    t8_collects_distinct_task_roots();
    t9_root_dominance_matches_complete_literal_scan();
    t10_equal_tail_keeps_current_scan_rank();
    t11_cold_tail_falls_back_without_compression();
    t12_candidate_count_is_root_bounded();
    t13_deadline_prefix_is_deliberate_divergence();
    std::cout << "default_scan_replica_test: ALL OK\n";
    return 0;
}
